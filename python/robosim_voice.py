"""Talking to the robot: listen to what you say, and speak out loud. Both
work offline, on your own computer.

    import robosim_voice

    text = robosim_voice.listen(seconds=5)    # what it heard, or ""
    robosim_voice.speak("Hello, I am ready.")
    print(robosim_voice.check())              # what works on this computer

Listening needs `pip install sounddevice faster-whisper`. The first time, it
downloads a speech model of about 150 MB. Speaking uses the voices of the
computer: they come with macOS and Windows, and on Linux with
`sudo apt install espeak-ng`.

The app calls it like this, and you can too:

    python robosim_voice.py check
    python robosim_voice.py listen --seconds 5
    python robosim_voice.py say Hello there

In a robosim program, `robot.say(text)` and `robot.listen()` use the robot's
own speaker and microphone when it has them, and this module when not.
"""

import argparse
import importlib.util
import json
import os
import shutil
import struct
import subprocess
import sys
import wave

try:
    from robosim import RoboSimError as _Base
except ImportError:  # robosim.py is not beside this file
    _Base = Exception

__all__ = ["listen", "speak", "check", "VoiceError"]

#: The rate that the speech model hears at.
RATE = 16000

_LISTEN_HINT = "pip install sounddevice faster-whisper"
_models = {}


class VoiceError(_Base):
    """Listening or speaking does not work: the message says what to install."""


def listen(seconds=5.0, model="base", language=None, file=None):
    """Records `seconds` from the computer's microphone, or reads a WAV
    `file`, and returns the words that it heard: "" if none.

    model     the speech model: tiny, base, small, medium or large-v3.
              Larger ones understand better, and are slower.
    language  such as "en" or "de". None: it finds out by itself.
    """
    if not _have("faster_whisper"):
        raise VoiceError(f"Listening needs two Python packages: {_LISTEN_HINT}")
    import numpy

    if file is not None:
        samples, rate = _read_wav(file)
        samples = numpy.asarray(_resample(samples, rate, RATE), dtype=numpy.float32)
    else:
        samples = _record(seconds)
    # Nothing but silence: the model would make words up.
    if len(samples) == 0 or float(numpy.abs(samples).max()) < 0.01:
        return ""
    whisper = _model(model)
    segments, _ = whisper.transcribe(samples, language=language, vad_filter=True)
    return "".join(s.text for s in segments).strip()


def speak(text):
    """Says `text` out loud with the computer's voice. Waits until it is said."""
    text = str(text).strip()
    if not text:
        return
    if _have("pyttsx3"):
        try:
            import pyttsx3

            engine = pyttsx3.init()
            engine.say(text)
            engine.runAndWait()
            return
        except Exception:  # its voices may be missing: try the others
            pass
    for _, command, env, feed in _speakers(text):
        if _run(command, feed, env):
            return
    if sys.platform == "darwin":
        hint = "the command `say`, which comes with macOS, did not work"
    elif sys.platform == "win32":
        hint = "Windows voices did not work: pip install pyttsx3"
    else:
        hint = "install a voice: sudo apt install espeak-ng"
    raise VoiceError(f"The computer cannot speak: {hint}")


def check():
    """What works on this computer, without recording or downloading anything:
    {"listen": bool, "speak": bool, "speaker": the voice's name or None,
    "missing": what to install}."""
    missing = []
    can_listen = _have("sounddevice") and _have("faster_whisper")
    if not can_listen:
        missing.append(f"To listen: {_LISTEN_HINT}")
    speaker = "pyttsx3" if _have("pyttsx3") else None
    if speaker is None:
        found = [name for name, command, _, _ in _speakers("") if shutil.which(command[0])]
        speaker = found[0] if found else None
    if speaker is None:
        if sys.platform in ("win32", "darwin"):
            missing.append("To speak: pip install pyttsx3")
        else:
            missing.append("To speak: sudo apt install espeak-ng")
    return {
        "listen": can_listen,
        "speak": speaker is not None,
        "speaker": speaker,
        "missing": missing,
    }


def _have(module):
    try:
        return importlib.util.find_spec(module) is not None
    except (ImportError, ValueError):
        return False


def _speakers(text):
    """The voices to try: a name, the command, its environment, and what to
    give it on its standard input. The text goes in by the standard input, the
    environment, or as one whole argument, never into a command line that a
    shell reads, so that nothing in it can change the command."""
    found = []
    if sys.platform == "darwin":
        # Without words on its command line, `say` reads them from its input.
        found.append(("say", ["say"], None, text))
    if sys.platform == "win32":
        script = (
            "Add-Type -AssemblyName System.Speech; "
            "(New-Object System.Speech.Synthesis.SpeechSynthesizer).Speak($env:ROBOSIM_SAY)"
        )
        env = dict(os.environ, ROBOSIM_SAY=text)
        for shell in ("powershell", "pwsh"):
            command = [shell, "-NoProfile", "-NonInteractive", "-Command", script]
            found.append(("Windows voices", command, env, None))
    # After --, the text is never taken for an option.
    found.append(("spd-say", ["spd-say", "-w", "--", text], None, None))
    found.append(("espeak-ng", ["espeak-ng", "--stdin"], None, text))
    found.append(("espeak", ["espeak", "--stdin"], None, text))
    return found


def _run(command, feed, env):
    """Runs a voice, with `feed` on its input. Returns whether it worked."""
    program = shutil.which(command[0])
    if program is None:
        return False
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    try:
        done = subprocess.run(
            [program, *command[1:]],
            input=feed,
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            text=True,
            encoding="utf-8",
            timeout=30 + len(" ".join(command) + (feed or "")) / 5,
            creationflags=flags,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return done.returncode == 0


def _record(seconds):
    if not _have("sounddevice"):
        raise VoiceError(f"Listening needs two Python packages: {_LISTEN_HINT}")
    try:
        import sounddevice
    except OSError as e:
        raise VoiceError(
            "sounddevice needs PortAudio. On Linux: sudo apt install libportaudio2"
        ) from e
    import numpy

    try:
        audio = sounddevice.rec(int(seconds * RATE), samplerate=RATE, channels=1, dtype="int16")
        sounddevice.wait()
    except Exception as e:
        raise VoiceError(f"The microphone did not work: {e}") from e
    return audio.reshape(-1).astype(numpy.float32) / 32768.0


def _model(name):
    if name not in _models:
        from faster_whisper import WhisperModel

        try:
            _models[name] = WhisperModel(name, device="cpu", compute_type="int8")
        except Exception as e:
            raise VoiceError(
                f"The speech model '{name}' could not be loaded. The first time, "
                f"it is downloaded, which needs the internet: {e}"
            ) from e
    return _models[name]


def _read_wav(path):
    """The first channel of a WAV file, from -1 to 1, and its rate."""
    try:
        with wave.open(str(path), "rb") as w:
            channels, width, rate = w.getnchannels(), w.getsampwidth(), w.getframerate()
            raw = w.readframes(w.getnframes())
    except (OSError, EOFError, wave.Error) as e:
        raise VoiceError(f"{path} is not a WAV file that can be read: {e}") from e
    frame = channels * width
    count = len(raw) // frame
    if width == 1:
        return [(raw[i * frame] - 128) / 128.0 for i in range(count)], rate
    if width == 2:
        values = struct.unpack(f"<{count * channels}h", raw[: count * frame])
        return [v / 32768.0 for v in values[::channels]], rate
    if width == 3:
        samples = []
        for i in range(count):
            b = raw[i * frame : i * frame + 3]
            samples.append(int.from_bytes(b, "little", signed=True) / 8388608.0)
        return samples, rate
    if width == 4:
        values = struct.unpack(f"<{count * channels}i", raw[: count * frame])
        return [v / 2147483648.0 for v in values[::channels]], rate
    raise VoiceError(f"{path} has {8 * width}-bit samples, which cannot be read")


def _resample(samples, rate, to):
    """The samples at another rate, by drawing straight lines between them."""
    if rate == to or not samples:
        return list(samples)
    count = int(len(samples) * to / rate)
    last = len(samples) - 1
    out = []
    for i in range(count):
        at = i * rate / to
        j = min(int(at), last)
        k = min(j + 1, last)
        part = at - j
        out.append(samples[j] * (1 - part) + samples[k] * part)
    return out


def _main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description="Listen and speak, offline.")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("check", help="say what works on this computer, as JSON")
    hear = commands.add_parser("listen", help="print what the microphone heard")
    hear.add_argument("--seconds", type=float, default=5.0)
    hear.add_argument("--model", default="base")
    hear.add_argument("--language")
    hear.add_argument("--file", help="a WAV file instead of the microphone")
    talk = commands.add_parser("say", help="say the words out loud")
    talk.add_argument("text", nargs="+")
    args = parser.parse_args(argv)
    try:
        if args.command == "check":
            print(json.dumps(check()))
        elif args.command == "listen":
            text = listen(args.seconds, args.model, args.language, args.file)
            print(text)
        else:
            speak(" ".join(args.text))
    except Exception as e:
        print(str(e) or type(e).__name__, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(_main())
