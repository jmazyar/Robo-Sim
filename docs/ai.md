# AI: robots that see, and tasks in plain language

A Python program can ask what the robot's camera sees, go to what it found, and be written for you from a task in plain language. The same program runs in the simulation and on the real robot: only the command that starts it changes.

```sh
python fetch.py                                # in the simulation
python fetch.py --real tcp/192.168.1.20:7447   # on the real robot
```

[examples/fetch.py](../examples/fetch.py) looks around for a crate, drives to it, and stops in front of it. In the app, **Find** in the panel does the same for any thing, and the robot can [listen and speak](#talking-to-the-robot). The [Python page](python.md) explains the rest of `robosim`.

In the app, **Program → Program…** does all of this in one window: write the task, have the program written, read it, and run it with the robot in the view.

## Seeing things

```python
import robosim

def task(sim):
    """Goes to the nearest crate."""
    crates = sim.robot.see(name="crate")
    if crates:
        print(crates[0].name, crates[0].distance, crates[0].position)
        sim.robot.go_to(crates[0])
        sim.run_until_done(60)

if __name__ == "__main__":
    robosim.main(task)
```

`robot.see()` takes a picture, and a **detector** finds things in it. For each thing it gives:

| | |
| --- | --- |
| `name` | what it is, such as `crate` |
| `box` | the pixels around it: left, top, right, and bottom |
| `score` | how sure the detector is, from 0 to 1 |
| `distance` | how far it is from the camera, in metres, from the depth camera |
| `position` | where it is, x, y, z, in the same coordinates as `navigate_to` |
| `direction` | its direction from straight ahead, in radians: left is positive |

The nearest thing comes first. `see(name="crate")` keeps only things whose name contains "crate". Without a depth camera, `distance` and `position` are None, but `direction` is known, so the robot can still turn towards a thing.

`robot.go_to(thing)` plans a way to the thing and stops 0.8 m before it, facing it. An arm moves its tool to 10 cm above it instead. Wait until `robot.reached`, as for `navigate_to`.

`robot.camera()` gives the picture itself: its colours in `picture.rgb`, the distance of every pixel in `picture.depth`, `picture.save("seen.png")`, and `picture.to_numpy()` for AI libraries.

## Detectors

A detector gets a picture and returns what it recognized. Choose one for each place the program runs:

| Detector | In the simulation | On the real robot | Needs |
| --- | --- | --- | --- |
| `robosim.Names()` | Recognizes the scene's things by their names | — | nothing |
| `robosim.Colors({"crate": (194, 148, 92)})` | Finds patches of a colour | The same | nothing |
| `robosim.Yolo()` | — | Recognizes 80 kinds of everyday things, such as people, chairs, and bottles, or what your own model was trained on | `pip install ultralytics` |
| `robosim.HuggingFace(...)` | — | Recognizes things with a [model from the Hugging Face Hub](#models-from-hugging-face), downloaded once, then offline | `pip install transformers torch pillow` |
| `robosim_ai.Finder(["red crate", "open door"])` | Finds what you describe in words | The same | an [AI service](#ai-services) that sees pictures |
| A function of your own | Anything | Anything | your choice |

In the simulation, `see()` uses `Names()` unless it is given another detector. A real robot always needs one:

```python
detector = robosim.Colors({"crate": CRATE}) if sim.robot.real else None
crates = sim.robot.see(detector, name="crate")
```

**Why names in the simulation?** Simulated pictures show plain coloured shapes, and a detector trained on photos, such as YOLO, does not recognize a "crate" in a brown box. So in the simulation, things are recognized by the names that the scene gives them, as a well-trained detector would recognize them on the real robot. `Names(miss=0.2, smallest=50)` makes it miss a fifth of them, and everything smaller than 50 pixels, as real detectors do. `Colors` and `Finder` work the same in both places.

**A detector of your own** is any function that takes a picture and returns a list of `robosim.Thing(name, box, score)`, or of tuples `(name, box, score)`:

```python
def red_things(picture):
    model_output = my_model(picture.to_numpy())
    return [(o.label, o.box, o.confidence) for o in model_output]

sim.robot.see(red_things)
```

**Finder** sends each picture to an AI and asks for the things that you describe. It understands descriptions such as "the crate nearest the door" and needs no training, but each picture takes a few seconds. It uses Claude unless you choose another [AI service](#ai-services) that sees pictures:

```python
finder = robosim_ai.Finder(["red crate"])                       # Claude
finder = robosim_ai.Finder(["red crate"], provider="gemini")    # Google's Gemini
finder = robosim_ai.Finder(["red crate"], provider="ollama")    # on your own computer
```

`model=...` chooses the model, and `effort="low"` how hard Claude looks. A service without a model that sees pictures, such as Groq, says so: name one with `model=...`.

### Models from Hugging Face

The [Hugging Face Hub](https://huggingface.co/models?pipeline_tag=object-detection) has thousands of ready-made models that recognize things in pictures. `robosim.HuggingFace` downloads one the first time, keeps it, and then runs it on your computer, without the internet and without a key. First `pip install transformers torch pillow` (or `pip install robosim[hf]`). Two kinds work:

- **Models that know a list of things**, such as [`facebook/detr-resnet-50`](https://huggingface.co/facebook/detr-resnet-50) (the default), which knows 80 everyday things: people, chairs, bottles, and more.
- **Models that find what you name in words**, such as [`google/owlv2-base-patch16-ensemble`](https://huggingface.co/google/owlv2-base-patch16-ensemble) or [`IDEA-Research/grounding-dino-tiny`](https://huggingface.co/IDEA-Research/grounding-dino-tiny). Like `Finder`, but on your own computer and much faster. Give them `things`:

```python
detector = robosim.HuggingFace()                                       # 80 everyday things
detector = robosim.HuggingFace("google/owlv2-base-patch16-ensemble",
                               things=["red crate", "pallet", "person"])
crates = sim.robot.see(detector, name="crate")
```

`smallest_score=0.3` leaves out less sure detections. Like `Yolo`, these models are made for real camera pictures, not the plain shapes of the simulation. The first picture takes longer, while the model loads; a computer with a graphics card (NVIDIA, with the CUDA build of torch) is much faster.

Hugging Face is used in three ways in Robo-Sim:

| What | How |
| --- | --- |
| Recognize things in pictures, on your computer | `robosim.HuggingFace(...)`, above |
| A YOLO model someone trained, such as for one kind of part | Download its `.pt` file from the Hub, then `robosim.Yolo("its-file.pt")` |
| Chat models that write programs and drive | Online, with `--provider huggingface` and a token; or downloaded to your computer through [Ollama](#models-on-your-own-computer) |

## Finding things

In the app, type the name of a thing, such as `crate`, under **Find or say** in the panel, or pick one of the scene's things from the ▾ menu beside it, and choose **Find**. It sends the robot to look for it, and shows the program in the Program window. It runs this program, which you can write yourself too:

```python
import robosim

robosim.main(lambda sim: robosim.find(sim, "crate") is not None)
```

`robosim.find(sim, "crate")` does what a person would do:

1. The robot turns once around and looks.
2. If no crate is in sight, it goes to the scene's places one by one and looks around there. Places whose name mentions the thing, such as "Crates", come first, then the nearest.
3. When it sees one, it goes there and stops in front of it.

It says what it does as it goes: "Looking around for crate", "Going to look from Aisle 1", "Found a crate 2.1 m away", "In front of the crate." It returns the thing, or None if it found none. `find(sim, "crate", places=False)` only looks around where the robot stands.

In the simulation, things are recognized by their names. A real robot needs a detector, as for `see`:

```python
crate = robosim.find(sim, "crate", robosim.Colors({"crate": (194, 148, 92)}))
```

[examples/fetch.py](../examples/fetch.py) is the same in a program of its own.

## Talking to the robot

The robot can speak, and listen to what you say. Both work offline, on your own computer: nothing is sent to the internet.

**To listen**, the computer needs two Python packages:

```sh
pip install sounddevice faster-whisper
```

The first time it listens, it downloads a speech model of about 150 MB. After that, it needs no internet. On Linux, `sounddevice` also needs `sudo apt install libportaudio2`.

**To speak**, it uses the computer's own voices:

| Computer | Voice | Needs |
| --- | --- | --- |
| Windows | Windows voices | nothing |
| macOS | `say` | nothing |
| Linux | `spd-say` or `espeak-ng` | `sudo apt install espeak-ng` |

With `pip install pyttsx3`, that is used first on every computer.

**In the app**, **Program → Voice…** shows what works on this computer and what to install, and sets how long it listens, the speech model, and whether it answers out loud. **Speak** in the panel, under **Find or say**, listens for four seconds. Then:

| You say | The robot |
| --- | --- |
| "go to the kitchen" | goes to the scene's place of that name |
| "find the crate" | looks for a crate, as **Find** does |
| "stop" | stops |
| anything else | gets it as a task in **Program → Program…**, which writes a program for it |

**In a program**, `robot.say("I found the crate.")` speaks, and `robot.listen(seconds=5)` returns the words it heard:

```python
def task(sim):
    sim.robot.say("Where shall I go?")
    place = sim.robot.listen()
    sim.robot.go_to(place)
    sim.run_until_done(60)
```

If the computer cannot speak, `say` prints the words instead, so the program goes on.

**On a real robot**, `say` and `listen` use the robot's own speaker and microphone when it has them: through ROS 2 with `sound_play` and `audio_capture`. [The guide](guide.md#5-move-to-the-real-robot) shows how to set them up. A robot without them uses the computer's.

## Names in scenes

Any box or cylinder of a scene can have a name:

```toml
[[box]]
pos = [9.0, -2.0, 0.25]
size = [0.5, 0.5, 0.5]
mass = 8.0
name = "crate"
```

In the scene editor, **Name** in the item's window sets it. **Shelf**, **Table**, **Crate**, and **Person** come with their names. Things without a name are not recognized, as walls are not. The included scenes name their shelves, crates, person, table, and cubes.

## Tasks in plain language

`robosim_ai` asks a language model to write the program for a task:

```sh
pip install anthropic
ant auth login          # or set ANTHROPIC_API_KEY
python -m robosim_ai "find the crate and stop in front of it" -o fetch.py
python fetch.py
```

That uses Claude. Any other [AI service](#ai-services) works the same way, with `--provider`:

```sh
pip install openai
export GEMINI_API_KEY=...       # on Windows: set GEMINI_API_KEY=...
python -m robosim_ai "find the crate" --provider gemini -o fetch.py
```

To fix a program that stopped with an error, give it the program and what Python printed:

```sh
python fetch.py 2> error.txt
python -m robosim_ai "find the crate" --fix fetch.py --error error.txt -o fetch.py
```

The model gets the task, the robot's file and the scene's file if it finds them, and what `robosim` has, so it uses only what exists: Claude reads all of `robosim.py`; other services get a short summary of its functions, which fits the smaller memory of models on your own computer. It writes a complete program with `robosim.main`, which takes `--real` like any other. Read the program before it drives a real robot.

| Option | |
| --- | --- |
| `--robot amr --scene warehouse` | what it runs on in the simulation, and tells the model about |
| `-o fetch.py` | the file to write; without it, the program is shown |
| `--run` | then run it in the simulation |
| `--fix fetch.py --error error.txt` | fix that program, with what Python printed when it stopped, instead of writing a new one |
| `--effort high` | how hard Claude thinks: `low`, `medium`, `high`, `xhigh`, or `max` |
| `--provider gemini` | another [AI service](#ai-services): `claude` (the default), `openai`, `gemini`, `deepseek`, `qwen`, `kimi`, `mistral`, `grok`, `groq`, `openrouter`, `huggingface`, `ollama`, `lmstudio`, or `custom` |
| `--model NAME` | another model of that service; `python -m robosim_ai --list-models --provider gemini` lists them |
| `--base-url URL` | another address for the service, such as `--provider custom --base-url http://my-server:8000/v1` for any service that speaks OpenAI's API |

From Python:

```python
import robosim_ai

program = robosim_ai.write_program("pick up the red cube", robot="arm6", scene="workcell")
program = robosim_ai.write_program("find the crate", provider="deepseek")
```

## AI services

Robo-Sim can ask many AI services. Claude is the default. Every other one speaks OpenAI's API, so it needs one Python package, `pip install openai`, and a key, which you get from the service's website and put in an environment variable:

```sh
export DEEPSEEK_API_KEY=sk-...          # macOS and Linux
set DEEPSEEK_API_KEY=sk-...             # Windows
```

| `--provider` | Service | Costs | Key in |
| --- | --- | --- | --- |
| `claude` | [Claude](https://platform.claude.com), by Anthropic | paid | `ant auth login`, or `ANTHROPIC_API_KEY` |
| `openai` | [OpenAI](https://platform.openai.com/api-keys) | paid | `OPENAI_API_KEY` |
| `gemini` | [Gemini](https://aistudio.google.com/apikey), by Google | free tier, then paid | `GEMINI_API_KEY` |
| `deepseek` | [DeepSeek](https://platform.deepseek.com/api_keys) | paid, very cheap | `DEEPSEEK_API_KEY` |
| `qwen` | [Qwen](https://modelstudio.console.alibabacloud.com/), by Alibaba (international) | free trial quota, then paid | `DASHSCOPE_API_KEY` |
| `kimi` | [Kimi](https://platform.kimi.ai/), by Moonshot AI | paid | `MOONSHOT_API_KEY` |
| `mistral` | [Mistral AI](https://console.mistral.ai/api-keys) | free plan to try, then paid | `MISTRAL_API_KEY` |
| `grok` | [Grok by xAI](https://console.x.ai): the Grok models, as in X; sees pictures | paid | `XAI_API_KEY` |
| `groq` | [Groq](https://console.groq.com/keys): open models, very fast | free tier with limits | `GROQ_API_KEY` |
| `openrouter` | [OpenRouter](https://openrouter.ai/keys): hundreds of models with one key | some models free | `OPENROUTER_API_KEY` |
| `huggingface` | [Hugging Face](https://huggingface.co/settings/tokens): open models from the Hub | monthly free credits, then paid | `HF_TOKEN` |
| `ollama` | [Ollama](https://ollama.com), on your own computer | free | no key |
| `lmstudio` | [LM Studio](https://lmstudio.ai), on your own computer | free | no key |
| `custom` | any other service that speaks OpenAI's API, with `--base-url` | — | `ROBO_SIM_AI_KEY`, if it needs one |

`custom` has its own variable, `ROBO_SIM_AI_KEY`, so that an OpenAI key is never sent to another company's server. Only when `--base-url` is OpenAI's own address (`https://api.openai.com/v1`) does it fall back to `OPENAI_API_KEY`. In the same way, a named service sent to another address with `--base-url` gets only `ROBO_SIM_AI_KEY`, never its own key.

Each service has a model it uses unless you choose another with `--model`. Models come and go, so ask the service which it has now:

```sh
python -m robosim_ai --providers                          # every service, and whether its key is set
python -m robosim_ai --list-models --provider deepseek    # the models it has now
```

Which is best? Claude writes the most reliable programs. Gemini, Groq, and OpenRouter's free models cost nothing to try. Ollama and LM Studio keep everything on your computer and work without the internet, but small models write weaker programs. To find things in pictures, the service needs a model that sees pictures: Groq, LM Studio, and `custom` have none by default.

## Models on your own computer

[Ollama](https://ollama.com) runs AI models on your own computer: free, private, and without the internet once a model is downloaded. A model of 7 billion parameters ("7b") needs about 8 GB of memory; larger ones write better programs but need more.

1. Install Ollama from [ollama.com/download](https://ollama.com/download) and start it. On Windows and macOS, it starts with its app; on Linux, `ollama serve`.
2. Download a model:

   ```sh
   python -m robosim_ai --pull qwen2.5-coder:7b
   ```

   It says how far it got: `Downloading qwen2.5-coder:7b: 42%`, then `Done: qwen2.5-coder:7b`. `ollama pull qwen2.5-coder:7b` does the same.
3. Use it:

   ```sh
   python -m robosim_ai "find the crate" --provider ollama --model qwen2.5-coder:7b -o fetch.py
   ```

**Models from Hugging Face.** Ollama also downloads models straight from the [Hugging Face](https://huggingface.co/models?library=gguf) hub, by the name `hf.co/USER/REPO`, or `hf.co/USER/REPO:QUANT` for one size of it. The model must come as GGUF files:

```sh
python -m robosim_ai --pull hf.co/bartowski/Qwen2.5-Coder-7B-Instruct-GGUF:Q4_K_M
python -m robosim_ai "find the crate" --provider ollama --model hf.co/bartowski/Qwen2.5-Coder-7B-Instruct-GGUF:Q4_K_M
```

Good models to start with: `qwen2.5-coder:7b` writes programs, and `qwen2.5vl:7b` sees pictures, for `Finder(..., provider="ollama")`.

**LM Studio** does the same with a window: download a model in it, load it, and start its server. `--provider lmstudio` then uses the loaded model.

**Room for the whole task.** A model reads only as much as fits in its *context length*. Writing a program takes about 8,000 tokens: the rules, the robot's and the scene's files, and a short summary of `robosim`. Some Ollama versions give models only 4,096 unless told otherwise, and then quietly drop the rest, so the program comes out wrong. To give it more room, either:

- in the Ollama app, open **Settings** and move **Context length** to 16k or more, or
- start Ollama with the environment variable `OLLAMA_CONTEXT_LENGTH=16384`, such as `OLLAMA_CONTEXT_LENGTH=16384 ollama serve`.

In LM Studio, set **Context Length** when you load the model.

## Explaining a run

The AI can look at what happened in a run and explain it: what the robot did, what went wrong or looks odd, such as bumping into things, going back and forth, being slow, or drifting off, and what to change in the program or the robot's settings. Put what was recorded in a folder, with any of these files:

| File | What is in it |
| --- | --- |
| `run.csv` | the numbers from the app's graphs: a header row, then one row of numbers for each moment |
| `program.py` | the program |
| `output.txt` | what it printed |
| `robot.toml`, `scene.toml` | the robot's and the scene's files |
| `events.txt` | what happened, such as bumps |

```sh
python -m robosim_ai --analyze my_run
python -m robosim_ai --analyze my_run --question "Why does it stop before the shelf?" -o answer.md
```

The answer is shown, and written to `-o` if given. A long `run.csv` is summed up first, with the smallest, largest, average and last value of each column and 200 of its rows, so a long run costs no more than a short one. `--provider` and `--model` choose the AI, as above. From Python:

```python
print(robosim_ai.analyze_run("my_run", "Why is it so slow?"))
```

## The AI pilot

The AI can also drive the robot itself, live. Every second, it gets the task, where the robot is, how fast it goes, what its laser sees ahead, left, right and behind, what its camera recognizes, and what came of its last actions. It answers with one action: drive at a speed for a few seconds, go to a position or one of the scene's places, stop, say something, or finish.

```sh
python -m robosim_ai --pilot "drive to the kitchen and say hello" --robot amr --scene home
python -m robosim_ai --pilot "look for the crate" --provider gemini --seconds 60
```

It prints each action and why, such as `12.0 s  go to Kitchen: the task names it`. It stops when the AI says it is done, after `--seconds` (120 unless given), or when three answers in a row make no sense. It is a robosim program like any other, so it runs in the app's view, and on the real robot with `--real`.

In the app, **Let the AI drive** in the Program window starts it. With real robots connected, it drives the first of them, through the app, once you tick **Let the AI drive the real robot**: the switch is off again each time real robots connect. It moves only a robot that you chose **Let it drive** for in the Real robot window, at the safe speed chosen there. **STOP**, Space and **STOP ALL** end its driving at once, and a robot that is not heard for 2 seconds gets nothing but stop. It is told what the robot's laser measures, where it is and the scene's places; what its camera sees needs a detector, as for `see`. It does not start while that robot only listens.

**Safety.** The AI's speeds are kept within the robot's limits from its file, and every drive stops by itself after at most five seconds. Still, an AI can misjudge what it sees. Try a task in the simulation first. On a real robot, start slowly with `--speed 0.2`, keep people away, and **keep the emergency stop at hand**.

From Python:

```python
import robosim, robosim_ai

def task(sim):
    """Lets an AI drive to the kitchen."""
    return robosim_ai.pilot(sim, "drive to the kitchen", provider="deepseek")

if __name__ == "__main__":
    robosim.main(task, scene="home")
```

## AI missions

A mission is the next step up: say *find and photograph the red crate*, and the robot plans the steps, does them, takes checked photos, remembers where it saw things, and writes a report. It works with or without an AI service. In the app: **Program → AI missions…**. See [AI missions](missions.md).

```sh
python -m robosim_missions --mission "find and photograph the red crate"
```

## Moving to the real robot

- **The camera.** The robot file names its camera's topic, and the depth camera's, in `[topics]` as `camera` and `depth`. Without depth, `see()` gives directions but not positions. `see()` takes the depth picture only when it is as large as the colour picture, as aligned depth from RealSense and similar cameras is. See [Run on a real robot](real-robots.md).
- **Where the camera is.** `camera` in the robot file gives its position, tilt, and field of view, which `position` is worked out from. Measure them on the robot.
- **The detector.** Choose one that works there: `Colors`, `Yolo`, `Finder`, or your own.
- **The AI pilot.** Its speeds are kept within the robot's limits, but keep the emergency stop at hand.
- **Positions.** On the real robot, positions count from where the robot was switched on, or from its own map. Programs that use what they see, rather than fixed positions from the scene, carry over best.
- **Speed.** `--speed 0.2`, the default, uses a fifth of the robot's speed limits. Keep the emergency stop at hand.

## Chat apps

Cursor, VS Code, Windsurf and other AI chat apps can see and drive the robot too: see [Chat apps](chat-apps.md).
