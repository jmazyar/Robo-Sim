"""Robot programs from plain language, and a camera detector that understands
words. Both work in a simulation and on the real robot.

Write a program from a task, then run it:

    python -m robosim_ai "find the crate and drive to it" -o fetch.py
    python fetch.py                                in a simulation
    python fetch.py --real tcp/192.168.1.20:7447   on the real robot

Or from Python:

    import robosim_ai
    print(robosim_ai.write_program("find the crate and drive to it"))

Find things described in words in the camera's picture:

    finder = robosim_ai.Finder(["red crate", "person"])
    for thing in sim.robot.see(finder):
        print(thing.name, thing.position)

Claude needs `pip install anthropic` and credentials: `ant auth login`, or the
environment variable ANTHROPIC_API_KEY. With provider="openai", programs come
from any service that speaks OpenAI's API instead, such as a model on your
own computer in Ollama or LM Studio: `pip install openai`.

Read a program before it drives a real robot.
"""

import argparse
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import robosim

__all__ = ["write_program", "Finder"]

#: Claude's model, unless another is given.
MODEL = "claude-opus-5-5"

# Models whose refusals can be answered by another model on the server.
_FALLBACKS = ("claude-opus-5", "claude-fable-5", "claude-mythos-5", "claude-sonnet-5-5")

_RULES = """You write Python programs that control a robot with the robosim module, whose
source follows. The same program runs in the Robo-Sim simulation and on the real
robot.

- Write one complete program. Put the work in a function `task(sim)` with a
  docstring that says what it does, and end with:
      if __name__ == "__main__":
          robosim.main(task, robot=ROBOT, scene=SCENE)
  with the robot and scene given below.
- Use only robosim and Python's standard library.
- Time passes only in sim.step(). Loop with it, check robot.status, and give up
  after a sensible time, saying why.
- Prefer what the robot sees (robot.see, robot.go_to) and senses to fixed
  positions from the scene, so that the program also works on the real robot,
  where the scene is not known. Use positions only for places the task names.
  For a place that the scene file names ([[place]]), use robot.go_to("its
  name"): it also works on the real robot, given --scene.
- To look around for something, turn in place a little at a time with
  robot.drive(turn=...) and look again.
- Print short messages about what the robot does.
- Answer with the program only, in one ```python block."""


def write_program(
    task,
    robot="amr",
    scene="warehouse",
    *,
    provider="claude",
    model=None,
    base_url=None,
    effort="high",
    program=None,
    error=None,
):
    """A Python program that does `task`, as text.

    robot, scene  what it runs on in a simulation: names or files, as for
                  robosim.Simulation. Their files tell the model about them.
    provider      "claude", or "openai" for any service that speaks OpenAI's
                  API, such as Ollama or LM Studio on your own computer
    model         Claude's model, or the model of that service
    base_url      the address of that service, such as
                  http://localhost:11434/v1 for Ollama
    effort        how hard Claude thinks: low, medium, high, xhigh or max
    program       a program to fix instead of writing a new one, as text
    error         what Python printed when that program stopped
    """
    parts = [f"ROBOT = {robot!r}\nSCENE = {scene!r}"]
    for kind, name in (("robots", robot), ("scenes", scene)):
        text = _data_file(kind, name)
        if text:
            parts.append(f"The {kind[:-1]} file:\n```toml\n{text}\n```")
    source = Path(robosim.__file__).read_text(encoding="utf-8")
    parts.append(f"robosim.py:\n```python\n{source}\n```")
    parts.append(f"The task: {task}")
    if program:
        parts.append(f"The program so far:\n```python\n{program.rstrip()}\n```")
        if error:
            parts.append(f"When it ran, it stopped with this error:\n```\n{error}\n```")
        parts.append("Fix the program. Keep what works; change only what is needed.")
    prompt = "\n\n".join(parts)
    for attempt in range(2):
        if provider == "claude":
            answer = _ask_claude(_RULES, prompt, model or MODEL, effort)
        elif provider == "openai":
            answer = _ask_openai(_RULES, prompt, model, base_url)
        else:
            raise ValueError(f"provider must be claude or openai, not {provider!r}")
        program = _code(answer)
        try:
            compile(program, "program.py", "exec")
            return program
        except SyntaxError as e:
            if attempt:
                raise RuntimeError(f"the program it wrote does not run: {e}") from e
            prompt += f"\n\nThis program has a mistake ({e}). Write it again:\n{program}"
    raise AssertionError("not reached")


class Finder:
    """Finds things described in words in the camera's picture, with Claude:
    a detector for robot.see(). Works on real cameras and simulated pictures
    alike. Each picture is one request to Claude, which takes a few seconds.

    names   what to look for, such as ["red crate", "open door", "person"]
    model   Claude's model
    effort  how hard Claude looks: low is quickest
    """

    def __init__(self, names, model=MODEL, effort="low"):
        if isinstance(names, str):
            names = [names]
        self.names = list(names)
        self.model = model
        self.effort = effort

    def __call__(self, picture):
        import base64

        width, height = _resized(picture.width, picture.height)
        listed = ", ".join(repr(n) for n in self.names)
        ask = (
            f"This is a robot's camera picture, {width} by {height} pixels. Find each "
            f"of these in it: {listed}. For every one that you see, give the name from "
            "the list, the box around it as whole pixels [left, top, right, bottom] "
            "counted from the top left, and how sure you are, from 0 to 1. Leave out "
            "what you do not see."
        )
        image = {
            "type": "image",
            "source": {
                "type": "base64",
                "media_type": "image/png",
                "data": base64.standard_b64encode(picture.png()).decode("ascii"),
            },
        }
        box = {"type": "array", "items": {"type": "integer"}}
        thing = {
            "type": "object",
            "properties": {"name": {"type": "string"}, "box": box, "sure": {"type": "number"}},
            "required": ["name", "box", "sure"],
            "additionalProperties": False,
        }
        schema = {
            "type": "object",
            "properties": {"things": {"type": "array", "items": thing}},
            "required": ["things"],
            "additionalProperties": False,
        }
        answer = _ask_claude(
            None,
            [image, {"type": "text", "text": ask}],
            self.model,
            self.effort,
            schema=schema,
        )
        sx, sy = picture.width / width, picture.height / height
        found = []
        for t in json.loads(answer)["things"]:
            if len(t["box"]) == 4:
                left, top, right, bottom = t["box"]
                scaled = (left * sx, top * sy, right * sx, bottom * sy)
                found.append(robosim.Thing(t["name"], scaled, t["sure"]))
        return found


def _resized(width, height, max_edge=2576, max_tokens=4784):
    """The size that Claude shrinks a picture to, if it is too large."""

    def fits(w, h):
        edges = math.ceil(w / 28) * 28 <= max_edge and math.ceil(h / 28) * 28 <= max_edge
        return edges and math.ceil(w / 28) * math.ceil(h / 28) <= max_tokens

    if fits(width, height):
        return width, height
    if height > width:
        h, w = _resized(height, width, max_edge, max_tokens)
        return w, h
    aspect = width / height
    low, high = 1, width
    while low + 1 < high:
        middle = (low + high) // 2
        if fits(middle, max(round(middle / aspect), 1)):
            low = middle
        else:
            high = middle
    return low, max(round(low / aspect), 1)


def _ask_claude(system, content, model, effort, schema=None):
    """Claude's answer, as text."""
    try:
        import anthropic
    except ImportError as e:
        raise RuntimeError("Claude needs its Python package: pip install anthropic") from e
    client = anthropic.Anthropic()
    output = {"effort": effort}
    if schema:
        output["format"] = {"type": "json_schema", "schema": schema}
    request = {
        "model": model,
        "max_tokens": 64000,
        "thinking": {"type": "adaptive"},
        "output_config": output,
        "messages": [{"role": "user", "content": content}],
    }
    if system:
        request["system"] = system
    try:
        if model.startswith(_FALLBACKS):
            # When the model declines, another one answers instead.
            stream = client.beta.messages.stream(
                betas=["server-side-fallback-2026-07-01"], fallbacks="default", **request
            )
        else:
            stream = client.messages.stream(**request)
        with stream as answer:
            message = answer.get_final_message()
    except anthropic.AuthenticationError as e:
        raise RuntimeError(
            "Claude needs credentials: run `ant auth login`, or set ANTHROPIC_API_KEY"
        ) from e
    if message.stop_reason == "refusal":
        raise RuntimeError("Claude declined this request")
    if message.stop_reason == "max_tokens":
        raise RuntimeError("Claude's answer was cut off")
    # What came before a fallback is the declining model's.
    blocks = list(message.content)
    last = max((i for i, b in enumerate(blocks) if b.type == "fallback"), default=-1)
    return "".join(b.text for b in blocks[last + 1 :] if b.type == "text")


def _ask_openai(system, prompt, model, base_url):
    """The answer of a service that speaks OpenAI's API."""
    try:
        from openai import OpenAI
    except ImportError as e:
        raise RuntimeError("This needs OpenAI's Python package: pip install openai") from e
    if not model:
        raise ValueError("name the model, such as model='qwen3-coder'")
    # Services on your own computer want a key, but not a real one.
    key = os.environ.get("OPENAI_API_KEY") or ("none" if base_url else None)
    client = OpenAI(base_url=base_url, api_key=key)
    reply = client.chat.completions.create(
        model=model,
        messages=[{"role": "system", "content": system}, {"role": "user", "content": prompt}],
    )
    return reply.choices[0].message.content or ""


def _code(answer):
    """The program in an answer: its first ```python block, or all of it."""
    found = re.search(r"```(?:python|py)?\s*\n(.*?)```", answer, re.DOTALL)
    return (found.group(1) if found else answer).strip() + "\n"


def _data_file(kind, name):
    """The text of a robot or scene file, if it can be found here."""
    here = Path(__file__).resolve().parent
    candidates = [Path(name)]
    for folder in (Path.cwd(), here.parent, here):
        candidates += [folder / kind / f"{name}.toml", folder / kind / name / "robot.toml"]
    for file in candidates:
        if file.suffix == ".toml" and file.is_file():
            return file.read_text(encoding="utf-8")
    return None


def _main():
    parser = argparse.ArgumentParser(
        prog="python -m robosim_ai",
        description="Writes a robot program from a task in plain language.",
    )
    parser.add_argument("task", help='what the robot should do, such as "find the crate"')
    parser.add_argument("--robot", default="amr", help="the robot in a simulation")
    parser.add_argument("--scene", default="warehouse", help="the scene in a simulation")
    parser.add_argument("-o", "--output", help="the file to write, instead of showing it")
    parser.add_argument("--run", action="store_true", help="then run it in a simulation")
    parser.add_argument("--provider", choices=["claude", "openai"], default="claude")
    parser.add_argument("--model", help=f"the model (Claude's: {MODEL})")
    parser.add_argument("--base-url", help="the address of a service that speaks OpenAI's API")
    parser.add_argument("--effort", default="high", help="how hard Claude thinks")
    parser.add_argument("--fix", metavar="FILE", help="a program to fix instead of a new one")
    parser.add_argument("--error", metavar="FILE", help="what Python printed when it stopped")
    args = parser.parse_args()
    try:
        fix = Path(args.fix).read_text(encoding="utf-8") if args.fix else None
        error = Path(args.error).read_text(encoding="utf-8") if args.error else None
        program = write_program(
            args.task,
            args.robot,
            args.scene,
            provider=args.provider,
            model=args.model,
            base_url=args.base_url,
            effort=args.effort,
            program=fix,
            error=error,
        )
    except (OSError, RuntimeError, ValueError) as e:
        sys.exit(f"robosim_ai: {e}")
    if not args.output:
        print(program, end="")
        if not args.run:
            return
    output = Path(args.output or "program.py")
    output.write_text(program, encoding="utf-8")
    print(f"Wrote {output}. Read it before it drives a real robot.", file=sys.stderr)
    if args.run:
        sys.exit(subprocess.call([sys.executable, str(output)]))


if __name__ == "__main__":
    _main()
