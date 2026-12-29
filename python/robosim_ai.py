"""Robot programs from plain language, a camera detector that understands
words, a look back at a run, and an AI that drives live. All of it works in a
simulation and on the real robot.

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

Have the AI explain a run, from a folder with run.csv, program.py, output.txt:

    python -m robosim_ai --analyze my_run -o answer.md

Let the AI drive, one decision a second:

    python -m robosim_ai --pilot "drive to the kitchen without bumping"

Many AI services work: see PROVIDERS, or `python -m robosim_ai --providers`.
Claude, the default, needs `pip install anthropic` and credentials: `ant auth
login`, or the environment variable ANTHROPIC_API_KEY. The others speak
OpenAI's API and need `pip install openai`, and a key in their environment
variable, except models on your own computer in Ollama or LM Studio.

Read a program before it drives a real robot.
"""

import argparse
import csv
import io
import json
import math
import os
import re
import subprocess
import sys
import urllib.error
import urllib.request
from pathlib import Path

import robosim

__all__ = ["PROVIDERS", "write_program", "Finder", "analyze_run", "Pilot", "pilot"]

#: Claude's model, unless another is given.
MODEL = "claude-opus-5-5"

#: The AI services, by name. The models are only suggestions: the service's
#: own list (list_models) says what it has now.
PROVIDERS = {
    "claude": {
        "label": "Claude (Anthropic)",
        "base_url": "https://api.anthropic.com",
        "key_env": "ANTHROPIC_API_KEY",
        "model": MODEL,
        "vision_model": MODEL,
        "local": False,
        "keys_url": "https://platform.claude.com/settings/keys",
        "note": "Writes the best programs. Paid. Sign in with `ant auth login` or use a key.",
    },
    "openai": {
        "label": "OpenAI",
        "base_url": "https://api.openai.com/v1",
        "key_env": "OPENAI_API_KEY",
        "model": "gpt-6.2-sol",
        "vision_model": "gpt-6.2-sol",
        "local": False,
        "keys_url": "https://platform.openai.com/api-keys",
        "note": "The makers of ChatGPT. Paid.",
    },
    "gemini": {
        "label": "Gemini (Google)",
        "base_url": "https://generativelanguage.googleapis.com/v1beta/openai/",
        "key_env": "GEMINI_API_KEY",
        "model": "gemini-flash-latest",
        "vision_model": "gemini-flash-latest",
        "local": False,
        "keys_url": "https://aistudio.google.com/apikey",
        "note": "Google's models. A free tier with a Google account; sees pictures well.",
    },
    "deepseek": {
        "label": "DeepSeek",
        "base_url": "https://api.deepseek.com",
        "key_env": "DEEPSEEK_API_KEY",
        "model": "deepseek-flash",
        "vision_model": "deepseek-flash",
        "local": False,
        "keys_url": "https://platform.deepseek.com/api_keys",
        "note": "Strong and very cheap. Paid, by prepaid credit.",
    },
    "qwen": {
        "label": "Qwen (Alibaba Model Studio)",
        "base_url": "https://dashscope-intl.aliyuncs.com/compatible-mode/v1",
        "key_env": "DASHSCOPE_API_KEY",
        "model": "qwen-plus",
        "vision_model": "qwen3-vl-plus",
        "local": False,
        "keys_url": "https://modelstudio.console.alibabacloud.com/",
        "note": "Alibaba's Qwen models, international region. Free trial quota, then paid.",
    },
    "kimi": {
        "label": "Kimi (Moonshot AI)",
        "base_url": "https://api.moonshot.ai/v1",
        "key_env": "MOONSHOT_API_KEY",
        "model": "kimi-k3.1-pro",
        "vision_model": "kimi-k3.1-pro",
        "local": False,
        "keys_url": "https://platform.kimi.ai/",
        "note": "Moonshot's Kimi models, good at code. Paid.",
    },
    "mistral": {
        "label": "Mistral AI",
        "base_url": "https://api.mistral.ai/v1",
        "key_env": "MISTRAL_API_KEY",
        "model": "mistral-large-latest",
        "vision_model": "mistral-large-latest",
        "local": False,
        "keys_url": "https://console.mistral.ai/api-keys",
        "note": "A European service. A free plan to try it, then paid.",
    },
    "grok": {
        "label": "Grok (xAI)",
        "base_url": "https://api.x.ai/v1",
        "key_env": "XAI_API_KEY",
        "model": "grok-4.7",
        "vision_model": "grok-4.7",
        "local": False,
        "keys_url": "https://console.x.ai",
        "note": "xAI's Grok models, as in X. Sees pictures. Paid.",
    },
    "groq": {
        "label": "Groq",
        "base_url": "https://api.groq.com/openai/v1",
        "key_env": "GROQ_API_KEY",
        "model": "openai/gpt-oss-120b",
        "vision_model": None,
        "local": False,
        "keys_url": "https://console.groq.com/keys",
        "note": "Open models that answer very fast. A free tier with limits.",
    },
    "openrouter": {
        "label": "OpenRouter",
        "base_url": "https://openrouter.ai/api/v1",
        "key_env": "OPENROUTER_API_KEY",
        "model": "openrouter/auto",
        "vision_model": "openrouter/auto",
        "local": False,
        "keys_url": "https://openrouter.ai/keys",
        "note": "One key for hundreds of models from many companies. Some are free.",
    },
    "huggingface": {
        "label": "Hugging Face",
        "base_url": "https://router.huggingface.co/v1",
        "key_env": "HF_TOKEN",
        "model": "deepseek-ai/DeepSeek-V4.1-Flash",
        "vision_model": "deepseek-ai/DeepSeek-V4.1-Flash",
        "local": False,
        "keys_url": "https://huggingface.co/settings/tokens",
        "note": "Open models from the Hugging Face hub. Monthly free credits, then paid.",
    },
    "ollama": {
        "label": "Ollama (on this computer)",
        "base_url": "http://localhost:11434/v1",
        "key_env": None,
        "model": "qwen2.5-coder:7b",
        "vision_model": "qwen2.5vl:7b",
        "local": True,
        "keys_url": "https://ollama.com/download",
        "note": "Free and private: models run on your computer. Needs a good one.",
    },
    "lmstudio": {
        "label": "LM Studio (on this computer)",
        "base_url": "http://localhost:1234/v1",
        "key_env": None,
        "model": None,
        "vision_model": None,
        "local": True,
        "keys_url": "https://lmstudio.ai",
        "note": "Free and private, with a window to download models. Uses the loaded model.",
    },
    "custom": {
        "label": "Another service (OpenAI-compatible)",
        "base_url": None,
        # Its own variable: an OpenAI key must not go to another company's server.
        "key_env": "ROBO_SIM_AI_KEY",
        "model": None,
        "vision_model": None,
        "local": False,
        "keys_url": "",
        "note": "Any service that speaks OpenAI's API: give its address with --base-url.",
    },
}

# Services that work without a key.
_KEY_OPTIONAL = ("ollama", "lmstudio", "custom")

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
    provider      a name in PROVIDERS: "claude", or a service that speaks
                  OpenAI's API, such as "gemini", "deepseek" or "ollama"
    model         the service's model; its default in PROVIDERS if not given
    base_url      another address for the service, such as
                  http://localhost:11434/v1 for Ollama
    effort        how hard Claude thinks: low, medium, high, xhigh or max
    program       a program to fix instead of writing a new one, as text
    error         what Python printed when that program stopped
    """
    _provider(provider)
    parts = [f"ROBOT = {robot!r}\nSCENE = {scene!r}"]
    for kind, name in (("robots", robot), ("scenes", scene)):
        text = _data_file(kind, name)
        if text:
            parts.append(f"The {kind[:-1]} file:\n```toml\n{text}\n```")
    source = Path(robosim.__file__).read_text(encoding="utf-8")
    rules = _RULES
    if provider == "claude":
        parts.append(f"robosim.py:\n```python\n{source}\n```")
    else:
        # All of robosim.py is too long for many models, such as small ones
        # in Ollama, which would silently drop part of it.
        rules = _RULES.replace("whose\nsource follows", "whose\nAPI follows")
        summary = _api_summary(source)
        parts.append(
            "robosim's API: the signatures and docstrings, without the code:\n"
            f"```python\n{summary}```"
        )
    parts.append(f"The task: {task}")
    if program:
        parts.append(f"The program so far:\n```python\n{program.rstrip()}\n```")
        if error:
            parts.append(f"When it ran, it stopped with this error:\n```\n{error}\n```")
        parts.append("Fix the program. Keep what works; change only what is needed.")
    prompt = "\n\n".join(parts)
    for attempt in range(2):
        answer = _ask(rules, prompt, provider, model, base_url, effort)
        program = _code(answer)
        try:
            compile(program, "program.py", "exec")
            return program
        except SyntaxError as e:
            if attempt:
                raise RuntimeError(f"the program it wrote does not run: {e}") from e
            prompt += f"\n\nThis program has a mistake ({e}). Write it again:\n{program}"
    raise AssertionError("not reached")


def _api_summary(source):
    """A short form of robosim.py, for models with little room: its docstring,
    and the signature and docstring of each public class, method and function
    (and of the classes these build on), without the code."""
    import ast

    tree = ast.parse(source)
    lines = source.splitlines()
    public = []
    for node in tree.body:
        targets = getattr(node, "targets", [])
        if any(getattr(t, "id", None) == "__all__" for t in targets):
            public = list(ast.literal_eval(node.value))
    classes = {n.name: n for n in tree.body if isinstance(n, ast.ClassDef)}
    for name in list(public):
        for base in getattr(classes.get(name), "bases", []):
            if getattr(base, "id", None) in classes and base.id not in public:
                public.append(base.id)

    def described(node, indent):
        # The lines from the decorators to the docstring, then the docstring.
        first = min([d.lineno for d in node.decorator_list] + [node.lineno])
        text = [line.rstrip() for line in lines[first - 1 : node.body[0].lineno - 1]]
        doc = ast.get_docstring(node)
        if doc:
            pad = indent + "    "
            doc = "\n".join((pad + line).rstrip() for line in doc.splitlines())
            text.append(f'{pad}"""{doc.lstrip()}"""')
        return text

    out = [f'"""{ast.get_docstring(tree) or ""}"""']
    for node in tree.body:
        if getattr(node, "name", None) not in public:
            continue
        out.append("")
        out += described(node, "")
        if isinstance(node, ast.ClassDef):
            for item in node.body:
                name = getattr(item, "name", "_")
                if isinstance(item, ast.FunctionDef) and (
                    not name.startswith("_") or name == "__init__"
                ):
                    out += described(item, "    ") + ["        ..."]
        else:
            out.append("    ...")
    return "\n".join(out) + "\n"


class Finder:
    """Finds things described in words in the camera's picture, with an AI
    that sees: a detector for robot.see(). Works on real cameras and simulated
    pictures alike. Each picture is one request, which takes a few seconds.

    names     what to look for, such as ["red crate", "open door", "person"]
    model     the model; the service's vision_model in PROVIDERS if not given
    effort    how hard Claude looks: low is quickest
    provider  a name in PROVIDERS whose service sees pictures
    base_url  another address for the service
    """

    def __init__(self, names, model=None, effort="low", *, provider="claude", base_url=None):
        if isinstance(names, str):
            names = [names]
        self.names = list(names)
        self.provider = provider
        self.base_url = base_url
        self.model = model or _provider(provider)["vision_model"]
        if not self.model:
            raise ValueError(
                f"{_provider(provider)['label']} has no model that sees pictures by "
                "default: name one with model=..., or choose another provider"
            )
        self.effort = effort

    def __call__(self, picture):
        import base64

        if self.provider == "claude":
            width, height = _resized(picture.width, picture.height)
        else:
            width, height = picture.width, picture.height
        listed = ", ".join(repr(n) for n in self.names)
        ask = (
            f"This is a robot's camera picture, {width} by {height} pixels. Find each "
            f"of these in it: {listed}. For every one that you see, give the name from "
            "the list, the box around it as whole pixels [left, top, right, bottom] "
            "counted from the top left, and how sure you are, from 0 to 1. Leave out "
            "what you do not see."
        )
        data = base64.standard_b64encode(picture.png()).decode("ascii")
        if self.provider == "claude":
            image = {
                "type": "image",
                "source": {"type": "base64", "media_type": "image/png", "data": data},
            }
            box = {"type": "array", "items": {"type": "integer"}}
            thing = {
                "type": "object",
                "properties": {
                    "name": {"type": "string"},
                    "box": box,
                    "sure": {"type": "number"},
                },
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
            things = json.loads(answer)["things"]
        else:
            ask += (
                ' Answer with JSON only, like {"things": [{"name": "crate", '
                '"box": [10, 20, 110, 90], "sure": 0.9}]}.'
            )
            content = [
                {"type": "text", "text": ask},
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{data}"}},
            ]
            answer = _ask_openai(
                None, content, self.model, self.base_url, self.provider, json_mode=True
            )
            things = (_first_json(answer) or {}).get("things") or []
        sx, sy = picture.width / width, picture.height / height
        found = []
        for t in things:
            try:
                left, top, right, bottom = (float(v) for v in t["box"])
                name, sure = str(t["name"]), float(t.get("sure", 1.0))
            except (KeyError, TypeError, ValueError):
                continue
            scaled = (left * sx, top * sy, right * sx, bottom * sy)
            found.append(robosim.Thing(name, scaled, sure))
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


# ---------------------------------------------------------------- services


def _provider(name):
    """The entry of PROVIDERS for `name`."""
    try:
        return PROVIDERS[name]
    except KeyError:
        known = ", ".join(PROVIDERS)
        raise ValueError(f"provider must be one of {known}, not {name!r}") from None


def _anthropic_config_dir():
    """Where `ant auth login` keeps its profiles."""
    if os.environ.get("ANTHROPIC_CONFIG_DIR"):
        return Path(os.environ["ANTHROPIC_CONFIG_DIR"])
    if sys.platform == "win32" and os.environ.get("APPDATA"):
        return Path(os.environ["APPDATA"]) / "Anthropic"
    config = os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config"
    return Path(config) / "anthropic"


def has_key(name):
    """Whether the service's credentials seem to be there, or it needs none."""
    entry = _provider(name)
    if name in _KEY_OPTIONAL:
        return True
    if entry["key_env"] and os.environ.get(entry["key_env"]):
        return True
    if name == "claude":
        if os.environ.get("ANTHROPIC_AUTH_TOKEN") or os.environ.get(
            "ANTHROPIC_FEDERATION_RULE_ID"
        ):
            return True
        try:
            return any((_anthropic_config_dir() / "credentials").glob("*.json"))
        except OSError:
            return False
    return False


def providers():
    """The services, as --providers prints them."""
    return [{"name": n, **e, "has_key": has_key(n)} for n, e in PROVIDERS.items()]


def _ask(system, content, provider="claude", model=None, base_url=None, effort="high",
         json_mode=False):
    """The answer of a service, as text."""
    entry = _provider(provider)
    if provider == "claude":
        return _ask_claude(system, content, model or entry["model"], effort)
    return _ask_openai(system, content, model, base_url, provider, json_mode=json_mode)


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


def _openai_client(provider="openai", base_url=None):
    """A client of the openai package for the service, and its address."""
    entry = _provider(provider)
    if provider == "claude":
        raise ValueError("Claude is asked with the anthropic package, not openai")
    url = base_url or entry["base_url"]
    if not url:
        raise ValueError(f"{entry['label']} needs its address: --base-url URL")
    # A service's key goes only to its own address: another address gets
    # only the key meant for it, in ROBO_SIM_AI_KEY.
    own = not base_url or base_url == entry["base_url"]
    own = own or (provider == "openai" and _is_openai(url))
    env = entry["key_env"] if own else PROVIDERS["custom"]["key_env"]
    key = os.environ.get(env) if env else None
    if not key and provider == "custom" and _is_openai(url):
        # A custom address that is OpenAI's own may use OpenAI's key.
        key = os.environ.get(PROVIDERS["openai"]["key_env"])
    # Services on your own computer want a key, but not a real one.
    if not key and (provider in _KEY_OPTIONAL or not own):
        key = "none"
    if not key:
        raise RuntimeError(
            f"{entry['label']} needs a key in the environment variable {env}. "
            f"Get one at {entry['keys_url']}"
        )
    try:
        from openai import OpenAI
    except ImportError as e:
        raise RuntimeError(
            f"{entry['label']} needs OpenAI's Python package: pip install openai"
        ) from e
    return OpenAI(base_url=url, api_key=key), url


def _is_openai(url):
    """Whether an address is OpenAI's own API."""
    from urllib.parse import urlsplit

    host = (urlsplit(url).hostname or "").lower()
    return host == "api.openai.com"


def _ask_openai(system, content, model, base_url, provider="openai", json_mode=False):
    """The answer of a service that speaks OpenAI's API. `content` is text, or
    a list of parts such as text and pictures."""
    entry = _provider(provider)
    client, url = _openai_client(provider, base_url)
    if not model:
        elsewhere = base_url and base_url != entry["base_url"]
        model = None if elsewhere else entry["model"]
    if not model:
        # Whatever the service has, such as the model loaded in LM Studio.
        names = sorted(m.id for m in client.models.list())
        if not names:
            raise RuntimeError(f"{url} has no model: load or download one first")
        model = names[0]
    messages = [{"role": "user", "content": content}]
    if system:
        messages.insert(0, {"role": "system", "content": system})
    request = {"model": model, "messages": messages}
    if json_mode:
        try:
            reply = client.chat.completions.create(
                response_format={"type": "json_object"}, **request
            )
            return reply.choices[0].message.content or ""
        except Exception as e:  # noqa: BLE001 - some services lack JSON mode
            if getattr(e, "status_code", None) not in (400, 404, 415, 422):
                raise
    reply = client.chat.completions.create(**request)
    return reply.choices[0].message.content or ""


def list_models(provider="claude", base_url=None):
    """The ids of the models the service has now, sorted."""
    entry = _provider(provider)
    if provider == "claude":
        try:
            import anthropic
        except ImportError as e:
            raise RuntimeError("Claude needs its Python package: pip install anthropic") from e
        try:
            return sorted(m.id for m in anthropic.Anthropic().models.list())
        except anthropic.AuthenticationError as e:
            raise RuntimeError(
                "Claude needs credentials: run `ant auth login`, or set ANTHROPIC_API_KEY"
            ) from e
    if provider == "ollama":
        root = _ollama_root(base_url or entry["base_url"])
        try:
            with urllib.request.urlopen(f"{root}/api/tags", timeout=10) as answer:
                tags = json.load(answer)
        except (urllib.error.URLError, OSError) as e:
            raise RuntimeError(_NO_OLLAMA.format(root=root)) from e
        return sorted(m["name"] for m in tags.get("models", []))
    client, _ = _openai_client(provider, base_url)
    return sorted(m.id for m in client.models.list())


# ---------------------------------------------------------------- Ollama

_NO_OLLAMA = (
    "Ollama does not answer at {root}. Install it from https://ollama.com/download, "
    "then start it: open the Ollama app, or run `ollama serve`."
)


def _ollama_root(base_url):
    """Ollama's own address, from the address of its OpenAI-like API."""
    root = (base_url or "http://localhost:11434").rstrip("/")
    return root[: -len("/v1")] if root.endswith("/v1") else root


def pull(model, base_url=None, say=print):
    """Downloads a model into Ollama, saying how far it got. Models from
    Hugging Face work as hf.co/USER/REPO or hf.co/USER/REPO:QUANT."""
    root = _ollama_root(base_url or PROVIDERS["ollama"]["base_url"])
    body = json.dumps({"model": model, "name": model, "stream": True}).encode()
    request = urllib.request.Request(
        f"{root}/api/pull", data=body, headers={"Content-Type": "application/json"}
    )
    try:
        answer = urllib.request.urlopen(request, timeout=60)
    except urllib.error.HTTPError as e:
        detail = e.read().decode("utf-8", "replace").strip()
        raise RuntimeError(f"Ollama could not download {model}: {detail or e}") from e
    except (urllib.error.URLError, OSError) as e:
        raise RuntimeError(_NO_OLLAMA.format(root=root)) from e
    with answer:
        return _pull_progress(answer, model, say)


def _pull_progress(lines, model, say=print):
    """Reads Ollama's lines of progress while it downloads, and says how far
    it got at most every 2%. True once it is done."""
    total, done, shown = {}, {}, -2
    for line in lines:
        if isinstance(line, bytes):
            line = line.decode("utf-8", "replace")
        line = line.strip()
        if not line:
            continue
        try:
            event = json.loads(line)
        except ValueError:
            continue
        if event.get("error"):
            raise RuntimeError(f"Ollama could not download {model}: {event['error']}")
        digest = event.get("digest")
        if digest and event.get("total"):
            total[digest] = event["total"]
            done[digest] = event.get("completed", 0)
            percent = int(100 * sum(done.values()) / sum(total.values()))
            if percent >= shown + 2:
                shown = percent
                say(f"Downloading {model}: {percent}%")
        if event.get("status") == "success":
            say(f"Done: {model}")
            return True
    raise RuntimeError(f"Ollama stopped before {model} was downloaded")


# ---------------------------------------------------------------- analyzing a run

_ANALYST = """You help beginners understand what their robot did in Robo-Sim, a
robot simulator whose programs also run on real robots. You get what was
recorded during one run: the numbers that the app's graphs showed, the
program, what it printed, the robot's and the scene's files, and events.

Answer in Markdown, in plain, friendly language, without jargon, in these parts:
## What the robot did
## What went wrong or looks odd
  Look for collisions, getting stuck, oscillation (going back and forth or
  wobbling), slowness, drift (where it thinks it is moves away from where it
  is), and errors. Point to the times and numbers that show it.
## How to make it better
  Concrete changes to the program (show the lines) or to the robot's settings
  (name the setting and a value to try). The most useful first.
If something cannot be told from the data, say so rather than guess."""


def _number(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return math.nan


def _csv_summary(text, rows=200):
    """A short account of a big CSV: every column's min, max, mean and last
    value, and about `rows` evenly spaced rows."""
    table = [r for r in csv.reader(io.StringIO(text)) if r]
    if not table:
        return "(empty)"
    header, data = table[0], table[1:]
    lines = [f"{len(data)} rows, {len(header)} columns.", "", "column: min, max, mean, last"]
    for i, name in enumerate(header):
        values = [_number(r[i]) for r in data if i < len(r)]
        values = [v for v in values if math.isfinite(v)]
        if values:
            mean = sum(values) / len(values)
            lines.append(
                f"{name}: {min(values):.4g}, {max(values):.4g}, {mean:.4g}, {values[-1]:.4g}"
            )
        else:
            lines.append(f"{name}: no numbers")
    if len(data) > rows:
        step = (len(data) - 1) / (rows - 1)
        picked = sorted({round(i * step) for i in range(rows)})
        sample = [data[i] for i in picked]
        lines += ["", f"{len(sample)} of the {len(data)} rows, evenly spaced:"]
    else:
        sample = data
        lines += ["", "All rows:"]
    out = io.StringIO()
    csv.writer(out, lineterminator="\n").writerows([header, *sample])
    lines.append(out.getvalue().rstrip())
    return "\n".join(lines)


def _tail(text, most):
    """Up to `most` characters from the end of a text, saying if cut."""
    if len(text) <= most:
        return text
    return f"(only its last {most} characters)\n{text[-most:]}"


def _analysis_prompt(folder, question=None):
    """What the model gets about the run in `folder`."""
    folder = Path(folder)
    if not folder.is_dir():
        raise ValueError(f"no folder {folder}")
    parts = []
    files = [
        ("program.py", "The program", "python", 40000),
        ("output.txt", "What it printed", "", 12000),
        ("events.txt", "Events", "", 12000),
        ("robot.toml", "The robot's file", "toml", 20000),
        ("scene.toml", "The scene's file", "toml", 20000),
    ]
    run = folder / "run.csv"
    if run.is_file():
        summary = _csv_summary(run.read_text(encoding="utf-8", errors="replace"))
        parts.append(f"The numbers recorded during the run (run.csv):\n```\n{summary}\n```")
    for name, title, kind, most in files:
        file = folder / name
        if file.is_file():
            text = _tail(file.read_text(encoding="utf-8", errors="replace"), most)
            parts.append(f"{title} ({name}):\n```{kind}\n{text.rstrip()}\n```")
    if not parts:
        raise ValueError(
            f"{folder} has none of run.csv, program.py, output.txt, robot.toml, "
            "scene.toml or events.txt"
        )
    if question:
        parts.append(f"The question: {question}")
    else:
        parts.append("Explain this run.")
    return "\n\n".join(parts)


def analyze_run(folder, question=None, provider="claude", model=None, base_url=None,
                effort="medium"):
    """An explanation of a run, in Markdown: what the robot did, what went
    wrong, and how to make it better. `folder` holds what was recorded:
    run.csv, program.py, output.txt, robot.toml, scene.toml, events.txt."""
    prompt = _analysis_prompt(folder, question)
    return _ask(_ANALYST, prompt, provider, model, base_url, effort).strip() + "\n"


# ---------------------------------------------------------------- the AI pilot

_PILOT = """You drive a robot, live, to do a task. Every second you get its state
and the results of your last actions, and answer with ONE action, as one JSON
object and nothing else:
  {"do": "drive", "forward": m/s, "left": m/s, "turn": rad/s, "seconds": s,
   "why": "..."}   drive at this speed for a while (up to 5 s), then stop.
                   left is sideways, for robots that can; turning left is
                   positive.
  {"do": "go_to", "x": metres, "y": metres, "why": "..."}   plan a way there
  {"do": "go_to", "place": "name", "why": "..."}   go to a place of the scene
  {"do": "stop", "why": "..."}
  {"do": "say", "text": "...", "why": "..."}   speak to people nearby
  {"do": "done", "why": "..."}   the task is done, or cannot be done
Positions are x, y in metres; heading is in radians, 0 along x. "nearest" is
the distance to the nearest obstacle, in metres, in each direction. Keep away
from obstacles: slow down nearer than 1 m, and never drive into anything nearer
than 0.4 m. A go_to takes a while: while the status is "moving", repeat the
same go_to to let it go on, or stop if something is wrong. Keep "why" short."""

_ACTIONS = ("drive", "go_to", "stop", "say", "done")


def _first_json(text):
    """The first JSON object in a text, or None."""
    decoder = json.JSONDecoder()
    for i, c in enumerate(text or ""):
        if c == "{":
            try:
                value, _ = decoder.raw_decode(text, i)
            except ValueError:
                continue
            if isinstance(value, dict):
                return value
    return None


def _limits(robot):
    """The robot's top speed (m/s) and turn rate (rad/s) from its file, or
    careful guesses."""
    speed, turn = 0.5, 1.0
    text = _data_file("robots", str(robot)) if robot else None
    if text:
        found = re.search(r"^\s*max_speed\s*=\s*([0-9.]+)", text, re.MULTILINE)
        if found:
            speed = float(found.group(1))
        found = re.search(r"^\s*max_turn\s*=\s*([0-9.]+)", text, re.MULTILINE)
        if found:
            turn = float(found.group(1))
    return speed, turn


class Pilot:
    """An AI that drives the robot live: every second of robot time it gets
    the task and the robot's state and answers with one action, which is
    checked, and its speeds kept within the robot's limits.

        robosim.main(lambda sim: robosim_ai.Pilot(sim, "go to the kitchen").run())

    sim        a robosim Simulation or Connection
    task       what to do, in plain language
    provider, model, base_url, effort  which AI, as for write_program
    seconds    stop after this much robot time
    max_speed, max_turn  limits in m/s and rad/s; from the robot file if not given
    robot      the robot's file or name, for its limits
    ask        a function(system, prompt) -> text instead of a service, for tests
    say        where each action and its reason go
    """

    every = 1.0
    most_bad = 3

    def __init__(self, sim, task, provider="claude", model=None, base_url=None, *,
                 effort="low", seconds=120.0, max_speed=None, max_turn=None, robot=None,
                 ask=None, say=print):
        _provider(provider)
        self.sim, self.task, self.seconds = sim, task, seconds
        self.provider, self.model, self.base_url, self.effort = provider, model, base_url, effort
        speed, turn = _limits(robot or getattr(sim.robot, "name", None))
        self.max_speed = speed if max_speed is None else max_speed
        self.max_turn = turn if max_turn is None else max_turn
        self._ask_fn = ask
        self.say = say
        self.history = []
        self._can_see = True

    def ask(self, prompt):
        if self._ask_fn:
            return self._ask_fn(_PILOT, prompt)
        return _ask(_PILOT, prompt, self.provider, self.model, self.base_url, self.effort,
                    json_mode=True)

    def state(self):
        """What the AI is told about the robot."""
        robot = self.sim.robot
        position = robot.position
        state = {
            "time": round(self.sim.time, 1),
            "position": position and [round(v, 2) for v in position[:2]],
            "heading": round(robot.heading or 0.0, 2),
            "speed": [round(v, 2) for v in robot.speed],
            "status": robot.status,
            "limits": {"forward": self.max_speed, "turn": self.max_turn},
        }
        if robot.reason:
            state["why blocked"] = robot.reason
        scan = robot.lidar()
        if scan:
            ways = {"ahead": 0.0, "left": math.pi / 2, "behind": math.pi, "right": -math.pi / 2}
            state["nearest"] = {
                way: _rounded(scan.nearest(angle, math.pi / 2)) for way, angle in ways.items()
            }
        elif robot.ranges:
            state["range sensors"] = [_rounded(r) for r in robot.ranges]
        if getattr(robot, "touching", False):
            state["touching something"] = True
        places = robot.places
        if places:
            state["places"] = sorted(places)
        if self._can_see:
            try:
                seen = robot.see()
                state["sees"] = [
                    {
                        "name": t.name,
                        "distance": t.distance and round(t.distance, 2),
                        "direction": t.direction and round(t.direction, 2),
                    }
                    for t in seen[:8]
                ]
            except Exception:  # noqa: BLE001 - no camera, or a real one without a detector
                self._can_see = False
        return state

    def prompt(self):
        lines = [f"The task: {self.task}", f"The robot now: {json.dumps(self.state())}"]
        if self.history:
            lines.append("Your last actions and what came of them:")
            lines += [f"- {json.dumps(a)} -> {r}" for a, r in self.history[-6:]]
        lines.append("Your next action, as one JSON object:")
        return "\n".join(lines)

    def check(self, answer):
        """The action in an answer, checked and within limits. ValueError if
        it is no action."""
        action = answer if isinstance(answer, dict) else _first_json(answer)
        if not action:
            raise ValueError("no JSON object in the answer")
        do = str(action.get("do", "")).strip().lower().replace("-", "_")
        if do not in _ACTIONS:
            raise ValueError(f"unknown action {action.get('do')!r}")
        checked = {"do": do}
        why = str(action.get("why", "")).strip()
        if do == "drive":
            values = {}
            for name in ("forward", "left", "turn", "seconds"):
                value = _number(action.get(name, 1.0 if name == "seconds" else 0.0))
                if not math.isfinite(value):
                    raise ValueError(f"{name} must be a number")
                values[name] = value
            checked["forward"] = _clamp(values["forward"], self.max_speed)
            checked["left"] = _clamp(values["left"], self.max_speed)
            checked["turn"] = _clamp(values["turn"], self.max_turn)
            checked["seconds"] = min(max(values["seconds"], 0.0), 5.0)
        elif do == "go_to":
            if action.get("place"):
                checked["place"] = str(action["place"])
            else:
                x, y = _number(action.get("x")), _number(action.get("y"))
                if not (math.isfinite(x) and math.isfinite(y)):
                    raise ValueError("go_to needs x and y, or a place")
                checked["x"], checked["y"] = x, y
        elif do == "say":
            text = str(action.get("text", "")).strip()
            if not text:
                raise ValueError("say needs text")
            checked["text"] = text[:300]
        checked["why"] = why[:200]
        return checked

    def act(self, action):
        """Does an action, and lets time pass. What came of it, as text."""
        robot, do = self.sim.robot, action["do"]
        if do == "drive":
            robot.drive(forward=action["forward"], left=action["left"], turn=action["turn"])
            self.sim.step(max(action["seconds"], 0.05))
            robot.stop()
            return "drove; now " + robot.status
        if do == "go_to":
            if "place" in action:
                robot.go_to(action["place"])
            else:
                robot.navigate_to(action["x"], action["y"])
        elif do == "stop":
            robot.stop()
        elif do == "say":
            robot.say(action["text"])
        self.sim.step(self.every)
        result = robot.status
        if robot.reason:
            result += f" ({robot.reason})"
        return result

    def run(self):
        """Drives until the task is done, the time is up, or the AI gave
        three bad answers in a row. True if it said it is done."""
        robot = self.sim.robot
        state = getattr(robot, "_state", None)
        if getattr(robot, "real", False) and isinstance(state, dict) and (
                state.get("driving") is False):
            self.say("Stopped: the real robot only listens. Choose Let it drive for it in the "
                     "Real robot window first.")
            return False
        start, bad = self.sim.time, 0
        try:
            while self.sim.time - start < self.seconds:
                answer = self.ask(self.prompt())
                try:
                    action = self.check(answer)
                except ValueError as e:
                    bad += 1
                    self.say(f"{self.sim.time:6.1f} s  bad answer ({e}): {answer[:120]!r}")
                    self.history.append(({"answer": str(answer)[:120]}, f"not understood: {e}"))
                    if bad >= self.most_bad:
                        self.say("Stopped: three answers in a row were not understood.")
                        return False
                    if not self.sim.step(self.every):
                        break
                    continue
                bad = 0
                self.say(f"{self.sim.time:6.1f} s  {_describe(action)}")
                if action["do"] == "done":
                    return True
                try:
                    result = self.act(action)
                except robosim.RoboSimError as e:
                    result = f"error: {e}"
                    self.sim.step(self.every)
                self.history.append((action, result))
                limit = getattr(self.sim, "time_limit", None)
                if limit is not None and self.sim.time >= limit:
                    break
            self.say(f"Stopped: the time is up after {self.seconds:g} s.")
            return False
        finally:
            try:
                self.sim.robot.stop()
            except robosim.RoboSimError:
                pass


def pilot(sim, task, provider="claude", model=None, base_url=None, **options):
    """Lets an AI drive the robot live until the task is done. See Pilot."""
    return Pilot(sim, task, provider, model, base_url, **options).run()


def _rounded(value):
    return round(value, 2) if math.isfinite(value) else None


def _clamp(value, limit):
    return max(-limit, min(limit, value))


def _describe(action):
    """One line about an action, and why."""
    do = action["do"]
    if do == "drive":
        what = (
            f"drive forward {action['forward']:.2f} m/s, left {action['left']:.2f} m/s, "
            f"turn {action['turn']:.2f} rad/s for {action['seconds']:g} s"
        )
    elif do == "go_to":
        what = f"go to {action['place']}" if "place" in action else (
            f"go to x {action['x']:.2f}, y {action['y']:.2f}"
        )
    elif do == "say":
        what = f"say {action['text']!r}"
    else:
        what = do
    return f"{what}: {action['why']}" if action.get("why") else what


# ---------------------------------------------------------------- helpers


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
        try:
            if file.suffix == ".toml" and file.is_file():
                return file.read_text(encoding="utf-8")
        except OSError:
            continue
    return None


def _one_line(error):
    return " ".join(str(error).split())


def _main():
    parser = argparse.ArgumentParser(
        prog="python -m robosim_ai",
        description=(
            "Writes a robot program from a task in plain language, explains a run, "
            "or lets an AI drive live. Works with many AI services: see --providers."
        ),
        epilog=(
            "Models on your own computer: --pull MODEL downloads one into Ollama, such "
            "as qwen2.5-coder:7b. Models from Hugging Face work too, by their Ollama "
            "name hf.co/USER/REPO or hf.co/USER/REPO:QUANT, such as "
            "hf.co/bartowski/Qwen2.5-Coder-7B-Instruct-GGUF:Q4_K_M (GGUF files only)."
        ),
    )
    parser.add_argument(
        "task", nargs="?", help='what the robot should do, such as "find the crate"'
    )
    parser.add_argument("--robot", default="amr", help="the robot in a simulation")
    parser.add_argument("--scene", default="warehouse", help="the scene in a simulation")
    parser.add_argument("-o", "--output", help="the file to write, instead of showing it")
    parser.add_argument("--run", action="store_true", help="then run it in a simulation")
    parser.add_argument("--provider", choices=list(PROVIDERS), default="claude",
                        help="the AI service (default: claude)")
    parser.add_argument("--model", help=f"the model (Claude's: {MODEL})")
    parser.add_argument("--base-url", help="another address for the service")
    parser.add_argument("--effort", default=None, help="how hard Claude thinks")
    parser.add_argument("--fix", metavar="FILE", help="a program to fix instead of a new one")
    parser.add_argument("--error", metavar="FILE", help="what Python printed when it stopped")
    what = parser.add_argument_group("other things to do")
    what.add_argument("--providers", action="store_true",
                      help="print the AI services as JSON, on one line")
    what.add_argument("--list-models", action="store_true",
                      help="print the models that --provider has now, one a line")
    what.add_argument("--pull", metavar="MODEL", help="download a model into Ollama")
    what.add_argument("--analyze", metavar="FOLDER",
                      help="explain a run from what was recorded in FOLDER")
    what.add_argument("--question", help="with --analyze: what to ask about the run")
    what.add_argument("--pilot", metavar="TASK", help="let the AI drive live to do TASK")
    what.add_argument("--seconds", type=float, default=120.0,
                      help="with --pilot: stop after this much robot time")
    what.add_argument("--real", metavar="ADDRESS", nargs="?", const=None, default=False,
                      help="with --pilot: drive the real robot")
    what.add_argument("--speed", type=float, help="with --pilot --real: of its speed limits")
    what.add_argument("--seed", type=int, help="with --pilot: the simulation's seed")
    what.add_argument("--time-limit", type=float, help="with --pilot: in seconds")
    args = parser.parse_args()
    try:
        if args.providers:
            print(json.dumps(providers()))
        elif args.list_models:
            print("\n".join(list_models(args.provider, args.base_url)))
        elif args.pull:
            pull(args.pull, args.base_url, say=lambda line: print(line, flush=True))
        elif args.analyze:
            answer = analyze_run(
                args.analyze,
                args.question,
                args.provider,
                args.model,
                args.base_url,
                args.effort or "medium",
            )
            if args.output:
                Path(args.output).write_text(answer, encoding="utf-8")
            print(answer, end="")
        elif args.pilot:
            _pilot_main(args)
        else:
            if not args.task:
                parser.error("say what the robot should do, or choose another thing to do")
            _write_main(args)
    except (OSError, RuntimeError, ValueError, robosim.RoboSimError) as e:
        sys.exit(f"robosim_ai: {_one_line(e)}")


def _pilot_main(args):
    """Runs the pilot as a robosim program, as robosim.main does for any."""
    argv = [sys.argv[0], "--robot", args.robot, "--scene", args.scene]
    if args.real is not False:
        argv += ["--real", args.real or ""]
    if args.speed is not None:
        argv += ["--speed", str(args.speed)]
    if args.seed is not None:
        argv += ["--seed", str(args.seed)]
    if args.time_limit is not None:
        argv += ["--time-limit", str(args.time_limit)]
    sys.argv = argv

    def task(sim):
        """Lets an AI drive the robot live."""
        print(f"The AI drives: {args.pilot}", flush=True)
        if sim.robot.real:
            print("A real robot: keep the emergency stop at hand.", flush=True)
        say = lambda line: print(line, flush=True)  # noqa: E731
        return pilot(
            sim,
            args.pilot,
            args.provider,
            args.model,
            args.base_url,
            effort=args.effort or "low",
            seconds=args.seconds,
            robot=args.robot,
            say=say,
        )

    done = robosim.main(task, robot=args.robot, scene=args.scene)
    sys.exit(0 if done else 1)


def _write_main(args):
    fix = Path(args.fix).read_text(encoding="utf-8") if args.fix else None
    error = Path(args.error).read_text(encoding="utf-8") if args.error else None
    program = write_program(
        args.task,
        args.robot,
        args.scene,
        provider=args.provider,
        model=args.model,
        base_url=args.base_url,
        effort=args.effort or "high",
        program=fix,
        error=error,
    )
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
