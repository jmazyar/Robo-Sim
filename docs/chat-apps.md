# Chat apps: let an AI chat drive the robot

AI chat apps such as Cursor, VS Code with Copilot, and Windsurf can see and drive the robot in Robo-Sim. You ask in plain words, such as "drive to the dock and tell me what the camera sees", and the chat looks at the robot, moves it, and answers.

This works with the **Model Context Protocol** (MCP), a standard way for chat apps to use tools. Robo-Sim comes with a small MCP server, `robosim_mcp.py`, which the app puts in `programs/modules` in its data folder (and which is in the `python` folder of the source). The chat app starts it, and it passes what the chat asks on to the running Robo-Sim app. It needs only Python 3, nothing else to install.

## 1. Turn it on in the app

1. Start Robo-Sim and open the robot and scene you want.
2. Choose **Program → AI settings…** and turn on **Let AI chats use Robo-Sim**, under **Chat apps**.

The app then waits for chats on your own computer only, at `127.0.0.1:47447`. Nothing on the network can reach it. It serves one chat at a time; **Disconnect** ends that chat's connection and stops the robot. The switch is off each time the app starts. Each time you turn it on, the app writes a new secret to `chat-token` in its data folder, readable only by you. The server shows it first, and the app turns away anything else, such as a web page. Start the server from the path that the app copies, or set `ROBO_SIM_DATA` to the app's data folder.

While a program runs in the Program window, the program drives and the chat waits. Real robots connected in the app need a switch of their own: see [A real robot](#a-real-robot).

## 2. Set up your chat app

The easiest way: under **Chat apps** in AI settings, click **Cursor**, **VS Code** or **Windsurf**. The app copies the settings for that app, with the paths of your computer filled in, and says which file to paste them into. If that file has other servers already, add only the `"robo-sim"` part.

Or from a terminal: `robosim_mcp.py --setup` prints the exact settings for your chat app, with the paths of your computer already filled in, and says where they go. Open a terminal in the folder that has `robosim_mcp.py`, and run the line for your app:

- **With the downloaded app:** `programs/modules` in the app's data folder, `Robo-Sim Data`. **File → Open data folder** shows where it is. The app puts the file there when you open **Program → AI settings…**.
- **With the source code:** the `python` folder.

On Windows, write `py` or `python` instead of `python3`. The settings name the Python that ran `--setup`, with its whole path, so the chat app finds the same one even when it does not look in `PATH`.

### Cursor

```sh
python3 robosim_mcp.py --setup cursor
```

Put what it prints in `~/.cursor/mcp.json` to use it in every project, or in `.cursor/mcp.json` in one project. On Windows, the first is `%USERPROFILE%\.cursor\mcp.json`. It looks like this:

```json
{
  "mcpServers": {
    "robo-sim": {
      "command": "/usr/bin/python3",
      "args": ["/home/you/Robo-Sim/python/robosim_mcp.py"]
    }
  }
}
```

Then open Cursor's settings, find **MCP**, and check that `robo-sim` is on.

### VS Code

```sh
python3 robosim_mcp.py --setup vscode
```

Put what it prints in `.vscode/mcp.json` in your project. To use it in every project, run the command **MCP: Open User Configuration** and put it there. VS Code calls the list `servers`:

```json
{
  "servers": {
    "robo-sim": {
      "type": "stdio",
      "command": "/usr/bin/python3",
      "args": ["/home/you/Robo-Sim/python/robosim_mcp.py"]
    }
  }
}
```

Then click **Start** above `robo-sim` in the file, and choose **Agent** in the Chat view.

### Windsurf

```sh
python3 robosim_mcp.py --setup windsurf
```

Put what it prints in `~/.codeium/windsurf/mcp_config.json`; on Windows, `%USERPROFILE%\.codeium\windsurf\mcp_config.json`. You can also open it from Cascade: **MCP servers → View raw config**. It has the same form as Cursor's. Then refresh the MCP servers in Cascade.

### Other chat apps

```sh
python3 robosim_mcp.py --setup generic
```

prints the `mcpServers` form that most other chat apps take, such as Claude Desktop and Claude Code.

If a settings file already has other servers, add only the `robo-sim` entry beside them.

### Check that it works

```sh
python3 robosim_mcp.py --check
```

says which robot it reached, or what is missing. If the app listens somewhere else, add `--app HOST:PORT`, both here and to `--setup`.

Add `--json` to `--setup` to get only the settings, on one line, ready to copy.

### A real robot

**Through the app.** When real robots are connected in the app, a chat can drive them the same way a program does, once you allow it:

1. In the **Real robot** window, choose **Let it drive** for each robot the chat may move. The others only listen.
2. In **Program → AI settings…**, under **Chat apps**, turn on **Let chat apps drive the real robots**. It shows only while real robots are connected, and it is off again each time real robots connect.

While it is off, the app answers the chat that it may not use the real robots, and nothing moves. While it is on, any program on this computer that can read your `chat-token` file could use the chat port, not only your chat app. Keep the emergency stop at hand.

The first time the chat would move each real robot, the app also asks, in a small window, with the robot, what the chat wants it to do and its speed limit, and the chat's command waits for your answer. **Allow** lets the chat move that robot until the robot disconnects or the chat connects again. **Don't allow** keeps the robot still, and the chat gets an error that says so.

- Each robot keeps the safe speed chosen for it in the app.
- **STOP**, **Space** and **STOP ALL** stop the robots at once. When a robot that the chat moved is stopped, or you take it over, the switch turns itself off: turn it on again to let the chat drive.
- Turning the switch off, or **Disconnect**, ends the chat's connection and stops the robots.
- When the chat asks nothing for a moment, the robots that it moved stop, within 2 seconds. A robot that the app no longer hears gets nothing but stop, and the chat is told so.
- Connecting or removing a real robot ends the chat's connection; it connects again when it next uses a tool.
- What only a simulation can do is refused with a plain message: `reset`, sensor faults, carrying the robot away, and `move_joints` on a real arm, also from `run_python`.

**Straight to the robot.** Without the app, the server connects to the robot itself, the same way `python program.py --real` does. Give the robot's address and which robot it is:

```sh
python3 robosim_mcp.py --setup cursor --real tcp/192.168.1.20:7447 --robot unitree_go2
```

The settings it prints start the server for that robot. `--real` without an address looks for the robot on the local network, says which one answered, and then only senses: add `--confirm` to let that robot move. The robot moves at 0.2 of its speed limits, unless you add `--speed` (up to 1). `--scene` gives it the places and zones of a scene, at their positions on the robot's map. If it cannot find Robo-Sim, add `--program` with the path of the Robo-Sim app. Try it first with `--check`:

```sh
python3 robosim_mcp.py --check --real tcp/192.168.1.20:7447 --robot unitree_go2
```

## What the chat can do

| Tool | What it does |
| --- | --- |
| `robot_state` | the robot's name, kind, position, heading, speed, status, and the time |
| `laser_scan` | how far the nearest obstacle is all around the robot |
| `camera_picture` | a picture from the robot's camera, and the things recognized in it |
| `places` | the scene's named places, such as the dock or the kitchen |
| `drive` | drives at a speed for some seconds, up to 30, then stops |
| `go_to` | goes to a place or a position, around obstacles, and says if it got there |
| `stop` | stops the robot at once |
| `move_tool`, `grip`, `move_joints` | moves an arm and its gripper |
| `use_tool` | fits another tool on a simulated arm, such as a pen or a magnet |
| `say` | speaks out loud |
| `step` | lets time pass |
| `reset` | starts the simulation again |
| `graphs` | draws numbers in the app's Graphs window |
| `run_python` | runs Python code that controls the robot, for up to 10 minutes |
| `write_program` | writes a robot program for a task, without running it |
| `run_mission` | does a mission from a task in plain words, such as "find and photograph the crate", and says where its report is |

Many chat apps give up on a tool after about a minute. So `go_to` and `run_python` wait at most 40 seconds unless the chat asks for longer, and tell the chat app how far they got while they wait. If the robot is not there yet, the chat asks again.

Try asking:

- "Where is the robot, and what is around it?"
- "Show me what the camera sees."
- "Go to the dock, then turn around and look for a crate."
- "Drive a square of one metre and plot the speed."
- "Write a program that patrols all the places."

`write_program` uses the AI chosen in the app's **Program → AI settings…**, with the key saved there, when the chat app starts `robosim_mcp.py` from the app's data folder (as the settings that the app copies do). To choose another one, or with the source code, set these environment variables in the server's settings, under `"env"`; they come first:

- `ROBO_SIM_AI_PROVIDER`: the service, such as `gemini` or `ollama` (see [AI services](ai.md#ai-services))
- `ROBO_SIM_AI_MODEL` and `ROBO_SIM_AI_BASE_URL`: its model and address, if not its own
- the service's key, such as `GEMINI_API_KEY`, if it needs one

```json
"robo-sim": {
  "command": "/usr/bin/python3",
  "args": ["/home/you/Robo-Sim/python/robosim_mcp.py"],
  "env": { "ROBO_SIM_AI_PROVIDER": "gemini", "GEMINI_API_KEY": "your key" }
}
```

With none of these, it uses Claude.

## Safety

- **The chat has full control.** It can drive the robot, and `run_python` runs any Python code on your computer, with your rights. Use chat apps and models that you trust. Most chat apps ask before each tool call: read what it wants to do before you allow it.
- **A real robot moves for real.** With `--real`, or with **Let chat apps drive the real robots** on, everything the chat does moves the real robot. Start slowly, keep people and things out of its way, and stay with it.
- **Keep the emergency stop at hand.** Asking the chat to stop is not fast enough when something goes wrong.
- **Turn the switch off when you are done.** Turn off **Let AI chats use Robo-Sim** in the app's AI settings, and no chat can reach the robot anymore. Turn off **Let chat apps drive the real robots** as soon as the chat no longer needs to move them. With `--real`, the switch does not apply: turn the `robo-sim` server off in the chat app's MCP settings.
