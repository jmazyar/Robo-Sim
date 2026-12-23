# What's new

Written by hand for each release. The release page shows the section of its
version.

## Unreleased

- **Windows that dock.** The windows beside the 3D view dock to its left, right, top or bottom, split the room, stack as tabs, or float, as you drag them by their tabs. **View → Windows** shows or hides each one, and **Reset layout** puts them back. The layout is kept between runs.
- **Grok.** **Program → AI settings…** also offers xAI's Grok models, which see pictures, with an `XAI_API_KEY`.
- **Robo-Sim's own Python.** **Program → Python setup…** sets up a Python for Robo-Sim alone, in its data folder, so nothing else has to be installed: one button downloads it, and tick boxes add the AI services, YOLO, Hugging Face models and listening. **Remove** deletes it all again.
- **A terminal inside the app.** **Program → Terminal…** runs commands, such as `pip install openai`, with the Python that the app uses, and shows what they print. Commands that the app suggests, such as in **Check setup** and the Voice window, have a **Run** button.
- **Recognize things with models from Hugging Face.** `robosim.HuggingFace(...)` downloads a model from the Hugging Face Hub once and runs it on your computer: models that know everyday things, or ones that find what you name in words, such as "red crate". Missions on a real robot use one when no AI service is chosen.

## v0.0.1

The first release. What Robo-Sim can do:

### Robots

- **A library of robots** from Unitree, ABB, KUKA, Universal Robots, DJI, Franka, FANUC, Boston Dynamics and others. **Get** downloads one and sets it up; **Update** shows when its file in the library is newer.
- **Wheeled robots** map with a laser scanner, plan a path and go around obstacles. **Drones** fly with simulated rotors and a flight controller. **Walking robots** step ahead, turn and step sideways, with the drive pad's arrows or **Q** and **E**. **Arms** plan around obstacles and pick things up with a gripper.
- **One set of speed limits** for the drive pad, the keys and Python's `robot.drive(...)`, in the simulation and on a real robot. A request above them is slowed down, and its answer says so.
- **A blocked robot says why:** the goal is too far away, inside a zone to keep out of, or too close to an obstacle for the robot's size.
- **Clear errors in robot and scene files:** every message names the section, the item and the value, such as "box 2 ('crate'): size must be more than 0, not [1, 0, 1]".
- **Robot properties** changes sizes, speeds and sensors without a text editor. **Choose sensors** adds cameras, depth cameras, 3D lidars, IMUs and range sensors, also made to measure like real models.

### Real robots

- **From the simulation to the real robot** in four steps: test the mission, connect, check the sensors, and drive. ROS 2 through Zenoh, PX4 drones by MAVLink, Universal Robots arms, a Roomba or an Arduino on a cable, and anything else through a small adapter program.
- **Drive a real drone by hand** with the drive pad, the keys or Python: **Up** arms it and takes off. A drone that the pilot or a fail-safe disarms stays disarmed until you choose **Connect again**.
- **Clear messages from real robots:** every safety stop of a UR arm, Nav2 that stopped reporting on a goal, a lost heartbeat, and a connection that closed.

### Scenes and 3D models

- **Angles in degrees** in robot, scene and test suite files: headings, a box's `yaw` and `pitch`, and a 3D model's `yaw`. Scenes imported from Gazebo and MuJoCo use degrees too.
- **Degrees or radians on screen.** **View → Settings… → Units** chooses how the app shows and takes angles: in the scene editor, the robot's properties, the arm window, the status line and the graphs. Degrees is the default; files always keep degrees.
- **Add a 3D model, step by step.** **Scene → Add a 3D model…** opens a wizard with its own file browser. It shows the model's size in metres, guesses its units, asks which way is up, and lets you choose where it stands. OBJ files with their .mtl file, and DAE files, keep their own colours. Dropping a file on the window opens the wizard too.
- **A 3D model never replaces another:** a different model with the same file name is copied as `part-2.stl`, so the scenes that use the first keep it.
- **A scene editor.** Saving under the name of another scene asks **Replace it?** first, and the sample scenes are never replaced: the editor offers a free name, such as Warehouse 2.
- **Real places as scenes.** **Load a ROS map…** under **Map** makes a scene of a map, and a robot with a laser scanner draws and saves maps as it drives.

### Importing and exporting

- **File → Import…** shows a file browser with only the files that fit: robots and scenes from Gazebo, MuJoCo and URDF, and ROS maps. A file that does not fit, dropped on the window, gets a message that says what can be dropped.
- **Broken robot files give an error**, such as a URDF whose links do not form one tree.
- **File → Export** writes the robot and the scene for Gazebo, MuJoCo, URDF and NVIDIA Isaac Sim 5.0 and newer, with their colours. The Isaac Sim export is new and not yet tried in Isaac Sim itself: please report what you find.

### Programs

- **A code editor.** Programs show in colour, **Commands** lists what the robot can do, and an error names its line and marks it. **Open…** and **Save as…** show a file browser that starts in the `programs` folder, and a `.py` file dropped on the window opens there.
- **Your changes are kept:** when another program takes the place of one with unsaved changes, they go to `programs/unsaved.py`.
- **Seven examples** to start from: wander, find something, patrol, follow a person, map a room, pick and place, and voice commands. Each also runs on a real robot.
- **Graphs and events.** `robot.plot(...)` draws values in the **Graphs** window, and `robot.on("bumped", ...)` runs code when something happens.
- **A program that ends stops the robot**, also when it ends with an error.
- **robosim.py finds the app** when it sits beside it, also `Robo-Sim.app` in Applications. The robot tools download has every Python module in its `python` folder.

### AI

- **Choose your AI.** **Program → AI settings…** chooses who writes and fixes programs: Claude, OpenAI, Gemini, DeepSeek, Qwen, Kimi, Mistral, Groq, OpenRouter, Hugging Face, any service that works like OpenAI's (with its own key, `ROBO_SIM_AI_KEY`), or a model on your own computer with Ollama or LM Studio. It lists a service's models, downloads Ollama models, and keeps a key you enter. `pip install robosim[ai]` installs what every service needs.
- **Programs from plain words.** **Program → Tell it what to do…** has an AI write the program, and **Ask the AI to fix it** mends one that stopped with an error.
- **Let the AI drive** the robot in the simulation itself, live, until the task is done.
- **Ask about a run.** **Ask the AI about this run…** in the Graphs window says what happened and what to change.
- **AI missions.** **Program → AI missions…** takes a task in plain words, such as "find and photograph the red crate". The robot makes a plan, does it step by step with checked photos, and writes a report. It remembers where it saw things, **Show on the map** draws them, and **Forget** clears them. **Test it N times** counts how often it finds the right thing. Without an AI, built-in plans do the usual missions. See docs/missions.md.
- **Chat apps drive the robot.** With **Let AI chats use Robo-Sim** on, AI chats in Cursor, VS Code or Windsurf see the robot, drive it, run Python and run missions. One click copies the settings each chat app needs. See docs/chat-apps.md.

### Testing

- **Test suites** repeat a mission with different starts, obstacles and people, and with sensors that drift, lag or fail, motors that slip, connections that drop, and robots carried away. Any run can be replayed.
- **Robot → Faults** makes the simulated robot as imperfect as a real one, and the app runs without a window too, many times faster than real time.
