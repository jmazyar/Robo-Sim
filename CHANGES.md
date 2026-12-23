# What's new

Written by hand for each release. The release page shows the section of its
version, or **Unreleased** for the next release; rename that section to the
version once it is published.

## Unreleased

### Robots

- **Sideways arrows for every walking robot.** The drive pad's left and right arrows, and **Q** and **E**, step walking robots such as the Unitree Go2 sideways, also when the robot's file has no sideways speed: then at half its speed ahead. No more setting it in the robot's properties first.
- **The same speed limits everywhere.** The drive pad, the keys and Python's `robot.drive(...)` keep to one set of limits, in the simulation as on a real robot. A request above them is slowed down, and its answer says so.
- **A blocked robot says why:** the goal is too far away, inside a zone to keep out of, or too close to an obstacle for the robot's size. A robot put down inside a zone to keep out of can drive out of it.
- **Stop** also stops a robot that is backing off after a bump.
- **Range sensors that look at the floor** no longer stop the robot.
- **Clearer errors in robot and scene files.** Wrong values of cameras, range sensors and a drone's flight height are found when the file is read, and every message names the section, the item and the value, such as "box 2 ('crate'): size must be more than 0, not [1, 0, 1]".
- **Maps larger than 80 m × 80 m** are refused with a message, instead of losing walls without a word.
- **Robot properties** can change values written over several lines, and sensors written as tables of their own.

### Real robots

- **Drive a real drone by hand.** The drive pad, the keys and Python's `drive` now fly a real drone: **Up** arms it and takes off. Before, they did nothing.
- **A drone that the pilot disarms stays disarmed.** When the pilot or a fail-safe disarms it in flight, the app no longer arms it again: choose **Connect again** to go on. When its heartbeat stops, the app says so.
- **Clearer messages from real robots:** every safety stop of a UR arm (safeguard stop, enabling switch, faults), Nav2 that stopped reporting on a goal, and a JSON adapter that sends joints without positions. A connection that closed says **Connect again to continue** once, instead of again and again.
- **Importing a robot again** no longer loses the old one when one of its files is in use.

### Scenes

- **Add a 3D model, step by step.** **Scene → Add a 3D model…** opens a wizard with its own file browser: start from Home, Downloads, Documents or a folder you used before, and double-click the file. It then shows the model's size in metres, guesses its units, asks which way is up, and draws it beside the robot. Last, choose where it stands, and **Finish**. Dropping a file on the window opens the wizard too.
- **A 3D model never replaces another.** When a different model with the same file name was added before, the new one is copied as `part-2.stl`, its colours too, so the scenes that use the first keep it. The same file again is used as it is.
- **Saving a scene asks first.** Saving under the name of another scene asks **Replace it?** first. The sample scenes are never replaced: the editor offers a free name, such as Warehouse 2.
- **Load a ROS map…** under **Map** in the panel finds a map's `.yaml` file in the file browser, and makes a scene of it.
- **File → Scene** and **File → Robot** add what you choose to **Recent**, as the panel does.

### Importing

- **Find files with the browser.** **File → Import…** shows the file browser, with only the files that fit, instead of a field for a path: start from Downloads or a folder you used before. It no longer stops the app while it searches Downloads, Desktop and Documents. **Browse…** beside **Import a robot or a scene** in the robot library does the same.
- **Dropped files that don't fit say so.** A file that Robo-Sim cannot use, such as a picture, gets a message that says what can be dropped, instead of going into the import field.
- **Broken robot files give an error.** A URDF whose links do not form one tree, or an arm joint whose limits are the wrong way round, is refused with a message instead of stopping the app.

### Programs

- **Open… and Save as…** in the Program window show the file browser, which starts in the `programs` folder. **Save** still saves to the file named beside it.
- **Drop a program.** A `.py` file dropped on the window opens in the Program window.
- **Your changes are kept.** When an example, a recording, another file or the AI's program takes the place of a program with changes that were not saved, those changes are kept in `programs/unsaved.py`.
- **A program that ends stops the robot**, also when it ends with an error.
- **robosim.py finds the app you downloaded** when it sits beside it, also `Robo-Sim.app` in Applications, and says clearly when a given path does not exist. When the simulation quits, programs say so instead of showing a BrokenPipeError.
- **The robot tools download has all Python modules** in its `python` folder, so the examples run as their help says.
- **wander.py and map_room.py** wait for a real robot's position instead of stopping with an error.

### AI

- **Choose your AI.** **Program → AI settings…** chooses who writes and fixes programs: Claude, OpenAI, Gemini, DeepSeek, Qwen, Kimi, Mistral, Groq, OpenRouter, Hugging Face, any service that works like OpenAI's, or a model on your own computer with Ollama or LM Studio. It says whether a key is found, lists a service's models, and keeps a key you enter.
- **Download a model.** With Ollama, the window downloads a model, also from Hugging Face, and suggests one for writing programs and one that also sees pictures.
- **Ask about a run.** **Ask the AI about this run…** in the Graphs window sends what was measured, the program and what it printed to the AI, which says what happened and what to change. Ask it a question too.
- **Let the AI drive.** Beside **Write the program**, the AI drives the robot in the simulation itself, live, until the task is done. **Stop** ends it.
- **Chat apps drive the robot.** Turn on **Let AI chats use Robo-Sim** in AI settings, and AI chats in Cursor, VS Code or Windsurf see the robot and drive it, ask for camera pictures and laser scans, and run Python. One click copies the settings each chat app needs. A real robot works too, with `robosim_mcp.py --real`. How: docs/chat-apps.md.
- **Clear** empties what a program printed in the Program window.
- **Another service (OpenAI-compatible)** keeps its own key, `ROBO_SIM_AI_KEY`, so an OpenAI key is never sent to another server. If you used it before, enter its key again.
- **Smaller prompts for other services.** Services other than Claude get a short summary of robosim's commands, which suits small models on your own computer.
- `pip install robosim[ai]` installs what every service needs.

## v0.0.6

### Programs

- **A code editor.** Programs show in colour, the line of the cursor shows below them, and **Commands** lists what the robot can do: a click puts a command where the cursor is.
- **Errors you can find.** When a program stops with an error, the window names its line and marks it. Click the message to go there.
- **Ask the AI to fix it.** After an error, one button sends the program and the error to the AI, which writes it again.
- **Programs to start from.** **Start from an example…** has seven now: wander, find something, patrol, follow a person, map a room, pick and place, and voice commands. Each also runs on a real robot.
- **Graphs and events.** `robot.plot(...)` draws values in the **Graphs** window, and `robot.on("bumped", ...)` runs code when something happens: bumped, an obstacle ahead, a goal reached or blocked, or every so many seconds.

### Robots

- **Walk sideways.** The drive pad moves walking robots such as the Unitree Go2 sideways, and offers to turn it on when the robot's file doesn't allow it.
- **Update robots.** The shop shows **Update** for an installed robot whose file in the library is newer.

### 3D models

- **Easier to find.** **Add a 3D model…** is in the **File** and **Scene** menus, with steps for saving a part from CAD programs.
- **Their own colours.** OBJ files with their .mtl file, and DAE files, keep the colours they give each part.

### Other simulators

- **Isaac Sim.** **File → Export → Isaac Sim** writes the robot and the scene for NVIDIA Isaac Sim 5.0 and newer, with a script that drives it over ROS 2, so Robo-Sim controls it like a real robot. New and not yet tried in Isaac Sim itself: please report what you find.
- Gazebo exports keep the colours of 3D models too.
