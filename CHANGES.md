# What's new

Written by hand for each release. The release page shows the section of its
version.

## Unreleased

- **Routes: spots without names, and things to do at each.** The **Route** tab of the Navigation window lists the stops, in order. A click on its map adds a spot, Spot 1, Spot 2 and so on, and a drag from it sets the way the robot faces there; **📌 Mark spots** in the toolbar does the same on the floor of the 3D view. Spots can be moved, removed, or kept as places with a name, and the scene's places are a click away. At each stop, the robot can sit down or stand up, move its arm to a pose, grip or let go, take photos with the cameras you choose, wait, say something or find a thing. Run it once, a number of rounds, or until you press Stop; the tab says what it does now. Photos go into a folder for each run in `captures`. The route replaces Steps and Patrol, and is saved with the project; older projects open with theirs as a route.
- **The Navigation window has tabs.** **Route**, **Map** and **Settings**. **Map a real place** is now part of the **Map** tab, and **Robot → Map a real place…** opens it there.
- **Sit and stand.** Walking robots sit down and stand up, in the simulation, on a Unitree Go2 or B2, in test suites with `"sit"` and `"stand"`, and from Python with `robot.sit()` and `robot.stand()`. In the 3D view, its body goes down and its legs bend, with the feet on the floor.
- **Arm poses with names.** **Save this pose…** in **Move the arm** keeps the joint angles under a name, in the robot file's `poses`. Routes, `robot.arm.pose("up")` and test suites, with `{ pose = "up" }`, move the arm there.
- **Photos from Python.** `robot.photo("front", "hand")` saves a picture of each camera in `captures`, and returns where.

- **Mount any sensors, and name them.** **Robot → Choose sensors…** is now a list of the sensors on the robot. **Add a sensor**, at the top, mounts any number of cameras, thermal cameras, laser scanners, 3D lidars and range sensors, each as a model you choose, such as an Intel RealSense and an Orbbec Gemini side by side. Each gets a name of its own, which you can change and programs use, and a place on the robot that you can move. Arms can carry several cameras too. Removed sensors can be put back with all their settings.
- **Fold the side panel by dragging.** Drag the panel's edge past its narrowest, to the window's edge, and it folds away to its thin strip; drag the strip, or **»**, to bring it back. **«** and **»** no longer move the panel's other parts when you point at them.
- **One place for your scenes.** **Scene → Scenes…**, or **…** beside **Scene** in the panel, lists your own scenes and the samples, with a search. Click one to use it, **Rename** or **Edit** it, or tick several, such as those made while trying out mapping, and delete them at once. They go to the **Deleted** folder in Robo-Sim Data, with the maps drawn in them, and **Undo** brings them back for a while. The samples and the scene in use stay.
- **Windows come to the front.** Choosing a window in a menu switches to its tab and brings it to the front, also when it was open behind other tabs. While another tab covers the 3D view, the view rests, and clicks on that tab no longer reach it.
- **Zoom into the sensors.** In **Robot → Sensors…**, each view fills its share of the window. The mouse wheel zooms toward the pointer, a drag moves the picture, and a double-click or **Fit** shows all of it. **+ Add a view** is at the top. A double-click on the 3D view shows the whole scene again, as at the start.
- **Map with a 3D lidar.** A robot without a laser scanner now maps, finds itself and avoids obstacles with its 3D lidar, with the ring of points around the lidar's height, as `pointcloud_to_laserscan` does in ROS. Also on a real robot, until it sends scans of its own.
- **Settings read well.** The section tree in **Settings** no longer writes over itself.
- **Plain colour cameras.** **Robot → Choose sensors…** has a new kind, **Camera (colour only)**, such as a USB webcam, a Logitech C920 or C270, a Raspberry Pi Camera or an Arducam. It is `depth = false` in the robot file. The simulation draws no depth for it, which is lighter, and the Sensors window shows only its picture.
- **Buttons that bring their window.** The side panel's **Navigation…**, the Welcome window's **Tell it what to do**, and the buttons that open the Sensors, Navigation and Drive pad windows from other windows now bring that window to the front, also when it is a tab behind others.
- **The robot stays in the scene.** The floor's edges have fences that nothing sees: a robot, or what it pushes, stops there instead of falling off, and drones fly no higher than 30 m. A goal outside the floor is refused, and a robot that still gets out goes back to its start, with a message.
- **A toolbar on the 3D view.** Buttons at the top of the view do what keys did before, each saying its key when you point at it: **STOP**, pause and continue, one step, start again, the speed, the whole scene, following the robot, zooming, a view from above, **Click to send**, which lets a plain click send the robot, **Put it somewhere**, and the Drive pad or the arm window. **«** folds it, and **View → Toolbar** hides it. The keys still work.
- **Real sensors on the simulated robot.** In **Robot → Choose sensors…**, a camera's **Source** can be this computer's webcam, a phone or network camera, such as the IP Webcam app or DroidCam, or a ROS 2 topic; a laser scanner's and the IMU's can be a ROS 2 topic. The simulated robot then sees, maps and avoids with what the real sensor measures, and programs and the AI get its pictures. When nothing comes for a second, the simulated sensor takes over again.
- **Map a room with a lidar in your hand.** **Robot → Map with a lidar in your hand…** maps a room with an RPLIDAR on USB, carried through it, with no robot. The map can be saved, and becomes a scene to practise in.
- **Replay a recording.** **Robot → Replay a recording…** plays a ROS 2 bag, without ROS, as if the robot were connected: laser, odometry or tf, IMU and cameras, with pause, speeds and loop. The map, the Sensors window and the graphs work as with the real robot.
- **See what each sensor covers, and drag it into place.** **Sensor coverage**, in the toolbar or the **View** menu, draws what each sensor sees around the robot. With **Choose sensors** open, drag a sensor's handle to move it on the robot; **Shift** moves it up and down, **Alt** or the right button turns it.
- **What the camera recognizes.** In the simulation, camera views draw a box around each thing programs recognize, with its name and distance.
- **Save and record the sensors.** Each view in **Robot → Sensors…** can save a picture, a depth picture, a scan as CSV or 3D points as PLY, and record them, into the `captures` folder. A recording of pictures becomes an MP4 video.
- **The toolbar remembers.** Folded or hidden, the toolbar stays so the next time the app starts.
- **Robots that carry an arm.** A wheeled or walking robot, such as a Unitree Go2, can carry an arm, such as a D1: **Robot → Robot properties… → Add an arm…** takes one from your library, or the robot file gets `[type.legged.arm]` with `mount` and `mount_yaw`. It drives with the Drive pad and moves its arm with **Move the arm**, in the simulation, from Python with `robot.arm`, and on the real robot over one ROS 2 connection. Importing a robot dog with an arm, or a mobile manipulator, finds the arm by itself. `robots/amr_arm.toml` is an example.
- **Sensors on the arm.** A camera, lidar or range sensor can sit on a link of the arm, or on its tool, and moves with it, such as an Orbbec Gemini on the wrist: **on** in **Choose sensors**, or `on = "tool"` in the robot file. Arm robots can have a camera in the hand too.
- **Sensor drags can be undone.** **Undo** in **Choose sensors** takes back a sensor dragged in the 3D view, and the sensor whose row you point at is drawn brighter.
- **What a program looks for stands out.** While a program or a **Find** step looks for something, its box in the Sensors window is thicker and orange. Thermal views show the boxes of a camera view beside them, when that camera sits in the same place.
- **Recordings stop properly.** Closing the Sensors window, or changing what a view shows, stops its recording and keeps **Recorded N frames**; a video being made finishes and shows when the window opens again. Checking Robo-Sim's Python for OpenCV or pyserial no longer stops the app for a moment.
- **A camera's scanner can come from ROS 2.** A depth camera that serves as the robot's laser scanner can take its scan from a ROS 2 topic: **Choose sensors** → the camera → **Its laser scan**.
- **The 3D view shows no old points.** The points the Sensors window measures are drawn in the 3D view only while it measures them, so they no longer stay where the robot was. A person is now seen once, whole, not as several, and names of sensors close together no longer cover each other.

## v0.0.3

- **Projects.** **File → Save project** keeps the robot, the scene, the program with its task, and where the real robot is, in one `.robosim` file, in the projects folder of Robo-Sim Data unless you choose another. **File → Open project…** takes it all up again. A program with changes is saved with the project.
- **Several sensors from the menu.** **Robot → Choose sensors…** has a **+** beside the camera, the thermal camera, the laser scanner and the 3D lidar, which adds another one: a camera at first looks back, a scanner sits at the back. Each one is listed with its name, the way it looks or the side it sits on, and **Remove**. Before, a second one needed the robot's file.
- **Settings in sections.** **Settings** has a tree on the left, Appearance, Programs, Robots and App, and shows one section at a time.
- **Windows lists its network adapters.** On Windows, the Connect page now lists the network adapters too, by the names Windows gives them, such as Wi-Fi or Ethernet 2, so you can choose the one that leads to the robot.
- **Bring a window to the front.** **View → Windows** lists the windows that are open, and a click brings one to the front, also when it is behind others or floats.
- **A side panel to fit.** Drag the edge of the panel on the left to make it wider or narrower. **«** at its top hides it to a thin strip, and **»** there brings it back; so does **View → Side panel**. Its width is kept between runs.
- **Delete your scenes.** **Scene → Delete scenes…** lists your own scenes, such as those made while trying out mapping: tick them and delete them at once. **×** beside one in the panel's **Scene** list deletes just that one. They go to the **Deleted** folder in Robo-Sim Data, with the maps drawn in them, where you can still find them. The samples and the scene in use stay.
- **Copy and cut with the mouse work.** A right click in the program's code, or any other text box, kept nothing selected before, so **Copy** and **Cut** had nothing to take. Now the selection stays while the menu is open.
- **Which model an AI uses.** In **Program → AI settings…**, with the **Model** box empty, a line says which model the service uses by itself. Hugging Face, for one, runs DeepSeek's open model unless you name another.
- **Steps are kept.** **Add** and **then** add a step after the others, also while the robot stands still; before, they could wipe the list. A click on a place puts a list you built aside instead of losing it, and **Undo** in **Steps** brings it back, as it does after **Clear**. A patrol leaves the steps alone.
- **Projects keep the steps and the patrol.** **File → Save project** now also keeps the steps and the patrol you set up. Opening a project checks it first: if something is missing, or the scene has changes not saved, nothing changes and a message says why. A project without a program clears the one shown.
- **Ask before work is lost.** Quitting asks first when the program or the scene has changes that are not saved, and keeps the program's changes in a file of their own. Closing the scene editor asks whether to save. **R**, **F5** and **Run → Start again…** ask before the run starts again and the map drawn so far is lost.
- **Undo in more places.** Deleting scenes, clearing the steps, unticking a sensor in **Choose sensors**, **Undo changes** in Robot properties, and the AI's fix of a program can all be undone. **Update** in **Get robots** keeps your robot's file as it was, and says where. Changes in Robot properties that are not saved stay when you choose another robot or close the window, and come back with that robot.
- **Your files are not written over.** Running an example, **Find**, a recording, or a program written by the AI picks a new name, such as `wander-2.py`, when a different program already has that name.
- **Writing Python is easier.** In the program, **Tab** indents with four spaces, also several lines at once, **Shift+Tab** takes them back, and **Enter** keeps the indent, with four more after a `:`.
- **Program output on Windows.** Characters such as °, ✓ and → no longer stop what a program prints, or the program.
- **Messages over the view.** While the side panel is hidden, messages and errors show at the bottom right of the 3D view.
- **Clearer menus.** A new **Run** menu holds pausing, a step, starting again, the speed and stopping. Choosing the robot and the scene moved to the **Robot** and **Scene** menus, and nothing is in two menus any more. Menus and windows use the same names, such as **Program…**, **Scene editor…** and **Navigation…**. Greyed-out items say why when you point at them, and the menu bar shows the open project, with **•** when something is not saved.
- **Keys.** **Ctrl+S** saves the project and **Ctrl+O** opens one (**Cmd** on a Mac), **F1** opens the user guide, **F5** starts the run again, and **Esc** stops **Put it somewhere…** or closes a small window. Driving keys do nothing while **Ctrl**, **Alt** or **Cmd** is held, and **Space** no longer stops the robot while you type.
- **Starts where you left off.** The app starts with the robot and scene you used last, if they are still there.
- **Safer on a real robot.** The arm window sets where a real arm should go and shows it as a shadow arm, and the arm moves only on **Move**; **Home** asks first. The real robot window has its own red **STOP**. **Run the mission** waits until the mission's test has passed, and **Run anyway…** asks first. The **Map a real place** steps now say to press **Let it drive** before driving.
- **A mission that ends early says why.** When a mission's program stops before it is done, the Missions window marks the step that failed and says what happened, instead of spinning.
- **Quieter edge and a heart.** The line around the app's window, when it is not maximized, is the grey of the app's dialogs. **Help → About Robo-Sim** says it was built with ❤.

## v0.0.2

- **Choose how the robot maps, finds itself and plans.** A `[navigation]` table in the robot file picks each method: build a map, use a saved one, get the true map or keep none; scan matching, odometry alone, a particle filter like AMCL, or the true place; A*, Dijkstra, Theta* or RRT* to plan; following the path or DWA to drive; and RRT-Connect, straight or RRT* for arms. The true map and place are for the simulation only, to show what the others lose. A `[compare]` table in a test suite runs the same goal with each choice and lists how each did, as [suites/compare-planners.toml](suites/compare-planners.toml) shows. [Choosing how the robot maps, finds itself and plans](docs/brain.md#choosing-how-the-robot-maps-finds-itself-and-plans) explains them.
- **A better way to connect to a real robot.** The Connect page asks for the robot's IP address and port, filled in with the usual ones, instead of one long address, and offers the addresses used before. Choose the network adapter that leads to the robot, such as the cable, Wi-Fi or USB: the app picks the one in the robot's network by itself. **Check the connection** tests the way, step by step, and says what to fix, such as giving this computer a fixed address in the robot's network, with the command for it. **Find robots** lists what answers in the adapter's network. The full address is still there, under **Advanced**. [Connecting](docs/real-robots.md#connecting) explains it.
- **Tools for arms.** An arm can carry a gripper, a suction cup, a magnet, a pen, a welding torch or a screwdriver, and change between them: `robot.use_tool("pen")`, then `robot.tool_on()` and `robot.tool_off()`. In the simulation the suction cup lifts boxes from above, the magnet only things with `metal = true`, and the pen and the torch draw lines where they touch. On a real arm a tool is switched by a Universal Robots digital output or a ROS 2 GripperCommand action, and changed by hand when the robot file says `changer = "manual"`. [Tools on the arm](docs/add-a-robot.md#tools-on-the-arm) explains the robot file.
- **Tools in the app.** **View → Move the arm** has a **Tool** row: choose the tool, and turn it on and off with buttons named for it, such as **Suck** and **Let go**. The 3D view shows the tool and the lines that a pen or torch drew. In the scene editor, a box or cylinder can be **Metal**, for the magnet.
- **Several sensors of one kind.** A robot can have two cameras, a front and a rear laser scanner, several thermal cameras or 3D lidars: a list of tables in its file, with a name each. Each one may be connected or not. Programs name the one they want, as `robot.camera("rear")`, and `robot.sensors` lists them all. Cameras can look sideways or back with `yaw`. [robots/amr_two_cameras.toml](robots/amr_two_cameras.toml) shows how.
- **Several views of the sensors.** **Robot → Sensors…** shows up to four views side by side, each of a sensor and view you choose: a camera, depth, a thermal camera, a laser scan from above, or 3D points, which the mouse turns and the wheel brings nearer. Untick a sensor under **Connected** to see the simulated robot without it. **Move it…** opens Robot properties. Robot properties and Choose sensors only show a kind of sensor that the robot has several of, so that they never lose one.
- **A Navigation window.** **Robot → Navigation…**, or **Places, steps and map…** in the panel, gathers the scene's places, the robot's steps, patrols and the map. A **Patrol** goes round the places you tick, in your order, waiting at each if you like, for a number of rounds or until stopped. **Map** saves, loads, clears and shows the map from above, with the robot and its path. **Methods** picks how the robot maps, finds itself and plans, and **Show how it works** draws what those methods try on the map. The panel shows the keys and clicks that send the robot, **View** shows the Drive pad and the arm window, and a click in the 3D view closes an open menu.
- **Wait, say and find as steps.** Under **Steps** in the Navigation window, a step can also wait a number of seconds, say words, or turn the robot until its camera sees a thing, such as a crate. Test suites take them as `{ wait = 2.0 }`, `{ say = "hello" }` and `{ find = "crate" }`, recorded programs as `sim.step(2)`, `robot.say(...)` and the new `robot.find(...)`. On a real robot, finding needs a program with a detector.
- **Copy and paste with the mouse.** A right click in the program's code or its task opens a menu with Cut, Copy, Paste, Select all, Undo and Redo, showing their keys.
- **Windows that dock.** The windows beside the 3D view dock to its left, right, top or bottom, split the room, stack as tabs, or float, as you drag them by their tabs. **View → Windows** shows or hides each one, and **Reset layout** puts them back. The layout is kept between runs. On Windows and Linux, a thin light line marks the app's edge while it is not maximized, so it stands out from what is behind it.
- **Support the project.** **Help → About Robo-Sim** has **Sponsor** and **PayPal** buttons beside **Source code**.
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
