# User guide

This guide goes from the first start to a mission on a real robot. The first half needs no robot, and even the second half can be practised without one.

- [1. First start](#1-first-start)
- [2. Choose your robot](#2-choose-your-robot)
- [3. Make the scene](#3-make-the-scene)
- [4. Give it a mission](#4-give-it-a-mission)
- [5. Move to the real robot](#5-move-to-the-real-robot)
- [If something does not work](#if-something-does-not-work)

## 1. First start

Put the app in a folder of its own and open it. It makes a folder named **Robo-Sim Data** beside it for robots, scenes, and settings. To move everything to another computer, copy both.

A window asks **What would you like to do?**: **Drive a robot** starts a wheeled robot in the warehouse, **Move a robot arm** an arm at a table, **Fly a drone** a quadcopter on a course with gates, **Build a place** opens the scene editor, **Tell it what to do** the Program window, and **Use a real robot** the steps to connect one. Below them, **Recent** starts a robot and scene that you used before. **Help → Welcome** shows the window again.

Otherwise you see an empty floor and a small wheeled robot. **Ctrl**+click somewhere on the floor (**Cmd**+click on a Mac), and it drives there. Build your own place with **Scene → Scene editor…**, or pick a sample beside **Scene** in the panel: **warehouse** has shelves and a person walking up and down an aisle, **workcell** a table with cubes for arms, **office** rooms, desks and a server room to keep out of, **home** a living room, kitchen and bedroom, **hospital** a long corridor with patient rooms and people walking, **factory** conveyors, machines and workers, and **drone course** gates, trees and a building to fly around. Each has **Places** to send the robot to with a click. Your own scenes are listed above the samples. **Scene → Scenes…**, or **…** beside **Scene** in the panel, opens the **Scenes** window: search them by name, click one to use it, **Rename** or **Edit** it, or tick several and delete them, into the **Deleted** folder of Robo-Sim Data, with **Undo** for a while. The scene in use stays.

The menus at the top hold everything. **File → Save project** keeps the robot, the scene, the program and its task, the route, and where the real robot is, in one `.robosim` file, and **File → Open project…** takes them up again. The panel on the left holds what you need while the robot runs; drag its edge to make it wider or narrower, and past the narrowest to the window's edge to fold it away. **«** at its top folds it too, as does **View → Side panel**; **»**, or dragging the thin strip to the right, brings it back. Choosing a window in a menu brings it to the front, also when it is a tab behind others. It holds **STOP**, the robot and the scene, the keys and clicks that send it, and how it is doing. **Navigation…** at the end of its goals opens the **Navigation** window (also **Robot → Navigation…**), which docks below the view. It has three tabs: **Route**, the spots and places to go to, in order, and what to do at each; **Map**, the map that the robot draws; and **Settings**, how the robot maps, finds where it is and plans its way. At the top of the panel, one switch chooses **Simulation** or **Real robot**, and the line below says what runs where: everything in the app, or the brain in the app driving the robot over the network, or a virtual robot to practise with. **Simulation** disconnects a real robot, and **Real robot** opens the steps of [5. Move to the real robot](#5-move-to-the-real-robot). The line at the bottom shows whether it is a simulation or the real robot, the time, and where the robot is and how fast it goes.

| On the screen | Meaning |
| --- | --- |
| Red points | What the laser scanner hits |
| Purple | The map that the robot draws while it drives |
| Green line | The way it plans to go |
| Arrow on the floor | The way the robot is to face at its goal |
| Blue flags | Places, with their names |
| Yellow frames | Zones. Red and crossed: zones to keep out of. |

Turn the view with the right mouse button, move it with the middle button, and zoom with the wheel. A double-click shows the whole scene again, as at the start. **Space** stops the robot at any time, but not while you type in a box.

The toolbar at the top of the 3D view has a button for each of these, so you need no keys: **STOP**, pause and continue, one step, start again, the speed, the whole scene, following the robot, zooming in and out, a view from above, **Click to send**, which makes a plain click on the floor send the robot until you turn it off or press **Esc**, **Put it somewhere**, and the Drive pad or the arm window. Point at a button to see what it does and its key. **«** folds the toolbar, and **View → Toolbar** hides it; the app remembers both for next time. **Sensor coverage** shows what each sensor sees, around the robot.

**Run** in the menu bar pauses the simulation (**P**), moves it one step (**.**), sets its speed, and starts it again (**R** or **F5**), which asks first, since the map drawn so far is lost. **Ctrl+S** saves the project and **Ctrl+O** opens one (**Cmd** on a Mac), **F1** opens this guide, and **Esc** stops **Put it somewhere…** or closes a small window. A greyed-out menu item says why when you point at it. The menu bar also shows the open project's name, with **•** while something is not saved. When the side panel is hidden, its messages show at the bottom right of the view.

The app asks before work is lost: quitting with changes to the program or the scene, closing the scene editor with changes, or starting the run again. Most things that throw work away offer **Undo** for a while: deleting scenes, unticking a sensor, a sensor dragged in the 3D view, changes in **Choose sensors** and **Robot properties**, and the AI's fix of a program. Next time, the app starts with the robot and the scene you used last.

The app draws only as often as something changes, and stops simulating while nothing moves. It starts with light graphics: no shadows, and very detailed robot models drawn with fewer triangles. That way it runs well on slow computers and saves battery. **View → Graphics → Full** adds shadows and smooth edges, and draws models in full detail. **View → Panels** switches the panels between dark and light, and **View → Floor grid** shows lines every metre. **Help → About Robo-Sim → Performance** shows how often the app draws, whether the simulation rests, and how many triangles it draws.

**View → Settings…** gathers all settings in one window, each with a short explanation: the theme, the graphics, **Units** (whether the app shows and takes angles in degrees, the default, or in radians; files always keep degrees), whether to check for updates, the data folder (with a button that opens it), the namespace and the saved address of each real robot (**Forget** removes one), the list of recent robots and scenes, and whether the welcome window shows at the next start. Every change is saved at once.

The windows beside the 3D view dock. Drag a window by its tab to the left, right, top or bottom of the view, or of another window, to dock it there; drop it on another window's tabs to stack the two as tabs; drag the line between two windows to give one more room; or drag it out to let it float. The **×** on a tab closes the window, and the 3D view itself never closes. **Program**, **AI missions**, **Graphs** and **Terminal** open below the view the first time, stacked as tabs, and the others float; after that, a window opens where it was last. **View → Windows** lists the open ones first, and a click brings one to the front; below, it shows or hides each one, and **View → Windows → Reset layout** puts them all back where they first open. The layout is kept in **layout.json** in the data folder, so the app starts as you left it.

In the view:

| Do this | And |
| --- | --- |
| **Ctrl**+click on the floor (**Cmd**+click on a Mac) | the robot goes there |
| **Ctrl**+drag on the floor (**Cmd**+drag on a Mac) | it goes where the drag starts, and faces the way you dragged |
| **Ctrl+Shift**+click | it goes there after its other stops |
| Drag with the left or right button | the view turns |
| **Shift**+drag, or drag with the middle button | the view moves |
| Scroll | the view zooms |
| Double-click | the whole scene shows again |

A plain click never moves the robot, so you can look around freely, also on a touchpad. The robot cannot leave the floor: fences that no sensor sees stop it at the edge, a goal outside the floor is refused, and a robot that gets out anyway goes back to its start. The panel lists these keys and clicks too, and **Help → Keyboard shortcuts** all of them. **Scene → Scene editor…** opens the scene editor. A click on the view closes an open menu, and does nothing else.

## 2. Choose your robot

Choose **Robot → Get robots**, search for yours, and choose **Get**. The app downloads the 3D model and starts the robot.

| Your robot | What to do |
| --- | --- |
| In the library | **Get** it. |
| Not in the library, but you have a URDF, xacro, SDF, or MuJoCo file | Choose **File → Import…**, then **A robot from another simulator**. Choose the file in the wizard's file browser, or drop it on the window. In **Robot → Get robots…**, **Browse…** beside **Import a robot or a scene** does the same. Say what kind of robot it is, then check the sizes and speeds in its `robot.toml`. From Isaac Sim, Webots, Unity, or CoppeliaSim, export the robot as URDF first. |
| A real ROS 2 robot that is not in the library | Choose **Robot → Read from a real robot…**. The app listens to the robot for a few seconds and makes a robot from its description (`robot_description`) and its topics. 3D files that stay on the robot are drawn as small boxes. |
| Two wheels, built by yourself | Get **Two-wheel robot with an Arduino** and change the sizes in its file. |
| On wheels or legs, without any model | Copy `robots/amr.toml`, and change the sizes and speeds. The robot is then drawn as a simple shape. |

**File → Open data folder** shows the files. After a change, choose **File → Reload files**. Length, width, speed, and the position of the laser matter most, because the robot's distance from obstacles depends on them. **Robot → Robot properties…** changes them without a text editor.

## 3. Make the scene

Choose **Scene → Scene editor…**. Add walls, shelves, tables, and people with the buttons, drag them to their places, and set exact sizes in the window. **R** turns a thing, **Ctrl+D** copies it, and **Ctrl+Z** undoes a change.

To bring in a machine, a part, or a whole building from a CAD program, save it as STL first: SolidWorks, Fusion, Onshape, Inventor, and FreeCAD all can. OBJ and DAE files work too. Choose **Scene → Add a 3D model…** (also in the **File** menu, in **File → Import…**, and as **Browse…** under **3D models** in the scene editor). A wizard takes you through three steps:

1. **Choose the file.** Look for it in the app's own file browser: start from Home, Desktop, Downloads, Documents, the data folder, or a folder you used before. Type or paste a path in the field at the top, too. Type in **Find by name** to narrow the list. A double click opens a folder or chooses a file. **From a CAD program** says how to save STL in each of those programs.
2. **Check it.** The wizard shows how large it is, in metres. STL files do not say their units, so it guesses them from the size: check them, and choose millimetres, centimetres, metres, or inches. Choose which way is up: most CAD programs and STL files have z up, many OBJ and DAE files and SolidWorks have y up. A small picture shows the model from above and from the side, beside the robot.
3. **Place it.** It stands on the floor, with its middle in the middle of the view, or at the x and y you enter. **Finish** adds it.

You can also drop the file on the window at any time: the wizard opens at **Check it**. The model has the colours its file gives it. An OBJ file's colours are in the `.mtl` file next to it, which is copied too. STL files have no colours, so they are grey. When another model with the same file name is there already, the copy gets a number, such as `part-2.stl`, so the scenes that use the first one keep it. Afterwards, the scene editor shows its settings under **3D models**: its size, **Units**, **Its up is y**, position, turn, and **Surface**. **Undo** or **Remove** takes it away again. The robot's sensors see it and it bumps into it, as into anything else. The file is copied next to the scenes, so the scene keeps it.

Real places are not flat and not all walls are seen. **Ramp** and **Sill** add a slope and a low threshold for the robot to drive over: any box becomes a slope with **Tilt**. **Glass wall** adds a wall that laser scanners and depth cameras look through, though the robot still bumps into it. **Surface** in the window makes any box or pillar glass, or dark and shiny: lasers then get no echo from it, as from black or mirror-like surfaces. **Shape → A person** turns a pillar into a person with legs, arms and a head; **Person** adds one who walks. **Name**, such as crate or person, is what a simulated camera recognizes the thing as, for [programs that see](ai.md).

**Marks** in the editor adds **Place**, **Zone**, and **Keep out**. None of them is in the robot's way. A place has a name, such as Loading station, and the robot can then be sent there by name. Set where it is, its **Height** for a drone or an arm's tool, and, with **Faces a set way**, the way the robot is to face there: 0° is along x, 90° along y. A zone is an area with a name, for [test suites](test-suites.md#what-must-hold-too) to check, such as whether a box ends in it. Tick **keep out**, and the robot plans its way around it, in the simulation and on a real robot. In the scene's file they look like this:

```toml
[[place]]
name = "Loading station"
at = [4.0, 2.0, 0.0]      # x, y, height
heading = 90.0            # optional

[[zone]]
name = "Aisle"
at = [0.0, 3.0]           # its centre
size = [6.0, 1.5]         # length, width
keep_out = true           # optional
```

Measure the real place with a tape, and build it the same way: the closer it is, the more the simulation says about the real robot. Set the robot's start where the real one will stand. Then give the scene a name and save it. If another scene has that name already, the editor asks before it replaces it. The sample scenes are never replaced: the editor offers a free name, such as Warehouse 2.

A robot with a laser scanner also avoids things that are not in the scene. A robot without one knows only the scene, and the same is true for arms.

### Several robots

**Scene → Add a robot here…** puts another robot from your library in the scene: choose it, then click in the 3D view where it is to stand. **Esc** stops. It gets a name, such as `amr 2`, and is saved in the scene file at once. A scene can hold 8 robots, and each one more makes the simulation slower. Each robot has a brain of its own. They see each other with their sensors, as anything else that moves, and twice a second each brain is told where the others are, so that it plans its way around them, also without a laser scanner.

With more than one robot, **Robot:** at the top of the panel and in the toolbar chooses the robot that the panel, the Drive pad, goals, routes and the windows act on. The others go on with what they were told. Names float above the robots, and those not chosen have a ring and their planned way in their own colour. **STOP** stops the chosen robot; a program that ends stops them all. Each robot has a route of its own: the **Route** tab shows and changes the chosen robot's, and every robot's route goes on running while another robot is chosen, saying in the panel when it ends. The project keeps each robot's route. **Choose sensors**, **Robot properties**, the navigation methods and **Save this pose** change the chosen robot's file. When another robot of the scene uses the same file, the first change gives the chosen robot a copy of its own in your robots folder, such as `amr helper`, and the scene uses it from then on, so the others stay as they were. **Runs and ghost** records the chosen robot, and the ghost of a run is that of the robot it was recorded with. In the **Scene editor**, the other robots show as arrows with their names: drag one to move its start, **R** turns it, and **Remove** takes it out of the scene. **Robot → Sensors…** shows the chosen robot's sensors, and has a **Robot:** list of its own. Each robot's sensors can have a real camera or sensor as their **Source** (see [Real sensors on the simulated robot](#real-sensors-on-the-simulated-robot)), each one its own.

In the scene's file, each robot after the first looks like this. `file` is a robot of your library, by its name:

```toml
[[robot]]
name = "helper"
file = "amr"
start = [2.0, 1.0, 90.0]  # x, y, heading in degrees
```

Several robots work in the simulation, in [test suites](test-suites.md#several-robots), in exports to other simulators, and with real robots: see [several real robots at once](real-robots.md#several-robots-at-once).

### A scene from a map

Instead of measuring, let a robot with a laser scanner draw the place. Open the **Map** tab of the **Navigation** window (**Robot → Navigation…**), connect the real robot (see step 5), and drive it through the place with clicks or the arrow keys. The map also grows while the app only listens, so you can drive the robot with its own remote control instead. If the robot makes a map of its own, such as with slam_toolbox, and the app uses it (see page 3 in step 5), the app shows that map instead, as the robot's own mapping goes on. Then choose **Save map** and **Make a practice scene from this map**: a new scene whose walls are this map. Every wall of the map becomes a wall of the new scene, and the simulation starts in it, so you can practise the mission in the real place. Making it again keeps the earlier scene, and the new one gets a number after its name. Small things that the laser sees as dots, such as the legs of tables and chairs, become thin posts. Remove what was only there by chance, such as a person, with the **Scene editor**. Doors are as they were while mapping: open ones are gaps, closed ones are walls.

**Map a real place**, at the end of the **Map** tab, leads through the same in five steps (**Robot → Map a real place…** opens it there), with a tick at each step that is done: connect to the robot, drive it around slowly, save the map, make a scene from it, and use it, with Places added in the scene editor and missions run on the real robot. Each step says what to do and why, and has a button for it.

A map made with ROS, such as with slam_toolbox, works too: choose **Load a ROS map…** in the **Map** tab, or **File → Import…**, then **A map that a ROS robot drew**, and choose its `.yaml` file in the file browser. Or drop the `.yaml` file on the window. The image file must be next to it. A Gazebo world or a MuJoCo scene becomes a scene the same way, with **A place from another simulator**.

### A scene from a floor plan

A picture of a building's plan, such as a scan or an export from a drawing program, can become a scene too. Choose **Scene → Make a scene from a floor plan…**, or **File → Import…**, then **A floor plan (picture or PDF)**, and choose a PNG, JPEG or PDF file, or drop it on the open window. A PDF is read by a small helper in [Robo-Sim's own Python](python.md#robo-sims-own-python): the first time, the window offers **Install pypdfium2**, the package that reads it, and then shows **Reading the PDF…** for a moment. It shows the first page; for a PDF of several pages, choose another under **Page** and **Show this page**. Then three small steps:

1. **Scale.** Click both ends of something whose length you know, such as a wall or the plan's scale bar, and type how long it is. The window says how large a pixel is, and how large the whole plan is.
2. **Walls.** The dark lines of the plan become walls, shown in red over it. **How dark is a wall** sets which lines count, and **Leave out small marks** leaves out text and symbols, which are not walls. A plan larger than 80 m × 80 m cannot become a scene.
3. **Start and name.** Click where the robot starts, or let it start in a free place near the middle, give the scene a name, and choose **Make the scene**.

The walls are 1 m high, as in a scene made from a map. Doors drawn as gaps stay open; doors drawn as lines become walls, which the **Scene editor** can remove.

## 4. Give it a mission

- **Wheels, legs, drones:** **Ctrl**+click on the floor (**Cmd**+click on a Mac). To choose the way it faces there, keep the button down and drag that way, as with RViz's 2D Goal Pose. An arrow shows that way as you drag, and stays at the goal until the robot gets there. **Ctrl+Shift**+click adds more stops. To put the robot somewhere else at once, facing a way you choose, use **Robot → Put it somewhere…**.
- **A route:** the **Route** tab of the **Navigation** window lists stops, in order, and what the robot does at each. Click on the map in the tab to add a spot there, called Spot 1, Spot 2 and so on, with no name to think of: drag from the click to set the way the robot faces there, drag a spot to move it, and right-click it to remove it. **📌 Mark spots**, in the toolbar of the 3D view, does the same with clicks on the floor, until you turn it off or press **Esc**. The scene's places are buttons under **Places**: a click adds one as the next stop, and **+ Mark a place** opens the scene editor to add one with a name. **+ Spot where it stands** adds the spot where the robot is, and **+ Stop without moving** a stop where it only does things. **Keep as a place…** gives a spot a name, as a place of the scene: the route uses it at once, and the scene editor opens to keep it in the scene.

  **+ Do…** on a stop adds what to do there, in order: **Take a pose**, which lists the saved poses of the robot's 3D model and of its arm, and **Make a new pose…**, which opens the **Poses** window; **Sit down** and **Stand up**, only for walking robots whose maker's connection can do them; **Grip** and **Let go**, or another tool; **Take a photo**, with all cameras or those you tick; **Wait** a number of seconds; **Say something**; or **Find a thing**, such as a crate, which turns the robot on the spot until its camera sees one, or fails after a full turn; tick **then go up to it** to have it stop a number of metres in front of it, facing it. Arrows put stops and what is done at them earlier, and **✖** removes them. **Run it** chooses **once**, a number of **rounds**, or **keep going**. **▶ Start** sends the robot round, and a box lists the steps of the round: ✔ done, ▶ now, ✖ failed with the reason, and the rest to come; a step that finds a thing says **Found the printer**, and where, and the 3D view marks it with a ring, an arrow and its name, until the route starts again or changes. The box stays after the route ends, until you change the route or start it again; **⏹ Stop**, **STOP**, **Start again**, a goal of your own or a step that cannot be done ends the route, with the reason, on a real robot too. Photos go into the `captures` folder of `Robo-Sim Data`, in a folder for each run named after when it started, as `round 1 - Spot 2 - front.png`. **Open folder** shows them. The route is saved with the project, each robot's of its own; routes, steps and patrols of older projects open as the first robot's route.

  An arm's route has no spots: each stop is a list of things to do, such as **Move the arm to** a pose, **Grip** and **Take a photo**. **Save this pose…** in **View → Move the arm** keeps the joint angles set now under a name, in the robot's file, for stops to use; **Home** is always there. The robot, simulated or real, and programs that run can use a saved pose at once. A real robot cannot find things by itself: a [program](ai.md) can, with `robot.find("crate", robosim.Yolo())`.
- **By hand:** the **Drive pad** window at the bottom right has arrows: hold one to drive forward or back, turn, step sideways with walking robots and wheels that can, or climb and sink with a drone. The slider sets the speed, and **Stop** stops. It drives a real robot too, within its speed limits. **View → Drive pad** shows or hides it. The arrow keys or **W A S D** do the same, and **Q** and **E** step sideways. A robot with a laser scanner draws a map of the place as it goes, also when driven by hand: open the **Map** tab of the Navigation window to save it or make a scene of it.
- **Arms:** **Ctrl**+click where the tool should go: it goes there at the height set in the panel, and **Ctrl+Shift**+click adds it as the next step. Or set the tool's position in the panel, then choose **Go**. **Then go** adds the position as the next step, and **Then straight** too, but the tool moves along a straight line, as MoveL does in ABB's RAPID: for welding, gluing, or going straight down into a box. An arm with a gripper also has **Close** and **Open**, which take or put down what is at the tool point. Goals added with **Ctrl+Shift** run one after the other, and a route in the **Route** tab repeats moves with poses you saved. In a test suite, a straight move is written `{ line = [x, y, z] }`.
- **An arm by hand:** **View → Move the arm** shows the arm from above and from the side. Drag the tool's tip, the ring, to where it should go, or drag a joint, a dot, to turn it. The arm moves when you let go, around obstacles. Each joint also has a slider, and **Home** brings the arm back. With a real arm, all of this only sets where it should go, shown as a shadow arm, and the arm moves when you choose **Move**; **Home** asks first. The **Tool** row below picks the tool, for an arm with several, and turns it on and off: **Close** and **Open** for a gripper, **Suck** and **Let go** for a suction cup, **Pen down** and **Pen up** for a pen, and so on. It works the same on a real arm, but a real arm changes its tool only if somebody does it by hand: fit the tool first, then choose it, and only when the robot file says `changer = "manual"`.
- **Poses:** **View → Poses…**, or **Make a new pose…** in a route's **Take a pose**, puts the robot in a position of your own, such as a humanoid waving or a robot dog looking up, for any robot whose 3D model has joints. Each joint has a slider; you can also drag the dots on the robot in the 3D view: the dot under the mouse lights up with the joint's name, and dragging round it turns that joint (**Esc** puts it back). An arm's joints have light blue dots: drag one to turn or slide it, and the arm moves when you let go. **Rest** puts every joint back. A robot with an arm has a second group for the arm's joints: the arm moves when you let go, and **Home** brings it back. **Save as…** keeps the pose under a name in the robot's file, for a route's **Take a pose** and for programs, with `robot.body_pose("wave")`; **Show** brings a saved pose back, and **Delete** removes it. A pose of the 3D model moves only the picture of the robot, not its simulated shape, and a real robot's joints are never moved by it. Poses are made on the simulated robot.
- **Where an arm reaches:** **💪 Reach** in the toolbar, **View → Arm reach**, or **Show where the tool can reach** in **Move the arm** shades a see-through layer around the arm's base in the 3D view. Green is where the tool can reach pointing straight down, to pick from above; blue is where it reaches only at a slant. Faint rings show the edge of the reach at several heights. The slider in **Move the arm** sets the height of the layer, from the table or floor the arm stands on, and the view from above shows the same picture under the arm. For an arm on a wheeled or walking robot, the layer moves with the robot. Places where the arm would hit something in the scene, or itself, are left out; for an arm on a robot that drives, only itself. It takes a few seconds to work out, again when the scene's things change, and it is the chosen robot's arm when the scene has several robots.
- **In words, or with a program:** open **Program → Program…**, write the task, such as "find the crate and stop in front of it", and choose **Write the program**: an AI writes a Python program for it, which shows in the window. Read it, change it if you like, and choose **Run**: it drives the robot here, in the view, and what it prints shows below. **Open…**, **Save**, **Save as…**, and the examples are there too, for programs of your own: **Open…** and **Save as…** show a file browser that starts in the `programs` folder, and a `.py` file dropped on the window opens here too. The program shows in colour; **Commands** lists what the robot can do, and a click puts one where the cursor is. When a program stops with an error, the window names its line and marks it, and **Ask the AI to fix it** sends the program and the error to the AI, which writes it again. Programs are kept in the `programs` folder of `Robo-Sim Data`, and the same program runs on the real robot: see [AI](ai.md) and [Python](python.md). This needs [Python](https://www.python.org), and for the AI what the next section says. No Python on this computer? **Program → Python setup…** → **Set up Robo-Sim's Python** gets one for Robo-Sim alone, in its data folder: see [Python](python.md#robo-sims-own-python). **Program → Terminal…** runs commands such as `pip install openai` with the Python that Robo-Sim uses, and shows what they print. Where the app suggests a command, such as in **Check setup**, a small **Run** button runs it there.
- **By showing it:** in the same window, choose **Record** under **Or show it**, then send the robot as usual: clicks, places, the Drive window, the keys, the arm's picture, and the gripper. Each goal becomes a line. When you drive by hand, it keeps where the robot stopped and the way it faced. **Make a program of it** writes `programs/recorded.py`, with the names of places where a goal is at one. The window says which robot and scene the program drives.
- **As a mission:** **Program → AI missions…** takes a task in plain words, such as "find and photograph the red crate". The robot makes a plan, does it step by step with photos, and writes a report. See [AI missions](missions.md).

### Choose the AI

**Program → AI settings…** (also in **Settings**, and the **AI:** button in the Program window) chooses which AI writes and fixes programs, answers about runs and drives. **Service** lists Claude, the default, and other services on the internet, such as OpenAI, Gemini, DeepSeek, Qwen, Kimi, Mistral, Grok, Groq, OpenRouter and Hugging Face, models on this computer with [Ollama](https://ollama.com) or [LM Studio](https://lmstudio.ai), and **custom** for any other service that works like OpenAI's. Claude needs `pip install anthropic` and `ant auth login`; all others need `pip install openai`. The window says whether a key was found. **Get a key** opens the service's page for one; a key entered in **Key** is saved as plain text in `ai-keys.toml` in `Robo-Sim Data`. Leave it empty to use the environment variable that the window names instead. **Model** is empty for the service's own choice; **List models** shows the ones it has. With Ollama, **Download a model** fetches one, such as a coder model for writing programs, also from Hugging Face as `hf.co/USER/REPO`. Local models are free and offline, but need a strong computer.

AI chats in Cursor, VS Code or Windsurf can see and drive the robot too. Turn on **Let AI chats use Robo-Sim** under **Chat apps** in AI settings, and click your chat app's name to copy what goes in its settings. A chat then has full control, like a Python program: turn the switch off when you are done. See [chat apps](chat-apps.md).

### Ask the AI about a run

**Robot → Graphs…** has **Ask the AI about this run…**. Ask a question, such as "why does it stop before the crate?", or none, and choose **Ask**: the AI reads what the graphs measured, the program and what it printed, and the robot and scene files, and says what happened and what to change. What it read and its answer stay in `programs/analysis` in `Robo-Sim Data`.

### Compare runs

**Robot → Runs and ghost…** keeps what the robot does, to play it back and to compare tries. **⏺ Record this run** records ten times a second until **⏹ Stop**, for up to half an hour; starting the simulation again ends the recording too. Tick **Record every run**, and recording starts by itself when the robot is sent somewhere or a program starts, and ends a few seconds after the robot rests. Each run is saved in the `runs` folder of `Robo-Sim Data`, named after the scene and the time. The window lists the saved runs: click one to open it, or **Rename** or **Delete** it.

The open run plays on a timeline: **▶ Play**, **⏮ From the start**, a speed from 0.5× to 5×, and a bar to click or drag to any moment. Orange marks on the bar show where the goal changed, and red ones where a step failed; **Goals and failed steps** lists them, and a click goes there. Below, the window shows where the robot was at that moment, its goal, its joints, and the values that **Graphs** shows. **Show as a ghost** draws the robot as it was then, pale and see-through, in the 3D view, with the way it went as a faint line, and its goal. **Keep in step with the live robot** keeps the ghost as many seconds into its run as the robot is into its run now: run the same route or program again, and the two race side by side. It records the chosen robot, and choosing another one ends the recording. The ghost is drawn for the robot that the run was recorded with. A run of another robot, or of one that is not in the scene, shows its ghost as small boxes. It works with a real robot too.

A run also keeps what the robot was told: its steps, goals sent by a route, a program, the AI or a chat app, to a real robot too, the speeds it was driven at, by hand with the drive pad or the arrow keys or by a program, the AI or a chat app, and stops. Runs saved before this was kept still play, but cannot be tried again. Below the timeline, three more things can be done with the open run:

- **Try it in the simulation**, for a run of a real robot. The simulated robot is put where the real one started, in the scene that is open, and is told the same as the real one was, at the same times. The real run is its ghost, so you see at once where the two go apart, and the try is saved as a run of its own. To try it in another scene, open that scene first. A try only ever drives the simulation: it cannot start while a real robot is connected, and it ends when one is connected, when the simulation starts again, or when the robot is told anything else, such as **STOP**. **What it was told** lists it all.
- **Why did it fail?**, for a run in which a step failed or that ended short of its goal (for other runs it is called **Look for trouble**). **🔎 Look through the run** lists what the recording shows, in plain words, each with a time to click to go there: no progress for a while on the way to a goal, no safe way found and why, driven by hand but the wheels measured much less, wheels that turned while the robot hardly moved (only in the simulation, which knows where the robot really was), touching something, being unsure where it stood, a lost connection, or no fresh sensor data. When nothing in the recording explains it, it says so instead of guessing.
- **Match the simulation to this robot**, for any robot that drives: on wheels, on legs or flying. Record a run of the real robot while you drive it from standing, a few seconds at a time, ahead and turning, or sideways or up if it can. Driving by hand and by a program both count: the drive pad, the arrow keys, a button, a Python program, the AI or a chat app. Goals and routes are not measured. **📏 Measure how it answers** shows how long it took to answer, how quickly it sped up, and how far it went and turned for what it was told, each with how sure that is. **Use these in the simulation** writes them into the chosen robot's file, under `[motors]`. In the simulation, it starts again at once, and every robot made from that file answers the same. While a real robot is connected, it goes on as it is, and the simulated robot answers as measured when you switch back to the simulation.

### Let the AI drive

**Let the AI drive**, beside **Write the program**, has the AI drive the robot itself, live, for the task: it looks at what the robot senses and sends it commands until the task is done. It runs in the simulation like a program, and **Stop** ends it at once. It asks the AI many times, so it costs more than writing a program once. With real robots connected, it drives the first of them once you tick **Let the AI drive the real robot** in the Program window, and only if you chose **Let it drive** for that robot: see [the AI pilot](ai.md#the-ai-pilot).

A robot with a laser scanner draws a map while it drives. **Save map**, in the **Map** tab of the Navigation window, keeps it in the `maps` folder of `Robo-Sim Data`, in the format of ROS. The real robot can start from it, and even find where it stands on it. The window also shows the map from above, with the robot, the way it plans to go and the places. **Clear the map** forgets the walls drawn so far, while the robot stays where it is; what its laser sees then is drawn again at once. **Start again** starts the whole simulation anew, with an empty map, which the laser at once fills with what it sees from the start.

The **Settings** tab of the Navigation window chooses how the robot does each part: how it gets its map (draws it, starts from a saved one, or is given the true one), how it finds where it stands (laying scans over the map, odometry alone, a particle filter, or the true place), how it plans (A\*, Dijkstra, Theta\* or RRT\*), and how it drives along the plan (follows it, or DWA, which tries many speeds and picks the safest). An arm chooses how it plans its moves. Hover a choice for what it does. A change is saved in the robot's file, under `[navigation]`, and the simulation starts again. **Show how it works** draws on the map what the methods try: the particle filter's guesses, the cells a search looked at, the RRT\* tree and the ways DWA imagined. The true map and the true place are for comparing in the simulation only; a real robot refuses them. See [the brain](brain.md) for more, and [test suites](test-suites.md) to compare methods over many runs.

Open **Robot → Faults** and make the robot as imperfect as real ones, to see whether it still manages: noisy and lost sensor data, motors that react late, do not manage very slow speeds, or slip on a smooth floor, and a connection that breaks now and then. **Robot → Put it somewhere…** lets you click where the robot is to stand, and drag the way it is to face. It then knows where it was put. Hold Shift as you let go to keep that from it, as when somebody carries a real robot away: its wheels do not notice. When what its laser sees no longer fits its map, it stops, finds where it stands, and goes on. **Robot → Graphs…** shows its speed, its distance from obstacles, and what its IMU measures, and what a running program draws with `robot.plot` ([Python](python.md#graphs-and-events)). Laser scanners turn, as real ones do: each ray is measured a little later than the one before, so a scan taken while the robot moves or turns is slightly bent. The robot corrects this with the time of each ray, as it does on the real robot. For a scanner that measures all rays at once, write `spinning = false` in the `lidar` of the robot's file. A robot with an IMU in its file (see [Add a robot](add-a-robot.md)) takes its heading from the gyro, as most real robots do: wheels that slip then no longer turn its idea of where it faces, but the gyro drifts slowly with time.

**Robot → Sensors…** shows what the robot's sensors measure, in up to four views side by side. Each view has a list above it to choose what it shows: what a camera sees, how far away everything is, as a depth or stereo camera measures it, what a thermal camera feels (people are warm), what a laser scanner sees, from above, or the points of a 3D lidar. Each view fills its share of the window and grows with it. The mouse wheel zooms toward the pointer, a drag moves a picture or the laser's view, and a double-click, or **Fit**, shows all of it again. Drag the points to turn them, and **Shift**+drag to move them. **+ Add a view**, at the top, adds another view, and **×** takes one away. A robot with several sensors of a kind, such as a front and a rear camera, lists each by its name. The points are also drawn in the 3D view, blue low down and red high up, while the Sensors window is in sight, such as beside the 3D view. Point at a camera's picture to see how far away that is, and click two points to measure between them. A robot whose file has no camera or 3D lidar gets one to try out. **Connected** at the top ticks the robot's sensors: untick one, and the simulation starts again without it, as if its cable were out. The robot's file stays as it is; `connected = false` in the sensor's table keeps it so. **Move it…** opens **Robot properties**, which moves the sensors. The window measures only while it is in sight, so it costs nothing when it is closed or behind another.

In the simulation, a camera's view draws a green box around each thing that programs recognize with `robot.see()` and `robot.find()`, with its name, and how far away it is when the camera measures depth. **Show what it sees**, above the view, turns the boxes off. **📷 Save** keeps what a view shows in the `captures` folder of Robo-Sim Data: a picture as PNG, a depth picture coloured from red near to blue far, a laser scan as a CSV table, and 3D points as a PLY file, which MeshLab and CloudCompare open. **⏺ Record** keeps up to 10 of them a second, as numbered files in a folder of their own, until **⏹ Stop**. A recording of pictures becomes a video with **🎞 Make a video**, which needs OpenCV in [Robo-Sim's Python](python.md#robo-sims-own-python); the button installs it when it is missing.

**Sensor coverage**, in the toolbar or the **View** menu, draws what each sensor sees around the robot in the 3D view, each in its colour and with its name: a camera's view as a pyramid, a laser scanner as a ring or a fan, a 3D lidar as two cones, and a range sensor as a narrow cone. It shows by itself while **Choose sensors** or **Robot properties** is open. With **Choose sensors** open, each sensor also has a round handle in the 3D view: drag it to move the sensor over the robot, to the centimetre, **Shift**+drag to move it up or down, and **Alt**+drag or a right drag to turn a camera or a range sensor. Letting go writes the robot's file and starts the robot again, and **Undo** in **Choose sensors** takes it back; **Esc** while dragging leaves it where it was. The sensor whose row you point at, or have open, is drawn brighter.

### Real sensors on the simulated robot

A camera, a laser scanner or an IMU of the simulated robot can show what a real one measures, while the robot drives in the scene. In **Robot → Choose sensors…**, open the sensor's row and choose its **Source**:

| Source | What it is |
| --- | --- |
| **Simulated** | The scene, as before. |
| **This computer's camera** | A webcam, by its number. **Look for cameras** lists them. |
| **A phone or network camera** | The address of an MJPEG stream or a picture, such as `http://PHONE:8080/video` from the IP Webcam app on Android, or `http://PHONE:4747/video` from DroidCam. |
| **A ROS 2 topic** | A camera's `Image` or `CompressedImage`, a `LaserScan`, or an `Imu`, from a real robot or any ROS 2 program. **Find topics** lists them. |

The sensor's row then says, for example, **Live: webcam 0**, and how many pictures a second come. The real picture is what the Sensors window, programs, the AI and **Find** get. A depth camera keeps the simulated depth, with the real colours; the scene's named things are not found in a real picture. A real laser scan also goes to the robot's brain, so it maps and avoids what the real scanner sees, not the scene. When nothing comes for a second, the simulated sensor takes over again. Webcams and phones need OpenCV in [Robo-Sim's Python](python.md#robo-sims-own-python); the row offers to install it. The choice is kept in the app's settings, not in the robot's file, for each robot of a scene, even robots that share a file. It stays with its robot when the scene is saved under another name, and with its sensor when the sensor is renamed; a robot taken out of the scene loses its choices. Every robot's sensors can have a source: one robot can see with this computer's camera while another one hears a ROS 2 topic. A webcam on a cable is on one robot, so it feeds one sensor: the first robot's, if several choose it, and the others' rows say which sensor has it. A phone or network camera can feed several sensors, of one robot or of several: it is opened once, all of them show the same pictures, and the row says which others get them.

**View → Displays…** lists what the 3D view shows, as RViz's Displays panel does: the floor grid, the laser scan, the map, the path, the frames, and the costmaps, each to switch on and off. It also shows point clouds in the 3D view, live: the 3D lidar's points, and the depth camera's, in the colours the camera sees or by height or distance. **Point size** sets how large the points are drawn, and **keep for** how long they stay, as RViz's decay time: with a few seconds, the view fills up with what the robot has seen as it moves. On a real robot, the points come from the topics chosen on the Check page.

**Robot → Choose sensors…** mounts sensors on the robot, as many as you like: cameras, thermal cameras, laser scanners, 3D lidars, infrared, ultrasonic and time-of-flight range sensors, an IMU and a bumper. **Add a sensor**, at the top, picks the kind and the model, such as a generic camera, an Intel RealSense, an Orbbec Gemini, a ZED or an OAK-D, an RPLIDAR, Hokuyo or SICK scanner, a Velodyne, Ouster, Hesai or Livox 3D lidar, or a FLIR or InfiRay thermal camera, and **Add** mounts it, measuring as that model does, from its data sheet. Each mounted sensor is a row in the list below: click its name to rename it, as programs then call it, such as `robot.camera("gemini")`. Open a row to see its ROS 2 topics, change its model with **Like**, put it at an edge of the robot or at exact **At** coordinates, turn a camera, untick **Connected**, make it the first of its kind, the one programs get without a name, or **Remove** it. A depth camera that looks ahead, or a 3D lidar, can serve as the robot's laser scanner, to map, when the robot has none. Removed sensors wait under **Taken off** to be put back, and **Undo** takes back the last change. The window writes the robot's file and loads the robot again. Each sensor's **At** row also says what it sits **on**: the robot, the tool, or any link of the robot's arm. On a link, the sensor moves with the arm, and its numbers are measured from that link; on the tool, a camera looks along it, as a camera in the hand does.

**An arm on a robot.** A wheeled or walking robot can carry an arm, such as a Unitree Go2 with a D1. In **Robot → Robot properties…**, **Add an arm…** picks one of the arm robots in your library and puts it on top of the robot, at the front; **Mount** and **Mount turned** move it, and **Save** keeps it. The robot then has both the Drive pad and **Move the arm** (✋ in the toolbar). The robot stands still while its arm moves. In the arm window, hold **Shift** as you let go of the tip to add the move as the next step. **Remove the arm** takes it off again, once no sensor sits on it.

**Robot → Robot properties…** changes the robot's size, mass, wheels, top speeds, and where its sensors sit and how far they see, without opening its file. Point at a name to see what it means and its unit. A value the robot cannot have turns red and says why, and **Save** waits until it is fixed. **Save** writes the changes into the robot's file, keeps the notes in it, and starts the robot again. **Undo changes** puts back what the file has.

## 5. Move to the real robot

![The window with its four steps](screenshots/real.png)

Choose **Run on the real robot** in the panel, or in the **Robot** menu. A window leads through four pages. **Next** goes on, and the names at the top go to any page. Each gets a green tick when it is done.

To only see what a robot senses, choose **Robot → Connect to a real robot…** instead. Its pages are: choose the robot, connect, check what it sends, and see what it senses: where it is and how fast it goes, the laser from above, its joint angles, its camera, and how often each arrives. **Give it a mission…** then leads to the pages below.

**No robot yet?** Choose **Practise with a virtual robot** on page 2. The app then behaves as if a robot were connected, and the rest of the steps are the same.

### Page 1: test the mission

**Test it 20 times** repeats your mission with other starts and with sensors as bad as real ones. Two choices make it harder: **Move loose things a little**, those with a mass, in every run, and **Carry the robot elsewhere once**, early in every run. If a run fails, choose **Watch** beside it to see why. The test also checks that the robot never enters a zone to keep out of. Usually a gap is too narrow or a goal is too close to a wall. Change the mission or the scene, and test again.

### Page 2: connect

The window says what to start on your robot, and shows the command to copy. Enter the robot's address, then choose **Connect**. The app only listens now: nothing moves.

| Robot | How |
| --- | --- |
| With ROS 2, and Unitree | A [bridge program](real-robots.md#ros-2-robots) on the robot or in its network |
| Universal Robots | Directly |
| PX4 drones | Directly |
| Roomba, Create 2 | [On a USB cable](real-robots.md#roomba-and-create-2) |
| Arduino | [With a ready-made sketch](real-robots.md#your-own-robot-with-an-arduino) |
| Everything else | [With a small program](real-robots.md#any-other-robot) |

### Page 3: check what the robot sends

The app shows how often each measurement arrives. With ROS 2, it also looks for the right names: if your robot calls its laser `scan_front`, choose **Use it** beside that name, and the robot's file is changed. If the robot's own navigation already knows where it is on a map, such as with `amcl_pose`, the app offers to use that too. After that, it also offers the robot's own map, such as `map` from slam_toolbox or Nav2. Under **Topics**, you can choose every topic yourself, from the robot's topics of the right kind: its position, laser scanner, commands, goals, place and map, or an arm's joint angles and commands, and its camera. Thermal cameras and range sensors are chosen there too. It also offers the robot's cameras, depth cameras, thermal cameras, and 3D points with **Use it**, and Nav2's costmaps and planned path, which **View → Costmaps and plan** shows. **View → Frames (tf)** shows where the robot's parts are, from its tf. If the robot's own navigation, such as AMCL, has lost it, choose **Tell it where it stands…** in the panel, then click where the robot stands and drag the way it faces. **Robot → Sensors…** then shows them while you check and drive the robot, and the points in the 3D view, where the robot is. JPEG pictures, on topics that end in `compressed`, need far less of the network than raw ones.

Then compare the picture with reality. The red laser points must match the walls around the robot, and an arm on the screen must stand exactly like the real one.

**Microphone and speaker.** A ROS 2 robot can also hear and speak, for programs that talk to it. This is optional. Plug a microphone and a speaker into the robot, install `ros-$ROS_DISTRO-audio-common` and `festival` there, and start `ros2 run audio_capture audio_capture_node --ros-args -p format:=wave -p sample_rate:=16000 -p channels:=1` for the microphone and `ros2 run sound_play soundplay_node.py` for the speaker. **Topics → Microphone and speaker** shows these commands to copy. Then choose `audio` as the **Microphone** and `robotsound` as the **Speaker** under **Topics**, or write them under `[topics]` in the robot file as `audio = "audio"` and `speech = "robotsound"`. Left empty, the robot has neither. A simulated robot does not speak or hear.

### Page 4: let it drive

1. Make room, and take the emergency stop in your hand. For the first try, lift the wheels off the floor, or take a drone's propellers off.
2. If the robot stands at the start of your scene, and faces the same way, tick that box. The goals then lead to the same places as in the simulation. If you saved a map of the scene, choose it as the **Map** below: the robot knows the walls at once. With **Let it find where it stands**, it may stand anywhere on that map. Turn it a little if it cannot tell.
3. Under **Who does what**, choose who drives, who finds where the robot is, and who draws the map: this app, or the robot's own software, such as Nav2, AMCL and slam_toolbox. With the robot's own map, also choose its SLAM package: the page explains what that package needs, and offers buttons to save the map on the robot, and more. For an arm, choose who plans its motion: this app, or MoveIt. See [Who does what](real-robots.md#who-does-what).
4. Leave the speed low, and choose **Let it drive**.
5. Hold **Forward**, **Back**, **Turn left**, and **Turn right**, one after the other. The app says how far the robot believes it went. If the direction is wrong, stop here and fix that on the robot.
6. Choose **Run the mission**. It waits until the mission's test on page 1 has passed; **Run anyway…** asks first.

The red **STOP** at the top of the window, the one in the panel, and the **Space** key stop the robot; with several real robots connected, they are **STOP ALL** and stop every one. They go over the network, so they do not replace the emergency stop.

To connect more than one real robot, see [several robots at once](real-robots.md#several-robots-at-once).

Raise the speed in small steps. Read [Run on a real robot](real-robots.md) for the details of your kind of robot.

## If something does not work

When the robot stops, or does not start, the panel shows why under its state, and **What to try**: for the app's own planning, the connection, Nav2, MoveIt, and the robot's SLAM. On a real robot, **Topics**, on the page where you see what it senses, lists every topic that the app listens to: how often it arrives, when the last one came, and, if none did, whether the robot sends it at all.

| What you see | What to do |
| --- | --- |
| The app does not start | Update the graphics driver. On Linux, it must support Vulkan. |
| "Cannot write to ..." | Move the app to a folder you may write to, such as one in your home folder. |
| "No way to the goal" | The goal is inside or beside an obstacle, or a gap is narrower than the robot. The robot needs its own width plus some room. |
| The robot never moves, though the goal is free | Its laser may be seeing the robot itself. Raise `min_range` in its file, or correct the laser's position. |
| An arm says it cannot reach the goal | Try a place closer to the arm and above the table. The tool points straight down. |
| "No sensor data" on a real robot | Check the address. Is the bridge or the adapter program running? Does a firewall block the port? |
| A measurement never arrives | Look at **Topics**: "never" beside a topic that the robot does not send means a wrong name. Look for **Use it** on page 3, **Check**. If nothing is offered, the robot's driver is not running, or the namespace is wrong. |
| The laser points are turned or mirrored | The laser is mounted in another direction than the robot's driver says. Correct it there. |
| The robot drives, but ends beside the goal | It did not stand exactly at the scene's start. A few centimetres are normal. |
| "Nothing heard for ..." | The network was interrupted, and the robot has stopped. After two seconds its mission ends, so it does not move by itself when the network is back. |

Something else? [Open an issue](https://github.com/jmazyar/Robo-Sim/issues), and add the robot's file and the text from the app.
