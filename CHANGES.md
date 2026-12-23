# What's new

Written by hand for each release. The release page shows the section of its
version, or **Unreleased** for the next release; rename that section to the
version once it is published.

## Unreleased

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
