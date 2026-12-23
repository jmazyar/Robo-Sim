# Development

## Checks

The checks run on GitHub's computers. Under **Actions**, choose **Check**, then **Run workflow**, and pick what to run, one or several at once: formatting and Clippy (with a quick test of the workflow's own scripts), the tests on Linux, the tests on Windows, the test suites, robots of the library (`all`, or names such as `therobotstudio_so101 unitree_go2`), the connection tests (all, or one of them), and the screenshots, which the run saves in `docs/screenshots/` as a commit of their own ([check.yml](../.github/workflows/check.yml)). When something fails, the run's summary page shows what: build errors, the failed tests with their messages, or the last lines of a connection test.

The connection tests and screenshots run in the Docker image of this folder ([Dockerfile](Dockerfile), [compose.yaml](compose.yaml)). Each connection test has the other side in Docker:

| Test | What it connects to |
| --- | --- |
| [ros2](tests/ros2/run.sh) | Plain ROS 2 robots, through the Zenoh bridge |
| [px4](tests/px4/run.sh) | PX4's simulator |
| [ur](tests/ur/run.sh) | Universal Robots' simulator |
| [unitree](tests/unitree/run.sh) | Unitree's messages |
| [json](tests/json/run.sh) | The example adapter |
| [serial](tests/serial/run.sh) | The adapter for Roomba and Arduino |
| [python](tests/python/run.sh) | Python |
| [simulators](tests/simulators/run.sh) | Exports in Gazebo and MuJoCo |

## Project layout

| Folder | Contents |
| --- | --- |
| [crates/robo-msgs](../crates/robo-msgs/) | Messages in the ROS 2 format, and the robot file |
| [crates/robo-brain](../crates/robo-brain/) | Mapping, planning, driving, and arm kinematics. Does not know the simulator. |
| [crates/robo-sim](../crates/robo-sim/) | Physics, sensors, scenes, and test suites, without a window. Includes `robo-run` and `robo-test`. |
| [crates/robo-models](../crates/robo-models/) | Import and export, the robot library, `robo-check`, and `robo-serve` for Python |
| [crates/robo-link](../crates/robo-link/) | The connections to robots, `robo-brain-node`, and `robo-sim-node` |
| [crates/robo-app](../crates/robo-app/) | The desktop app |
| [catalog](../catalog/) | The robots of the library |
| [examples](../examples/) | Adapters for robots without ROS, an Arduino sketch, and Python programs |
| [dev](./) | This folder: the Docker image of the checks, tests of every connection, the [design](design.md) of the code, and [releasing](releases.md) |
| [suites](../suites/) | Test suites |
| [python](../python/) | The Python modules: robosim, robosim_ai, robosim_voice, and robosim_mcp for chat apps |
| [docs](../docs/) | [User guide](../docs/guide.md), [the simulation](../docs/simulation.md), [the brain](../docs/brain.md), [test suites](../docs/test-suites.md), [AI](../docs/ai.md), [chat apps](../docs/chat-apps.md), [other simulators](../docs/other-simulators.md), [Python](../docs/python.md), [adding robots](../docs/add-a-robot.md), and [real robots](../docs/real-robots.md) |
