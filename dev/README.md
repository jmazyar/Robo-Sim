# Development

## On GitHub

Everything below can also run on GitHub's computers instead of your own. Under **Actions**, choose **Check**, then **Run workflow**, and pick what to run, one or several at once: formatting and Clippy, the tests on Linux, the tests on Windows, the test suites, robots of the library (`all`, or names such as `therobotstudio_so101 unitree_go2`), the connection tests (all, or one of them), and the screenshots, which the run saves in `docs/screenshots/` as a commit of their own ([ci.yml](../.github/workflows/ci.yml)). When something fails, the run's summary page shows what: the failed tests with their messages, or the last lines of a connection test.

## Build and test locally

Builds run in Docker, so nothing else needs to be installed. From the project folder:

```sh
docker compose -f dev/compose.yaml run --rm check        # formatting, Clippy, Windows check, and tests
docker compose -f dev/compose.yaml run --rm build        # optimized Linux programs in target/release/
docker compose -f dev/compose.yaml run --rm windows      # optimized Windows programs
docker compose -f dev/compose.yaml run --rm screenshots  # regenerate the images in docs/screenshots/
docker compose -f dev/compose.yaml run --rm shell        # a shell with the Rust toolchain
```

After a build, these test the connections, each with the other side in Docker:

```sh
dev/tests/ros2/run.sh         # plain ROS 2 robots, through the Zenoh bridge
dev/tests/px4/run.sh          # PX4's simulator
dev/tests/ur/run.sh           # Universal Robots' simulator
dev/tests/unitree/run.sh      # Unitree's messages
dev/tests/json/run.sh         # the example adapter
dev/tests/serial/run.sh       # the adapter for Roomba and Arduino
dev/tests/python/run.sh       # Python
dev/tests/simulators/run.sh   # exports in Gazebo and MuJoCo
```

Builds use at most 4 processor cores and 8 GB of memory, to leave room for other programs. To give them more: `CPUS=8 MEMORY=12g docker compose -f dev/compose.yaml run --rm build`.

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
| [dev](./) | This folder: the Docker setup, tests of every connection, the [design](design.md) of the code, and [releasing](releases.md) |
| [suites](../suites/) | Test suites |
| [python](../python/) | The Python module |
| [docs](../docs/) | [User guide](../docs/guide.md), [the simulation](../docs/simulation.md), [the brain](../docs/brain.md), [test suites](../docs/test-suites.md), [AI](../docs/ai.md), [other simulators](../docs/other-simulators.md), [Python](../docs/python.md), [adding robots](../docs/add-a-robot.md), and [real robots](../docs/real-robots.md) |
