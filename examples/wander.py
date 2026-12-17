"""A robot with a brain of its own: it drives, and turns away from obstacles.

    PYTHONPATH=python python3 examples/wander.py
"""

import robosim

with robosim.Simulation("amr", "warehouse", time_limit=60) as sim:
    robot = sim.robot
    turn = 1.0
    while sim.step(0.1):
        scan = robot.lidar()
        if scan.nearest(0, 1.2) < 1.0:
            robot.drive(turn=turn)
        else:
            robot.drive(forward=0.6)
            turn = 1.0 if scan.nearest(0.8, 1.0) > scan.nearest(-0.8, 1.0) else -1.0
        if robot.touching:
            print("Ouch!")
            break
        if round(sim.time * 10) % 50 == 0:
            x, y, _ = robot.position
            print(f"{sim.time:5.1f} s  x {x:6.2f}  y {y:6.2f}")
