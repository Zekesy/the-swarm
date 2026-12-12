"""
Several omni robots drive to their goals, each choosing its velocity
every step with velocity obstacles (VO). No static obstacles yet.

Example:
    python run_collision_avoidance.py --world head_on_swap --tau 3
    python run_collision_avoidance.py --world circle_swap --tau 3
    python run_collision_avoidance.py --world circle_12 --tau 3
    python run_collision_avoidance.py --world crossing_traffic --tau 3
    python run_collision_avoidance.py --world overtaking --tau 3
    python run_collision_avoidance.py --world parked_robot --tau 3
    python run_collision_avoidance.py --world two_groups_swap --tau 3

    tau 3 works in every world above. Failures worth comparing:
    python run_collision_avoidance.py --world circle_swap --tau 7    # FAILS: robots deadlock, none arrive
    python run_collision_avoidance.py --world overtaking --tau 1     # FAILS: one robot gets stuck, sometimes collides
"""
import argparse

import irsim
import numpy as np

from collision_avoidance.orca import choose_velocity


# ---------------------------------------------------------------- arguments
parser = argparse.ArgumentParser(description="Multi-robot collision avoidance in IR-SIM")
parser.add_argument("--world", default="head_on_swap",
                    help="world file name in worlds/collision_avoidance/ (no .yaml)")
parser.add_argument("--tau", type=float, default=3.0,
                    help="velocity obstacle time horizon (s)")
parser.add_argument("--max-speed", type=float, default=1.0,
                    help="max robot speed (m/s)")
parser.add_argument("--max-steps", type=int, default=600)
args = parser.parse_args()

env = irsim.make(f"worlds/collision_avoidance/{args.world}.yaml")
robots = env.robot_list
dt = env.step_time
print(f"{len(robots)} robots, tau={args.tau}, max speed={args.max_speed}")


# ---------------------------------------------------------------- run
for step in range(args.max_steps):
    # 1. Every robot decides using the SAME snapshot of the world,
    #    so robot 0's choice doesn't leak into robot 1's decision this step.
    actions = []
    for i, robot in enumerate(robots):
        if robot.arrive:
            actions.append(np.zeros((2, 1)))        # finished robots stay put
            continue

        others = [r for j, r in enumerate(robots) if j != i]
        goal_xy = (robot.goal[0, 0], robot.goal[1, 0])

        vx, vy = choose_velocity(robot, others, goal_xy, args.max_speed, args.tau, dt)
        actions.append(np.array([[vx], [vy]]))

    # 2. Apply all actions at once: action_id=0 means "robot 0 and the ones after it"
    env.step(actions, action_id=0)
    env.render(0.02)

    # 3. Report collisions and stop when everyone has arrived
    for i, robot in enumerate(robots):
        if robot.collision:
            print(f"step {step}: robot {i} COLLIDED")
    if all(r.arrive for r in robots):
        print(f"ALL ARRIVED after {step} steps ({step * dt:.1f} s)")
        break
else:
    print(f"Not all robots arrived within {args.max_steps} steps")

env.end(3)