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
import copy 
import os 
import tempfile

import irsim
import numpy as np
import yaml
import matplotlib.pyplot as plt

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
parser.add_argument("--irsim", choices=["matched, default"], default="matched")
args = parser.parse_args()

# ----------------------------------------------------------------  Build the two half worlds to show orca + our ver. side by side
GAP = 2.0
data = yaml.safe_load(open(f"worlds/collision_avoidance/{args.world}.yaml"))
width, height = data["world"]["width"], data["world"]["height"]
data["world"]["width"] = 2 * width + GAP
shift = width + GAP

if args.irsim == "matched":
    orca = {"name": "orca", "timeHorizon": args.tau, "maxSpeed": args.max_speed,
            "safe_radius": 0.0, "neighborDist": 50.0, "maxNeighbors": 50}
else:
    orca = {"name": "orca"}

ours = data["robot"]
theirs = []
for r in ours:
    twin = copy.deepcopy(r)
    twin["state"][0] += shift
    twin["goal"][0] += shift
    twin["group"] = 999                      # all right-half robots share one group
    twin["group_behavior"] = dict(orca)      # ...which IR-SIM drives with ORCA
    theirs.append(twin)
data["robot"] = ours + theirs

fd, world_path = tempfile.mkstemp(suffix=".yaml", prefix=f"{args.world}_side_by_side_")
with os.fdopen(fd, "w") as f:
    yaml.safe_dump(data, f)

# ------------------------------------------------------------------ run 
env = irsim.make(world_path)
os.remove(world_path)
n = len(ours)
left = env.robot_list[:n]
right = env.robot_list[n:]
dt = env.step_time
print(f"{len(left)} robots, tau={args.tau}, max speed={args.max_speed}")

ax = plt.gca()
ax.axvline(width + GAP / 2, color="0.6", ls="--", lw=1)
irsim_name = f"IR-SIM ORCA ({args.irsim}"
ax.text(width / 2, height - 0.4, f"our ORCA (tau {args.tau:g})", ha="center", va="top", fontsize=11,
        bbox=dict(boxstyle="round", fc="white", ec="0.6"))
ax.text(shift + width / 2, height - 0.4, irsim_name, ha="center", va="top", fontsize=11,
        bbox=dict(boxstyle="round", fc="white", ec="0.6"))
print(f"{args.world}: {n} robots per side, tau={args.tau}, max speed={args.max_speed}")

done = {"ours": None, "irsim": None}
reported = set()

for step in range(args.max_steps):
    # our ORCA picks velocities for the left robots; the right robots get None,
    # so IR-SIM fills them in with the group's ORCA behavior
    actions = []
    for i, robot in enumerate(left):
        if robot.arrive:
            actions.append(np.zeros((2, 1)))        # finished robots stay put
            continue

        others = [r for j, r in enumerate(left) if j != i]
        goal_xy = (robot.goal[0, 0], robot.goal[1, 0])

        vx, vy = choose_velocity(robot, others, goal_xy, args.max_speed, args.tau, dt)
        actions.append(np.array([[vx], [vy]]))

    #  Apply all actions at once: action_id=0 means "robot 0 and the ones after it"
    env.step(actions, action_id=0)
    env.render(0.02)

    # Report collisions and stop when everyone has arrived
    for side, robots in (("ours", left), ("irsim", right)):
        for i, r in enumerate(robots):
            if r.collision and (side, i) not in reported:
                reported.add((side, i))
                print(f"step {step}: {side} robot {i} COLLIDED")
        if done[side] is None and all(r.arrive for r in robots):
            done[side] = (step + 1) * dt
            print(f"{side}: ALL ARRIVED after {done[side]:.1f} s")
    if all(t is not None for t in done.values()):
        break

for side, robots in (("ours", left), ("irsim", right)):
    if done[side] is None:
        print(f"{side}: {sum(r.arrive for r in robots)}/{n} arrived within {args.max_steps * dt:.0f} s")

env.end(3)