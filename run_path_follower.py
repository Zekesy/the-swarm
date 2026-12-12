"""
Plan a path with A* (or Dijkstra), then drive a differential-drive robot
along it with pure pursuit.

Example:
    python run_path_follower.py --world three_doors_diff --lookahead 1.5 --speed 1.0
    python run_path_follower.py --world maze_diff                    # lookahead 1.5 (default)
    python run_path_follower.py --world rooms_diff
    python run_path_follower.py --world maze_diff --lookahead 0.75   # hugs the path tightly
    python run_path_follower.py --world rooms_diff --show-search     # animate A* first
    python run_path_follower.py --world three_doors_diff --lookahead 3.0   # FAILS: cuts the corner into the wall
"""
import argparse
import math

import irsim
import numpy as np

from path_finding.a_star import a_star, HEURISTICS
from path_finding.dijkstra import dijkstra
from path_finding.grid import world_to_cell, cell_to_world, inflate
from path_following.pure_pursuit import PurePursuit
from path_following.pure_pursuit import find_goal_point
import matplotlib.pyplot as plt

parser = argparse.ArgumentParser(description="Plan a path, then follow it with pure pursuit in IR-SIM")
parser.add_argument("--world", default="three_doors_diff",
                    help="world file name in worlds/path_following/ (no .yaml)")
parser.add_argument("--algo", choices=["a_star", "dijkstra"], default="a_star")
parser.add_argument("--heuristic", choices=list(HEURISTICS), default="octile",
                    help="only used by a_star")
parser.add_argument("--lookahead", type=float, default=1.5,
                    help="pure pursuit lookahead distance (m)")
parser.add_argument("--speed", type=float, default=1.0,
                    help="forward speed (m/s)")
parser.add_argument("--max-steps", type=int, default=2000,
                    help="give up after this many simulation steps")
parser.add_argument("--show-search", action=argparse.BooleanOptionalAction, default=False,
                    help="animate the planner's explored cells before driving")
args = parser.parse_args()

env = irsim.make(f"worlds/path_following/{args.world}.yaml")


env_map = env.get_map(resolution=0.5)
grid = env_map.grid
res_x, res_y = env_map.grid_resolution

margin = 0.5
radius_cells = math.ceil((env.robot.radius + margin) / res_x)
inflated_grid = inflate(grid, radius_cells)

state = env.get_robot_state()
goal_state = env.get_robot_info().goal
start = world_to_cell(res_x, res_y, (state[0, 0], state[1, 0]))
goal = world_to_cell(res_x, res_y, (goal_state[0, 0], goal_state[1, 0]))

for name, cell in [("start", start), ("goal", goal)]:
    status = "free" if inflated_grid[cell] < 50 else "BLOCKED"
    print(f"{name} {cell}: {status}")


if args.algo == "a_star":
    path_cells, explored_history = a_star(inflated_grid, args.heuristic, start, goal)
    print(f"PATH PLANNER: A_STAR ({args.heuristic})")
else:
    path_cells, explored_history = dijkstra(inflated_grid, start, goal)
    print("PATH PLANNER: DIJKSTRA")
print(f"CELLS EXPLORED: {len(explored_history)}")


def to_column(cell):
    """Cell -> (2, 1) numpy array in metres, the shape IR-SIM's draw functions expect."""
    return np.array(cell_to_world(res_x, res_y, cell)).reshape(2, 1)


def arc_points(x, y, heading, goal_x, goal_y):
    # the circular arc pure pursuit steers along, from the robot to the lookahead point
    dx = goal_x - x
    dy = goal_y - y
    lateral = -dx * math.sin(heading) + dy * math.cos(heading)
    l = math.sqrt(dx**2 + dy**2)
    curvature = 2 * lateral / max(l**2, 1e-9)
    if abs(curvature) < 1e-6:
        return [x, goal_x], [y, goal_y]   # straight ahead

    # arc length along the circle up to the lookahead point
    arc_length = 2 / abs(curvature) * math.asin(min(1.0, l * abs(curvature) / 2))
    s = np.linspace(0, arc_length, 30)
    arc_x = x + (np.sin(heading + curvature * s) - math.sin(heading)) / curvature
    arc_y = y - (np.cos(heading + curvature * s) - math.cos(heading)) / curvature
    return arc_x, arc_y


inflated_cells = np.argwhere((inflated_grid >= 50) & (grid < 50))
env.draw_points([to_column(c) for c in inflated_cells], s=8, c="lightgray", refresh=False)
env.render(0.01)

if args.show_search:
    chunk = 20
    explored_points = [to_column(c) for c in explored_history]
    for i in range(0, len(explored_points), chunk):
        env.draw_points(explored_points[i:i + chunk], s=8, c="orange", refresh=False)
        env.render(0.01)

if path_cells is None:
    print("NO PATH FOUND")
    env.end(3)
    raise SystemExit

print(f"PATH LENGTH: {len(path_cells)} cells")
env.draw_trajectory([to_column(c) for c in path_cells], traj_type="r-")
env.render(0.5)


# ---------------------------------------------------------------- follow
# The controller works with plain (x, y) tuples in metres, not numpy columns
path_xy = [cell_to_world(res_x, res_y, c) for c in path_cells]
follower = PurePursuit(path_xy, lookahead=args.lookahead, speed=args.speed)

# Lookahead circle, the point it's chasing and the arc it steers along (moved every step)
ax = plt.gca()
lookahead_circle = plt.Circle((0, 0), args.lookahead, fill=False, ls="--", color="darkviolet")
ax.add_patch(lookahead_circle)
goal_dot, = ax.plot([], [], "o", color="darkviolet")
arc_line, = ax.plot([], [], "-", color="darkviolet", lw=2)
trail_line, = ax.plot([], [], "-", color="royalblue", lw=1.5)
trail_x, trail_y = [], []

for step in range(args.max_steps):
    state = env.get_robot_state()
    v, omega = follower.step(state[0, 0], state[1, 0], state[2, 0])

    x, y, heading = state[0, 0], state[1, 0], state[2, 0]
    lookahead_circle.center = (x, y)
    goal_index = find_goal_point(path_xy, (x, y), follower.closest_index, args.lookahead)
    goal_x, goal_y = path_xy[goal_index]
    goal_dot.set_data([goal_x], [goal_y])
    arc_line.set_data(*arc_points(x, y, heading, goal_x, goal_y))
    trail_x.append(x)
    trail_y.append(y)
    trail_line.set_data(trail_x, trail_y)

    env.step(np.array([[v], [omega]]))
    env.render(0.01)

    if v == 0:
        print(f"ARRIVED after {step} steps")
        break
else:
    # runs only if the loop finished without break
    print(f"DID NOT ARRIVE within {args.max_steps} steps")

env.end(3)