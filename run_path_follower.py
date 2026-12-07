"""
Plan a path with A* (or Dijkstra), then drive a differential-drive robot
along it with pure pursuit.

Example:
    python run_path_follower.py --world three_doors_diff --lookahead 1.5 --speed 1.0
"""
import argparse
import math

import irsim
import numpy as np

from path_finding.a_star import a_star, HEURISTICS
from path_finding.dijkstra import dijkstra
from path_finding.grid import world_to_cell, cell_to_world, inflate
from path_following.pure_pursuit import PurePursuit

parser = argparse.ArgumentParser(description="Plan a path, then follow it with pure pursuit in IR-SIM")
parser.add_argument("--world", default="three_doors_diff",
                    help="world file name in worlds/ (no .yaml)")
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

env = irsim.make(f"worlds/{args.world}.yaml")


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

for step in range(args.max_steps):
    state = env.get_robot_state()
    v, omega = follower.step(state[0, 0], state[1, 0], state[2, 0])

    env.step(np.array([[v], [omega]]))
    env.render(0.01)

    if v == 0:
        print(f"ARRIVED after {step} steps")
        break
else:
    # runs only if the loop finished without break
    print(f"DID NOT ARRIVE within {args.max_steps} steps")

env.end(3)