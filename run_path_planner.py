"""
Plan a path on an occupancy grid with A* or Dijkstra and animate the search.
Worlds are in worlds/path_finding/.

Examples:
    python run_path_planner.py                                       # maze, A* + octile
    python run_path_planner.py --world rooms
    python run_path_planner.py --world rooms --algo dijkstra         # explores in rings, many more cells
    python run_path_planner.py --world three_doors                   # octile picks the right door
    python run_path_planner.py --world three_doors --heuristic manhattan   # overestimates, wrong door
    python run_path_planner.py --world three_doors --heuristic euclidean
    python run_path_planner.py --world blocked_test                  # start/goal inside inflation get moved
    python run_path_planner.py --world maze --no-keep-explored       # only show the newest explored cells
"""
import sys
import math
import numpy as np
import irsim

from path_finding.a_star import a_star, HEURISTICS
from path_finding.grid import world_to_cell, cell_to_world, inflate, nearest_free_cell
from path_finding.dijkstra import dijkstra

import argparse

parser = argparse.ArgumentParser(description="Grid path planning in IR-SIM")
parser.add_argument("--world", default="maze",
                    help="world file name in worlds/path_finding/ (no .yaml)")
parser.add_argument("--algo", choices=["a_star", "dijkstra"], default="a_star")
parser.add_argument("--heuristic", choices=list(HEURISTICS), default="octile",
                    help="only used by a_star")
parser.add_argument("--keep-explored", action=argparse.BooleanOptionalAction, default=True,
                    help="keep explored cells on screen (--no-keep-explored shows only the newest ones)")
args = parser.parse_args()

world = args.world
algo = args.algo
env = irsim.make(f"worlds/path_finding/{world}.yaml")

map = env.get_map(resolution=0.5)
grid = map.grid
res_x, res_y = map.grid_resolution
offset = map.world_offset

# Inflate the obstacle walls to avoid robot colliding
radius = env.robot.radius
radius_cells = math.ceil(radius / res_x)
inflated_grid = inflate(grid, radius_cells)

state = env.get_robot_state()
goal = env.get_robot_info().goal
start_xy = (state[0,0], state[1,0])
goal_xy = (goal[0,0], goal[1,0])

# Convert start and goal meters into cells
start = world_to_cell(res_x, res_y, start_xy)
goal = world_to_cell(res_x, res_y, goal_xy)

# Move a blocked start or goal to the nearest free cell
new_start = nearest_free_cell(grid, inflated_grid, start)
new_goal = nearest_free_cell(grid, inflated_grid, goal)

if new_start is None or new_goal is None:
    print("NO FREE CELL NEAR START OR GOAL")
    env.end()
    sys.exit()

start_moved = new_start != start
goal_moved = new_goal != goal

if start_moved:
    print(f"start {start} blocked, moved to {new_start}")
if goal_moved:
    print(f"goal {goal} blocked, moved to {new_goal}")

start = new_start
goal = new_goal

if algo == "a_star":
    path_cells, explored_history = a_star(inflated_grid, args.heuristic, start, goal)
    print("PATH PLANNER: A_STAR")
else:
    path_cells, explored_history = dijkstra(inflated_grid, start, goal)
    print("PATH PLANNER: DIJKSTRA")

def to_column(cell):
    return np.array(cell_to_world(res_x, res_y, cell)).reshape(2, 1)

print(f"NUMBER OF CELLS EXPLORED: {len(explored_history)}")

# Show the inflated cells: blocked for the planner, but not real walls
inflated_cells = np.argwhere((inflated_grid >= 100) & (grid < 100))
inflated_points = [to_column(c) for c in inflated_cells]
env.draw_points(inflated_points, s=8, c="lightgray", refresh=False)  # refresh=False keeps them on screen

# Mark a moved start or goal, so it's clear where the path really begins and ends
if start_moved:
    env.draw_points([to_column(start)], s=60, c="limegreen", marker="s", refresh=False)
if goal_moved:
    env.draw_points([to_column(goal)], s=60, c="magenta", marker="s", refresh=False)
env.render(0.01)

# Animate the search, a few cells per frame
chunk = 20
explored_points = [to_column(c) for c in explored_history]
for i in range(0, len(explored_points), chunk):
    # refresh=True clears these points on the next render
    env.draw_points(explored_points[i:i + chunk], s=8, c="orange", refresh=not args.keep_explored)
    env.render(0.01)

# Then draw the final path
if path_cells is None:
    print("NO PATH FOUND")
else:
    print(f"PATH LENGTH: {len(path_cells)}")
    path_points = [to_column(c) for c in path_cells]
    for i in range(1, len(path_points)):
        env.draw_trajectory(path_points[i - 1:i + 1], traj_type="r-")
        env.render(0.02)

env.end()
