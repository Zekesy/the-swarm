import sys

import numpy as np
import irsim

from path_finding.a_star import a_star
from path_finding.grid import world_to_cell, cell_to_world
from path_finding.dijkstra import dijkstra

world = sys.argv[1] if len(sys.argv) > 1 else "maze"
algo = sys.argv[2] if len(sys.argv) > 2 else "dijkstra"


env = irsim.make(f"path_finding/worlds/{world}.yaml")


"""
Map variables:
    width: Width of the world (metres).
    height: Height of the world (metres).
    resolution: Planner discretisation cell size (metres/cell).
    obstacle_list: Obstacle objects for Shapely collision detection.
    grid: Occupancy grid (0-100) for grid-based collision detection.
    world_offset: World origin (x, y) for grid indexing. When non-zero,
        geometry and positions are interpreted in world coordinates so
        grid lookups align with ObstacleMap. Default (0, 0).
"""
map = env.get_map(resolution=0.5)
grid = map.grid
res_x, res_y = map.grid_resolution
offset = map.world_offset

state = env.get_robot_state()
goal = env.get_robot_info().goal
start_xy = (state[0,0], state[1,0])
goal_xy = (goal[0,0], goal[1,0])

print("grid shape:", grid.shape)
print("resolution:", res_x, res_y, "offset:", offset)
print("start:", start_xy, "goal:", goal_xy)

start = world_to_cell(res_x, res_y, start_xy)
goal = world_to_cell(res_x, res_y, goal_xy)

if algo == "a_star":
    path_cells, explored_history = a_star(grid, start, goal)
    print("PATH PLANNER: A_STAR")
else:
    path_cells, explored_history = dijkstra(grid, start, goal)
    print("PATH PLANNER: DIJKSTRA")

def to_column(cell):
    return np.array(cell_to_world(res_x, res_y, cell)).reshape(2, 1)

# Animate the search, a few cells per frame
chunk = 20
explored_points = [to_column(c) for c in explored_history]
for i in range(0, len(explored_points), chunk):
    env.draw_points(explored_points[i:i + chunk], s=8, c="orange")
    env.render(0.01)

# Then draw the final path
path_points = [to_column(c) for c in path_cells]
for i in range(1, len(path_points)):
    env.draw_trajectory(path_points[i - 1:i + 1], traj_type="r-")
    env.render(0.02)

env.end()