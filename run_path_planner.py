import sys

import numpy as np
import irsim

from path_finding.a_star import a_star, world_to_cell, cell_to_world

world = sys.argv[1] if len(sys.argv) > 1 else "maze"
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

print("Grid Resolution:", map.grid_resolution)
print("Height:", map.height)
print("Widtht:", map.width)
print("grid", map.grid)
print("grid shape", map.grid.shape)

state = env.get_robot_state()
goal = env.get_robot_info().goal
start_xy = (state[0,0], state[1,0])
goal_xy = (goal[0,0], goal[1,0])

print("grid shape:", grid.shape)
print("resolution:", res_x, res_y, "offset:", offset)
print("start:", start_xy, "goal:", goal_xy)

start = world_to_cell(res_x, res_y, start_xy)
goal = world_to_cell(res_x, res_y, goal_xy)

path_cells = a_star(grid, start, goal)

path_meters = []
for cell in path_cells:
    if cell is None:
        continue
    meters = cell_to_world(res_x, res_y, cell)
    path_meters.append(np.array(meters).reshape(2, 1))

for i in range(1, len(path_meters)):
    segment = path_meters[i - 1:i + 1]
    env.draw_trajectory(segment, traj_type="r-")
    env.render(0.05)  # pause in seconds; increase to slow it downk

env.end()