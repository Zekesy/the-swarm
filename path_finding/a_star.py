from typing import Dict
import numpy as np
import math
import heapq

from irsim.lib.behavior.behavior_registry import register_group_behavior
from irsim.world.object_base import ObjectBase

Cell = tuple[int, int]

def find_neighbors(grid: np.ndarray, current: Cell, processed: set, g_score: dict, occupancy: int = 100) -> Dict[Cell, int]:
    length, width = grid.shape
    lower_x = 0
    lower_y = 0
    upper_x = length
    upper_y = width 
    
    # loop all around grid cells (diagonals included)
    offsets = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    diag_offsets = [(-1, -1), (-1, 1), (1, -1), (1, 1)]
    neighbors = {}
    for offset in offsets:
        neighbor = tuple(a + b for a, b in zip(current, offset)) 
        if neighbor in processed:
            continue
        if lower_x <= neighbor[0] < upper_x and lower_y <= neighbor[1] < upper_y:
            if grid[neighbor[0], neighbor[1]] != occupancy:
                neighbors[neighbor] = g_score[current] + 10

    for diag_offset in diag_offsets:
        neighbor = tuple(a + b for a, b in zip(current, diag_offset)) 
        if neighbor in processed:
            continue
        if lower_x <= neighbor[0] < upper_x and lower_y <= neighbor[1] < upper_y:
            if grid[neighbor[0], neighbor[1]] != occupancy:
                neighbors[neighbor] = g_score[current] + 14

    return neighbors

def heuristic(current: Cell, goal: Cell) -> int:
    # using octile distance formula
    delta_x = abs(goal[0] - current[0])
    delta_y = abs(goal[1] - current[1])
    
    
    h_octile = 10 * max(delta_x, delta_y) + 4 * min(delta_x, delta_y)

    return h_octile 

def reconstruct_path(parent: dict, goal):
    current = goal

    path = []
    path.append(goal)
    while current is not None:
        next_cell = parent[current]
        path.append(next_cell)
        current = next_cell
    
    return path[::-1]

def cell_to_world(grid_res_x: int, grid_res_y: int, cell: Cell) -> Cell:
    x_center = grid_res_x / 2
    y_center = grid_res_y / 2
    return ((cell[0] * grid_res_x)+ x_center, (cell[1] * grid_res_y) + y_center)

def world_to_cell(grid_res_x: int, grid_res_y: int, world: Cell) -> Cell:
    return (int(world[0] // grid_res_x), int(world[1] // grid_res_y))

def a_star(grid: np.ndarray, start: Cell, goal: Cell) -> list[Cell]:
    goal_reached = False
    g_score = {}
    g_score[start] = 0

    processed = set()
    parent = {}
    parent[start] = None

    # use heapq.heapush(heap, value)
    # lowest f first, then lowest H
    heap = []
    
    start_h = heuristic(start, goal)
    start_f = 0 + start_h
    heapq.heappush(heap, (start_f, start_h, start))

    while heap:
        current_f, current_h, current_cell = heapq.heappop(heap)

        # If processed, skip it
        if current_cell in processed:
            continue
        
        # Mark curernt cell as processed
        processed.add(current_cell)

        # check if its the goal
        if current_cell == goal:
            goal_reached = True
            break

        neighbors = find_neighbors(grid, current_cell, processed, g_score)
        
        for neighbor in neighbors:
            # use .get in case first time reaching this cell
            # use infinity as any real path better than current one
            best_score = g_score.get(neighbor, math.inf) 
            neighbor_score = neighbors[neighbor]
            
            # if cell seen before and new path is cheaper
            # update G score and parent and push to heap
            if best_score > neighbor_score:
                g_score[neighbor] = neighbor_score
                parent[neighbor] = current_cell
                
                h = heuristic(neighbor, goal)
                f = neighbor_score + h 
                heapq.heappush(heap, (f, h, neighbor))
    
    return reconstruct_path(parent, goal) if goal_reached else None
        
def main():
    # 5x5 test grid: 100 = wall, 0 = free
    grid = np.array([
        [100, 100, 100, 100, 100],
        [100,   0,   0,   0, 100],
        [100,   0, 100,   0, 100],
        [100,   0,   0,   0, 100],
        [100, 100, 100, 100, 100],
    ])

    test_cell = (1, 2)
    g_score = {test_cell: 0}
    processed = set()

    neighbors = find_neighbors(grid, test_cell, processed, g_score)
    print(f"Neighbors of {test_cell}:")
    for cell, g in neighbors.items():
        print(f"  {cell}: g = {g}")
    
    path = a_star(grid, (1,1), (3,3))

    print(path)


if __name__ == "__main__":
    main()