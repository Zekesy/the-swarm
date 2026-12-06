import numpy as np
from collections import deque

Cell = tuple[int, int]

def cell_to_world(grid_res_x: float, grid_res_y: float, cell: Cell) -> tuple[float, float]:
    # center of the cell, in meters
    x_center = grid_res_x / 2
    y_center = grid_res_y / 2
    return ((cell[0] * grid_res_x) + x_center, (cell[1] * grid_res_y) + y_center)

def world_to_cell(grid_res_x: float, grid_res_y: float, world: tuple[float, float]) -> Cell:
    return (int(world[0] // grid_res_x), int(world[1] // grid_res_y))

def reconstruct_path(parent: dict, goal: Cell) -> list[Cell]:
    # walk back from the goal until the start (parent is None)
    current = goal

    path = []
    path.append(goal)
    while current is not None:
        next_cell = parent[current]
        if next_cell is None:
            break
        path.append(next_cell)
        current = next_cell

    return path[::-1]

def inflate(grid: np.ndarray, radius: int, occupancy: int=100) -> np.ndarray:
    new_grid = grid.copy()
    length, width = grid.shape 

    for x in range(len(grid)):
        for y in range(len(grid[0])):
           # Check if its obstacle
           if grid[x][y] >= occupancy:
              # 2r+1 x 2r+1 offset grid 
              # range stops before stop value
              for dx in range(-radius, radius+1):
                  for dy in range(-radius, radius+1):
                      # Fix: Need to measure from center to the obstacle edge not center
                      gap_x = max(abs(dx) - 0.5, 0)
                      gap_y = max(abs(dy) - 0.5, 0)
                      if dx == 0 and dy == 0: 
                          continue
                      if (gap_x**2 + gap_y**2) <= radius**2:
                          if 0 <= x + dx < length and 0 <= y + dy < width: 
                              new_grid[x + dx][y + dy] = occupancy
                      else:
                          continue
    
    return new_grid

def nearest_free_cell(grid: np.ndarray, inflated_grid: np.ndarray, cell: Cell, occupancy: int = 100) -> Cell | None:
    if inflated_grid[cell] < occupancy:
        return cell
    
    length, width = grid.shape

    queue = deque([cell])
    visited = {cell}

    offsets = [
        (-1, 0), (1, 0), (0, 1), (0, -1),
        (-1, 1), (1, 1), (-1, -1), (1, -1)
    ]

    while queue:
        current = queue.popleft()

        for dx, dy in offsets:
            neighbor = (current[0] + dx, current[1] + dy)

            if neighbor in visited:
                continue
            if not (0 <= neighbor[0] < length and 0 <= neighbor[1] < width):
                continue
            if grid[neighbor] >= occupancy:
                continue    
            if inflated_grid[neighbor] < occupancy:
                return neighbor

            visited.add(neighbor)
            queue.append(neighbor)

    return None 
             