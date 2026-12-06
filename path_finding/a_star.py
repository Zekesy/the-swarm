from typing import Dict, Callable
import numpy as np
import math
import heapq

from path_finding.grid import Cell, reconstruct_path
from path_finding.heuristics import octile_distance, euclidean_distance


HEURISTICS: dict [str, Callable[[Cell, Cell], float]] = {
    "octile": octile_distance,
    "euclidean": euclidean_distance
}

def find_neighbors(grid: np.ndarray, current: Cell, processed: set, g_score: dict, occupancy: int = 100) -> Dict[Cell, int]:
    length, width = grid.shape

    # all 8 surrounding cells as (dx, dy, cost)
    # cost is distance x10 to keep integers: straight = 1 -> 10, diagonal = sqrt(2) -> 14
    moves = [
        (-1, 0, 10), (1, 0, 10), (0, -1, 10), (0, 1, 10),
        (-1, -1, 14), (-1, 1, 14), (1, -1, 14), (1, 1, 14),
    ]

    neighbors = {}
    for dx, dy, cost in moves:
        neighbor = (current[0] + dx, current[1] + dy)

        # skip cells already processed, outside the grid, or occupied
        if neighbor in processed:
            continue
        if not (0 <= neighbor[0] < length and 0 <= neighbor[1] < width):
            continue
        if grid[neighbor[0], neighbor[1]] == occupancy:
            continue

        neighbors[neighbor] = g_score[current] + cost

    return neighbors


def a_star(grid: np.ndarray, heuristic: str, start: Cell, goal: Cell) -> list[Cell]:
    if heuristic not in HEURISTICS:
        raise ValueError(f"Unknown heuristic '{heuristic}'. Choose from : {list(HEURISTICS)}")
    h_fn = HEURISTICS[heuristic]

    goal_reached = False
    g_score = {}
    g_score[start] = 0

    processed = set()
    explored_history = []
    parent = {}
    parent[start] = None

    # use heapq.heappush(heap, value)
    # lowest f first, then lowest H
    heap = []
    
    start_h = h_fn(start, goal)
    start_f = 0 + start_h
    heapq.heappush(heap, (start_f, start_h, start))

    while heap:
        current_f, current_h, current_cell = heapq.heappop(heap)

        # If processed, skip it
        if current_cell in processed:
            continue
        
        # Mark current cell as processed
        processed.add(current_cell)
        explored_history.append(current_cell)

        # check if it's the goal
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
                
                h = h_fn(neighbor, goal)
                f = neighbor_score + h 
                heapq.heappush(heap, (f, h, neighbor))
    path = reconstruct_path(parent, goal) if goal_reached else None
    return path, explored_history        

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