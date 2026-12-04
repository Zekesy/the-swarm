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
