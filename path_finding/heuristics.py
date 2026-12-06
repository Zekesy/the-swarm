import math

from path_finding.grid import Cell 

def octile_distance(current: Cell, goal: Cell) -> int: 
    """
    How long is shortest route to the goal using only the 8
    grid moves?
    """
    dx = abs(goal[0] - current[0])
    dy = abs(goal[1] - current[1])

    h_octile = 10 * max(dx, dy) + 4 * min(dx, dy)

    return h_octile 

def euclidean_distance(current: Cell, goal: Cell) -> int:
    """How long is a straight line to the goal, ignoring the grid?"""
    dx = abs(goal[0] - current[0])
    dy = abs(goal[1] - current[1])
    
    h_euclidean = 10 * math.sqrt(dx ** 2 + dy ** 2)

    return h_euclidean

def manhattan_distance(current: Cell, goal: Cell) -> int: 
    """
    How far is the goal is you can only move up, down, left, or right?
    Not admissable with 8 direction moves
    """
    dx = abs(goal[0] - current[0])
    dy = abs(goal[1] - current[1])
    
    h_manhattan = 10 * (dx + dy)

    return h_manhattan