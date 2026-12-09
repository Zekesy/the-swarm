"""
Velocity obstacle for 2 robots A, B: is the set of all relative velocities of A 
with respect to B htat will result in a collision between A and b at some moment
before time t. 

robot A starts in the origin. The VO is a region that if robot_a given a speed and
time ends up inside the region it will crash.

Steps
Multiple velocity vector by time to get new position
Check if posiiton is inside the VO region with formula:
(x-center_of_disc_x)^2 + (y-center_of_disc_y)^2 <= r^2

The VO disc region is defined as:
VO^τ_{A|B} = { v | ∃ t ∈ [0, τ] :: t v ∈ D(p_B − p_A, r_A + r_B) }

Where the center is robot_b_pos - robot_a_pos
And radius is robot_b_radius + robot_a_radius
"""

import math
import numpy

def in_velocity_obstacle(v, p_rel, r_sum, tau) -> bool:
    for t in numpy.linspace(0, tau, 50):        
        vt = v[0] * t, v[1] * t
        distance = (vt[0] - p_rel[0])**2 + (vt[1] - p_rel[1])**2
        
        if distance**2 < r_sum**2:
            return True

    return False 


def main():
    p_rel, r_sum, tau = (5, 1), 1.0, 2.0

    tests = [
        ((3, 1), True),     # aimed at B, arrives in time
        ((3, -1), False),   # aimed below B, misses
        ((1, 0.2), False),  # aimed at B, but too slow to arrive within tau
        ((6, 1.2), True),   # fast: passes through B before tau
    ] 
    
    for v, expected in tests:
        got = in_velocity_obstacle(v, p_rel, r_sum, tau)
        print(f"v={v}: got {got}, expected {expected}  {'ok' if got == expected else 'WRONG'}")

if __name__ == "__main__":
    main()    