"""
Drive a robot to its goal with potential fields (goal attraction + obstacle repulsion).
Worlds are in worlds/potential_fields/. The world name is a plain argument, not --world.

Examples:
    python run_potential_fields.py                       # mixed_obstacles: reaches the goal
    python run_potential_fields.py narrow_gap            # reaches the goal through the gap
    python run_potential_fields.py u_trap                # FAILS: stuck in the U (local minimum)
    python run_potential_fields.py pillar_in_line        # FAILS: stuck in front of the pillar
    python run_potential_fields.py goal_near_obstacle    # FAILS: repulsion keeps it ~1.4 m short
"""
import sys
import irsim

world = sys.argv[1] if len(sys.argv) > 1 else "mixed_obstacles"
env = irsim.make(f"worlds/potential_fields/{world}.yaml")
env.load_behavior("potential_fields.potential_fields")



for _ in range(1000):
    env.step()
    env.render()

    if env.done():
        break

env.end(5)