# the-swarm

A personal learning repo for **multi-agent coordination**: implementing
algorithms from scratch, seeing them run, and understanding the math behind
them. Simulations run in [IR-SIM](https://github.com/hanruihua/ir-sim), a
lightweight Python robot simulator.

The goal isn't production code. It's to build intuition for how simple local
rules, planning and coordination let groups of agents do things no single
agent could, and to keep my math (vectors, trig, linear algebra) sharp along
the way.

## Demos

| Boids and predators | Potential fields | A\* path planning |
| :---: | :---: | :---: |
| ![Boids flocking while two predators hunt them](assets/ex_boids.gif) | ![Robot following a potential field around obstacles to the goal](assets/ex_potential_fields.gif) | ![A* path through a maze](assets/ex_a_star.gif) |
| Flocking with field of view, soft walls and fleeing (2× speed) | Attraction to the goal plus repulsion from obstacles | Shortest path on an occupancy grid |

## ORCA comparison

`run_collision_avoidance.py` runs every world twice, side by side in one window:
our ORCA (`collision_avoidance/orca.py`) on the left, and IR-SIM's built-in ORCA on
the right. IR-SIM's version wraps RVO2, the reference ORCA library by the
original paper's authors. Both sides get the same robots, goals, time horizon
and speed limit, and the two halves can't see each other.

![Our ORCA (left) gets all 12 robots across circle_12 while IR-SIM's ORCA (right) freezes in a ring](assets/ex_orca_vs_irsim.gif)

In `circle_12` (above) our version gets every robot across, while IR-SIM's
freezes in a ring around the center. The scene is perfectly symmetric and RVO2
is deterministic, so every robot computes the mirror image of the same answer
and they all stop together. Our version adds a small random nudge to each
robot's preferred velocity, which breaks the symmetry. RVO2's own circle
example does the same thing.

The two also solve for the new velocity differently. RVO2 solves an exact
linear program in C++, so it is much faster. Ours is plain Python: it builds a
set of candidate velocities and keeps the allowed one closest to the
preferred velocity.

## What's here

| Module | What it does | Key idea |
| --- | --- | --- |
| `boids/boids.py` | Reynolds flocking: separation, alignment, cohesion, field of view, soft walls, fleeing predators | Simple local rules produce emergent group behavior |
| `boids/predator.py` | Predators that hunt boids in range, patrol to the center otherwise, and never share a target | Greedy one-to-one task allocation |
| `potential_fields/potential_fields.py` | Goal attraction (bowl near, cone far) plus repulsion from every obstacle in range | Follow the negative gradient of a potential; gets stuck in local minima |
| `path_finding/a_star.py` | A\* on an 8-connected occupancy grid, with a selectable heuristic | `f = g + h`: cost so far plus an estimate of the cost to go |
| `path_finding/dijkstra.py` | Dijkstra on the same grid | A\* with `h = 0`: expands in rings by cost so far |
| `path_finding/heuristics.py` | Octile, Euclidean and Manhattan distance | A good heuristic never overestimates and is as close to the true cost as possible |
| `path_finding/grid.py` | Cell ↔ world conversion, path reconstruction, obstacle inflation, and moving a blocked start or goal to the nearest free cell (BFS) | Planning happens in cells; the robot lives in meters and has a size |
| `path_following/pure_pursuit.py` | Pure pursuit for a differential-drive robot: find the closest path point, pick a goal point one lookahead ahead, steer along the arc to it | Curvature `γ = 2·lateral / l²` from the goal point in the robot's frame |
| `collision_avoidance/velocity_obstacle.py` | Checks whether a relative velocity leads to a collision within a time horizon `τ` | The velocity obstacle: every velocity that hits the other robot before `τ` |
| `collision_avoidance/orca.py` | ORCA for omni robots: one half-plane of allowed velocities per neighbor, then the allowed velocity closest to the preferred one | Each robot takes half the responsibility for avoiding the other |
| `commons/helpers.py` | Shared steering utilities (`limit`, `clamp_speed`, neighbors, soft walls) | Steering = desired velocity − current velocity |

## Worlds

Every world file lives in `worlds/`, in a folder named after the module it tests.
The runners only take the world name, not the path.

| Folder | Used by | Worlds |
| --- | --- | --- |
| `worlds/potential_fields/` | `run_potential_fields.py` | `mixed_obstacles`, `narrow_gap`, `u_trap`, `pillar_in_line`, `goal_near_obstacle` |
| `worlds/path_finding/` | `run_path_planner.py` | `maze`, `rooms`, `three_doors`, `blocked_test` (omni robot) |
| `worlds/path_following/` | `run_path_follower.py` | `maze_diff`, `rooms_diff`, `three_doors_diff`, `blocked_test_diff` (differential-drive robot) |
| `worlds/collision_avoidance/` | `run_collision_avoidance.py` | `head_on_swap`, `circle_swap`, `circle_12`, `crossing_traffic`, `overtaking`, `parked_robot`, `two_groups_swap` |
| `worlds/maps/` | path finding and path following worlds | The occupancy grid images (`maze`, `rooms`, `three_doors`) |

Boids uses its own world, `boids/robot_world.yaml`.

## Running

```bash
pip install ir-sim

python run_boids.py

python run_potential_fields.py                 # mixed_obstacles
python run_potential_fields.py u_trap          # or: goal_near_obstacle, narrow_gap, pillar_in_line

python run_path_planner.py                                  # A*, octile, maze
python run_path_planner.py --world rooms --algo dijkstra
python run_path_planner.py --heuristic euclidean
python run_path_planner.py --world three_doors --heuristic manhattan
python run_path_planner.py --world blocked_test             # start and goal inside the inflated walls

python run_path_follower.py                                 # three_doors_diff, lookahead 1.5
python run_path_follower.py --world maze_diff --lookahead 0.75

python run_collision_avoidance.py                           # head_on_swap, tau 3
python run_collision_avoidance.py --world circle_12 --tau 3
```

Each `run_*.py` file lists more example runs in its docstring, including
settings that fail on purpose. `--help` shows every option (except for
`run_potential_fields.py`, which takes the world name as a plain argument).

Some potential-field worlds are built to show where the method fails: U-traps,
pillars in line with the goal and goals next to obstacles all create local minima.

The `three_doors` world is built to show an inadmissible heuristic failing:
compare `--heuristic manhattan` with `--heuristic octile` and Manhattan goes
through the wrong door.

Before planning, walls are inflated by the robot's radius (drawn in light gray),
so the path keeps the robot's body clear of the walls. If the start or goal ends
up inside the inflated area, it is moved to the nearest free cell (drawn as a
green or magenta square).

The path follower plans with A\* first, then drives a differential-drive robot
along the path with pure pursuit. Its walls are inflated by an extra margin,
because pure pursuit cuts corners. The lookahead circle, the goal point it is
chasing, the arc it steers along and the robot's trail are drawn every step.

The collision avoidance worlds have several omni robots and no walls. Every
robot picks its own velocity each step with ORCA, using the same snapshot of
the other robots' positions and velocities. The runner shows our ORCA and
IR-SIM's ORCA side by side (see [ORCA comparison](#orca-comparison)).

## Resources

- Craig Reynolds, *Steering Behaviors for Autonomous Characters*
- Daniel Shiffman, *The Nature of Code* (autonomous agents chapter)
- 3Blue1Brown, *Essence of Linear Algebra*; Freya Holmér, *Math for Game Devs*
- Red Blob Games: A\* and path finding articles
- Lynch & Park, *Modern Robotics*
- PythonRobotics (Atsushi Sakai) on GitHub

## License

[MIT](LICENSE) © 2026 Zeke Sy
