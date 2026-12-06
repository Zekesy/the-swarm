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

## What's here

| Module | What it does | Key idea |
| --- | --- | --- |
| `boids/boids.py` | Reynolds flocking: separation, alignment, cohesion, field of view, soft walls, fleeing predators | Simple local rules produce emergent group behavior |
| `boids/predator.py` | Predators that hunt boids in range, patrol to the center otherwise, and never share a target | Greedy one-to-one task allocation |
| `potential_fields/potential_fields.py` | Goal attraction (bowl near, cone far) plus repulsion from every obstacle in range | Follow the negative gradient of a potential; gets stuck in local minima |
| `path_finding/a_star.py` | A\* on an 8-connected occupancy grid, with a selectable heuristic | `f = g + h`: cost so far plus an estimate of the cost to go |
| `path_finding/dijkstra.py` | Dijkstra on the same grid | A\* with `h = 0`: expands in rings by cost so far |
| `path_finding/heuristics.py` | Octile, Euclidean and Manhattan distance | A good heuristic never overestimates and is as close to the true cost as possible |
| `path_finding/grid.py` | Cell ↔ world conversion, path reconstruction and obstacle inflation | Planning happens in cells; the robot lives in meters and has a size |
| `commons/helpers.py` | Shared steering utilities (`limit`, `clamp_speed`, neighbors, soft walls) | Steering = desired velocity − current velocity |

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
```

The potential-field worlds are built to show where the method fails: U-traps,
narrow gaps and goals next to obstacles all create local minima.

The `three_doors` world is built to show an inadmissible heuristic failing:
compare `--heuristic manhattan` with `--heuristic octile` and Manhattan goes
through the wrong door.

Before planning, walls are inflated by the robot's radius (drawn in light gray),
so the path keeps the robot's body clear of the walls.

## Lessons learned

**Steering (boids)**

- **Steer, don't replace.** New velocity = current + limited steering. Returning
  a steering vector as the velocity (`v_next = desired − v`) makes agents
  oscillate every step.
- **Keep the per-step change below the minimum speed** so agents can only turn, never reverse.
- **Prioritize with separate budgets.** Walls > fleeing > flocking, so an
  important rule can't be outvoted.

**Potential fields**

- **Bowl near, cone far.** A quadratic (bowl) potential's pull grows with
  distance, so it is far too strong far from the goal. Switch to a cone (constant
  pull) beyond a threshold.
- **Repulsion only acts within an influence range**, and grows quickly as the gap shrinks.
- **Local minima are built in.** Where attraction and repulsion cancel, the robot
  stops short of the goal. That is the motivation for global planners.

**Path planning**

- **Dijkstra is A\* with `h = 0`.** The only difference is what orders the heap.
- **Integer move costs:** a straight step costs 10 and a diagonal 14 (√2 ≈ 1.414).
- **Match the heuristic to the moves.** Octile distance is exactly the cost of the
  best 8-connected route on an empty grid, so it guides the search best. Euclidean
  ignores the grid and underestimates most moves, so A\* explores more cells.
  With the diagonal rounded to 14 it also slightly overestimates pure diagonals
  (14.14 vs 14), which technically breaks A\*'s guarantee of the shortest path.
- **An overestimating heuristic gives longer paths.** Manhattan assumes only
  straight moves, so it prices a diagonal step at 10 + 10 = 20 instead of 14.
  A\* then trusts the heuristic too much and commits to a worse route. It also
  doesn't guarantee a faster search: in `three_doors` it explores more cells
  than octile.

**IR-SIM**

- **Omni robots take body-frame velocity commands.** Do the math in the
  world frame, then convert once with `vel_world2body`.
- **Omni robots never change theta.** Use the velocity direction as the heading.
- **Set `vel_max`/`vel_min` in the YAML.** The default omni limit is 1 per axis.

## Resources

- Craig Reynolds, *Steering Behaviors for Autonomous Characters*
- Daniel Shiffman, *The Nature of Code* (autonomous agents chapter)
- 3Blue1Brown, *Essence of Linear Algebra*; Freya Holmér, *Math for Game Devs*
- Red Blob Games: A\* and path finding articles
- Lynch & Park, *Modern Robotics*
- PythonRobotics (Atsushi Sakai) on GitHub
