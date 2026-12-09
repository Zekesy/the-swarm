import math

from collision_avoidance.velocity_obstacle import in_velocity_obstacle

def dist_two_points(a: tuple[float, float], b: tuple[float, float]) -> float:
    dx = a[0] - b[0]
    dy = a[1] - b[1]

    return math.sqrt((dx**2) + (dy**2))
                     
def preferred_velocity(robot_xy: tuple[float, float], max_speed: float , goal: tuple[float, float], dt: float) -> tuple[float, float]:
    dx = goal[0] - robot_xy[0]
    dy = goal[1] - robot_xy[1]
    distance = dist_two_points(robot_xy, goal) 

    if distance < 1e-6:                    # already at the goal
        return (0.0, 0.0)
    direction = (dx / distance, dy / distance)
    speed = min(max_speed, distance / dt)
    v_pref = (direction[0] * speed, direction[1] * speed)

    return v_pref

def candidate_velocities(v_pref: tuple[float, float], max_speed: float, n_speeds: int = 4, n_angles: int = 16) -> list[tuple[float,float]]:
    """ Generate candidate velocities """        
    candidates = [v_pref]
    
    for i in range(1, n_speeds + 1):
        s = max_speed * i / n_speeds
        for k in range(n_angles):
            angle = 2 * math.pi * k / n_angles
            candidates.append((s * math.cos(angle), s * math.sin(angle)))

    candidates.append((0.0, 0.0)) # Stopping is always a option
    
    return candidates

def is_safe(v, robot, others, tau) -> bool:
    """Check if this particular velocity is in any other robots Velocity Obstacle"""
    for robot_b in others:
        p_rel = robot_b.state[0,0] - robot.state[0,0], robot_b.state[1,0] - robot.state[1,0]
        r_sum = robot_b.radius + robot.radius
        v_rel = v[0] - robot_b.velocity_xy[0, 0], v[1] - robot_b.velocity_xy[1,0] 
        if in_velocity_obstacle(v_rel, p_rel, r_sum, tau):
            return False
    
    return True

def choose_velocity(robot, others, goal, max_speed, tau, dt) -> tuple[float, float]:
    # Calculate preferred velocity
    robot_xy = (robot.state[0,0], robot.state[1,0])
    v_pref = preferred_velocity(robot_xy, max_speed, goal, dt)

    # Generate possible candidates, preferred vel + no moving included
    candidates = candidate_velocities(v_pref, max_speed, n_speeds=5, n_angles=16)
    
    # Filter out unsafe candidates
    safe = []
    for candidate in candidates: 
        if is_safe(candidate, robot, others, tau):
            safe.append(candidate)
    
    # Choose best fit candidate
    # The choice is "change plan as little as possible"
    best_dist = math.inf 
    best_v = (0.0, 0.0)
    for v in safe: 
        d = dist_two_points(v,v_pref)
        if d < best_dist:
            best_v = v
            best_dist = d 

    return best_v