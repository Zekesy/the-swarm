import math
import random

from collision_avoidance.velocity_obstacle import in_velocity_obstacle

def dist_two_points(a: tuple[float, float], b: tuple[float, float]) -> float:
    dx = a[0] - b[0]
    dy = a[1] - b[1]

    return math.sqrt((dx**2) + (dy**2))

def dot(a, b):
    return a[0] * b[0] + a[1] * b[1]

def det(a, b):
    return a[0] * b[1] - a[1] * b[0]                    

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
def within_speed(v, max_speed):
    return math.hypot(v[0], v[1]) <= max_speed +  1e-9

def project_onto_line(v, point, n) -> tuple[float, float]:
    # how far v is from the line measured straight out along n
    # s is speed since v is velocity, magnitude is speed
    s = dot((v[0] - point[0], v[1] - point[1]), n)
    
    # Step back the point toward the line by exactly that distance along n
    v = (v[0] - s * n[0], v[1] - s * n[1])

    return v 

def line_intersection(p1, n1, p2, n2):
    """Find candidate velocity that sits at the intersection of 2 halfplanes"""
    # Rotate normal by 90 to get direction of the halfplane line
    d1 =(-n1[1], n1[0])

    # Gives the per_step change when following along line 1 relative to line 2
    # "how much steps goes straight away from line 2"
    per_step = dot(d1, n2)

    # parallel lines check
    if abs(per_step) < 1e-9:
        return None
    
    # distance from line 1 and line 2
    gap = dot((p2[0] - p1[0], p2[1] - p1[1]), n2) 
    t = gap / per_step # Find how many steps it will take a along line 1

    # Find the point along line 1 that intersects
    # Multiply steps with unit vector d (direction along lne 1)+ current position
    crossing_point = p1[0] + t * d1[0], p1[1] + t * d1[1] 

    return crossing_point
        

def orca_halfplane(pA, vA, pB, vB, r_sum, tau):
    p_rel = pB[0] - pA[0], pB[1] - pA[1] # where B is, seen from A
    v_rel = vA[0] - vB[0], vA[1] - vB[1] # how A moves, seen from BB

    # Already overlapping: the cone maths below breaks, so skip for now
    if dot(p_rel, p_rel) <= r_sum**2:
        return None


    # Find which edge of the VO cone is closest to v_rel
     
    # The rounded end is a circle: centre p_rel/tau, radius r_sum/tau.
    # w is the arrow from that centre to v_rel.
    # p / t is the velocitty what would carry A to B center in t seconds
    w = v_rel[0] - p_rel[0] / tau, v_rel[1] - p_rel[1] / tau
    
    # dot product of two arrows says whether they point the same way
    # positive w points roughly same way, away from origin. v is past circle center deeper into the cone
    # negative w points back toward the origin. v is front fo the circle between origin and centre, 
    # postive w -> leg is closest
    # negative w -> rounded end is closest
    wp = dot(w, p_rel)   # < 0 means w points back toward the origin
    ww = dot(w, w)       # |w| squared
    
    # Rounded end if w points back toward the origin, steeply enough
    # wp < 0: does w point back at all, within 90°? A rough test.
    # wp**2 > r_sum**2 * ww: is it within the narrower 90° − α? The exact test.
    if wp < 0 and wp**2 > r_sum**2 * ww:
        # calculate the normal
        w_len = math.sqrt(ww)
        n = w[0] / w_len, w[1] / w_len  # out from the centre, through v_rel
        k = r_sum / tau - w_len         # radius minus v_rel's distance from centre
        u = (k * n[0], k * n[1])        # step from v_rel to the circle
        # The difference, k = r/τ − |w|, is how far to move along:n 
    else:
        p_len = math.sqrt(dot(p_rel, p_rel))
        sin_a = r_sum / p_len
        cos_a = math.sqrt(p_len**2 - r_sum**2) / p_len

        # unit vector direction
        p_hat = p_rel[0] / p_len, p_rel[1] / p_len

        
        if det(p_rel, w) > 0:
            # d is left of centerline -> left leg
            # d = p_hat turned by +alpha;  n = d turned +90 deg (outward)
            d = (p_hat[0] * cos_a - p_hat[1] * sin_a,
                 p_hat[0] * sin_a + p_hat[1] * cos_a)
            n = (-d[1], d[0])
        else:
            # d is right of center line -> right leg
            # d = p_hat turned by -alpha;  n = d turned -90 deg (outward)
            d = (p_hat[0] * cos_a + p_hat[1] * sin_a,
                 -p_hat[0] * sin_a + p_hat[1] * cos_a)
            n = (d[1], -d[0])
        
        # nearest point on the leg
        # bec d has length 1 (just direction) v * d is v's shadown on the leg
        # how far along the leg v reaches
        s = dot(v_rel, d)                       # how far along the leg (d has length 1)
        nearest = (s * d[0], s * d[1])          # that distance, as a point

        u = (nearest[0] - v_rel[0], nearest[1] - v_rel[1])

    point = (vA[0] + u[0] / 2, vA[1] + u[1] / 2)
    return point, n

def satisfies(v, point, n):
    """True if velocity v is on the allowed side of the half-plane."""
    return dot((v[0] - point[0], v[1] - point[1]), n) >= 1e-9

def choose_velocity(robot, others, goal, max_speed, tau, dt) -> tuple[float, float]:
    pA = (robot.state[0, 0], robot.state[1, 0])
    vA = (robot.velocity_xy[0, 0], robot.velocity_xy[1, 0])
    v_pref = preferred_velocity(pA, max_speed, goal, dt)
    
    # Random nudge to maybe avoid freeze situations where all robots dont move
    angle = random.uniform(0, 2 * math.pi)
    size = random.uniform(0, 0.05)
    v_pref = (v_pref[0] + size * math.cos(angle), v_pref[1] + size * math.sin(angle))

    # One half-plane per neighbour, built once per step (not per candidate)
    halfplanes = []
    candidates = [] # new velocity candidates
    for b in others:
        pB = (b.state[0, 0], b.state[1, 0])
        vB = (b.velocity_xy[0, 0], b.velocity_xy[1, 0])
        hp = orca_halfplane(pA, vA, pB, vB, robot.radius + b.radius, tau)
        if hp is not None:              # None = already overlapping, skip for now
            halfplanes.append(hp)       # hp is (point, n)
            v = project_onto_line(v_pref, hp[0], hp[1]) # Find closest v to v_pref on hp
            if within_speed(v, max_speed):
                candidates.append(v)

    candidates.extend(candidate_velocities(v_pref, max_speed, n_speeds=5, n_angles=16))

    # Linear Programming search to find candidate velocities
    # Loop through all pairs of half planes and 
    for i in range(len(halfplanes)):
        for j in range(i + 1, len(halfplanes)):
            p1, n1 = halfplanes[i]
            p2, n2 = halfplanes[j]
            crossing = line_intersection(p1, n1, p2, n2)
            if crossing is not None and within_speed(crossing, max_speed):
                candidates.append(crossing)

    
    # Keep candidates on the allowed side of EVERY half-plane
    safe = [v for v in candidates
            if all(satisfies(v, point, n) for point, n in halfplanes)]

    #  Normal case: the allowed candidate closest to v_pref
    if safe:
        best_v, best_dist = (0.0, 0.0), math.inf
        for v in safe:
            d = math.dist(v, v_pref)
            if d < best_dist:
                best_v, best_dist = v, d
        return best_v

    # Fallback: nothing satisfies every half-plane, so break the rules least.
    #    violation = how far v is on the wrong side of one half-plane (> 0 = wrong side)
    #    worst     = its biggest violation over all half-planes
    #    pick the candidate whose worst violation is smallest
    best_v, best_worst = (0.0, 0.0), math.inf
    for v in candidates:
        worst = max(-dot((v[0] - point[0], v[1] - point[1]), n) for point, n in halfplanes)
        if worst < best_worst:
            best_v, best_worst = v, worst
    return best_v