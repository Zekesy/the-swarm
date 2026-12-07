"""
Pure pursuit is a tracking algorithm that works by calculating the curvature that
will move avehicle from its current posiiton to some goal position. 

The whole point of the algo is to choose a goal position that is some 
distance ahead of the vehicle on the path. 

- Coulter Craig 1992 original paper

Theoretical Derivation:
Method of geometricall determining the curvature that will drive the vehicle
to the choesn path point, termed the goal point. 

This goal point is a point on the path that is one lookahead distance from the
current vehicle position. An arc that joins the current point and the goal 
point is constructed. The chord length of this arc is the lookahead distance
and acts as 3rd constraint in determining a unique arc. 
"""
import math

class PurePursuit:
    """Pure Pursuit path follower for a differential-drive robot"""

    def __init__(self, path: list[tuple[float, float]], lookahead: float = 1.5,
                 speed: float = 1.0, goal_threshold: float = 0.3, window: int = 10):
        self.path = path
        self.lookahead = lookahead
        self.speed = speed
        self.goal_threshold = goal_threshold
        self.window = window
        self.closest_index = 0          # state, updated every step
        
    def step(self, x: float, y: float, heading: float) -> tuple[float, float]:
        if dist_two_points(self.path[-1], (x,y)) < self.goal_threshold:
            return 0, 0
        self.closest_index = find_closest_index(self.path, (x,y), self.closest_index, self.window)
        goal_idx = find_goal_point(self.path, (x,y), self.closest_index, self.lookahead)

        forward, lateral = to_robot_frame(x, y, heading, self.path[goal_idx])
                    
        # γ = 2x / l²
        l = math.sqrt(forward**2 + lateral**2)

        # if below threshold to avoid ZeroDivision error
        # stop the robot
        curvature = (2*lateral) / l**2
        omega = self.speed * curvature

        return self.speed, omega

def to_robot_frame(rx: float, ry: float, th: float, goal: tuple[float,float]) -> tuple[float, float]:
    # translate, goal relative to robot frame
    dx = goal[0] - rx
    dy = goal[1] - ry

    # rotate, turn axes to match robot
    # [forward]   [ cos θ   sin θ] [dx]
    # [lateral] = [-sin θ   cos θ] [dy]
    forward = dx * math.cos(th) + dy * math.sin(th)
    lateral = -dx * math.sin(th) + dy * math.cos(th)

    return forward, lateral

def find_closest_index(path: list[tuple[float, float]], robot_xy, last_index, window: int = 10) -> int:
    closest_index = last_index 
    closest = dist_two_points(path[closest_index], robot_xy) 
    
    end = min(last_index + window, len(path))
    for index in range(last_index, end):
        current = dist_two_points(path[index], robot_xy)    

        if current < closest:
            closest = current
            closest_index = index

    return closest_index    

def find_goal_point(path: list[tuple[float, float]], robot_xy: tuple[float, float], closest_index: int, L: float = 10) -> int:
    end = len(path)
    for index in range(closest_index, end):
        current_dist = dist_two_points(path[index], robot_xy)

        if current_dist >= L:
            goal_index = index
            return goal_index
    
    return end - 1

def dist_two_points(a: tuple[float, float], b: tuple[float, float]) -> float:
    dx = a[0] - b[0]
    dy = a[1] - b[1]

    return math.sqrt((dx**2) + (dy**2))