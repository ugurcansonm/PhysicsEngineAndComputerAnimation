import pygame
import math
import random
import numpy as np

# --- COLOR PALETTE ---
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)
YELLOW = (255, 255, 0)
GREEN = (0, 255, 0)
RED = (255, 0, 0)

# --- DISPLAY CONFIGURATION ---
SCREEN_WIDTH = 800
SCREEN_HEIGHT = 600

# --- BOUNDARY SINK HOLES ---
HOLES = [(70, 300), (730, 300)]
HOLE_RADIUS = 20

# --- COEFFICIENTS OF RIGID BODY DYNAMICS ---
RESTITUTION = 0.9  # Linear coefficient of restitution (e)
FRICTION = 0.2     # Tangential friction for angular torque transfer (f)

class RigidBodyBall:
    """Stores vector spaces, angular momentum, and inertia profiles for structural nodes."""
    def __init__(self, x, y, radius, color):
        self.x = x
        self.y = y
        self.radius = radius
        self.color = color
        
        # Linear velocity vectors
        self.velocity_x = random.choice([-5, -4, -3, 3, 4, 5])
        self.velocity_y = random.choice([-5, -4, -3, 3, 4, 5])
        
        # Angular velocity metrics
        self.angle = 0.0
        self.angular_velocity = random.uniform(0.0, 0.0) 
        
        # Physical parameters derived from geometric volume properties
        self.mass = float(self.radius * 2)     
        self.moment_of_inertia = 0.5 * self.mass * (self.radius ** 2)
        
# ==============================================
# DISCRETE PROCEDURAL SAFE SPAWN CONTROLLER
# ==============================================
def spawn_ball(ball_list, is_low_mass):
    """Safely instantiates nodes inside clear tracking coordinates to prevent overlapping states."""
    if is_low_mass:
        diameter = random.choice([24, 28, 32, 36])
        color = GREEN
    else:
        diameter = random.choice([44, 48, 52, 56])
        color = RED
        
    r = diameter / 2

    for _ in range(100):
        x = random.randint(int(r), SCREEN_WIDTH - int(r))
        y = random.randint(int(r), SCREEN_HEIGHT - int(r))
        
        valid_spot = True
        for hx, hy in HOLES:
            if math.hypot(x - hx, y - hy) < HOLE_RADIUS + r + 10:
                valid_spot = False
                break
                
        if valid_spot:
            for b in ball_list:
                if math.hypot(x - b.x, y - b.y) < b.radius + r + 10:
                    valid_spot = False
                    break
        
        if valid_spot:
            return RigidBodyBall(x, y, r, color)
    return None

# ==============================================
# RIGID BODY IMPULSE & TORQUE SOLVER
# ==============================================
def resolve_rigid_collision(b1, b2, angle):
    """Calculates linear impulse forces and rotational torque distribution vectors."""
    n_x, n_y = math.cos(angle), math.sin(angle)
    t_x, t_y = -n_y, n_x
    
    r1_x, r1_y = b1.radius * n_x, b1.radius * n_y
    r2_x, r2_y = -b2.radius * n_x, -b2.radius * n_y
    
    vp1_x = b1.velocity_x - b1.angular_velocity * r1_y
    vp1_y = b1.velocity_y + b1.angular_velocity * r1_x
    
    vp2_x = b2.velocity_x - b2.angular_velocity * r2_y
    vp2_y = b2.velocity_y + b2.angular_velocity * r2_x
    
    vcp_x = vp2_x - vp1_x
    vcp_y = vp2_y - vp1_y
    
    v_n = vcp_x * n_x + vcp_y * n_y
    v_t = vcp_x * t_x + vcp_y * t_y
    
    if v_n > 0: 
        return
    
    # Process linear impulse scalars
    j_n = -(1 + RESTITUTION) * v_n / ((1/b1.mass) + (1/b2.mass))
    
    # Process tangential friction scalars transferring angular rotation metrics
    tang_denom = (1/b1.mass + 1/b2.mass) + ((r1_x**2 + r1_y**2)/b1.moment_of_inertia) + ((r2_x**2 + r2_y**2)/b2.moment_of_inertia)
    j_t = -FRICTION * v_t / tang_denom
    
    J_x = j_n * n_x + j_t * t_x
    J_y = j_n * n_y + j_t * t_y
    
    b1.velocity_x -= J_x / b1.mass
    b1.velocity_y -= J_y / b1.mass
    b2.velocity_x += J_x / b2.mass
    b2.velocity_y += J_y / b2.mass
    
    torque1 = r1_x * J_y - r1_y * J_x
    b1.angular_velocity