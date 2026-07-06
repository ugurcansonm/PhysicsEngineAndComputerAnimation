import pygame
import math
import numpy as np

# --- COLOR PALETTE ---
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)
RED = (255, 0, 0)

# --- DISPLAY CONFIGURATION ---
SCREEN_WIDTH = 700
SCREEN_HEIGHT = 500
BALL_SIZE = 25

# --- SYSTEM SPAWN SETTINGS ---
SPAWN_X = 100
SPAWN_Y = 100

class KinematicBall:
    """Stores vector spaces, topological steps, and rigid-body physical attributes."""
    def __init__(self):
        self.x = SPAWN_X
        self.y = SPAWN_Y
        self.radius = BALL_SIZE
        
        # Kinematic velocity vectors
        self.velocity_x = 4.0  
        self.velocity_y = 3.0
        
        # Rigid-body mechanics coefficients
        self.mass = 10.0     
        self.restitution = 0.9
        
        # Render layers state tracking
        self.color = WHITE
        self.collision_timer = 0 

# ==============================================
# DISCRETE COLLISION DETECTION PIPELINE
# ==============================================
def detect_collision(ball1, ball2):
    """Calculates spatial bounding intersections and parses local collision plane coordinates."""
    dx = ball2.x - ball1.x
    dy = ball2.y - ball1.y
    distance = math.hypot(dx, dy)
    
    if distance <= (ball1.radius + ball2.radius):
        # Local transformation plane angle
        angle = math.atan2(dy, dx)
        
        # Exact absolute coordinates mapping the contact intersection point
        collision_x = ball1.x + ball1.radius * math.cos(angle)
        collision_y = ball1.y + ball1.radius * math.sin(angle)
        
        return angle, (collision_x, collision_y)
    
    return None, None

# ==============================================
# MATRIX-OPTIMIZED ANGULAR MOMENTUM RESOLVER
# ==============================================
def calculate_post_collision_velocities(angle, m1, m2, restitution_coeff, v1, v2):
    """Resolves linear momentum distributions along localized 2D collision normal vectors."""
    c = np.cos(angle)
    s = np.sin(angle)
    
    # Forward rotation affine matrix
    R = np.array([
        [c, s],
        [-s, c]
    ])
    
    # Inverse / Transpose rotation array mapping spaces backward
    R_inv = np.array([
        [c, -s],
        [s, c]
    ])
    
    V1 = np.array(v1)
    V2 = np.array(v2)
    
    # Project initial linear velocity vectors into normal-tangent coordinates
    V1_rotated = R.dot(V1)
    V2_rotated = R.dot(V2)
    
    v1_normal = V1_rotated[0]
    v2_normal = V2_rotated[0]
    
    # Evaluate 1D impulse response dynamics equations
    v1_normal_new = ((m1 - restitution_coeff * m2) * v1_normal + (1 + restitution_coeff) * m2 * v2_normal) / (m1 + m2)
    v2_normal_new = ((1 + restitution_coeff) * m1 * v1_normal + (m2 - restitution_coeff * m1) * v2_normal) / (m1 + m2)
    
    # Reconstruct 2D transformation matrices preserving relative tangential paths
    V1_new_rotated = np.array([v1_normal_new, V1_rotated[1]])
    V2_new_rotated = np.array([v2_normal_new, V2_rotated[1]])
    
    # Remap normal-tangent coordinates back to global canvas space vectors
    V1_final = R_inv.dot(V1_new_rotated)
    V2_final = R_inv.dot(V2_new_rotated)
    
    return tuple(V1_final), tuple(V2_final)

# ==============================================
# AUXILIARY BUFFER SPATIAL CHECKS
# ==============================================
def verify_spawn_clearance(ball_list):
    """Checks localized spatial distributions to bypass safe boundaries overlap issues."""
    safe_distance = (BALL_SIZE * 2) + 10
    for b in ball_list:
        dist = math.hypot(b.x - SPAWN_X, b.y - SPAWN_Y)
        if dist < safe_distance:
            return False
    return True

# ==============================================
# RUN SIMULATION PIPELINE ENGINE
# ==============================================
def main():
    pygame.init()
    pygame.mixer.init() 

    try:
        hit_sound = pygame.mixer.Sound("boink.ogg")
        hit_sound.set_volume(0.2) 
    except (FileNotFoundError, pygame.error):
        print("[AUDIO WARNING] Audio stream channel mapping failed. Resource target missing.")
        hit_sound = None
        
    screen = pygame.display.set_