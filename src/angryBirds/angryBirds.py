import pygame
import math
import random
import os

# --- COLOR PALETTE ---
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)
YELLOW = (255, 255, 0)
GREEN = (0, 255, 0)
RED = (255, 0, 0)
SKY_BLUE = (135, 206, 235)
DARK_NAVY = (0, 0, 128)

# --- GLOBAL RENDERING PARAMETERS ---
SCREEN_WIDTH = 800
SCREEN_HEIGHT = 600

# --- PHYSICS PHYSICS ENGINE COEFFICIENTS ---
GRAVITY = 0.2          
RESTITUTION = 0.5      
FRICTION = 0.8         
GROUND_FRICTION = 0.95 

ASSETS_DIR = "assets"

def load_image(filename, scale=None):
    """Safely extracts sprite resources and processes scaling transforms."""
    path = os.path.join(ASSETS_DIR, filename)
    try:
        img = pygame.image.load(path).convert_alpha()
        if scale:
            img = pygame.transform.scale(img, scale)
        return img
    except Exception as e:
        print(f"[ASSET EXCEPTION] Micro-resource missing: {filename}. Details: {e}")
        return None

def load_sound(filename):
    """Safely binds peripheral sound effects to native workspace channels."""
    path = os.path.join(ASSETS_DIR, filename)
    try:
        return pygame.mixer.Sound(path)
    except Exception as e:
        return None

def draw_dotted_circle(surface, color, center, radius, dots=24):
    """Renders a structural dotted boundary loop mapping localized bounding spaces."""
    for i in range(dots):
        angle = i * (2 * math.pi / dots)
        x = center[0] + radius * math.cos(angle)
        y = center[1] + radius * math.sin(angle)
        pygame.draw.circle(surface, color, (int(x), int(y)), 2)

class PhysicsBall:
    """Rigid-body spherical node executing real-time kinematic calculations."""
    def __init__(self, x, y, radius, obj_type="rock", image=None):
        self.x = x
        self.y = y
        self.radius = radius
        self.obj_type = obj_type 
        
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.angle = 0.0
        self.angular_velocity = 0.0 
        
        # Non-projectile components default to a passive resting engine state
        self.sleeping = (obj_type != "bird") 
        
        if self.obj_type == "bird":
            self.mass = 20.0
        elif self.obj_type == "rock":
            self.mass = 30.0
            
        self.moment_of_inertia = 0.5 * self.mass * (self.radius ** 2)
        
        self.image = None
        if image:
            dim = int(self.radius * 2)
            self.image = pygame.transform.scale(image, (dim, dim))

    def draw(self, screen, font):
        """Processes affine rotation matrices and maps diagnostics layer outputs."""
        if self.image:
            rotated_image = pygame.transform.rotate(self.image, math.degrees(-self.angle))
            rect = rotated_image.get_rect(center=(int(self.x), int(self.y)))
            screen.blit(rotated_image, rect)
            
        # Draw dynamic bounding boxes
        draw_dotted_circle(screen, RED, (int(self.x), int(self.y)), int(self.radius))
        
        # Display heading orientation vector
        line_end_x = self.x + self.radius * math.cos(self.angle)
        line_end_y = self.y + self.radius * math.sin(self.angle)
        pygame.draw.line(screen, DARK_NAVY, (int(self.x), int(self.y)), (int(line_end_x), int(line_end_y)), 4)
        
        mass_text = font.render(f"{int(self.mass)}kg", True, BLACK)
        mass_shadow = font.render(f"{int(self.mass)}kg", True, WHITE)
        screen.blit(mass_shadow, (int(self.x) + 12, int(self.y) - 20))
        screen.blit(mass_text, (int(self.x) + 10, int(self.y) - 22))

def resolve_rigid_collision(b1, b2, angle):
    """Applies impulse forces to calculate momentum vectors post-collision."""
    b1.sleeping = False
    b2.sleeping = False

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
        
    j_n = -(1 + RESTITUTION) * v_n / ((1/b1.mass) + (1/b2.mass))
    
    tang_denom = (1/b1.mass + 1/b2.mass) + ((r1_x**2 + r1_y**2)/b1.moment_of_inertia) + ((r2_x**2 + r2_y**2)/b2.moment_of_inertia)
    j_t = -FRICTION * v_t / tang_denom
    
    J_x = j_n * n_x + j_t * t_x
    J_y = j_n * n_y + j_t * t_y
    
    b1.velocity_x -= J_x / b1.mass
    b1.velocity_y -= J_y / b1.mass
    b2.velocity_x += J_x / b2.mass
    b2.velocity_y += J_y / b2.mass
    
    torque1 = r1_x * J_y - r1_y * J_x
    b1.angular_velocity -= torque1 / b1.moment_of_inertia
    
    torque2 = r2_x * J_y - r2_y * J_x
    b2.angular_velocity += torque2 / b2.moment_of_inertia

def run_simulation():
    """Initializes and runs the main 2D physics simulation pipeline execution loop."""
    pygame.init()
    screen = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))
    pygame.display.set_caption("2D Rigid-Body Physics Engine Simulator")
    
    pygame.mixer.init()
    pygame.font.init()

    font_ui = pygame.font.SysFont(None, 24, bold=True)
    font_ball = pygame.font.SysFont(None, 16, bold=True)

    bg_image = load_image("background.png", (SCREEN_WIDTH, SCREEN_HEIGHT))
    bird_img = load_image("red_sprite_small.png")
    rock_img = load_image("rock.png")
    
    launch_sound = load_sound("voyyy.ogg")
    hit_sound = load_sound("boink.ogg")

    clock = pygame.time.Clock()
    
    # Static level launch parameters
    SLING_X, SLING_Y = 150, 380  
    floor_level = SCREEN_HEIGHT - 100 
    r = 20 

    def initialize_scene():
        """Helper to safely instantiate tracking objects and structures."""
        nodes = []
        # Procedural rock triangle array positioning bounds setup
        for row in range(3):
            for col in range(3 - row):
                tx = 550 + col * (r * 2.1) + row * r
                ty = floor_level - r - row * (r * 2.1)
                nodes.append(PhysicsBall(tx, ty, r, obj_type="rock", image=rock_img))
                
        projectile = PhysicsBall(SLING_X, SLING_Y, 18, obj_type="bird", image=bird_img)
        nodes.append(projectile)
        return nodes, projectile

    ball_list, bird = initialize_scene()

    is_pulling = False
    bird_launched = False
    max_pull = 150 
    
    running = True
    while running:
        mouse_x, mouse_y = pygame.mouse.get_pos()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
                
            elif event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 1 and not bird_launched:
                    dist = math.hypot(mouse_x - bird.x, mouse_y - bird.y)
                    if dist < bird.radius + 30:
                        is_pulling = True
                        
            elif event.type == pygame.MOUSEBUTTONUP:
                if event.button == 1 and is_pulling:
                    is_pulling = False
                    bird_launched = True
                    bird.sleeping = False 
                    
                    dx = SLING_X - bird.x
                    dy = SLING_Y - bird.y
                    
                    power_multiplier = 0.15 
                    bird.velocity_x = dx * power_multiplier
                    bird.velocity_y = dy * power_multiplier
                    bird.angular_velocity = random.uniform(0.02, 0.05)
                    
                    if launch_sound: 
                        launch_sound.play()
            
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_r:
                    # Clean reset state triggers without leaking standard thread stacks
                    ball_list, bird = initialize_scene()
                    is_pulling = False
                    bird_launched = False

        # --- Aiming Control Interface ---
        aim_angle = 0
        pull_mag = 0
        
        if not bird_launched:
            bird.velocity_x = 0.0
            bird.velocity_y = 0.0
            bird.angular_velocity = 0.0
            
            if is_pulling:
                dx = SLING_X - mouse_x
                dy = SLING_Y - mouse_y
                aim_angle = math.atan2(dy, dx)
                
                raw_pull = math.hypot(dx, dy)
                pull_mag = min(raw_pull, max_pull)
                
                bird.x = SLING_X - math.cos(aim_angle) * pull_mag
                bird.y = SLING_Y - math.sin(aim_angle) * pull_mag
            else:
                bird.x = SLING_X
                bird.y = SLING_Y

        # --- Real-Time Kinematics Framework Updates ---
        total_linear_ke = 0.0
        total_angular_ke = 0.0
        
        for ball in ball_list:
            if not ball.sleeping:
                ball.velocity_y += GRAVITY
                
                # Apply localized drag coefficient forces
                ball.velocity_x *= 0.999
                ball.velocity_y *= 0.999
                ball.angular_velocity *= 0.995
                
                if abs(ball.velocity_x) < 0.05: ball.velocity_x = 0.0
                if abs(ball.velocity_y) < 0.05: ball.velocity_y = 0.0
                if abs(ball.angular_velocity) < 0.01: ball.angular_velocity = 0.0
                
                ball.x += ball.velocity_x
                ball.y += ball.velocity_y
                ball.angle += ball.angular_velocity 
                
            v_squared = ball.velocity_x**2 + ball.velocity_y**2
            lin_ke = 0.5 * ball.mass * v_squared
            ang_ke = 0.5 * ball.moment_of_inertia * (ball.angular_velocity**2)
            
            if lin_ke > 1.0: total_linear_ke += lin_ke
            if ang_ke > 1.0: total_angular_ke += ang_ke

        total_system_ke = total_linear_ke + total_angular_ke

        # --- Bounds Constraints & Environment Collision ---
        for ball in ball_list:
            if ball.sleeping: 
                continue
            
            if ball.y > floor_level - ball.radius:
                ball.y = floor_level - ball.radius
                ball.velocity_y *= -RESTITUTION
                ball.velocity_x *= GROUND_FRICTION 
                ball.angular_velocity *= GROUND_FRICTION
                
            if ball.x > SCREEN_WIDTH - ball.radius:
                ball.x = SCREEN_WIDTH - ball.radius
                ball.velocity_x *= -RESTITUTION
            elif ball.x < ball.radius:
                ball.x = ball.radius
                ball.velocity_x *= -RESTITUTION

        # --- Node-to-Node Precision Intersections ---
        for i in range(len(ball_list)):
            for j in range(i + 1, len(ball_list)):
                b1 = ball_list[i]
                b2 = ball_list[j]
                
                if abs(b1.x - b2.x) > (b1.radius + b2.radius) or abs(b1.y - b2.y) > (b1.radius + b2.radius):
                    continue

                cdx, cdy = b2.x - b1.x, b2.y - b1.y
                dist = math.hypot(cdx, cdy)
                
                if dist <= (b1.radius + b2.radius):
                    if dist == 0: dist = 0.1
                    
                    rel_vel = math.hypot(b1.velocity_x - b2.velocity_x, b1.velocity_y - b2.velocity_y)
                    if hit_sound and rel_vel > 2.0:
                        hit_sound.play()
                        
                    overlap = (b1.radius + b2.radius) - dist
                    b1.x -= (cdx / dist) * (overlap / 2)
                    b1.y -= (cdy / dist) * (overlap / 2)
                    b2.x += (cdx / dist) * (overlap / 2)
                    b2.y += (cdy / dist) * (overlap / 2)

                    col_angle = math.atan2(cdy, cdx)
                    resolve_rigid_collision(b1, b2, col_angle)

        # --- Graphics Overlay Rendering ---
        if bg_image:
            screen.blit(bg_image, (0, 0))
        else:
            screen.fill(SKY_BLUE) 

        if is_pulling:
            end_line_x = bird.x + math.cos(aim_angle) * (pull_mag * 3)
            end_line_y = bird.y + math.sin(aim_angle) * (pull_mag * 3)
            pygame.draw.line(screen, DARK_NAVY, (int(bird.x), int(bird.y)), (int(end_line_x), int(end_line_y)), 3)
            
            # Draw standard projection vector arrowhead
            arrow_size = 15
            angle1 = aim_angle + math.pi - 0.4
            angle2 = aim_angle + math.pi + 0.4
            pt1 = (end_line_x + math.cos(angle1) * arrow_size, end_line_y + math.sin(angle1) * arrow_size)
            pt2 = (end_line_x + math.cos(angle2) * arrow_size, end_line_y + math.sin(angle2) * arrow_size)
            pygame.draw.polygon(screen, DARK_NAVY, [(end_line_x, end_line_y), pt1, pt2])

        for ball in ball_list:
            ball.draw(screen, font_ball)

        # --- Heads-Up Display UI Overlays ---
        def draw_ui_overlay(text, color, x, y):
            surf = font_ui.render(text, True, color)
            shadow = font_ui.render(text, True, BLACK)
            screen.blit(shadow, (x+2, y+2))
            screen.blit(surf, (x, y))

        if is_pulling:
            aim_deg = int(math.degrees(aim_angle))
            mag_int = int(pull_mag)
            draw_ui_overlay(f"Vector Launch Angle: {aim_deg} deg | Force Magnitude: {mag_int}", YELLOW, 20, 20)
            
        draw_ui_overlay(f"Linear Kinetic Energy: {int(total_linear_ke)} J", WHITE, 20, 50)
        draw_ui_overlay(f"Angular Kinetic Energy: {int(total_angular_ke)} J", WHITE, 20, 80)
        draw_ui_overlay(f"Total Combined KE: {int(total_system_ke)} J", YELLOW, 20, 110)
            
        draw_ui_overlay("Press 'R' to Reset System", WHITE, SCREEN_WIDTH - 240, 20)

        clock.tick(60)
        pygame.display.flip()

    pygame.quit()

if __name__ == "__main__":
    run_simulation()