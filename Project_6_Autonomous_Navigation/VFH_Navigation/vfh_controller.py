from controller import Robot
import math
import matplotlib.pyplot as plt

# --- INITIALIZATION ---
robot = Robot()
timestep = int(robot.getBasicTimeStep())

left_motor = robot.getDevice('left wheel')
right_motor = robot.getDevice('right wheel')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0)
right_motor.setVelocity(0)

lidar = robot.getDevice('Sick LMS 291')
lidar.enable(timestep)
lidar.enablePointCloud()

gps = robot.getDevice('gps')
gps.enable(timestep)
compass = robot.getDevice('compass')
compass.enable(timestep)

robot.step(timestep)

# --- CAPTURE START ---
start_gps = gps.getValues()
start_x, start_y = start_gps[0], start_gps[1]

# --- HARDWARE ---
num_readings = lidar.getHorizontalResolution()
num_sectors = 21 
rays_per_sector = int(num_readings / num_sectors)
sector_angle = math.pi / num_sectors

# --- TUNING ---
MAX_SPEED = 5.0
GOAL_X = 0.0
GOAL_Y = 0.0
Kp = 3.0  
Kd = 1.0   
ALPHA = 0.2
SIDE_MARGIN = 0.6        
WALL_FOLLOW_GAIN = 15.0 

# --- MEMORY ---
prev_steering_error = 0.0
prev_left_speed = 0.0
prev_right_speed = 0.0
committed_side = 0 

# --- MAPPING ARRAYS ---
map_x = []
map_y = []
path_x = []
path_y = []

print("Starting navigation...")

while robot.step(timestep) != -1:
    range_image = lidar.getRangeImage()
    if not range_image: continue
    
    # --- CRITICAL FIX ---
    # We reverse FIRST. Now index 0 is RIGHT, index End is LEFT.
    range_image.reverse() 

    # --- 1. NAVIGATION ---
    gps_vals = gps.getValues()
    compass_vals = compass.getValues()
    cx, cy = gps_vals[0], gps_vals[1]
    current_heading = math.atan2(compass_vals[0], compass_vals[1])
    
    path_x.append(cx)
    path_y.append(cy)
    
    dx = GOAL_X - cx
    dy = GOAL_Y - cy
    dist_to_goal = math.sqrt(dx*dx + dy*dy)
    global_goal_angle = math.atan2(dy, dx)
    
    heading_error = global_goal_angle - current_heading
    while heading_error > math.pi: heading_error -= 2 * math.pi
    while heading_error < -math.pi: heading_error += 2 * math.pi
    
    offset = int(heading_error / sector_angle)
    desired_sector = 10 + offset
    if desired_sector < 0: desired_sector = 0
    if desired_sector > 20: desired_sector = 20

    if dist_to_goal < 0.5:
        left_motor.setVelocity(0)
        right_motor.setVelocity(0)
        print("GOAL REACHED!")
        break 

    # --- 1.5 MAPPING (FIXED) ---
    fov = lidar.getFov()
    
    # Since range_image is reversed: 0 is Right (-FOV/2)
    start_angle = -fov / 2 
    
    # We skip every 2 rays for speed (optional)
    for i in range(0, num_readings, 3): 
        r = range_image[i] # Use the reversed image!
        
        # Filter noise and "infinite" distances
        if r > 8.0 or r < 0.1: 
            continue
        
        # Calculate Angle
        # i=0 -> start_angle (-FOV/2) -> Right
        # i=Max -> end_angle (+FOV/2) -> Left
        ray_angle_local = start_angle + (i / num_readings) * fov
        
        # Add to Robot Heading
        global_angle = current_heading + ray_angle_local
        
        # Polar to Cartesian
        wall_x = cx + math.cos(global_angle) * r
        wall_y = cy + math.sin(global_angle) * r
        
        map_x.append(wall_x)
        map_y.append(wall_y)

    # --- 2. DANGER MAPPING ---
    raw_histogram = [0.0] * num_sectors
    min_dist_overall = 100.0
    for i in range(num_sectors):
        start = i * rays_per_sector
        end = start + rays_per_sector
        sector_rays = range_image[start : end]
        min_dist = min(sector_rays)
        if min_dist < min_dist_overall: min_dist_overall = min_dist
        danger = 0.0
        if min_dist < 2.5:
            danger = (1.0 - (min_dist / 2.5)) ** 2
        raw_histogram[i] = danger

    # --- 3. GAUSSIAN PADDING ---
    padded_histogram = [0.0] * num_sectors
    for i in range(num_sectors):
        v_self = raw_histogram[i] * 1.0
        v_L1 = raw_histogram[i-1] * 0.6 if i > 0 else 0.0
        v_R1 = raw_histogram[i+1] * 0.6 if i < num_sectors - 1 else 0.0
        v_L2 = raw_histogram[i-2] * 0.4 if i > 1 else 0.0
        v_R2 = raw_histogram[i+2] * 0.4 if i < num_sectors - 2 else 0.0
        padded_histogram[i] = max(v_self, v_L1, v_R1, v_L2, v_R2)

    # --- 4. COMMITMENT LOGIC ---
    front_danger = max(padded_histogram[8:13])
    if front_danger > 0.1:
        if committed_side == 0:
            left_danger_sum = sum(padded_histogram[0:10])
            right_danger_sum = sum(padded_histogram[11:21])
            if left_danger_sum < right_danger_sum:
                committed_side = -1 
            else:
                committed_side = 1  
    else:
        committed_side = 0 

    # --- 4.5 CORNER SAFETY ---
    if committed_side == 1: 
        left_side_rays = range_image[0 : int(num_readings/3)] 
        min_side_dist = min(left_side_rays)
        if min_side_dist < SIDE_MARGIN:
            push = int((SIDE_MARGIN - min_side_dist) * WALL_FOLLOW_GAIN)
            override_sector = 10 + push 
            if desired_sector < override_sector:
                desired_sector = override_sector
    elif committed_side == -1: 
        right_side_start = int(num_readings * (2/3))
        right_side_rays = range_image[right_side_start : num_readings]
        min_side_dist = min(right_side_rays)
        if min_side_dist < SIDE_MARGIN:
            push = int((SIDE_MARGIN - min_side_dist) * WALL_FOLLOW_GAIN)
            override_sector = 10 - push 
            if desired_sector > override_sector:
                desired_sector = override_sector

    # --- 5. COST FUNCTION ---
    best_sector = 10
    lowest_cost = 1000.0
    for i in range(num_sectors):
        obstacle_cost = padded_histogram[i] * 400.0
        target_cost = abs(i - desired_sector) * 1.5
        bias_cost = 0
        if committed_side == -1 and i > 10: bias_cost = 500.0
        elif committed_side == 1 and i < 10: bias_cost = 500.0
        total_cost = obstacle_cost + target_cost + bias_cost
        if total_cost < lowest_cost:
            lowest_cost = total_cost
            best_sector = i

    # --- 6. SPEED CONTROL ---
    approach_factor = min_dist_overall / 1.5 
    approach_factor = max(0.5, min(1.0, approach_factor))
    current_max_speed = MAX_SPEED * approach_factor

    # --- 7. CONTROL ---
    current_error = best_sector - 10.0
    delta_error = current_error - prev_steering_error
    turn_cmd = (current_error * Kp) + (delta_error * Kd)
    prev_steering_error = current_error
    
    target_left = current_max_speed - turn_cmd
    target_right = current_max_speed + turn_cmd
    max_req = max(abs(target_left), abs(target_right))
    if max_req > MAX_SPEED:
        scale = MAX_SPEED / max_req
        target_left *= scale
        target_right *= scale

    final_left = (target_left * ALPHA) + (prev_left_speed * (1.0 - ALPHA))
    final_right = (target_right * ALPHA) + (prev_right_speed * (1.0 - ALPHA))
    final_left = max(-10, min(10, final_left))
    final_right = max(-10, min(10, final_right))

    left_motor.setVelocity(final_left)
    right_motor.setVelocity(final_right)
    prev_left_speed = final_left
    prev_right_speed = final_right
    
# --- FINAL PLOTTING ---
print("Displaying Generated Map...")
plt.figure(figsize=(12, 10))
plt.scatter(map_x, map_y, s=1, c='black', label='Walls') 
plt.plot(path_x, path_y, 'b--', linewidth=2, label='Robot Path')
plt.scatter(start_x, start_y, c='green', s=150, marker='o', label='Start')
plt.scatter(GOAL_X, GOAL_Y, c='red', s=150, marker='x', label='Goal')
plt.axis('equal') 
plt.grid(True)
plt.legend()
plt.title("Robot Navigation & Mapping")
plt.show()