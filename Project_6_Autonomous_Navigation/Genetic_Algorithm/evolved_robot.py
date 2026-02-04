"""
Final Evolved Robot Controller
------------------------------
Runs the E-Puck using the best weights found by the Genetic Algorithm.
Includes a 'cleanup' step to remove evolutionary noise.
"""

from controller import Robot

# --- 1. PASTE YOUR EVOLVED GENOME HERE ---
# (Left Motor Weights first, then Right Motor Weights)
genome = [
    0.65, 0.05, 0.52, 0.02, 0.88, 0.72, 0.04, -0.85,  # Left Motor (ps0-ps7)
    0.81, -0.80, 0.83, -0.64, -0.99, 0.78, 0.53, 0.40 # Right Motor (ps0-ps7)
]

# --- 2. CLEANUP FILTER (Manual Override) ---
# Since we only follow the Left Wall, sensors on the Right (ps0-ps2) 
# and Rear (ps3-ps4) should be 0 to prevent "ghost" movements.
# We KEEP ps5 (Left Side), ps6 (Front Left), and ps7 (Front).

# Indices to zero out (0-4 are Right/Rear sensors)
ignore_indices = [0, 1, 2, 3, 4] 

for i in ignore_indices:
    genome[i] = 0.0      # Zero out Left Motor weight
    genome[i + 8] = 0.0  # Zero out Right Motor weight

# --- ROBOT SETUP ---
robot = Robot()
timestep = int(robot.getBasicTimeStep())
MAX_SPEED = 6.28
SENSOR_MAX = 2000.0  # Match the value used in training!

# Enable Motors
left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0)
right_motor.setVelocity(0)

# Enable Sensors
sensors = []
for i in range(8):
    s = robot.getDevice(f'ps{i}')
    s.enable(timestep)
    sensors.append(s)

print("Starting Evolved Wall Follower...")
print("Cleaned Weights:", genome)

# --- MAIN LOOP ---
while robot.step(timestep) != -1:
    
    # 1. Read Sensors
    sensor_values = []
    for s in sensors:
        val = s.getValue()
        # Normalize (0.0 to 1.0)
        norm_val = min(val / SENSOR_MAX, 1.0) 
        sensor_values.append(norm_val)

    # 2. Calculate Speeds (Braitenberg Style)
    # Start with a forward bias (half speed)
    left_speed = 0.5 * MAX_SPEED
    right_speed = 0.5 * MAX_SPEED
    
    for i in range(8):
        # Get learned weights from our list
        w_left = genome[i]
        w_right = genome[i + 8]
        
        # Modify speed based on sensor reading
        left_speed  += w_left  * sensor_values[i] * MAX_SPEED
        right_speed += w_right * sensor_values[i] * MAX_SPEED

    # 3. Clamp and Set
    left_speed = max(-MAX_SPEED, min(MAX_SPEED, left_speed))
    right_speed = max(-MAX_SPEED, min(MAX_SPEED, right_speed))
    
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)