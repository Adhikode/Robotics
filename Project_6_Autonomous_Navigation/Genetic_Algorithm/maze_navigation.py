from controller import Robot

def run():
    # --- 1. Initialization ---
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    
    # Constants
    MAX_SPEED = 6.28
    BASE_SPEED = 3.0   # Cruising speed (approx 50% of max)
    
    # Tuning Parameters (Adjust these to fix oscillation!)
    TARGET_DISTANCE = 150.0  # Ideal sensor value (higher = closer to wall)
    KP = 0.01                # Proportional Gain: Lower this if robot wobbles
    
    # --- 2. Device Setup ---
    # Motors
    left_motor = robot.getDevice('left wheel motor')
    right_motor = robot.getDevice('right wheel motor')
    
    # Set motors to velocity control mode
    left_motor.setPosition(float('inf'))
    right_motor.setPosition(float('inf'))
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
    
    # Sensors (Enabling all 8 proximity sensors)
    ps = []
    for i in range(8):
        sensor_name = f'ps{i}'
        sensor = robot.getDevice(sensor_name)
        sensor.enable(timestep)
        ps.append(sensor)

    # --- 3. Main Control Loop ---
    while robot.step(timestep) != -1:
        # Read Sensors
        ps_values = [s.getValue() for s in ps]
        
        # Sensor mapping: 
        # ps0, ps7 = Front
        # ps2 = Right Side (Used for wall following)
        front_obstacle = ps_values[0] > 100 or ps_values[7] > 100
        right_wall_val = ps_values[2] 

        # --- Logic ---
        
        # Priority 1: Avoid crashing into front wall (Corner handling)
        if front_obstacle:
            # Turn Left sharply
            left_speed = -BASE_SPEED
            right_speed = BASE_SPEED
            
        # Priority 2: Follow Wall (Proportional Control)
        else:
            # Calculate Error: Difference between current distance and desired distance
            # Proximity sensors return HIGHER values when CLOSER
            error = right_wall_val - TARGET_DISTANCE
            
            # Calculate Correction (Proportional to error)
            correction = error * KP
            
            # Apply to wheels
            # If too close (error > 0), we want to turn LEFT (Left wheel slower)
            left_speed = BASE_SPEED - correction
            right_speed = BASE_SPEED + correction

        # --- 4. Actuation ---
        # Clamp speeds to stay within hardware limits
        left_speed = max(min(left_speed, MAX_SPEED), -MAX_SPEED)
        right_speed = max(min(right_speed, MAX_SPEED), -MAX_SPEED)
        
        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)

if __name__ == "__main__":
    run()