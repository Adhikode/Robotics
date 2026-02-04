"""
Evolutionary Braitenberg Supervisor
-----------------------------------------------
1. Runs a robot with a random brain (genome).
2. Calculates how well it followed the wall.
3. Resets the robot to the start.
4. Breeds the best brains and repeats.
"""

from controller import Supervisor
import random
import math

# --- CONFIGURATION ---
POPULATION_SIZE = 10     # Robots per generation
GENERATIONS = 20         # How many times to evolve
TIME_STEP = 32           # Matches default WorldInfo
MAX_DURATION = 1000      # How long (in steps) to let it run before resetting
MAX_SPEED = 6.28

# SENSITIVITY: 
# Webots prox sensors usually give ~60-80 for empty, >2000 for collision.
# We normalize so ~1000 is 1.0 (very close).
SENSOR_MAX = 2000.0 

class GeneticRobot:
    def __init__(self):
        self.robot = Supervisor()
        self.timestep = int(self.robot.getBasicTimeStep())
        
        # 1. SETUP SUPERVISOR (To Reset Position)
        self.robot_node = self.robot.getFromDef("EPUCK")
        if self.robot_node is None:
            print("ERROR: Set your Robot's DEF field to 'EPUCK' in the scene tree!")
            return
            
        self.trans_field = self.robot_node.getField("translation")
        self.rot_field = self.robot_node.getField("rotation")
        
        # Save starting position to reset later
        self.start_pos = self.trans_field.getSFVec3f()
        self.start_rot = self.rot_field.getSFRotation()
        
        # 2. SETUP DEVICES
        self.left_motor = self.robot.getDevice('left wheel motor')
        self.right_motor = self.robot.getDevice('right wheel motor')
        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)
        
        self.sensors = []
        for i in range(8):
            s = self.robot.getDevice(f'ps{i}')
            s.enable(self.timestep)
            self.sensors.append(s)

    def reset_position(self):
        """Teleport back to start and stop motors."""
        self.trans_field.setSFVec3f(self.start_pos)
        self.rot_field.setSFRotation(self.start_rot)
        self.left_motor.setVelocity(0)
        self.right_motor.setVelocity(0)
        self.robot.step(self.timestep) # Wait one step for physics to reset

    def run_simulation(self, genome):
        self.reset_position()
        
        fitness = 0
        step = 0
        
        # Run until crash or time limit
        while self.robot.step(self.timestep) != -1 and step < MAX_DURATION:
            
            # --- 1. READ SENSORS ---
            sensor_values = []
            for s in self.sensors:
                val = s.getValue()
                # Normalize: 0.0 (far) to 1.0 (touching)
                norm_val = min(val / SENSOR_MAX, 1.0)
                sensor_values.append(norm_val)

            max_sensor = max(sensor_values)
            
            # --- 2. CRASH CHECK ---
            # If too close (value > 0.9), it crashed. Stop this run.
            if max_sensor > 0.9: 
                fitness -= 200  # Big penalty for crashing
                break 

            # --- 3. CALCULATE MOTORS (The Brain) ---
            # Base speed (forward bias)
            left_speed = 0.5 * MAX_SPEED
            right_speed = 0.5 * MAX_SPEED
            
            # Apply Genes (Weights)
            for i in range(8):
                # Genome has 16 numbers: First 8 for Left Wheel, Next 8 for Right
                w_left = genome[i]
                w_right = genome[i + 8]
                
                left_speed  += w_left  * sensor_values[i] * MAX_SPEED
                right_speed += w_right * sensor_values[i] * MAX_SPEED
            
            # Clamp speeds to max
            left_speed = max(-MAX_SPEED, min(MAX_SPEED, left_speed))
            right_speed = max(-MAX_SPEED, min(MAX_SPEED, right_speed))
            
            self.left_motor.setVelocity(left_speed)
            self.right_motor.setVelocity(right_speed)
            
            # --- 4. CALCULATE FITNESS ---
            # We want: FAST speed, LOW spinning, NEAR wall.
            
            avg_speed = (left_speed + right_speed) / 2
            spin = abs(left_speed - right_speed)
            
            # Only reward if near a wall (sensor > 0.05)
            # This prevents it from just driving straight into open space forever.
            if max_sensor > 0.05:
                # Reward speed, penalize spinning
                step_score = avg_speed * (1.0 - (spin / (2 * MAX_SPEED)))
                if step_score > 0:
                    fitness += step_score
            
            step += 1
            
        return fitness

    def evolve(self):
        print("STARTING EVOLUTION SIMULATION 🧬")
        print("Tip: Use the Fast Forward button in Webots to speed this up!")
        
        # 1. Create Random Population
        population = []
        for _ in range(POPULATION_SIZE):
            # 16 random weights between -1.0 and 1.0
            dna = [random.uniform(-1, 1) for _ in range(16)]
            population.append(dna)

        best_overall_dna = []
        best_overall_score = -99999

        for gen in range(GENERATIONS):
            print(f"\n--- GENERATION {gen+1} ---")
            
            gen_results = []
            
            # Test every robot in this generation
            for i, dna in enumerate(population):
                score = self.run_simulation(dna)
                gen_results.append((score, dna))
                # Optional: Print every robot's score
                # print(f" Robot {i}: Fitness {score:.2f}")

            # Sort: Highest score first
            gen_results.sort(key=lambda x: x[0], reverse=True)
            
            best_gen_score = gen_results[0][0]
            best_gen_dna = gen_results[0][1]
            
            print(f" Best Fitness this Gen: {best_gen_score:.2f}")
            
            if best_gen_score > best_overall_score:
                best_overall_score = best_gen_score
                best_overall_dna = best_gen_dna
                print(" NEW BEST BRAIN FOUND!")

            # EVOLUTION: Create next generation
            new_pop = []
            
            # Elitism: Keep the single best robot unchanged
            new_pop.append(gen_results[0][1])
            
            # Breed the rest
            while len(new_pop) < POPULATION_SIZE:
                # Pick 2 parents from the top 50%
                top_half = gen_results[:len(gen_results)//2]
                parent_a = random.choice(top_half)[1]
                parent_b = random.choice(top_half)[1]
                
                # Crossover (Mix weights)
                split = random.randint(0, 15)
                child = parent_a[:split] + parent_b[split:]
                
                # Mutation (Random changes)
                if random.random() < 0.15: # 15% chance
                    idx = random.randint(0, 15)
                    child[idx] += random.uniform(-0.5, 0.5)
                
                new_pop.append(child)
            
            population = new_pop

        print("\n\nEVOLUTION COMPLETE")
        print("Copy this list into your final robot code:")
        print(best_overall_dna)
        
        # Run the best one forever to show off
        print("Running the best robot now...")
        while self.robot.step(self.timestep) != -1:
            self.run_simulation(best_overall_dna)

if __name__ == "__main__":
    ga_robot = GeneticRobot()
    ga_robot.evolve()

from controller import Supervisor
import random
import math

# --- CONFIGURATION ---
POPULATION_SIZE = 10     # Robots per generation
GENERATIONS = 20         # How many times to evolve
TIME_STEP = 32           # Matches default WorldInfo
MAX_DURATION = 1000      # How long (in steps) to let it run before resetting
MAX_SPEED = 6.28

# SENSITIVITY: 
# Webots prox sensors usually give ~60-80 for empty, >2000 for collision.
# We normalize so ~1000 is 1.0 (very close).
SENSOR_MAX = 2000.0 

class GeneticRobot:
    def __init__(self):
        self.robot = Supervisor()
        self.timestep = int(self.robot.getBasicTimeStep())
        
        # 1. SETUP SUPERVISOR (To Reset Position)
        self.robot_node = self.robot.getFromDef("EPUCK")
        if self.robot_node is None:
            print("ERROR: Set your Robot's DEF field to 'EPUCK' in the scene tree!")
            return
            
        self.trans_field = self.robot_node.getField("translation")
        self.rot_field = self.robot_node.getField("rotation")
        
        # Save starting position to reset later
        self.start_pos = self.trans_field.getSFVec3f()
        self.start_rot = self.rot_field.getSFRotation()
        
        # 2. SETUP DEVICES
        self.left_motor = self.robot.getDevice('left wheel motor')
        self.right_motor = self.robot.getDevice('right wheel motor')
        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)
        
        self.sensors = []
        for i in range(8):
            s = self.robot.getDevice(f'ps{i}')
            s.enable(self.timestep)
            self.sensors.append(s)

    def reset_position(self):
        """Teleport back to start and stop motors."""
        self.trans_field.setSFVec3f(self.start_pos)
        self.rot_field.setSFRotation(self.start_rot)
        self.left_motor.setVelocity(0)
        self.right_motor.setVelocity(0)
        self.robot.step(self.timestep) # Wait one step for physics to reset

    def run_simulation(self, genome):
        self.reset_position()
        
        fitness = 0
        step = 0
        
        # Run until crash or time limit
        while self.robot.step(self.timestep) != -1 and step < MAX_DURATION:
            
            # --- 1. READ SENSORS ---
            sensor_values = []
            for s in self.sensors:
                val = s.getValue()
                # Normalize: 0.0 (far) to 1.0 (touching)
                norm_val = min(val / SENSOR_MAX, 1.0)
                sensor_values.append(norm_val)

            max_sensor = max(sensor_values)
            
            # --- 2. CRASH CHECK ---
            # If too close (value > 0.9), it crashed. Stop this run.
            if max_sensor > 0.9: 
                fitness -= 200  # Big penalty for crashing
                break 

            # --- 3. CALCULATE MOTORS (The Brain) ---
            # Base speed (forward bias)
            left_speed = 0.5 * MAX_SPEED
            right_speed = 0.5 * MAX_SPEED
            
            # Apply Genes (Weights)
            for i in range(8):
                # Genome has 16 numbers: First 8 for Left Wheel, Next 8 for Right
                w_left = genome[i]
                w_right = genome[i + 8]
                
                left_speed  += w_left  * sensor_values[i] * MAX_SPEED
                right_speed += w_right * sensor_values[i] * MAX_SPEED
            
            # Clamp speeds to max
            left_speed = max(-MAX_SPEED, min(MAX_SPEED, left_speed))
            right_speed = max(-MAX_SPEED, min(MAX_SPEED, right_speed))
            
            self.left_motor.setVelocity(left_speed)
            self.right_motor.setVelocity(right_speed)
            
            # --- 4. CALCULATE FITNESS ---
            # We want: FAST speed, LOW spinning, NEAR wall.
            
            avg_speed = (left_speed + right_speed) / 2
            spin = abs(left_speed - right_speed)
            
            # Only reward if near a wall (sensor > 0.05)
            # This prevents it from just driving straight into open space forever.
            if max_sensor > 0.05:
                # Reward speed, penalize spinning
                step_score = avg_speed * (1.0 - (spin / (2 * MAX_SPEED)))
                if step_score > 0:
                    fitness += step_score
            
            step += 1
            
        return fitness

    def evolve(self):
        print("🧬 STARTING EVOLUTION SIMULATION 🧬")
        print("Tip: Use the Fast Forward button in Webots to speed this up!")
        
        # 1. Create Random Population
        population = []
        for _ in range(POPULATION_SIZE):
            # 16 random weights between -1.0 and 1.0
            dna = [random.uniform(-1, 1) for _ in range(16)]
            population.append(dna)

        best_overall_dna = []
        best_overall_score = -99999

        for gen in range(GENERATIONS):
            print(f"\n--- GENERATION {gen+1} ---")
            
            gen_results = []
            
            # Test every robot in this generation
            for i, dna in enumerate(population):
                score = self.run_simulation(dna)
                gen_results.append((score, dna))
                # Optional: Print every robot's score
                # print(f" Robot {i}: Fitness {score:.2f}")

            # Sort: Highest score first
            gen_results.sort(key=lambda x: x[0], reverse=True)
            
            best_gen_score = gen_results[0][0]
            best_gen_dna = gen_results[0][1]
            
            print(f" Best Fitness this Gen: {best_gen_score:.2f}")
            
            if best_gen_score > best_overall_score:
                best_overall_score = best_gen_score
                best_overall_dna = best_gen_dna
                print(" NEW BEST BRAIN FOUND!")

            # EVOLUTION: Create next generation
            new_pop = []
            
            # Elitism: Keep the single best robot unchanged
            new_pop.append(gen_results[0][1])
            
            # Breed the rest
            while len(new_pop) < POPULATION_SIZE:
                # Pick 2 parents from the top 50%
                top_half = gen_results[:len(gen_results)//2]
                parent_a = random.choice(top_half)[1]
                parent_b = random.choice(top_half)[1]
                
                # Crossover (Mix weights)
                split = random.randint(0, 15)
                child = parent_a[:split] + parent_b[split:]
                
                # Mutation (Random changes)
                if random.random() < 0.15: # 15% chance
                    idx = random.randint(0, 15)
                    child[idx] += random.uniform(-0.5, 0.5)
                
                new_pop.append(child)
            
            population = new_pop

        print("\n\nEVOLUTION COMPLETE")
        print("Copy this list into your final robot code:")
        print(best_overall_dna)
        
        # Run the best one forever to show off
        print("Running the best robot now...")
        while self.robot.step(self.timestep) != -1:
            self.run_simulation(best_overall_dna)

if __name__ == "__main__":
    ga_robot = GeneticRobot()
    ga_robot.evolve()