# ME625 Introduction to Robotics - Course Projects

A comprehensive collection of robotics projects completed during the ME625 Introduction to Robotics course at NJIT. This repository demonstrates core robotics concepts including robot kinematics, multi-robot systems, path planning, localization, and autonomous navigation.

## 📚 Table of Contents

| Project | Topic | Language |
|---------|-------|----------|
| [Project 1](#project-1-forward-kinematics) | Forward Kinematics | MATLAB |
| [Project 2](#project-2-inverse-kinematics) | Inverse Kinematics | MATLAB |
| [Project 3](#project-3-swarm-robotics) | Swarm Robotics | MATLAB |
| [Project 4](#project-4-a-path-planning) | A* Path Planning | MATLAB |
| [Project 5](#project-5-particle-filter-localization) | Particle Filter Localization | MATLAB |
| [Project 6](#project-6-autonomous-navigation) | Autonomous Navigation | Python/Webots |

---

## Project 1: Forward Kinematics

**Topic:** Product of Exponentials (PoE) for Robot Kinematics

Implementation of forward kinematics for a UR5 6-DOF robot arm using the modern Product of Exponentials formulation.

### Key Concepts
- **Twist Coordinates** - Representing joint axes using 6D twist vectors (ω, v)
- **Rodrigues' Formula** - Efficient computation of rotation matrices from axis-angle
- **Body Frame FK** - Computing end-effector pose from joint configuration

### Main Files
| File | Description |
|------|-------------|
| `run_1b.m` | Main script demonstrating FK with multiple robot poses |
| `twist2T.m` | Convert twist + angle to transformation matrix |
| `ForwardKinematics.m` | Compute end-effector pose from joint angles |
| `rodrigues.m` | Rodrigues' rotation formula implementation |
| `drawRobot.m` | 3D visualization of robot configuration |

### Usage
```matlab
% Run the main demonstration
run_1b
```

---

## Project 2: Inverse Kinematics

**Topic:** Newton-Raphson Iterative IK Solver

Implementation of inverse kinematics using iterative numerical methods with the Body Jacobian.

### Key Concepts
- **Newton-Raphson Method** - Iterative solver for nonlinear IK problem
- **Body Jacobian** - Relating joint velocities to end-effector twist
- **Warm-Start IK** - Using previous solution to prevent elbow flipping
- **Joint Velocity Analysis** - Computing velocities along trajectories

### Main Files
| File | Description |
|------|-------------|
| `run_c.m` | Main script with IK demonstrations and animations |
| `InverseKinematics.m` | Newton-Raphson IK solver |
| `makeBodyJacobian.m` | Compute Body frame Jacobian matrix |
| `getAdjointT.m` | Adjoint transformation computation |

### Features
- Reachability checking for target poses
- Smooth trajectory following between poses
- Joint velocity plotting

### Usage
```matlab
% Run the main demonstration
run_c
```

---

## Project 3: Swarm Robotics

**Topic:** Multi-Robot Simulation with Distributed Control

A simulator for multi-robot swarm systems implementing Braitenberg vehicle behaviors and inter-robot communication.

### Key Concepts
- **Braitenberg Vehicles** - Reactive robot behaviors using sensor-motor mappings
- **Distributed Communication** - Range-limited messaging between robots
- **Collision Avoidance** - Multi-robot collision detection and handling
- **Swarm Formations** - Various initial configurations for different behaviors

### Project Structure
```
Project_3_Swarm_Robotics/
├── run.m                    # Main simulation entry point
├── placeRobots_*.m          # Various robot configurations
├── Configuration/           # Simulation and robot parameters
├── Graphics/                # Visualization functions
├── Handlers/                # Communication & movement handlers
├── Helpers/                 # Utility functions
└── Robot/                   # Robot class and logic
```

### Available Configurations
- `placeRobots_1a.m` - Basic swarm
- `placeRobots_2a.m` to `2c.m` - Localization scenarios
- `placeRobots_3i.m` to `3iv.m` - Advanced formations

### Usage
```matlab
% Edit run.m to select a configuration, then:
run
```

---

## Project 4: A* Path Planning

**Topic:** Grid-Based Path Planning with Heuristic Search

Implementation of the A* search algorithm for finding optimal paths through maze environments.

### Key Concepts
- **A* Algorithm** - Optimal pathfinding with f(n) = g(n) + h(n)
- **Heuristic Function** - Euclidean distance to goal
- **8-Connected Grid** - Diagonal movement with √2 cost
- **Cost Maps** - Handling terrain with variable traversal costs

### Main Files
| File | Description |
|------|-------------|
| `run.m` | Main script to run pathfinding |
| `Astar.m` | A* algorithm implementation |
| `heuristic.m` | Heuristic function (Euclidean distance) |
| `loadMaze.m` | Load maze configurations |
| `drawMaze.m` / `drawBox.m` | Visualization functions |

### Sample Results
The `images/` folder contains visualizations of A* finding paths through various mazes.

### Usage
```matlab
% Run pathfinding demonstration
run
```

---

## Project 5: Particle Filter Localization

**Topic:** Monte Carlo Localization for Mobile Robots

Implementation of a particle filter for robot localization using landmark measurements.

### Key Concepts
- **Particle Filter** - Monte Carlo approach to probabilistic localization
- **Motion Model** - Predicting particle positions from drive commands
- **Sensor Model** - Weighting particles based on landmark measurements
- **Low-Variance Resampling** - Efficient particle selection

### Main Files
| File | Description |
|------|-------------|
| `run_particle.m` | Main localization simulation |
| `moveParticles.m` | Motion model - propagate particles |
| `particleMeasurementComparison.m` | Sensor model - compute weights |
| `particleCollapseToPose.m` | Estimate pose from particle cloud |
| `landmarks.m` | Landmark positions |

### Data Files
- `ground_truth.mat` - Robot ground truth trajectory
- `command_drive.mat` - Drive commands for simulation

### Features
- Real-time visualization of particle cloud convergence
- Position error and spread tracking
- Configurable particle count and keep ratio

### Usage
```matlab
% Run localization simulation
run_particle
```

---

## Project 6: Autonomous Navigation

**Topic:** Evolutionary Robotics & Obstacle Avoidance in Webots

Two approaches to autonomous robot navigation in the Webots simulator:

### 6.1 Genetic Algorithm Controller

Evolving neural network weights for wall-following behavior using genetic algorithms.

**Key Concepts:**
- **Evolutionary Robotics** - Evolving robot controllers through simulation
- **Fitness Function** - Rewarding speed and wall-following, penalizing collisions
- **Genetic Operators** - Selection, crossover, and mutation
- **Braitenberg-style Network** - Sensor-to-motor weight mappings

**Main Files:**
| File | Description |
|------|-------------|
| `evolutionary_supervisor.py` | GA training loop with fitness evaluation |
| `maze_navigation.py` | Wall-following with proportional control |

### 6.2 VFH Navigation

Vector Field Histogram (VFH) obstacle avoidance with LIDAR sensing.

**Key Concepts:**
- **VFH Algorithm** - Polar histogram for obstacle representation
- **LIDAR Processing** - Converting range data to obstacle map
- **Goal-Directed Navigation** - Balancing obstacle avoidance with goal-seeking
- **Commitment Logic** - Consistent path selection around obstacles

**Main Files:**
| File | Description |
|------|-------------|
| `vfh_controller.py` | Full VFH implementation with LIDAR mapping |

**Features:**
- Real-time obstacle mapping
- PD control for smooth steering
- Dynamic speed adjustment based on obstacle proximity

### Requirements
- [Webots](https://cyberbotics.com/) robot simulator
- Python 3.x with matplotlib

---

## 🛠️ Technologies Used

| Tool | Purpose |
|------|---------|
| **MATLAB** | Kinematics, path planning, localization algorithms |
| **Python** | Webots robot controllers |
| **Webots** | 3D robot simulation environment |

---

## 📁 Repository Structure

```
ME625-Introduction-to-Robotics/
├── README.md
├── Project_1_Forward_Kinematics/     # 25 MATLAB files
├── Project_2_Inverse_Kinematics/     # 30 MATLAB files  
├── Project_3_Swarm_Robotics/         # Multi-folder MATLAB project
├── Project_4_Path_Planning/          # A* with visualization images
├── Project_5_Particle_Filter_Localization/  # Particle filter with data
└── Project_6_Autonomous_Navigation/  # Python/Webots controllers
    ├── Genetic_Algorithm/
    └── VFH_Navigation/
```

---

## 👤 Author

**Niraj Adhikari**  
PhD Student, NJIT  
Course: ME625 - Introduction to Robotics (Fall 2025)

---

## 📝 License

This project is for educational purposes as part of graduate coursework at NJIT.
