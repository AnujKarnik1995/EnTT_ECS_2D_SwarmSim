# ROS2 EnTT Swarm Simulation

![Status](https://img.shields.io/badge/Status-Work_In_Progress-yellow)
![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue)
![License](https://img.shields.io/badge/License-MIT-green)

A high-performance 2D swarm simulation framework for warehouse logistics, built by interfacing **ROS2** nodes with the **EnTT** Entity Component System (ECS).

## About the Project

This project explores an architectural hybrid: combining the communication standard of ROS2 with the data-oriented design of EnTT.

**Why this architecture?**
Standard ROS2 simulations often rely on Object-Oriented patterns where every robot is a heavy node. By utilizing an ECS (EnTT), this project decouples data (Components) from behavior (Systems). This allows for:
* **Scalability:** Efficiently simulating large numbers of swarm agents with better cache locality.
* **Flexibility:** Interfacing a centralized high-speed simulation loop with distributed ROS2 tooling.

### Simulation Context
The simulation runs a swarm of robots in a warehouse setting. The agents are autonomous and manage two primary directives:
1.  **Tasking:** Performing pick and place operations within the warehouse.
2.  **Self-Preservation:** Monitoring internal charge levels and autonomously navigating to charging areas when batteries are low.

## Key Features

* **ECS-Based Architecture:** Uses EnTT for high-performance entity management.
* **Custom Navigation Primitives:** Custom implementation of tasking, path planning, and obstacle avoidance (no reliance on the Nav2 stack).
* **Resource Management:** Automated battery monitoring and recharging behavior.
* **RViz2 Integration:** Visualization of the 2D swarm and warehouse state using standard ROS2 visualization tools.

## Tech Stack

* **Language:** C++
* **Middleware:** ROS2 (Target: Jazzy Jalisco / Ubuntu 24.04)
* **ECS Framework:** EnTT
* **Visualization:** RViz2

## Installation

## Building the Project

## Usage

## License

Distributed under the MIT License. See `LICENSE` for more information.
