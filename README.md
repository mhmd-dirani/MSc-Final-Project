# MSc Final Project: Multi-Robot Path Planning, Coordination & Voice Control

## Overview

This project is a Python-based multi-robot simulation platform for path planning, obstacle avoidance, robot coordination, and natural language voice control. It integrates A* path planning, dynamic obstacle detection, robot-to-robot cooperation, and a voice-driven interface powered by GPT. The system is modular, extensible, and supports visualization and export of grid maps.

---

## Directory Structure

```
MSc-FInal-Project/
├── sim_app/                # Main simulation and control code
│   ├── __init__.py
│   ├── astar.py            # A* path planning (see reference below)
│   ├── astar_env.py        # Grid and environment utilities
│   ├── check_nearest_robot.py # Find nearest robot to a location
│   ├── Final_Map.npz       # Saved occupancy grid
│   ├── free_grids.txt      # Exported free grid cells
│   ├── occupied_grids.txt  # Exported occupied grid cells
│   ├── LLM.py              # Voice-driven command interface (GPT-powered)
│   ├── main.py             # Simulation entry point
│   ├── map_builder.py      # Occupancy grid construction
│   ├── npz_grid_viewer_astar.html # Interactive grid viewer
│   ├── obstacle_awareness.py # Obstacle detection and direction logic
│   ├── path_executor.py    # Path execution and parking logic
│   ├── robot_controller.py # Robot movement and control
│   ├── robot_motion.py     # Low-level robot motion commands
│   ├── robots_awareness.py # Robot cooperation and parking
│   ├── sensor_fetch.py     # Sensor data interface
│   ├── shared.py           # Shared state/configuration
│   ├── sim_client.py       # Simulation client interface
│   └── __pycache__/        # Compiled Python files
├── RemoteApi/              # Remote API scripts for simulation
├── Media/                  # Testing Images and Videos
├── Literatures/            # Reference papers and documentation
├── Reports/                # Project reports and appendices
│   ├── Appendices/
│   ├── FPR/
│   ├── IPR/
├── scenes/                 # Simulation scenes
```

---

## Key Features

- **A* Path Planning:** Fast, grid-based planning for multiple robots.
- **Dynamic Obstacle Avoidance:** Real-time detection of static and moving obstacles, including other robots.
- **Robot Cooperation:** Robots can request others to clear paths and park in validated free spots.
- **Voice Command Interface:** Control and query robots using natural language (speech-to-text + GPT).
- **Status & Position Queries:** Ask for robot status, force stop, go home, current position, and nearest robot.
- **Grid Export & Visualization:** Export free/occupied grid cells and view them interactively in HTML.
- **Modular Design:** Each major function is in a dedicated module for clarity and extensibility.

---

## How to Run

1. **Run the main simulation:**
   ```bash
   python -m sim_app.main
   ```

2. **Use the voice interface:**
   ```bash
   python -m sim_app.LLM
   ```

---

## Supported Voice Commands

- **Move a robot:**  
  `"Rob1 go to Meetings Table"`
- **Ask status:**  
  `"What is the status of Rob2?"`
- **Force stop:**  
  `"Stop Rob1"`
- **Go home:**  
  `"Rob0 go home"`
- **Ask position:**  
  `"Where is Rob2?"`
- **Nearest robot:**  
  `"Who is the nearest robot to Rack 1?"`
- **Obstacle actions:**  
  `"Continue"`, `"Wait"`, `"Abort"`, `"Set a new goal to Rack B for Rob1"`

---

## Requirements

- Python 3.10+
- `numpy`
- `speech_recognition`
- `pyttsx3`
- `openai`
- `python-dotenv`

- Microphone for voice commands
- OpenAI API key (in `.env`, not tracked by git)
- CoppeliaSim or compatible simulation environment

---


## Author

**Mohamad Dirani**  
MSc Robotics and Artificial Intelligence  
University of Hertfordshire  
GitHub: [@mohamaddirani](https://github.com/mohamaddirani)

---

## Security

- **Do NOT commit your `.env` file or API keys.**  
  `.env` is listed in `.gitignore` and must remain untracked.

---