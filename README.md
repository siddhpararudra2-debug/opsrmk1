# 🚀 RPSR Mk 1 - Planetary Surface Rover

[![Robotics Platform](https://img.shields.io/badge/Platform-NASA%20JPL%20OSR%20%7C%20RPSR%20Mk%201-FF4800?style=for-the-badge&logo=nasa&logoColor=white)](https://github.com/siddhpararudra2-debug/rpsrmk1)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Iron%20%7C%20Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/)
[![Python](https://img.shields.io/badge/Python-3.8%20%7C%203.10%20%7C%203.11%20%7C%203.12-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![Three.js](https://img.shields.io/badge/3D%20Digital%20Twin-Three.js%20WebGL-00D2FF?style=for-the-badge&logo=three.js&logoColor=black)](https://threejs.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue?style=for-the-badge)](LICENSE.txt)

> **RPSR Mk 1 (Rudra's Planetary Surface Rover / Open Source Rover Mk 1)** is an advanced, full-stack open-source 6-wheel Martian exploration rover platform. Built upon the legendary NASA JPL Rocker-Bogie mechanical architecture, RPSR Mk 1 integrates a robust ROS 2 autonomy & kinematics stack, Gazebo 3D physics simulation with closed-loop odometry, an Android mobile teleoperation suite, and a cross-platform **Three.js Web 3D Mission Control & Digital Twin Station**.

---

## 🌟 Key Highlights & Features

* 🦿 **6-Wheel Rocker-Bogie Suspension**: Dynamic weight offloading with differential pivot allowing high obstacle climbing without losing ground contact on all 6 wheels.
* 🔄 **4-Corner Ackerman Steering & Rotate-In-Place**: Pure inverse kinematics engine calculating Instantaneous Center of Rotation (ICR), individual corner servo angles ($\theta_{FL}, \theta_{FR}, \theta_{BL}, \theta_{BR}$), and independent wheel velocities to eliminate tire scrubbing.
* 🤖 **Complete ROS 2 Stack**: Nodes for RoboClaw dual-channel motor drivers, PCA9685 16-channel PWM servo interface, INA260 battery & current telemetry, and joystick teleoperation (`teleop_twist_joy`).
* 🌐 **3D Web Mission Control & Digital Twin**: Real-time browser-based Martian 3D simulation with live HUD, dual virtual joysticks, 2D trajectory tracking canvas, and servo calibration dock.
* 🎮 **Mobile Teleoperation**: Native Android application for Bluetooth & WiFi rover remote control.
* 🧪 **Hardware Diagnostic Suite**: Full test scripts for RoboClaw serial motors, PCA9685 PWM servos, and INA260 I2C sensors with built-in `--mock` modes for offline simulation.

---

## 📁 Repository Structure

```
rpsrmk1/
├── 📂 open-source-rover/       # Mechanical CAD, Electrical Schematics, Assembly Guides & BOM
│   ├── mechanical/            # Rocker-bogie, body, corner servos, wheel drive assemblies
│   ├── electrical/            # Custom PCB gerbers, wiring harness, power distribution
│   ├── expansion/             # Mast, camera mounts, robotic arm expansions
│   └── parts_list/            # Complete Bill of Materials (COTS & GoBilda part numbers)
│
├── 📂 osr-rover-code/          # ROS 2 Autonomous Robot Software Stack
│   ├── ROS/
│   │   ├── osr_interfaces/    # Custom ROS 2 msg interfaces (CommandDrive, CommandCorner, Status)
│   │   ├── osr_control/       # Kinematics engine, Roboclaw drivers, PCA9685 servo control
│   │   ├── osr_bringup/       # Master launch files, parameter YAMLs, joystick teleop
│   │   └── osr_gazebo/        # URDF, 3D STL meshes, RViz2 visualizer, Gazebo simulation
│   └── scripts/               # Motor calibration, Roboclaw testing, mock utilities
│
├── 📂 mission_control/         # Interactive 3D Web Simulation & Mission Control Station
│   ├── rover_server.py        # Standalone Python simulation & telemetry server (20 Hz)
│   ├── index.html             # Futuristic Martian HUD & Teleoperation station
│   ├── app.js                 # Three.js 3D rover digital twin with rocker-bogie kinematics
│   └── style.css              # Glassmorphic dark UI design
│
└── 📂 osr-android-app/         # Official Android Mobile Controller Application
    └── app/                   # Bluetooth & WiFi teleoperation UI for Android devices
```

---

## 🚀 Quickstart Guides

### 1. Launch 3D Web Mission Control & Digital Twin

Run the full interactive 3D simulation with live kinematics, dual joysticks, 2D trajectory tracking, and battery telemetry on any OS (Windows / macOS / Linux) with **zero dependencies**:

```bash
# Start the mission control server
python mission_control/rover_server.py --port 8080
```

Open **[http://localhost:8080](http://localhost:8080)** in your browser!

* **Drive & Steer**: Use <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> or on-screen Virtual Joystick.
* **Spin In Place**: Use <kbd>Q</kbd> and <kbd>E</kbd>.
* **Emergency Stop**: Press <kbd>SPACE</kbd> or click the **E-STOP** button.
* **Modes**: Toggle between **Intuitive Mode** and **Pure Mathematical Mode**.

---

### 2. Run Hardware Diagnostic & Mock Tests

Test your Roboclaw motor controllers, PCA9685 servos, and INA260 power sensors offline or on the physical robot:

```bash
# Test Roboclaw motor driver communication (address 128, 129, or 130)
python osr-rover-code/scripts/roboclawtest.py 128 --mock

# Test Roboclaw motor movement ramp
python osr-rover-code/scripts/roboclaw_movemotor.py 128 --mock

# Calibrate corner servo pulse widths (channel 0-3)
python osr-rover-code/scripts/calibrate_servos.py 0 148 --mock

# Test INA260 battery sensor reading
python osr-rover-code/scripts/test_ina260.py --mock
```

---

### 3. Run Automated Kinematic Unit Tests

Run mathematical verification for 6-wheel Ackerman steering, Instantaneous Center of Rotation (ICR), and velocity distribution:

```bash
python -m pytest osr-rover-code/ROS/osr_control/test/test_kinematics.py
```

---

### 4. Running on the Physical Rover (Raspberry Pi + ROS 2)

On the Raspberry Pi 4 / 5 running Ubuntu 22.04 with ROS 2 Humble:

```bash
# 1. Build ROS 2 workspace
cd ~/osr_ws
colcon build --symlink-install
source install/setup.bash

# 2. Launch OSR Robot Stack
ros2 launch osr_bringup osr_launch.py enable_odometry:=true
```

---

### 5. Running Gazebo 3D Simulation (ROS 2)

```bash
# Launch full Gazebo physics world with closed-loop odometry
ros2 launch osr_gazebo empty_world.launch.py

# Launch RViz visualization
ros2 launch osr_gazebo rviz.launch.py
```

---

## 🛠️ Key Improvements & Fixes in RPSR Mk 1

1. **Closed-Loop Odometry Feedback in Gazebo**: Implemented `/joint_states` to `/drive_state` and `/corner_state` translation in `gazebo_command_adapter.py`, enabling closed-loop wheel odometry in Gazebo.
2. **ROS 2 Launch Compatibility**: Fixed `osr_launch.py` and `rviz.launch.py` parameter declarations and string whitespace issues.
3. **Multi-Node Crash Safety**: Guarded `get_node_names()` in `servo_control.py` and `pca_9685_interface.py` to prevent crashes across ROS 2 distributions.
4. **Mock Hardware Testing**: Added `--mock` simulation flags and dynamic path resolution to all diagnostic scripts in `scripts/`.
5. **Interactive 3D Digital Twin**: Created a full WebGL 3D mission control center with live kinematics, dual joystick controls, and power telemetry.

---

## 👥 Contributors & Acknowledgements

* **Rudra Siddhpara** ([@siddhpararudra2-debug](https://github.com/siddhpararudra2-debug)) — Project Lead, Architecture Integration, 3D Web Digital Twin, Simulation Bridges & Diagnostics.
* **NASA Jet Propulsion Laboratory (JPL)** — Original Open Source Rover (OSR) mechanical, electrical, and core software designs.
* **Open Source Rover Community** — Global community of robotics builders and contributors.

---

## 📜 License

This project is licensed under the Apache 2.0 License. See the [LICENSE.txt](LICENSE.txt) file for details.
