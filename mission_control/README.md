# 🚀 Mission Control & 3D Web Digital Twin Station

This directory contains the cross-platform **Three.js WebGL 3D Simulation, Telemetry Dashboard, and Teleoperation Station** for the **RPSR Mk 1 / NASA JPL Open Source Rover**.

---

## 🌟 Key Features

* **3D Articulated Digital Twin**: Built with Three.js WebGL, rendering the rover chassis, 4 corner steering servo knuckles, 6 motorized wheels, and Martian terrain.
* **Live Kinematics Engine**: Real-time Ackerman steering calculations, Instantaneous Center of Rotation (ICR), velocity scaling, and rotate-in-place mode.
* **Teleoperation Dock**: Dual on-screen virtual joysticks, keyboard controls (<kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd>, <kbd>Q</kbd><kbd>E</kbd>, <kbd>SPACE</kbd>), speed & steering sensitivity sliders, and E-Stop toggle.
* **Telemetry HUD**: INA260 battery voltage, current, and power gauges, 6 wheel velocities, and 2D dead-reckoning trajectory map.
* **Servo Calibration Controls**: Interactive sliders to test and calibrate center pulse widths for each corner servo channel (0 to 3).

---

## 🚀 How to Run

```bash
# Start the mission control server
python rover_server.py --port 8080
```

Open **[http://localhost:8080](http://localhost:8080)** in your browser!

---

## 👥 Contributors

* **Rudra Siddhpara** ([@siddhpararudra2-debug](https://github.com/siddhpararudra2-debug))
