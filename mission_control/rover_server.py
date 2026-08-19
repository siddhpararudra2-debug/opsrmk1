#!/usr/bin/env python3
"""NASA JPL Open Source Rover - Web Mission Control & Simulation Server.

Provides real-time kinematic calculations, telemetry simulation,
WebSocket / REST endpoints, and web UI hosting for the OSR platform.
"""

from __future__ import annotations

import argparse
import http.server
import json
import math
import os
import socketserver
import sys
import threading
import time
from dataclasses import asdict, dataclass

# Add osr_control package to Python path for shared kinematics
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OSR_CONTROL_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..', 'osr-rover-code', 'ROS', 'osr_control', 'osr_control'))
if OSR_CONTROL_DIR not in sys.path:
    sys.path.insert(0, OSR_CONTROL_DIR)

try:
    from kinematics import CornerCommand, DriveCommand, RoverDimensions, RoverKinematics
except ImportError:
    # Standalone fallback definition if package not found
    @dataclass(frozen=True)
    class RoverDimensions:
        d1: float = 0.177
        d2: float = 0.310
        d3: float = 0.274
        d4: float = 0.253
        wheel_radius: float = 0.075

    @dataclass(frozen=True)
    class DriveCommand:
        left_front_vel: float = 0.0
        left_middle_vel: float = 0.0
        left_back_vel: float = 0.0
        right_front_vel: float = 0.0
        right_middle_vel: float = 0.0
        right_back_vel: float = 0.0

    @dataclass(frozen=True)
    class CornerCommand:
        left_front_pos: float = 0.0
        left_back_pos: float = 0.0
        right_front_pos: float = 0.0
        right_back_pos: float = 0.0

    class RoverKinematics:
        def __init__(self, dimensions: RoverDimensions, min_radius: float = 0.45, max_radius: float = 6.4, drive_no_load_rpm: float = 223.0):
            self.dimensions = dimensions
            self.min_radius = min_radius
            self.max_radius = max_radius
            self.max_vel = dimensions.wheel_radius * drive_no_load_rpm / 60.0 * 2.0 * math.pi
            self.d1 = dimensions.d1
            self.d2 = dimensions.d2
            self.d3 = dimensions.d3
            self.d4 = dimensions.d4
            self.wheel_radius = dimensions.wheel_radius

        def twist_to_turning_radius(self, linear_x: float, angular_z: float, intuitive_mode: bool = False) -> float:
            try:
                if intuitive_mode and linear_x < 0:
                    radius = linear_x / -angular_z
                else:
                    radius = linear_x / angular_z
            except ZeroDivisionError:
                return float("inf")
            if radius == 0:
                if not intuitive_mode or angular_z == 0:
                    return self.max_radius
                radius = self.min_radius * self.max_vel / angular_z
            if radius > 0:
                return max(self.min_radius, min(self.max_radius, radius))
            return max(-self.max_radius, min(-self.min_radius, radius))

        def calculate_corner_positions(self, radius: float) -> CornerCommand:
            if abs(radius) >= self.max_radius:
                return CornerCommand()
            theta_front_closest = math.atan2(self.d3, abs(radius) - self.d1)
            theta_front_farthest = math.atan2(self.d3, abs(radius) + self.d1)
            if radius > 0:
                return CornerCommand(-theta_front_closest, theta_front_closest, -theta_front_farthest, theta_front_farthest)
            return CornerCommand(theta_front_farthest, -theta_front_farthest, theta_front_closest, -theta_front_closest)

        def calculate_drive_velocities(self, speed: float, current_radius: float) -> DriveCommand:
            speed = max(-self.max_vel, min(self.max_vel, speed))
            if speed == 0:
                return DriveCommand()
            if abs(current_radius) >= self.max_radius:
                omega = speed / self.wheel_radius
                return DriveCommand(omega, omega, omega, -omega, -omega, -omega)
            radius = abs(current_radius)
            ang_vel_center = float(speed) / radius
            vel_mid_c = (radius - self.d4) * ang_vel_center
            vel_corn_c = math.hypot(radius - self.d1, self.d3) * ang_vel_center
            vel_corn_f = math.hypot(radius + self.d1, self.d3) * ang_vel_center
            vel_mid_f = (radius + self.d4) * ang_vel_center
            w_mid_c, w_corn_c = vel_mid_c / self.wheel_radius, vel_corn_c / self.wheel_radius
            w_corn_f, w_mid_f = vel_corn_f / self.wheel_radius, vel_mid_f / self.wheel_radius
            if current_radius > 0:
                return DriveCommand(w_corn_c, w_mid_c, w_corn_c, -w_corn_f, -w_mid_f, -w_corn_f)
            return DriveCommand(w_corn_f, w_mid_f, w_corn_f, -w_corn_c, -w_mid_c, -w_corn_c)

        def calculate_rotate_in_place_cmd(self, angular_y: float) -> tuple[CornerCommand, DriveCommand]:
            corner = CornerCommand(
                left_front_pos=math.atan(self.d3 / self.d1),
                left_back_pos=-math.atan(self.d3 / self.d1),
                right_back_pos=math.atan(self.d2 / self.d1),
                right_front_pos=-math.atan(self.d2 / self.d1),
            )
            front_vel = math.hypot(self.d1, self.d3) * angular_y / self.wheel_radius
            back_vel = math.hypot(self.d1, self.d2) * angular_y / self.wheel_radius
            mid_vel = self.d4 * angular_y / self.wheel_radius
            drive = DriveCommand(front_vel, mid_vel, back_vel, front_vel, mid_vel, back_vel)
            return corner, drive

        def body_speed_for_radius(self, linear_x: float, turning_radius: float) -> float:
            max_vel = abs(turning_radius) / (abs(turning_radius) + self.d1) * self.max_vel
            if math.isnan(max_vel):
                max_vel = self.max_vel
            limited = min(max_vel, abs(linear_x))
            return 0.0 if linear_x == 0.0 else math.copysign(limited, linear_x)


class RoverSimulationState:
    """State of the rover simulated in real time."""

    def __init__(self):
        self.lock = threading.Lock()
        self.dimensions = RoverDimensions(0.177, 0.310, 0.274, 0.253, 0.075)
        self.kin = RoverKinematics(self.dimensions, drive_no_load_rpm=223.0)

        # Teleop inputs
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.angular_y = 0.0  # rotate in place
        self.intuitive_mode = True
        self.estop = False

        # Commanded outputs
        self.turning_radius = 6.4
        self.corner_cmd = CornerCommand()
        self.drive_cmd = DriveCommand()

        # Simulated Rover Pose & Odometry (dead reckoning)
        self.x = 0.0
        self.y = 0.0
        self.heading = 0.0  # radians
        self.speed = 0.0
        self.path_history = []  # list of [x, y] points

        # Simulated INA260 Battery Telemetry
        self.battery_voltage = 16.2  # 4S LiPo fully charged ~ 16.8V
        self.battery_current = 0.8
        self.battery_soc = 92.0  # percentage

        # Servo calibration offsets (center pulse widths in degrees / microsec)
        self.centered_pulse_widths = [148, 155, 148, 158]

        # Rocker-bogie joint angles (simulated pitch of left/right rockers)
        self.left_rocker_pitch = 0.0
        self.right_rocker_pitch = 0.0
        self.diff_pivot_angle = 0.0

        self.last_update_time = time.time()

    def update(self):
        with self.lock:
            now = time.time()
            dt = now - self.last_update_time
            self.last_update_time = now

            if self.estop:
                self.linear_x = 0.0
                self.angular_z = 0.0
                self.angular_y = 0.0

            # Kinematic calculation
            if abs(self.angular_y) > 0.01 and abs(self.linear_x) < 0.01:
                # Rotate-in-place mode
                self.corner_cmd, self.drive_cmd = self.kin.calculate_rotate_in_place_cmd(self.angular_y)
                self.turning_radius = 0.0
                effective_speed = 0.0
                d_heading = self.angular_y * dt
            else:
                self.turning_radius = self.kin.twist_to_turning_radius(
                    self.linear_x, self.angular_z, intuitive_mode=self.intuitive_mode
                )
                self.corner_cmd = self.kin.calculate_corner_positions(self.turning_radius)
                effective_speed = self.kin.body_speed_for_radius(self.linear_x, self.turning_radius)
                self.drive_cmd = self.kin.calculate_drive_velocities(effective_speed, self.turning_radius)

                if math.isinf(self.turning_radius) or abs(self.turning_radius) >= self.kin.max_radius:
                    d_heading = 0.0
                else:
                    d_heading = (effective_speed / self.turning_radius) * dt

            self.speed = effective_speed
            self.heading += d_heading

            # Update 2D pose
            dx = effective_speed * math.cos(self.heading) * dt
            dy = effective_speed * math.sin(self.heading) * dt
            self.x += dx
            self.y += dy

            # Append path history periodically
            if len(self.path_history) == 0 or math.hypot(self.x - self.path_history[-1][0], self.y - self.path_history[-1][1]) > 0.05:
                self.path_history.append([round(self.x, 3), round(self.y, 3)])
                if len(self.path_history) > 500:
                    self.path_history.pop(0)

            # Simulated battery consumption
            active_motor_count = sum(1 for v in [
                self.drive_cmd.left_front_vel, self.drive_cmd.left_middle_vel, self.drive_cmd.left_back_vel,
                self.drive_cmd.right_front_vel, self.drive_cmd.right_middle_vel, self.drive_cmd.right_back_vel
            ] if abs(v) > 0.05)

            idle_current = 0.7  # Raspberry Pi 4 + PCB electronics
            motor_current = active_motor_count * 0.45 * (abs(effective_speed) + abs(self.angular_y))
            self.battery_current = round(idle_current + motor_current, 2)

            # Slow battery discharge simulation
            self.battery_voltage = max(13.5, round(self.battery_voltage - (self.battery_current * dt * 0.00005), 3))
            self.battery_soc = max(0.0, round(((self.battery_voltage - 13.5) / (16.8 - 13.5)) * 100.0, 1))

            # Rocker-bogie slight terrain response oscillation simulation
            time_factor = now * 2.0
            if abs(effective_speed) > 0.05:
                self.left_rocker_pitch = math.sin(time_factor) * 0.05
                self.right_rocker_pitch = math.sin(time_factor + math.pi) * 0.05
                self.diff_pivot_angle = (self.left_rocker_pitch - self.right_rocker_pitch) / 2.0
            else:
                self.left_rocker_pitch = 0.0
                self.right_rocker_pitch = 0.0
                self.diff_pivot_angle = 0.0

    def get_telemetry(self) -> dict:
        with self.lock:
            return {
                "pose": {
                    "x": round(self.x, 3),
                    "y": round(self.y, 3),
                    "heading_deg": round(math.degrees(self.heading) % 360, 1),
                    "speed_mps": round(self.speed, 3),
                },
                "kinematics": {
                    "turning_radius": "INF" if math.isinf(self.turning_radius) else round(self.turning_radius, 2),
                    "intuitive_mode": self.intuitive_mode,
                    "estop": self.estop,
                },
                "corners": {
                    "left_front_deg": round(math.degrees(self.corner_cmd.left_front_pos), 1),
                    "left_back_deg": round(math.degrees(self.corner_cmd.left_back_pos), 1),
                    "right_front_deg": round(math.degrees(self.corner_cmd.right_front_pos), 1),
                    "right_back_deg": round(math.degrees(self.corner_cmd.right_back_pos), 1),
                },
                "drive_velocities": {
                    "left_front_rads": round(self.drive_cmd.left_front_vel, 2),
                    "left_middle_rads": round(self.drive_cmd.left_middle_vel, 2),
                    "left_back_rads": round(self.drive_cmd.left_back_vel, 2),
                    "right_front_rads": round(self.drive_cmd.right_front_vel, 2),
                    "right_middle_rads": round(self.drive_cmd.right_middle_vel, 2),
                    "right_back_rads": round(self.drive_cmd.right_back_vel, 2),
                },
                "suspension": {
                    "left_rocker_pitch": round(self.left_rocker_pitch, 3),
                    "right_rocker_pitch": round(self.right_rocker_pitch, 3),
                    "diff_pivot_angle": round(self.diff_pivot_angle, 3),
                },
                "power": {
                    "voltage": self.battery_voltage,
                    "current": self.battery_current,
                    "power_watts": round(self.battery_voltage * self.battery_current, 2),
                    "soc_pct": self.battery_soc,
                },
                "calibration": {
                    "centered_pulse_widths": self.centered_pulse_widths,
                },
                "path_history": self.path_history[-100:],  # last 100 points
            }

    def set_command(self, linear_x: float, angular_z: float, angular_y: float = 0.0, intuitive: bool = True):
        with self.lock:
            self.linear_x = float(linear_x)
            self.angular_z = float(angular_z)
            self.angular_y = float(angular_y)
            self.intuitive_mode = bool(intuitive)

    def set_estop(self, state: bool):
        with self.lock:
            self.estop = bool(state)
            if self.estop:
                self.linear_x = 0.0
                self.angular_z = 0.0
                self.angular_y = 0.0

    def reset_odometry(self):
        with self.lock:
            self.x = 0.0
            self.y = 0.0
            self.heading = 0.0
            self.path_history = []


# Global simulation singleton
ROVER_SIM = RoverSimulationState()


def simulation_loop():
    while True:
        ROVER_SIM.update()
        time.sleep(0.05)  # 20 Hz update loop


class RoverHTTPHandler(http.server.SimpleHTTPRequestHandler):
    """Custom HTTP handler serving the mission control web UI and REST API."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=SCRIPT_DIR, **kwargs)

    def do_GET(self):
        if self.path == '/api/telemetry':
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            data = ROVER_SIM.get_telemetry()
            self.wfile.write(json.dumps(data).encode('utf-8'))
        elif self.path == '/api/reset_odom':
            ROVER_SIM.reset_odometry()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(json.dumps({"status": "ok"}).encode('utf-8'))
        else:
            super().do_GET()

    def do_POST(self):
        if self.path == '/api/cmd_vel':
            content_length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(content_length)
            try:
                data = json.loads(body.decode('utf-8'))
                linear_x = data.get('linear_x', 0.0)
                angular_z = data.get('angular_z', 0.0)
                angular_y = data.get('angular_y', 0.0)
                intuitive = data.get('intuitive', True)
                ROVER_SIM.set_command(linear_x, angular_z, angular_y, intuitive)

                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Access-Control-Allow-Origin', '*')
                self.end_headers()
                self.wfile.write(json.dumps({"status": "ok"}).encode('utf-8'))
            except Exception as e:
                self.send_response(400)
                self.end_headers()
                self.wfile.write(json.dumps({"error": str(e)}).encode('utf-8'))
        elif self.path == '/api/estop':
            content_length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(content_length)
            data = json.loads(body.decode('utf-8'))
            ROVER_SIM.set_estop(data.get('estop', True))
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(json.dumps({"status": "ok"}).encode('utf-8'))
        else:
            self.send_response(404)
            self.end_headers()

    def log_message(self, format, *args):
        # Suppress routine GET logging for high-rate telemetry polling
        if "GET /api/telemetry" in format % args:
            return
        super().log_message(format, *args)


def run_server(port: int = 8080):
    # Start background physics simulation thread
    sim_thread = threading.Thread(target=simulation_loop, daemon=True)
    sim_thread.start()

    server = socketserver.TCPServer(("", port), RoverHTTPHandler)
    server.allow_reuse_address = True
    print("==================================================================")
    print(">>> NASA JPL Open Source Rover - Mission Control & 3D Simulation")
    print(f"    Listening on: http://localhost:{port}")
    print("    Press Ctrl+C to terminate server")
    print("==================================================================")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down server...")
        server.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Start the JPL Open Source Rover Mission Control Server")
    parser.add_argument("--port", type=int, default=8080, help="Port to listen on (default: 8080)")
    args = parser.parse_args()
    run_server(args.port)
