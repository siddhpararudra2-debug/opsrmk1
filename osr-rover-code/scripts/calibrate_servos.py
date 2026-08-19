"""
Simple calibration/test script for PCA9685 PWM motor control

Moves motors back and forth

Setup:
$ pip3 install adafruit-circuitpython-servokit

Instructions: https://learn.adafruit.com/adafruit-16-channel-servo-driver-with-raspberry-pi/using-the-adafruit-library
"""
from time import sleep
import argparse
import sys

try:
    from adafruit_servokit import ServoKit
except ImportError:
    ServoKit = None


if __name__ == '__main__':
    parser = argparse.ArgumentParser(
                        prog='ServoCalibrator',
                        description='Helps calibrate the corner motors. When running this script, make sure that the servo motors can move freely.',
                        epilog='If you need help, please ask on Slack on the #troubleshooting channel!')
    
    parser.add_argument('motor_index', type=int, choices=range(16), help="which channel on the PCA9685 board and thus which motor we're commanding. "
                                                               "Normally, 0 corresponds to the back right corner, 1 to the front right, 2 to the front left, and 3 to the back left.")
    parser.add_argument('target_angle', type=int, help="what angle to send the motor to, should be a value somewhere between 120 and 180.")
    parser.add_argument('--mock', action='store_true', help="Run in mock simulation mode")
    args = parser.parse_args()

    if args.mock or ServoKit is None:
        print(f"[MOCK MODE] Simulating PCA9685 servo calibration...")
        pulse_us = 500 + int((args.target_angle / 300.0) * 2000)
        print(f"Servo channel {args.motor_index}: Target Angle = {args.target_angle}° (Calculated pulse width ~ {pulse_us} µs)")
        print("Calibration test completed successfully (Mock Mode).")
        sys.exit(0)

    try:
        kit = ServoKit(channels=16)
        sleep(0.1)
        kit.servo[args.motor_index].actuation_range = 300
        kit.servo[args.motor_index].set_pulse_width_range(500, 2500)
        kit.servo[args.motor_index].angle = args.target_angle
        print(f"Servo motor at channel {args.motor_index} was set to {args.target_angle}")
    except Exception as e:
        print(f"Error connecting to PCA9685: {e}. Run with --mock to test offline.")
