# A short and sweet script to test movement of a single roboclaw motor channel
#   $ python roboclaw_movemotor.py 130
#   $ python roboclaw_movemotor.py 130 --mock

from time import sleep
import sys
from os import path
import argparse

# Dynamically add the osr_control package directory
script_dir = path.dirname(path.abspath(__file__))
pkg_dir = path.abspath(path.join(script_dir, '..', 'ROS', 'osr_control', 'osr_control'))
if pkg_dir not in sys.path:
    sys.path.insert(0, pkg_dir)

try:
    from roboclaw import Roboclaw
except ImportError:
    Roboclaw = None

BAUD_RATE = 115200


class MockRoboclaw:
    def __init__(self, port, baud):
        self._port = port
        self._baud = baud

    def Open(self):
        return 1

    def ReadVersion(self, address):
        return (1, f"Mock RoboClaw 2x7A v4.2.1 [Address {address}]")

    def ReadEncM1(self, address):
        return (1, 512, 0)

    def SpeedAccelM1(self, address, accel, speed):
        return 1

    def SpeedAccelM2(self, address, accel, speed):
        return 1

    def ReadSpeedM1(self, address):
        return (1, 100)

    def ReadSpeedM2(self, address):
        return (1, 100)

    def DutyM1(self, address, duty):
        return 1

    def DutyM2(self, address, duty):
        return 1


def test_connection(address, port_override=None, mock=False):
    if mock or Roboclaw is None:
        print(f"[MOCK MODE] Simulating RoboClaw connection at address {address}")
        return MockRoboclaw("MOCK_SERIAL", BAUD_RATE)

    ports = [port_override] if port_override else ["/dev/serial0", "/dev/serial1"]
    for port in ports:
        rc = Roboclaw(port, BAUD_RATE)
        if rc.Open() == 1:
            print(f"Connected to {port}.")
            print(f"version: {rc.ReadVersion(address)}")
            print(f"encoders: {rc.ReadEncM1(address)}")
            return rc

    print(f"Could not open serial ports ({', '.join(ports)}). Use --mock to run offline.")
    return None


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Test movement of a single RoboClaw motor channel.")
    parser.add_argument("address", type=int, nargs="?", default=128, help="RoboClaw address (typically 128, 129, or 130)")
    parser.add_argument("--port", type=str, default=None, help="Serial port override")
    parser.add_argument("--mock", action="store_true", help="Run in mock mode without physical hardware")
    parser.add_argument("--target_qpps", type=int, default=100, help="Target QPPS speed (default: 100)")
    args = parser.parse_args()

    address = args.address
    rc = test_connection(address, args.port, args.mock)
    if rc is None:
        sys.exit(1)

    ## Set accel
    accel_max = 2**15 - 1
    accel_rate = 0.5
    drive_accel = int(accel_max * accel_rate)
    target_qpps = args.target_qpps

    print(f"Testing Motor M1 on address {address}...")
    for speed_cmd in range(10, target_qpps + 1, 20):
        rc.SpeedAccelM1(address, drive_accel, speed_cmd)
        speed = rc.ReadSpeedM1(address)
        print(f'M1 command: {speed_cmd} QPPS | readback: {speed[1]}')
        sleep(0.1 if args.mock else 0.5)
    rc.DutyM1(address, 0)
    print("M1 stopped.")

    print(f"Testing Motor M2 on address {address}...")
    for speed_cmd in range(10, target_qpps + 1, 20):
        rc.SpeedAccelM2(address, drive_accel, speed_cmd)
        speed = rc.ReadSpeedM2(address)
        print(f'M2 command: {speed_cmd} QPPS | readback: {speed[1]}')
        sleep(0.1 if args.mock else 0.5)
    rc.DutyM2(address, 0)
    print("M2 stopped.")
    print("Motor test completed successfully.")
