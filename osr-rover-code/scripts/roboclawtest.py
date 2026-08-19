# A short and sweet script to test communication with a single roboclaw motor controller.
# usage 
#   $ python roboclawtest.py 128
#   $ python roboclawtest.py 128 --mock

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


class MockRoboclaw:
    def __init__(self, port, baud):
        self._port = port
        self._baud = baud

    def Open(self):
        return 1

    def ReadVersion(self, address):
        return (1, f"Mock RoboClaw 2x7A v4.2.1 [Address {address}]")

    def ReadEncM1(self, address):
        return (1, 1024, 0)

    def ReadEncM2(self, address):
        return (1, -1024, 0)

    def ReadMainBatteryVoltage(self, address):
        return (1, 154)  # 15.4V in tenths of a volt


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Test communication with a single RoboClaw motor controller.")
    parser.add_argument("address", type=int, nargs="?", default=128, help="RoboClaw address (typically 128, 129, or 130)")
    parser.add_argument("--port", type=str, default=None, help="Serial port override (e.g. /dev/serial0, COM3)")
    parser.add_argument("--mock", action="store_true", help="Run in mock mode without physical hardware")
    args = parser.parse_args()

    address = args.address

    if args.mock or Roboclaw is None:
        print(f"[MOCK MODE] Simulating connection to RoboClaw at address {address}...")
        rc = MockRoboclaw(args.port or "MOCK_PORT", 115200)
        version = rc.ReadVersion(address)
        enc1 = rc.ReadEncM1(address)
        enc2 = rc.ReadEncM2(address)
        battery = rc.ReadMainBatteryVoltage(address)
        print(f"Mock connected! Firmware: {version[1]}")
        print(f"Encoder M1: {enc1[1]}, Encoder M2: {enc2[1]}")
        print(f"Main Battery Voltage: {battery[1] / 10.0:.1f} V")
        print("RoboClaw test completed successfully (Mock Mode).")
        sys.exit(0)

    ports = [args.port] if args.port else ["/dev/serial0", "/dev/serial1"]
    connected = False

    for port in ports:
        rc = Roboclaw(port, 115200)
        if rc.Open() != 1:
            continue
        connected = True
        print(f"Found open comport {rc._port}, attempting to communicate with address {address}")
        version = rc.ReadVersion(address)
        if version[0] == 1:
            print(f"Successfully connected, roboclaw firmware version: {version[1]}")
        else:
            print("Failed to read version, did not get response from roboclaw. Make sure it is properly connected.")
            continue
        enc1 = rc.ReadEncM1(address)
        enc2 = rc.ReadEncM2(address)
        battery = rc.ReadMainBatteryVoltage(address)
        if enc1[0] == 1 and enc2[0] == 1 and battery[0] == 1:
            print(f"Encoder for M1 = {enc1[1]}, M2 = {enc2[1]}. Roboclaw input voltage: {battery[1] / 10.0:.1f} V")
            break  # don't need to try the other port
        else:
            print("Failed to read encoder and/or battery values, connection is unstable. Check your wiring.")
            print(f"Raw responses: Encoder M1: {enc1}, Encoder M2: {enc2}, Battery: {battery}. A (0, value) response means no response.")

    if not connected:
        print(f"Could not open serial ports ({', '.join(ports)}). Use --mock to test offline.")
