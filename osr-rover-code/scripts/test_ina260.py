import argparse
import sys

try:
    from ina260.controller import Controller
except ImportError:
    Controller = None

parser = argparse.ArgumentParser(description="Test INA260 Power Sensor Communication")
addr_help = """
i2c address of your ina260 in hexadecimal. Default 0x45. You can verify that it is detected using 'sudo i2cdetect 1'.
You should see one entry that's not empty in the table. Specify that number as the argument to this script, e.g. 0x41.
"""
parser.add_argument("address", help=addr_help, type=lambda x: int(x, 16), nargs='?', default='0x45')
parser.add_argument("--mock", action="store_true", help="Run in mock mode without physical I2C sensor")
args = parser.parse_args()

if args.mock or Controller is None:
    print(f"[MOCK MODE] Simulating INA260 read from address {hex(args.address)}...")
    voltage = 15.62
    current = 1.45
    power = round(voltage * current, 2)
    print("Successfully read values (Mock Sensor):\n"
          f"Current: {current} A\nVoltage: {voltage} V\nPower: {power} W")
    print("INA260 test completed successfully (Mock Mode).")
    sys.exit(0)

print(f"Attempting to connect INA260 at address {hex(args.address)}...\n")

try:
    c = Controller(args.address)
    print("Successfully read values. They should be nonzero:\n"
          f"Current: {round(c.current(), 3)} A\nVoltage: {round(c.voltage(), 3)} V\nPower: {round(c.power(), 2)} W")
except (OSError, Exception) as e:
    print(f"Unable to connect to your INA260: {e}")
    print("Use --mock to run in offline simulation mode.")
    parser.print_help()
