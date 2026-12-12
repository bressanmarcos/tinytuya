#!/usr/bin/env python3
"""
Example usage of VacuumDevice from tinytuya

This example shows how to use the VacuumDevice class to control
a Tuya laser robot vacuum locally (tested: KaBuM! Smart K1100,
protocol 3.5).

Note: room ids come from the map stored on the device / in the
vendor app.  VacuumDevice does not download maps or room labels.

Author: Marcos Bressan (https://github.com/bressanmarcos)
For more information see https://github.com/jasonacox/tinytuya
"""

import sys
from tinytuya.Contrib import VacuumDevice

# Device Configuration
DEVICE_ID = "YOUR_DEV_ID"
IP_ADDRESS = "192.168.XX.YY"
LOCAL_KEY = "YOUR_LOCAL_KEY"
VERSION = 3.5

def main():
    """
    Main example function demonstrating VacuumDevice usage
    """
    # Initialize the device
    vacuum = VacuumDevice.VacuumDevice(
        dev_id=DEVICE_ID,
        address=IP_ADDRESS,
        local_key=LOCAL_KEY,
        version=VERSION
    )

    # Enable debug mode to see what's happening
    # vacuum.set_debug(True)

    try:
        print("=== Laser Robot Vacuum Control Example ===\n")

        # Get the current status
        print("1. Getting current status...")
        status = vacuum.status_json()
        print(f"   Status: {status}\n")

        # Clean a single room (room ids are specific to your map)
        print("2. Cleaning room 11...")
        vacuum.clean_rooms([11], times=1)
        status = vacuum.status_json()
        print(f"   Status: {status}\n")

        # Set the suction level
        print("3. Setting suction to 'strong'...")
        vacuum.set_suction("strong")
        print(f"   Suction: {vacuum.get_suction()}\n")

        # Pause and resume cleaning
        print("4. Pausing...")
        vacuum.pause()
        print(f"   State: {vacuum.get_state()}\n")

        print("5. Resuming...")
        vacuum.resume()
        print(f"   State: {vacuum.get_state()}\n")

        # Other commands:
        # vacuum.start()   # whole-home smart clean
        # vacuum.find()    # beep to locate the robot

        # Return to the charging dock
        print("6. Returning to dock...")
        vacuum.dock()
        status = vacuum.status_json()
        print(f"   Status: {status}\n")

        print("Example completed successfully!")

    except Exception as e:
        print(f"Error: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
