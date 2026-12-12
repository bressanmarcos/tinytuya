#!/usr/bin/env python3
"""
 TinyTuya Contrib Example - VacuumDevice

 Control a Tuya laser robot vacuum (tested: KaBuM! Smart K1100, protocol 3.5)

 Note: room ids come from the map stored on the device / in the vendor app.
 VacuumDevice does not download maps or room labels.

 Author: Marcos Bressan (https://github.com/bressanmarcos)
 For more information see https://github.com/jasonacox/tinytuya
"""
from tinytuya.Contrib import VacuumDevice

vacuum = VacuumDevice.VacuumDevice(
    dev_id='abcdefghijklmnop123456',
    address='192.168.1.50',
    local_key='1234567890123abc',
    version=3.5)

print('Battery: %s%%  State: %s' % (vacuum.get_battery(), vacuum.get_state()))

# Clean room id 11 once (ids are specific to your map)
vacuum.clean_rooms([11], times=1)

# Other commands:
# vacuum.start()               # whole-home smart clean
# vacuum.pause()
# vacuum.resume()
# vacuum.set_suction('strong') # gentle / normal / strong
# vacuum.dock()                # return to charging dock
# vacuum.find()                # beep to locate the robot
