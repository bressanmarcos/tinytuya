# TinyTuya Vacuum Device
# -*- coding: utf-8 -*-
"""
 Python module to interface with Tuya laser robot vacuums

 Author: Marcos Bressan (https://github.com/bressanmarcos)
 Tested: KaBuM! Smart K1100 (Tuya category 'sd', protocol 3.5), local control

 Local Control Classes
    VacuumDevice(...)
        See Device() for constructor arguments

 Functions
    VacuumDevice:
        start()                     # start (smart) cleaning
        pause() / resume()
        dock()                      # return to charging dock
        find()                      # beep to locate the robot
        set_suction(level)          # 'closed', 'gentle', 'normal' or 'strong'
        set_cistern(level)          # 'closed', 'low', 'middle' or 'high'
        set_dust_collection(num)    # auto-empty every N cleans (0-4), or None to disable
        set_volume(pct) / set_do_not_disturb(on) / set_break_clean(on)
        set_customize_mode(on) / direction(cmd)  # forward/turn_left/turn_right/stop
        reset_edge_brush() / reset_roll_brush() / reset_filter() / reset_duster_cloth()
        get_consumables() / get_fault() / get_totals()
        # mapped but NOT live-tested (destructive or raw/unknown format):
        reset_map() / set_language(lang) / set_timer_raw(b64) / set_disturb_time_raw(b64)
        clean_rooms(room_ids, times=1)
        clean_spot(x, y)
        clean_zone(zones, times=1)  # zones = list of polygons of (x, y)
        reset_map()
        status_json()
        get_battery() / get_state() / get_mode() / get_suction()
        get_clean_time() / get_clean_area()

    Module-level frame encoders (pure, no device needed).  Each returns the
    base64 string expected by DPS 15 ('command_trans'):
        encode_room_clean(room_ids, times=1)
        encode_spot_clean(x, y)
        encode_zone_clean(zones, times=1)
        encode_reset_map()

 Notes
    The DPS used here (1 switch_go, 2 pause, 3 switch_charge, 4 mode,
    5 status, 15 command_trans, 16 request) are the required datapoints
    of Tuya's standard laser robot vacuum solution (category 'sd'), so
    this should work on other OEM models built on that solution, not
    just the K1100.  Optional DPS vary by model though: suction enum
    values, the seek/find DPS and extra station features differ, so
    check your device's DPS (e.g. with the wizard / cloud functions)
    if something does not respond.

    Room ids and map coordinates come from the map stored on the device /
    in the vendor app or cloud.  This module does NOT download maps or room
    labels; you must obtain the room ids elsewhere (e.g. from the app).
    Coordinates for spot/zone cleaning are in map meters relative to the
    map origin, as used by the vendor panel.

    All commands except reset_map were validated over the LAN on the
    K1100: start/pause/resume/dock/find, suction levels, and room
    (DPS 15 frame, then DPS 4 = 'select_room', then DPS 1 = True),
    spot ('pose'/'part_clean') and zone ('zone'/'zone_clean')
    cleaning.  reset_map follows the same framing but was not
    live-tested (it wipes the map).

    Inherited
        json = status()                    # returns json payload
        set_version(version)               # 3.1 [default] or 3.3
        set_socketPersistent(False/True)   # False [default] or True
        set_socketNODELAY(False/True)      # False or True [default]
        set_socketRetryLimit(integer)      # retry count limit [default 5]
        set_socketTimeout(timeout)         # set connection timeout in seconds [default 5]
        set_dpsUsed(dps_to_request)        # add data points (DPS) to request
        add_dps_to_request(index)          # add data point (DPS) index set to None
        set_retry(retry=True)              # retry if response payload is truncated
        set_status(on, switch=1, nowait)   # Set status of switch to 'on' or 'off' (bool)
        set_value(index, value, nowait)    # Set int value of any index.
        heartbeat(nowait)                  # Send heartbeat to device
        updatedps(index=[1], nowait)       # Send updatedps command to device
        turn_on(switch=1, nowait)          # Turn on device / switch #
        turn_off(switch=1, nowait)         # Turn off
        set_timer(num_secs, nowait)        # Set timer for num_secs
        set_debug(toggle, color)           # Activate verbose debugging output
        set_sendWait(num_secs)             # Time to wait after sending commands before pulling response
        detect_available_dps()             # Return list of DPS available from device
        generate_payload(command, data)    # Generate TuyaMessage payload for command with data
        send(payload)                      # Send payload to device (do not wait for response)
        receive()
"""

import base64
import time

from ..core import Device, error_json, ERR_RANGE


# ---------------------------------------------------------------------------
# command_trans frame encoders (DPS 15)
#
# Frame: aa | version(00) | length(1 byte) | command | data | checksum
# where length counts command+data bytes and checksum is the sum of the
# command+data bytes modulo 256.  The whole frame is base64-encoded when
# written to DPS 15.
# ---------------------------------------------------------------------------

def _frame(command, data=b''):
    body = bytes([command]) + bytes(data)
    if len(body) > 255:
        raise ValueError('command_trans frame too long: %d bytes' % len(body))
    frame = b'\xaa\x00' + bytes([len(body)]) + body
    frame += bytes([sum(body) % 256])
    return base64.b64encode(frame).decode('ascii')


def _byte(value, name):
    value = int(value)
    if not 0 <= value <= 255:
        raise ValueError('%s must be between 0 and 255, got %r' % (name, value))
    return value


def encode_room_clean(room_ids, times=1):
    """Encode a select-room clean (command 0x14) for DPS 15.

    room_ids: iterable of room ids from the device map (ints 0-255)
    times:    number of cleaning passes
    Returns the base64 frame string, e.g. room 11, 1 pass -> 'qgAEFAEBCyE='
    """
    room_ids = [_byte(r, 'room id') for r in room_ids]
    if not room_ids:
        raise ValueError('room_ids must not be empty')
    data = bytes([_byte(times, 'times'), len(room_ids)] + room_ids)
    return _frame(0x14, data)


def _deal_scale(value, map_scale=1):
    # Mirror the vendor panel: round to map_scale decimals, then scale up.
    fixed = float('%.*f' % (map_scale, float(value)))
    return int(round(fixed * (10 ** map_scale)))


def _xy_bytes(x, y, origin=(0.0, 0.0), map_scale=1):
    """Map meters -> 4 protocol bytes (x then y, big-endian, wrapped)."""
    ox = float(origin[0]) * (10 ** map_scale)
    oy = float(origin[1]) * (10 ** map_scale)
    hx = int((65535 + _deal_scale(x, map_scale) - ox) % 65535)
    hy = int((65535 + oy - _deal_scale(y, map_scale)) % 65535)
    return hx.to_bytes(2, 'big') + hy.to_bytes(2, 'big')


def encode_spot_clean(x, y, origin=(0.0, 0.0), map_scale=1):
    """Encode a spot/pose clean (command 0x16) for DPS 15.

    x, y are map coordinates in meters relative to the map origin.
    """
    return _frame(0x16, _xy_bytes(x, y, origin, map_scale))


def encode_zone_clean(zones, times=1, origin=(0.0, 0.0), map_scale=1):
    """Encode a zone clean (command 0x28) for DPS 15.

    zones: list of polygons, each a list of (x, y) map coordinates in
    meters relative to the map origin.
    """
    zones = [list(points) for points in zones]
    if not zones:
        raise ValueError('zones must not be empty')
    data = bytes([_byte(times, 'times'), _byte(len(zones), 'zone count')])
    for points in zones:
        if not points:
            raise ValueError('zone polygon must not be empty')
        data += bytes([_byte(len(points), 'point count')])
        for px, py in points:
            data += _xy_bytes(px, py, origin, map_scale)
    return _frame(0x28, data)


def encode_reset_map():
    """Encode a map reset (command 0x42) for DPS 15."""
    return _frame(0x42, b'\x01')


def rect_to_zone_points(x1, y1, x2, y2):
    """Axis-aligned rectangle as 4 polygon corners for encode_zone_clean()."""
    xmin, xmax = sorted((x1, x2))
    ymin, ymax = sorted((y1, y2))
    return [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]


class VacuumDevice(Device):
    """
    Represents a Tuya based laser robot vacuum (category 'sd')
    """
    DPS = 'dps'
    DPS_POWER_GO = '1'        # bool: start cleaning
    DPS_PAUSE = '2'           # bool: pause/resume
    DPS_SWITCH_CHARGE = '3'   # bool: return to dock
    DPS_MODE = '4'            # enum: smart/zone/pose/part/select_room/goto_charge
    DPS_STATUS = '5'          # enum: standby/cleaning/charging/charge_done/...
    DPS_CLEAN_TIME = '6'      # minutes
    DPS_CLEAN_AREA = '7'      # m^2
    DPS_BATTERY = '8'         # percent
    DPS_SUCTION = '9'         # enum: closed/gentle/normal/strong
    DPS_CISTERN = '10'        # enum: closed/low/middle/high (mop water)
    DPS_SEEK = '11'           # bool: find robot (beep)
    DPS_COMMAND_TRANS = '15'  # raw base64 command_trans frame
    DPS_REQUEST = '16'        # enum: get_map/get_path/get_both
    DPS_DUST_NUM = '37'       # int 0-4: auto-empty every N cleans
    DPS_DUST_SWITCH = '38'    # bool: auto-empty enabled
    DPS_DIRECTION = '12'      # enum: forward/turn_left/turn_right/stop
    DPS_EDGE_BRUSH = '17'     # consumable life left, minutes
    DPS_RESET_EDGE = '18'     # bool: reset edge brush life
    DPS_ROLL_BRUSH = '19'     # consumable life left, minutes
    DPS_RESET_ROLL = '20'     # bool: reset roll brush life
    DPS_FILTER = '21'         # consumable life left, minutes
    DPS_RESET_FILTER = '22'   # bool: reset filter life
    DPS_DUSTER = '23'         # consumable life left, minutes
    DPS_RESET_DUSTER = '24'   # bool: reset duster cloth life
    DPS_DISTURB = '25'        # bool: do not disturb
    DPS_VOLUME = '26'         # int 0-100 percent
    DPS_BREAK_CLEAN = '27'    # bool: resume cleaning after recharge
    DPS_FAULT = '28'          # bitmap fault codes
    DPS_TOTAL_AREA = '29'     # lifetime m^2
    DPS_TOTAL_COUNT = '30'    # lifetime clean count
    DPS_TOTAL_TIME = '31'     # lifetime minutes
    DPS_CUSTOMIZE = '39'      # bool: per-room customize mode
    DPS_TIMER = '32'          # raw device_timer frame (write-only)
    DPS_DISTURB_TIME = '33'   # raw do-not-disturb window
    DPS_DEVICE_INFO = '34'    # raw device info
    DPS_VOICE = '35'          # raw voice pack data
    DPS_LANGUAGE = '36'       # enum: voice language
    DPS_PATH = '14'           # raw path_data (not emitted locally on K1100)
    LANGUAGES = ('chinese_simplified', 'chinese_traditional', 'english',
                 'german', 'french', 'russian', 'spanish', 'korean',
                 'latin', 'portuguese', 'japanese', 'italian')
    FAULT_LABELS = ('low_power', 'poweroff', 'wheel_trap', 'cannot_upgrade',
                    'collision_stuck', 'dust_station_full', 'tile_error',
                    'lidar_speed_err', 'lidar_cover', 'lidar_point_err',
                    'front_wall_dirty', 'psd_dirty', 'middle_sweep',
                    'side_sweep', 'fan_speed', 'dustbox_out', 'dustbox_full',
                    'no_dust_box', 'dustbox_fullout', 'trapped', 'pick_up',
                    'no_dust_water_box', 'water_box_empty', 'forbid_area',
                    'land_check', 'findcharge_fail', 'battery_err',
                    'kit_wheel', 'kit_lidar', 'kit_water_pump')

    SUCTION_LEVELS = ('closed', 'gentle', 'normal', 'strong')
    CISTERN_LEVELS = ('closed', 'low', 'middle', 'high')
    MODES = ('smart', 'zone', 'pose', 'part', 'select_room', 'goto_charge')

    # Seconds to wait between the command_trans frame, the mode change and
    # the start command, matching the sequence validated on the K1100.
    COMMAND_DELAY = 0.4

    def _dps(self, status_data=None):
        if status_data is None:
            status_data = self.status()
        return status_data.get(self.DPS, {}) if isinstance(status_data, dict) else {}

    def status_json(self, status_data=None):
        """Wrapper around status() that replaces DPS indices with human readable labels."""
        dps = self._dps(status_data)
        return {
            "State": dps.get(self.DPS_STATUS),
            "Mode": dps.get(self.DPS_MODE),
            "Battery": dps.get(self.DPS_BATTERY),
            "Suction": dps.get(self.DPS_SUCTION),
            "Cistern": dps.get(self.DPS_CISTERN),
            "CleanTime": dps.get(self.DPS_CLEAN_TIME),
            "CleanArea": dps.get(self.DPS_CLEAN_AREA),
        }

    def get_battery(self, status_data=None):
        return self._dps(status_data).get(self.DPS_BATTERY)

    def get_state(self, status_data=None):
        return self._dps(status_data).get(self.DPS_STATUS)

    def get_mode(self, status_data=None):
        return self._dps(status_data).get(self.DPS_MODE)

    def get_suction(self, status_data=None):
        return self._dps(status_data).get(self.DPS_SUCTION)

    def get_cistern(self, status_data=None):
        return self._dps(status_data).get(self.DPS_CISTERN)

    def get_clean_time(self, status_data=None):
        return self._dps(status_data).get(self.DPS_CLEAN_TIME)

    def get_clean_area(self, status_data=None):
        return self._dps(status_data).get(self.DPS_CLEAN_AREA)

    def start(self):
        return self.set_value(self.DPS_POWER_GO, True)

    def pause(self):
        return self.set_value(self.DPS_PAUSE, True)

    def resume(self):
        return self.set_value(self.DPS_PAUSE, False)

    def dock(self):
        return self.set_value(self.DPS_SWITCH_CHARGE, True)

    def find(self):
        return self.set_value(self.DPS_SEEK, True)

    def set_suction(self, level):
        if level not in self.SUCTION_LEVELS:
            return error_json(
                ERR_RANGE,
                "set_suction: level must be one of %s." % (', '.join(self.SUCTION_LEVELS),)
            )
        return self.set_value(self.DPS_SUCTION, level)

    def set_cistern(self, level):
        if level not in self.CISTERN_LEVELS:
            return error_json(
                ERR_RANGE,
                "set_cistern: level must be one of %s." % (', '.join(self.CISTERN_LEVELS),)
            )
        return self.set_value(self.DPS_CISTERN, level)

    def get_dust_collection(self, status_data=None):
        dps = self._dps(status_data)
        if not dps.get(self.DPS_DUST_SWITCH):
            return None
        return dps.get(self.DPS_DUST_NUM)

    def set_dust_collection(self, num):
        if num is None:
            return self.set_value(self.DPS_DUST_SWITCH, False)
        if not isinstance(num, int) or not 0 <= num <= 4:
            return error_json(ERR_RANGE, "set_dust_collection: num must be 0-4 or None")
        result = self.set_value(self.DPS_DUST_NUM, num)
        self.set_value(self.DPS_DUST_SWITCH, True)
        return result

    def get_consumables(self, status_data=None):
        dps = self._dps(status_data)
        return {
            'edge_brush': dps.get(self.DPS_EDGE_BRUSH),
            'roll_brush': dps.get(self.DPS_ROLL_BRUSH),
            'filter': dps.get(self.DPS_FILTER),
            'duster_cloth': dps.get(self.DPS_DUSTER),
        }

    def get_fault(self, status_data=None):
        return self._dps(status_data).get(self.DPS_FAULT)

    def get_totals(self, status_data=None):
        dps = self._dps(status_data)
        return {
            'area': dps.get(self.DPS_TOTAL_AREA),
            'count': dps.get(self.DPS_TOTAL_COUNT),
            'time': dps.get(self.DPS_TOTAL_TIME),
        }

    def get_volume(self, status_data=None):
        return self._dps(status_data).get(self.DPS_VOLUME)

    def set_volume(self, pct):
        if not isinstance(pct, int) or not 0 <= pct <= 100:
            return error_json(ERR_RANGE, "set_volume: pct must be 0-100")
        return self.set_value(self.DPS_VOLUME, pct)

    def set_do_not_disturb(self, on):
        return self.set_value(self.DPS_DISTURB, bool(on))

    def set_break_clean(self, on):
        return self.set_value(self.DPS_BREAK_CLEAN, bool(on))

    def set_customize_mode(self, on):
        return self.set_value(self.DPS_CUSTOMIZE, bool(on))

    def direction(self, cmd):
        if cmd not in ('forward', 'turn_left', 'turn_right', 'stop'):
            return error_json(ERR_RANGE, "direction: cmd must be forward/turn_left/turn_right/stop")
        return self.set_value(self.DPS_DIRECTION, cmd)

    def reset_edge_brush(self):
        return self.set_value(self.DPS_RESET_EDGE, True)

    def reset_roll_brush(self):
        return self.set_value(self.DPS_RESET_ROLL, True)

    def reset_filter(self):
        return self.set_value(self.DPS_RESET_FILTER, True)

    def reset_duster_cloth(self):
        return self.set_value(self.DPS_RESET_DUSTER, True)

    def get_fault_labels(self, status_data=None):
        fault = self.get_fault(status_data) or 0
        return [label for bit, label in enumerate(self.FAULT_LABELS)
                if fault & (1 << bit)]

    def set_language(self, lang):
        # not live-tested
        if lang not in self.LANGUAGES:
            return error_json(ERR_RANGE, "set_language: unknown language %r" % (lang,))
        return self.set_value(self.DPS_LANGUAGE, lang)

    def set_timer_raw(self, frame_b64):
        # device_timer raw frame; format decoded from app captures but
        # local writes were not accepted on the K1100 - not live-tested
        return self.set_value(self.DPS_TIMER, frame_b64)

    def set_disturb_time_raw(self, frame_b64):
        # raw format unknown - not live-tested
        return self.set_value(self.DPS_DISTURB_TIME, frame_b64)

    def set_mode(self, mode):
        if mode not in self.MODES:
            return error_json(
                ERR_RANGE,
                "set_mode: mode must be one of %s." % (', '.join(self.MODES),)
            )
        return self.set_value(self.DPS_MODE, mode)

    def _send_frame_then_start(self, frame, mode):
        result = self.set_value(self.DPS_COMMAND_TRANS, frame)
        time.sleep(self.COMMAND_DELAY)
        self.set_value(self.DPS_MODE, mode)
        time.sleep(self.COMMAND_DELAY)
        return self.set_value(self.DPS_POWER_GO, True) or result

    def clean_rooms(self, room_ids, times=1):
        """Clean the given map room ids (see module notes on room ids)."""
        return self._send_frame_then_start(
            encode_room_clean(room_ids, times=times), 'select_room')

    def clean_spot(self, x, y, origin=(0.0, 0.0), map_scale=1):
        """Clean around map coordinate (x, y) in meters."""
        return self._send_frame_then_start(
            encode_spot_clean(x, y, origin=origin, map_scale=map_scale), 'pose')

    def clean_zone(self, zones, times=1, origin=(0.0, 0.0), map_scale=1):
        """Clean the given zones (list of polygons of (x, y) in meters)."""
        return self._send_frame_then_start(
            encode_zone_clean(zones, times=times, origin=origin,
                              map_scale=map_scale), 'zone')

    def reset_map(self):
        """Reset the stored map. The robot will need to remap."""
        return self.set_value(self.DPS_COMMAND_TRANS, encode_reset_map())
