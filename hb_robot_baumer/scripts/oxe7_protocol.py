"""PosCon OXE7 ASCII RS485 protocol, ANW_81125408 V1.01 (Baumer).

No Modbus, raw-profile request, EEPROM save, factory reset or address change.
Protocol reference: https://media.baumer.com/mamfile_1583906.pdf
"""
from dataclasses import dataclass
import math
import re
import time

MODES = dict(edge_left_rising=0, edge_left_falling=1, edge_right_rising=2,
             edge_right_falling=3, object_width=4, object_center=5,
             gap_width=6, gap_center=7)
QUALITIES = {0: 'valid', 1: 'low_signal', 2: 'no_edge',
             3: 'low_signal_no_edge', 4: 'no_signal'}
ERRORS = {1: 'checksum', 2: 'command', 3: 'frame', 4: 'parameter',
          5: 'serial_control_not_acquired', 6: 'out_of_range', 7: 'buffer_overflow',
          100: 'distance_out_of_range', 101: 'angle_out_of_range',
          102: 'flatness_out_of_range', 103: 'length_out_of_range', 200: 'fatal_sensor_error'}
SETTING_NAMES = ('baud_code', 'address', 'display_light', 'language', 'touch_buttons',
                 'switch_type', 'switch_point_1', 'switch_point_2', 'switch_polarity',
                 'measurement_type', 'precision', 'object', 'edge_height_mm',
                 'flex_mount_active', 'flex_mount_angle_deg', 'flex_mount_distance_mm',
                 'limit_left_mm', 'limit_right_mm', 'offset_mm', 'height_mm')


class FrameError(ValueError):
    pass


class ReplyTimeout(TimeoutError):
    pass


class SensorError(RuntimeError):
    def __init__(self, command, code):
        self.command, self.code = command, code
        super().__init__('command %03d: sensor error %03d (%s)' %
                         (command, code, ERRORS.get(code, 'unknown')))


@dataclass(frozen=True)
class Frame:
    address: int
    command: int
    fields: tuple


def checksum(data):
    value = 0
    for b in data:
        value ^= b
    return value


def encode(address, command, *fields):
    if not (1 <= address <= 999 and 0 <= command <= 999):
        raise ValueError('Use a specific sensor address 1..999; no broadcast writes')
    values = [str(address), '%03d' % command]+[str(x) for x in fields]
    if any(not x or any(c in x for c in ',{}\r\n') or not x.isascii() for x in values):
        raise ValueError('Invalid frame field')
    body = ('{'+','.join(values)+',').encode('ascii')
    return body+('%03d}' % checksum(body)).encode('ascii')


def decode(data):
    if not (data.startswith(b'{') and data.endswith(b'}') and len(data) <= 1024):
        raise FrameError('Bad frame delimiters/size')
    try:
        prefix, check = data[:-1].rsplit(b',', 1)
        if not re.fullmatch(rb'[0-9]{3}', check) or int(check) != checksum(prefix+b','):
            raise FrameError('Bad checksum')
        values = prefix[1:].decode('ascii').split(',')
        if not re.fullmatch(r'[0-9]{1,3}', values[0]) or not re.fullmatch(r'[0-9]{3}', values[1]):
            raise FrameError('Bad address/command')
        return Frame(int(values[0]), int(values[1]), tuple(x.strip() for x in values[2:]))
    except (UnicodeDecodeError, IndexError, ValueError) as error:
        raise FrameError(str(error)) from error


class Decoder:
    """Bounded streaming framing; discard noise/partial frames on resynchronization."""
    def __init__(self):
        self.buffer = bytearray()
        self.errors = 0

    def feed(self, chunk):
        frames = []
        for byte in chunk:
            if byte == ord('{'):
                if self.buffer:
                    self.errors += 1
                self.buffer = bytearray([byte])
            elif self.buffer:
                self.buffer.append(byte)
                if len(self.buffer) > 1024:
                    self.buffer.clear(); self.errors += 1
                elif byte == ord('}'):
                    try:
                        frames.append(decode(bytes(self.buffer)))
                    except FrameError:
                        self.errors += 1
                    self.buffer.clear()
        return frames


class Link:
    """One outstanding request. A timeout requires closing/reopening the session.

    This protocol has no transaction ID; do not immediately retry a timed-out
    measurement and mislabel a late response as a new sample.
    """
    def __init__(self, port, address=1, timeout_s=.15, local_echo=False):
        self.port, self.address, self.timeout = port, address, timeout_s
        self.local_echo = local_echo
        self.decoder = Decoder()
        self.unsolicited = 0
        self.poisoned = False

    def request(self, command, *fields):
        if self.poisoned:
            raise ReplyTimeout('Session timed out; reconnect before another request')
        packet = encode(self.address, command, *fields)
        # Only one transaction is outstanding; buffered bytes are not a new reply.
        self.port.reset_input_buffer()
        self.decoder.buffer.clear()
        start = time.monotonic()
        if self.port.write(packet) != len(packet):
            self.poisoned = True
            raise OSError('Partial serial write')
        echo_pending = self.local_echo
        while time.monotonic()-start < self.timeout:
            for frame in self.decoder.feed(self.port.read(max(1, min(1024, self.port.in_waiting)))):
                if frame.address != self.address or frame.command != command:
                    self.unsolicited += 1
                    continue
                if echo_pending and frame.fields == tuple(str(x) for x in fields):
                    echo_pending = False
                    continue
                if frame.fields[:1] == ('E',):
                    if len(frame.fields) != 2 or not re.fullmatch(r'[0-9]{3}', frame.fields[1]):
                        raise FrameError('Malformed sensor error')
                    raise SensorError(command, int(frame.fields[1]))
                # The 401 prose includes FOV status, but its numbered table omits it.
                expected = {31: (2,), 91: (2,), 93: (2,), 401: (21, 22)}.get(command)
                if expected is not None and len(frame.fields) not in expected:
                    self.unsolicited += 1
                    continue  # Includes a reflected query without payload.
                if expected is None:
                    try:
                        matches = len(frame.fields) == len(fields) and all(
                            float(a) == float(b) for a, b in zip(frame.fields, fields))
                    except ValueError:
                        matches = frame.fields == tuple(str(x) for x in fields)
                    if not matches:
                        self.unsolicited += 1
                        continue
                return frame, (time.monotonic()-start)*1000
        self.poisoned = True
        raise ReplyTimeout('No matched reply to %03d within %.3f s' % (command, self.timeout))


def measurement(frame):
    if frame.command != 31 or len(frame.fields) != 2:
        raise FrameError('Not a measurement reply')
    try:
        raw, quality = float(frame.fields[0]), int(frame.fields[1])
    except ValueError as error:
        raise FrameError('Non-numeric measurement/quality') from error
    if quality not in QUALITIES:
        raise FrameError('Unknown quality code: '+str(quality))
    valid = quality == 0 and math.isfinite(raw) and abs(raw) != 9999.99
    return dict(raw=raw, value_m=raw*.001 if valid else math.nan, valid=valid,
                quality=quality, quality_text=QUALITIES[quality] if valid or quality else 'invalid_sentinel')


def monitor(frame):
    if frame.command != 93 or len(frame.fields) != 2:
        raise FrameError('Not a live-monitor reply')
    try:
        angle, distance = map(float, frame.fields)
    except ValueError as error:
        raise FrameError('Non-numeric live monitor') from error
    valid = all(math.isfinite(x) and abs(x) != 9999.99 for x in (angle, distance)) and distance > 0
    return (math.radians(angle), distance*.001, True) if valid else (math.nan, math.nan, False)


def settings(frame):
    if frame.command != 401 or len(frame.fields) not in (21, 22) or frame.fields[0] != '0':
        raise FrameError('Unexpected working-settings reply')
    names = SETTING_NAMES
    if len(frame.fields) == 22:
        names = names[:16]+('field_of_view_status',)+names[16:]
    return dict(zip(names, frame.fields[1:]))
