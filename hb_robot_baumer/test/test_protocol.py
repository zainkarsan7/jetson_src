import math
from pathlib import Path
import sys
import time
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from oxe7_protocol import (encode, decode, Decoder, Link, Frame, FrameError,
                           ReplyTimeout, SensorError, measurement, monitor, settings)


class Port:
    def __init__(self, reply=b''):
        self.reply = reply; self.buffer = bytearray(); self.writes = []
    def reset_input_buffer(self): self.buffer.clear()
    def write(self, packet):
        self.writes.append(packet); self.buffer.extend(self.reply); return len(packet)
    @property
    def in_waiting(self): return min(3, len(self.buffer))  # Exercise fragmented USB reads.
    def read(self, count):
        value = bytes(self.buffer[:count]); del self.buffer[:count]
        if not value: time.sleep(.001)
        return value


class ProtocolTests(unittest.TestCase):
    def test_manufacturer_checksum_vector(self):
        self.assertEqual(encode(1, 10, 2), b'{1,010,2,101}')

    def test_negative_edge_and_units(self):
        m = measurement(decode(encode(1, 31, '-12.34', 0)))
        self.assertAlmostEqual(m['value_m'], -.01234); self.assertTrue(m['valid'])

    def test_no_edge_and_low_signal_are_not_zero_gap(self):
        for quality in range(1, 5):
            m = measurement(decode(encode(1, 31, 2.05, quality)))
            self.assertFalse(m['valid']); self.assertTrue(math.isnan(m['value_m']))
            self.assertEqual(m['raw'], 2.05)

    def test_invalid_sentinel_even_with_quality_zero(self):
        for value in ('9999.99', '-9999.99', 'nan', 'inf'):
            m = measurement(decode(encode(1, 31, value, 0)))
            self.assertFalse(m['valid']); self.assertTrue(math.isnan(m['value_m']))

    def test_unknown_quality_rejected(self):
        with self.assertRaises(FrameError): measurement(Frame(1, 31, ('2', '9')))

    def test_wrong_checksum_rejected(self):
        with self.assertRaises(FrameError): decode(b'{1,031,2.0,0,000}')

    def test_fragmentation_noise_and_multiple_frames(self):
        decoder = Decoder(); packet = encode(1, 31, 2.1, 0)
        result = []
        for byte in b'noise\r\n'+packet+packet:
            result.extend(decoder.feed(bytes([byte])))
        self.assertEqual(len(result), 2); self.assertEqual(result[0].command, 31)

    def test_decoder_resynchronizes_and_bounds_buffer(self):
        decoder = Decoder()
        frames = decoder.feed(b'{bad'+b'x'*2000+encode(1, 31, 2.0, 0))
        self.assertEqual(len(frames), 1); self.assertLessEqual(len(decoder.buffer), 1024)
        self.assertGreater(decoder.errors, 0)

    def test_no_frame_injection_or_broadcast(self):
        for fields in [(0, 31), (1, 31, '0},evil'), (1, 31, 'a\nb')]:
            with self.assertRaises(ValueError): encode(*fields)

    def test_request_matching_skips_other_address_command_and_echo(self):
        reply = encode(2, 31, 99, 0)+encode(1, 93, 0, 200)+encode(1, 31)+encode(1, 31, 2.1, 0)
        link = Link(Port(reply)); frame, _ = link.request(31)
        self.assertEqual(frame.fields, ('2.1', '0')); self.assertEqual(link.unsolicited, 3)

    def test_setter_with_explicit_local_echo(self):
        packet = encode(1, 0, 1)
        link = Link(Port(packet+packet), local_echo=True)
        self.assertEqual(link.request(0, 1)[0].fields, ('1',))

    def test_timeout_poison_prevents_late_reply_reuse(self):
        port = Port(); link = Link(port, timeout_s=.02)
        with self.assertRaises(ReplyTimeout): link.request(31)
        port.reply = encode(1, 31, 42, 0)
        with self.assertRaises(ReplyTimeout): link.request(31)
        self.assertEqual(len(port.writes), 1)

    def test_sensor_error_decoded(self):
        with self.assertRaises(SensorError) as raised:
            Link(Port(encode(1, 31, 'E', '005'))).request(31)
        self.assertEqual(raised.exception.code, 5)

    def test_bad_frame_does_not_hide_following_valid_reply(self):
        link = Link(Port(b'{1,031,2,0,000}'+encode(1, 31, 2.02, 0)))
        frame, _ = link.request(31)
        self.assertAlmostEqual(measurement(frame)['value_m'], .00202)
        self.assertEqual(link.decoder.errors, 1)

    def test_monitor_units_and_invalid_distance(self):
        a, d, valid = monitor(Frame(1, 93, ('-15.2', '200')))
        self.assertAlmostEqual(a, math.radians(-15.2)); self.assertEqual(d, .2); self.assertTrue(valid)
        self.assertFalse(monitor(Frame(1, 93, ('0', '9999.99')))[2])

    def test_settings_index_and_no_assumed_frame_from_flexmount(self):
        fields = ('0',)+tuple(str(i) for i in range(20))
        data = settings(Frame(1, 401, fields))
        self.assertEqual(data['measurement_type'], '9'); self.assertEqual(data['flex_mount_active'], '13')
        self.assertEqual(data['offset_mm'], '18')

    def test_settings_variant_with_field_of_view_status(self):
        fields = ('0',)+tuple(str(i) for i in range(21))
        data = settings(Frame(1, 401, fields))
        self.assertEqual(data['field_of_view_status'], '16')
        self.assertEqual(data['limit_left_mm'], '17')
        self.assertEqual(data['offset_mm'], '19')


if __name__ == '__main__': unittest.main()
