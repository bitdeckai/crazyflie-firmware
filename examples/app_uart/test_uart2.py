import struct
import unittest
import zlib
from unittest.mock import patch

from micropython.uart2_protocol import Decoder, GOTO, TELEMETRY
from swarm_goto import goto_packet


def frame(kind, payload):
    header = struct.pack("<2sBBHHI", b"\xaa\x55", 2, kind, len(payload), 42, 23964)
    return header + payload + struct.pack("<I", zlib.crc32(header + payload))


class ProtocolTest(unittest.TestCase):
    def test_swarm_target_to_micropython(self):
        with patch("swarm_goto.secrets.randbits", return_value=123):
            packet = goto_packet(0.4, 0, 0, 1.57, 2, True)
        self.assertEqual(packet[:4], b"\xaa\x55\x02\x02")
        wire = frame(packet[3], packet[4:])
        self.assertEqual(wire[-4:], bytes.fromhex("1b 4b 33 7c"))
        decoder = Decoder()
        messages = [m for b in wire for m in decoder.feed(bytes([b]))]
        (kind, target), = messages
        self.assertEqual((kind, target["command_id"], target["relative"]), (GOTO, 123, 1))
        self.assertAlmostEqual(target["yaw_rad"], 1.57, places=6)

    def test_resync_and_skip_unknown_type(self):
        telemetry = frame(1, struct.pack("<20fHBBbB", *range(19), 3.875, 526, 40, 0, 0, 0))
        bad = telemetry[:-1] + bytes([telemetry[-1] ^ 1])
        decoder = Decoder()
        stream = b"noise" + bad + frame(77, b"\xaa\x55") + telemetry
        (kind, state), = decoder.feed(stream)
        self.assertEqual(decoder.errors, 1)
        self.assertEqual((kind, state["vbat_V"], state["supervisor"]), (TELEMETRY, 3.875, 526))

    def test_reject_invalid_targets(self):
        for x, duration in ((float("nan"), 1), (1, 0), (1, -1)):
            with self.assertRaises(ValueError):
                goto_packet(x, 0, 0, 0, duration)
            payload = struct.pack("<I5fB", 1, x, 0, 0, 0, duration, 0)
            self.assertEqual(list(Decoder().feed(frame(2, payload))), [])
