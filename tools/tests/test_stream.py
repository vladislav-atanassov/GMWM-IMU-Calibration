import json
import struct
import tempfile
import unittest
from argparse import Namespace
from pathlib import Path
from unittest.mock import patch

from gmwm import __main__ as cli
from gmwm.stream import decode_imu, decode_window, write_dataset


def packet(seq, source=2, payload=struct.pack("<BB7h", 0x40, 0x42, 256, 1, -2, 3, -4, 5, -6)):
    return struct.pack("<IHHI", 0xC0DEC0DE, source, len(payload), seq) + payload


class StreamTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.log = Path(directory.name) / "test.bin"

    def test_record_and_read(self):
        # Split the first header across serial reads, then stop after two frames.
        data = b"junk" + packet(3) + packet(4) + packet(5)
        args = Namespace(output=self.log, duration=None, sample_time=2/104)
        with patch.object(cli, "_open_port") as port, patch.object(cli, "_keep_awake"), patch("time.sleep"):
            port.return_value.read.side_effect = [data[:6], data[6:]]
            cli.cmd_record(args)
        self.assertEqual(self.log.read_bytes(), packet(3) + packet(4))
        header, raw = decode_window(self.log)
        live = decode_imu(packet(3)[12:])
        self.assertEqual(header["temp"], [live["temp_c"]] * 2)
        self.assertEqual(header["fs"], 104)
        self.assertEqual(struct.unpack_from("<6h", raw), (1, -2, 3, -4, 5, -6))
        self.assertEqual(live["gyro_dps"][1], [-2 * header["gyro_scale"]])

    def test_gaps_count_toward_window_time(self):
        self.log.write_bytes(packet(10) + packet(11) + packet(14) + packet(15))
        header, _ = decode_window(self.log, (0.5/104, 5/104))
        self.assertEqual(header["seq"], [11, 14])
        self.assertEqual(header["lost_blocks"], 2)
        self.assertEqual(header["t0_s"], 1/104)

    def test_invalid_recordings(self):
        changed_gyro = packet(5).replace(b"\x40\x42", b"\x40\x40")
        for other in (packet(4), packet(3), packet(5, 1, b"1234"), changed_gyro):
            with self.subTest(other=other), self.assertRaises(ValueError):
                self.log.write_bytes(packet(4) + other)
                decode_window(self.log)

    def test_unsigned_emulator(self):
        raw = struct.pack("<HH", 32768, 65535)
        self.log.write_bytes(packet(1, 1, raw) + packet(2, 1, raw)[:-1])
        output = self.log.with_suffix(".json")
        with self.assertWarns(UserWarning):
            write_dataset(self.log, output, [0, 1])
        header = json.loads(output.read_text())
        self.assertEqual(header["samples"], 1)
        self.assertEqual(header["fs"], 1000)
        self.assertEqual((output.parent / header["samples_file"]).read_bytes(), raw)
