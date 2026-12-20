"""Hardware-independent tests for the ASCII diagnostic protocol."""
import csv
import io
import math
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import patch

import imu_quadruped_test as imu


class ProtocolTests(unittest.TestCase):
    def test_quaternion_wire_order_and_units(self):
        s = imu.parse_sample(b"*0.3,0.2,0.1,0.9274,180,-90,0,0,0,1,59990\r\n", "quaternion")
        self.assertEqual(s.orientation, (0.1, 0.2, 0.3, 0.9274))
        self.assertEqual(s.gyro, (math.pi, -math.pi / 2, 0))
        self.assertEqual(s.accel, (0, 0, imu.G))
        self.assertEqual(s.timestamp, 59990)

    def test_euler(self):
        s = imu.parse_sample(b"*10,20,30,0,0,0,0,0,1,5", "euler")
        self.assertEqual(s.orientation, (10, 20, 30))
        self.assertEqual(s.accel, (0, 0, imu.G))

    def test_malformed_frames(self):
        for line in (b"*1,2", b"*nan,0,0,0,0,0,0,0,1,100",
                     b"*0,0,0,0,0,0,0,0,1,100.5", b"<ok>"):
            with self.subTest(line=line), self.assertRaises(ValueError):
                imu.parse_sample(line, "euler")

    def test_timestamp_rollover_and_backwards(self):
        self.assertEqual(imu.timestamp_delta(59990, 0), (10, True))
        self.assertEqual(imu.timestamp_delta(59999, 0), (1, True))
        self.assertEqual(imu.timestamp_delta(100, 90), (-10, False))


class FakeCommandSerial:
    def __init__(self, baud):
        self._baud = baud
        self.commands = []
        self.pending = b""

    @property
    def baudrate(self):
        return self._baud

    @baudrate.setter
    def baudrate(self, value):
        self.commands.append(("host_baud", value))
        self._baud = value

    def reset_input_buffer(self):
        self.pending = b""

    def write(self, data):
        self.commands.append((self.baudrate, data))
        self.pending = b"<ok>" if data.startswith(b"<") else b""

    def flush(self):
        pass

    @property
    def in_waiting(self):
        return len(self.pending)

    def read(self, n):
        result, self.pending = self.pending[:n], self.pending[n:]
        return result


class SettingsTests(unittest.TestCase):
    @patch("imu_quadruped_test.time.sleep", return_value=None)
    def test_increase_baud_before_rate(self, _sleep):
        ser = FakeCommandSerial(115200)
        args = SimpleNamespace(configure=False, set_rate=True, set_baud=460800,
                               period_ms=5, orientation="quaternion")
        with redirect_stdout(io.StringIO()):
            imu.apply_settings(ser, args)
        self.assertEqual(ser.commands, [(115200, b">"), (115200, b"<sb7>"),
                                        ("host_baud", 460800), (460800, b"<sor5>")])

    @patch("imu_quadruped_test.time.sleep", return_value=None)
    def test_decrease_rate_before_baud(self, _sleep):
        ser = FakeCommandSerial(460800)
        args = SimpleNamespace(configure=False, set_rate=True, set_baud=115200,
                               period_ms=10, orientation="quaternion")
        with redirect_stdout(io.StringIO()):
            imu.apply_settings(ser, args)
        self.assertEqual(ser.commands, [(460800, b">"), (460800, b"<sor10>"),
                                        (460800, b"<sb5>"), ("host_baud", 115200)])


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def monotonic(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds


class FakeStream:
    def __init__(self, clock):
        self.clock = clock
        self.i = 0

    def reset_input_buffer(self):
        pass

    @property
    def in_waiting(self):
        return 80

    def read(self, _n):
        self.clock.t += 0.001
        i = self.i
        self.i += 1
        if i == 6:
            return b"*broken\r\n"
        timestamp = 43969 + i + (130 if i >= 7 else 0)
        return f"*0,0,0,1,0,0,0,0,0,1,{timestamp}\r\n".encode("ascii")


class ReceiveTests(unittest.TestCase):
    def run_receive(self, warmup):
        clock = FakeClock()
        stream = FakeStream(clock)
        args = SimpleNamespace(period_ms=1, orientation="quaternion", duration=0.25, warmup=warmup)
        output, log = io.StringIO(), io.StringIO()
        with patch.object(imu, "time", clock), redirect_stdout(log):
            stats = imu.receive(stream, args, csv.writer(output))
        return stats, list(csv.reader(io.StringIO(output.getvalue()))), log.getvalue()

    def test_errors_counted_without_warmup(self):
        stats, rows, _ = self.run_receive(0)
        self.assertEqual(stats.invalid, 1)
        self.assertEqual(stats.long_gaps, 1)
        self.assertEqual(stats.samples, len(rows))

    def test_warmup_errors_separated_and_reported(self):
        stats, rows, log = self.run_receive(0.1)
        self.assertEqual(stats.samples, 250)
        self.assertEqual(stats.invalid, 0)
        self.assertEqual(stats.long_gaps, 0)
        self.assertEqual(stats.samples, len(rows))
        self.assertIn("malformed=1", log)
        self.assertIn("timestamp gaps=1", log)
        self.assertIn("max sensor dt=132 ms", log)
        self.assertAlmostEqual(float(rows[0][0]), 0.001, places=5)

    def test_all_target_rates(self):
        for period, baud in ((10, 115200), (5, 460800), (2, 460800), (1, 921600)):
            with self.subTest(period=period, baud=baud):
                stats = imu.Stats(period)
                n = 1000 // period
                for i in range(n):
                    line = f"*0,0,0,1,0,0,0,0,0,1,{(59990+i*period)%60000}\r\n".encode()
                    stats.add(imu.parse_sample(line, "quaternion"), i*period/1000, "quaternion", len(line))
                stats.run_elapsed = 1.0
                self.assertEqual(stats.rollovers, 1)
                self.assertEqual(stats.long_gaps, 0)
                with redirect_stdout(io.StringIO()):
                    self.assertTrue(stats.summary(True, baud))


if __name__ == "__main__":
    unittest.main()
