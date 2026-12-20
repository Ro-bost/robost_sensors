#!/usr/bin/env python3
"""EBIMU-9DOFV6 ASCII receive/quality test for quadruped state estimation.

Protocol: EBIMU-9DOFV6_rev12.pdf, sections 5-1 and 6-1.
Default expects Euler + gyro + gravity-included accel + timestamp.
Use --configure --orientation quaternion to select the native quaternion output.
This is a sensor-frame diagnostic, NOT a robot-frame/ROS orientation conversion.
"""

import argparse
import csv
import math
import time
from dataclasses import dataclass
from pathlib import Path

G = 9.80665  # standard gravity [m/s^2]
TIMESTAMP_WRAP_MS = 60_000
BAUD_COMMANDS = {9600: 1, 19200: 2, 38400: 3, 57600: 4, 115200: 5,
                 230400: 6, 460800: 7, 921600: 8}


@dataclass(frozen=True)
class Sample:
    orientation: tuple[float, ...]  # RPY [deg], or quaternion [x,y,z,w]
    gyro: tuple[float, ...]         # sensor-frame [rad/s]
    accel: tuple[float, ...]        # sensor-frame [m/s^2], includes gravity
    timestamp: int                 # sensor clock [ms], wraps every minute


def parse_sample(line: bytes, orientation: str) -> Sample:
    n = 4 if orientation == "quaternion" else 3
    if not line.startswith(b"*"):
        raise ValueError("not an ASCII data frame")
    fields = line[1:].decode("ascii").strip().split(",")
    if len(fields) != n + 7:
        raise ValueError(f"expected {n + 7} fields, got {len(fields)}")
    values = tuple(float(field) for field in fields)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("non-finite field")
    ts = values[-1]
    if not ts.is_integer() or not 0 <= ts <= TIMESTAMP_WRAP_MS:
        raise ValueError("invalid timestamp")
    if orientation == "quaternion":
        # Device wire order is qz,qy,qx,qw (Rev1.2, section 6-1-4).
        z, y, x, w = values[:n]
        attitude = (x, y, z, w)
    else:
        attitude = values[:n]
    return Sample(attitude, tuple(math.radians(v) for v in values[n:n+3]),
                  tuple(v * G for v in values[n+3:n+6]), int(ts))


def timestamp_delta(previous: int, current: int) -> tuple[int, bool]:
    # A normal rollover is close to the 60 s boundary, not an arbitrary reset.
    wrapped = previous >= 59_000 and current <= 1_000
    if wrapped:
        return max(1, TIMESTAMP_WRAP_MS - previous + current), True
    return current - previous, False


def fmt(values):
    return "[" + ", ".join(f"{v: .4f}" for v in values) + "]"


class Stats:
    def __init__(self, period_ms):
        self.period_ms = period_ms
        self.samples = 0
        self.invalid = 0
        self.ignored = 0
        self.long_gaps = 0
        self.duplicate_ts = 0
        self.backward_ts = 0
        self.rollovers = 0
        self.bad_orientation = 0
        self.min_accel_norm = math.inf
        self.max_accel_norm = 0.0
        self.sum_accel_norm = 0.0
        self.sum_gyro_squared = 0.0
        self.gyro_sum = [0.0] * 3
        self.gyro_square_sum = [0.0] * 3
        self.accel_sum = [0.0] * 3
        self.accel_square_sum = [0.0] * 3
        self.delta_count = 0
        self.delta_sum = 0.0
        self.max_delta = 0
        self.last_ts = None
        self.latest = None
        self.first_at = None
        self.last_at = None
        self.last_error = ""
        self.run_elapsed = 0.0
        self.frame_bytes = 0
        self.max_frame_bytes = 0
        self.max_host_gap = 0.0

    def add(self, sample, host_time, orientation, frame_bytes=0):
        self.samples += 1
        self.frame_bytes += frame_bytes
        self.max_frame_bytes = max(self.max_frame_bytes, frame_bytes)
        if self.first_at is None:
            self.first_at = host_time
        if self.last_at is not None:
            self.max_host_gap = max(self.max_host_gap, host_time - self.last_at)
        self.last_at = host_time
        self.latest = sample
        if self.last_ts is not None:
            dt, wrapped = timestamp_delta(self.last_ts, sample.timestamp)
            self.rollovers += int(wrapped)
            if dt == 0:
                self.duplicate_ts += 1
            elif dt < 0:
                self.backward_ts += 1
            else:
                self.delta_count += 1
                self.delta_sum += dt
                self.max_delta = max(self.max_delta, dt)
                self.long_gaps += int(dt > 1.5 * self.period_ms)
        self.last_ts = sample.timestamp
        accel_norm = math.hypot(*sample.accel)
        self.min_accel_norm = min(self.min_accel_norm, accel_norm)
        self.max_accel_norm = max(self.max_accel_norm, accel_norm)
        self.sum_accel_norm += accel_norm
        self.sum_gyro_squared += sum(v*v for v in sample.gyro)
        for i in range(3):
            for sums, squares, vec in ((self.gyro_sum, self.gyro_square_sum, sample.gyro),
                                       (self.accel_sum, self.accel_square_sum, sample.accel)):
                sums[i] += vec[i]
                squares[i] += vec[i] ** 2
        if orientation == "quaternion":
            self.bad_orientation += int(abs(math.hypot(*sample.orientation) - 1) > 0.02)
        else:
            r, p, y = sample.orientation
            self.bad_orientation += int(abs(r) > 180.01 or abs(p) > 90.01 or abs(y) > 180.01)

    @property
    def host_hz(self):
        if self.samples < 2 or self.last_at <= self.first_at:
            return 0.0
        return (self.samples - 1) / (self.last_at - self.first_at)

    @property
    def sensor_hz(self):
        return 1000 * self.delta_count / self.delta_sum if self.delta_sum else 0.0

    def show_live(self, orientation):
        if self.latest is None:
            print(f"Waiting for valid frames... malformed={self.invalid}, ignored={self.ignored}")
            if self.last_error:
                print(f"  Last error: {self.last_error}")
            return
        s = self.latest
        attitude_label = "Quaternion xyzw" if orientation == "quaternion" else "RPY [deg]"
        norm = f" |q|={math.hypot(*s.orientation):.5f}" if orientation == "quaternion" else ""
        print(f"RX={self.host_hz:6.1f} Hz  sensor={self.sensor_hz:6.1f} Hz  "
              f"frames={self.samples}  invalid={self.invalid}  gap={self.long_gaps}  "
              f"timestamp={s.timestamp} ms")
        print(f"  {attitude_label:16} {fmt(s.orientation)}{norm}")
        print(f"  Gyro [rad/s]     {fmt(s.gyro)}")
        print(f"  Accel [m/s^2]    {fmt(s.accel)}  |a|={math.hypot(*s.accel) / G:.3f} g", flush=True)

    def summary(self, stationary, baud=115200):
        expected_hz = 1000 / self.period_ms
        print("\n=== IMU test summary ===")
        print(f"Valid frames: {self.samples}, malformed: {self.invalid}, non-data lines: {self.ignored}")
        if not self.samples:
            print("FAIL: no valid frames. Check port, baud, output mode and sensor configuration.")
            if self.last_error:
                print(f"Last parse error: {self.last_error}")
            return False
        print(f"RX rate (host): {self.host_hz:.2f} Hz / expected {expected_hz:.2f} Hz")
        overall_hz = self.samples / max(self.run_elapsed, 1e-9)
        print(f"Overall receive rate (entire test): {overall_hz:.2f} Hz")
        print(f"RX rate (sensor timestamps): {self.sensor_hz:.2f} Hz")
        print(f"Maximum host parse-time gap: {self.max_host_gap*1000:.2f} ms")
        if self.frame_bytes:
            # UART 8N1 = 10 transmitted bits per byte, including start/stop bits.
            # Only valid received frames are counted; this is not a physical wire capture.
            avg_bytes = self.frame_bytes / self.samples
            required = expected_hz * avg_bytes * 10
            peak_required = expected_hz * self.max_frame_bytes * 10
            print(f"ASCII frame length average/max: {avg_bytes:.2f}/{self.max_frame_bytes} bytes")
            print(f"Estimated UART occupancy at target Hz (avg/max frame size): "
                  f"{100*required/baud:.1f}%/{100*peak_required/baud:.1f}%")
            if required > 0.85*baud or peak_required > baud:
                print("  WARN: limited UART headroom; longer frames during motion may reduce output rate.")
        print(f"Timestamp gaps (> {1.5*self.period_ms:g} ms): {self.long_gaps}; duplicates: "
              f"{self.duplicate_ts}; backwards: {self.backward_ts}; rollovers: {self.rollovers}")
        if self.delta_count:
            print(f"Sensor dt average/max: {self.delta_sum/self.delta_count:.2f}/{self.max_delta} ms")
        print(f"Invalid orientation (range/norm): {self.bad_orientation}")
        n = self.samples
        accel_mean = self.sum_accel_norm / n / G
        gyro_rms = math.sqrt(self.sum_gyro_squared / n)
        print(f"Accel magnitude [g] min/mean/max: {self.min_accel_norm/G:.3f}/"
              f"{accel_mean:.3f}/{self.max_accel_norm/G:.3f}")
        print(f"Gyro vector RMS [rad/s]: {gyro_rms:.5f}")
        for label, total, squares in (("Gyro [rad/s]", self.gyro_sum, self.gyro_square_sum),
                                       ("Accel [m/s^2]", self.accel_sum, self.accel_square_sum)):
            mean = [v/n for v in total]
            std = [math.sqrt(max(0.0, sq/n-m*m)) for sq, m in zip(squares, mean)]
            print(f"{label} mean={fmt(mean)}  std={fmt(std)}")
        checks = [
            ("At least 2 valid frames", n >= 2),
            ("Host rate within 10% of expected", abs(self.host_hz-expected_hz) <= 0.1*expected_hz),
            ("Overall received frames cover test duration", abs(overall_hz-expected_hz) <= 0.1*expected_hz),
            ("No prolonged silence at test end", self.run_elapsed-self.last_at <= max(0.2, 3*self.period_ms/1000)),
            ("Sensor rate within 10% of expected", abs(self.sensor_hz-expected_hz) <= 0.1*expected_hz),
            ("No malformed frames", self.invalid == 0),
            ("No timestamp gaps/duplicates/backwards", self.long_gaps == self.duplicate_ts == self.backward_ts == 0),
            ("Orientation range/norm", self.bad_orientation == 0),
        ]
        if stationary:
            # Loose bench-test thresholds, not calibration or control acceptance criteria.
            checks += [("Stationary mean |a| in 0.9-1.1 g", 0.9 <= accel_mean <= 1.1),
                       ("Stationary gyro RMS < 0.10 rad/s", gyro_rms < 0.10)]
        for label, ok in checks:
            print(f"  {'PASS' if ok else 'WARN'}: {label}")
        print("Bench diagnostic only: sensor axes, mounting, attitude convention and bias need validation.")
        return all(ok for _, ok in checks)


def send_command(ser, command):
    ser.reset_input_buffer()
    ser.write(f"<{command}>".encode("ascii"))
    ser.flush()
    deadline = time.monotonic() + 2.0
    response = bytearray()
    while time.monotonic() < deadline:
        response.extend(ser.read(ser.in_waiting or 1))
        if b"<ok>" in response:
            print(f"  <{command}> OK", flush=True)
            return
        if b"<er>" in response:
            break
    raise RuntimeError(f"<{command}> did not return <ok>; response={bytes(response[:200])!r}")


def configure_sensor(ser, orientation, period_ms):
    """Apply only output settings. No calibration/magnetometer fusion changes."""
    commands = ("soc1", "sof2" if orientation == "quaternion" else "sof1", "sog1", "soa1",
                "som0", "sod0", "sot0", "sots1", f"sor{period_ms}")
    print("Applying persistent IMU output settings (--configure)...", flush=True)
    for command in commands:
        send_command(ser, command)


def set_sensor_baud(ser, target_baud):
    """Sensor acknowledges at old baud; then change host baud to match (manual 6-1-1)."""
    old_baud = ser.baudrate
    if target_baud == old_baud:
        print(f"Baud already {target_baud}; no change needed.", flush=True)
        return
    print(f"Changing persistent UART baud {old_baud} -> {target_baud}...", flush=True)
    try:
        send_command(ser, f"sb{BAUD_COMMANDS[target_baud]}")
        ser.baudrate = target_baud
        time.sleep(0.1)
        ser.reset_input_buffer()
    except (OSError, RuntimeError, ValueError) as exc:
        raise RuntimeError(f"Baud change not verified: {exc}. Sensor might use either {old_baud} or "
                           f"{target_baud}; reconnect at the actual baud before sending more settings.") from exc


def apply_settings(ser, args):
    """Increase bandwidth before raising Hz; reduce Hz before lowering bandwidth."""
    if not (args.configure or args.set_rate or args.set_baud is not None):
        return
    ser.write(b">")  # release a previous <cfg> state, if present
    time.sleep(0.1)
    if args.set_baud is not None and args.set_baud > ser.baudrate:
        set_sensor_baud(ser, args.set_baud)
    if args.configure:
        configure_sensor(ser, args.orientation, args.period_ms)
    elif args.set_rate:
        print(f"Applying persistent output period {args.period_ms} ms...", flush=True)
        send_command(ser, f"sor{args.period_ms}")
    if args.set_baud is not None and args.set_baud < ser.baudrate:
        set_sensor_baud(ser, args.set_baud)


def receive(ser, args, writer):
    ser.reset_input_buffer()
    stats = Stats(args.period_ms)
    warmup_stats = Stats(args.period_ms) if args.warmup else None
    rx_buffer = bytearray()
    start = time.monotonic()
    measurement_start = None if warmup_stats is not None else start
    last_display = start
    started_again = False
    if warmup_stats is not None:
        print(f"Startup warm-up: {args.warmup:g} s (reported separately; not included in CSV).", flush=True)
    try:
        while True:
            now = time.monotonic()
            if measurement_start is None and now - start >= args.warmup:
                print(f"Startup summary: frames={warmup_stats.samples}, malformed={warmup_stats.invalid}, "
                      f"non-data={warmup_stats.ignored}, timestamp gaps={warmup_stats.long_gaps}, "
                      f"duplicates={warmup_stats.duplicate_ts}, backwards={warmup_stats.backward_ts}, "
                      f"max sensor dt={warmup_stats.max_delta} ms", flush=True)
                if not warmup_stats.samples:
                    print("  WARN: no valid frames during startup.", flush=True)
                # Keep the live receive buffer, including any partial frame. Do not flush again.
                measurement_start = now
                last_display = now
                print("Starting timed measurement.", flush=True)
            measuring = measurement_start is not None
            if measuring and args.duration and now - measurement_start >= args.duration:
                break
            active = stats if measuring else warmup_stats
            origin = measurement_start if measuring else start
            rx_buffer.extend(ser.read(ser.in_waiting or 1))
            while b"\n" in rx_buffer:
                line, _, rest = rx_buffer.partition(b"\n")
                rx_buffer[:] = rest
                frame_bytes = len(line) + 1  # includes CR, LF and all ASCII fields
                line = line.strip()
                if not line.startswith(b"*"):
                    active.ignored += 1
                    continue
                try:
                    sample = parse_sample(line, args.orientation)
                except (ValueError, UnicodeError) as exc:
                    active.invalid += 1
                    active.last_error = str(exc)
                    continue
                elapsed = time.monotonic() - origin
                active.add(sample, elapsed, args.orientation, frame_bytes)
                if writer and measuring:
                    writer.writerow([f"{elapsed:.6f}", *sample.orientation, *sample.gyro,
                                     *sample.accel, sample.timestamp])
            if len(rx_buffer) > 4096:
                active.invalid += 1
                active.last_error = "no newline in 4096 bytes (check ASCII mode and baud)"
                rx_buffer.clear()
            now = time.monotonic()
            startup_samples = warmup_stats.samples if warmup_stats is not None else 0
            startup_invalid = warmup_stats.invalid if warmup_stats is not None else 0
            if not (stats.samples or startup_samples) and not started_again and now - start >= 1.0:
                # A previous <cfg> can halt the stream until '>' (manual 6-4-1).
                # <start> is non-persistent; use it only if the stream is silent.
                if stats.invalid == 0 and startup_invalid == 0:
                    print("No data yet: sending '>' and <start> to resume output.", flush=True)
                    ser.write(b">")
                    time.sleep(0.1)
                    ser.write(b"<start>")
                    ser.flush()
                started_again = True
            if measuring and now - last_display >= 1.0:
                stats.show_live(args.orientation)
                last_display = now
    except KeyboardInterrupt:
        print("\nStopped by user.")
    stats.run_elapsed = time.monotonic() - measurement_start if measurement_start is not None else 0.0
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200, help="current sensor UART baud")
    parser.add_argument("--set-baud", type=int, choices=tuple(BAUD_COMMANDS),
                        help="change persistent sensor baud and reconnect host; requires --set-rate or --configure")
    parser.add_argument("--orientation", choices=("euler", "quaternion"), default="euler")
    parser.add_argument("--period-ms", type=int, default=10, help="expected output period (default 10 ms / 100 Hz)")
    parser.add_argument("--configure", action="store_true", help="write output settings to persistent IMU memory")
    parser.add_argument("--set-rate", action="store_true", help="write ONLY output period (--period-ms) to IMU memory")
    parser.add_argument("--duration", type=float, default=10, help="test seconds; 0 = until Ctrl+C")
    parser.add_argument("--warmup", type=float, default=0, help="startup seconds reported separately, not included in test/CSV; default 0")
    parser.add_argument("--stationary", action="store_true", help="add stationary accelerometer and gyro checks")
    parser.add_argument("--csv", type=Path, help="save SI-unit samples to a NEW CSV file (no overwrite)")
    args = parser.parse_args()
    if not 1 <= args.period_ms <= 1000 or not math.isfinite(args.duration) or args.duration < 0 or args.baud <= 0:
        parser.error("period-ms must be 1..1000, duration finite and >= 0, and baud positive")
    if not math.isfinite(args.warmup) or args.warmup < 0:
        parser.error("--warmup must be finite and >= 0")
    if args.set_baud is not None and not (args.set_rate or args.configure):
        parser.error("--set-baud requires --set-rate or --configure to use a known output period")
    try:
        import serial
    except ImportError:
        parser.exit(1, "pyserial missing; activate .venv or install pyserial.\n")
    csv_file = None
    try:
        with serial.Serial(args.port, args.baud, timeout=0.05, write_timeout=1, exclusive=True) as ser:
            time.sleep(0.2)
            apply_settings(ser, args)
            writer = None
            if args.csv:
                csv_file = args.csv.open("x", newline="")
                writer = csv.writer(csv_file)
                attitude_columns = (["qx", "qy", "qz", "qw"] if args.orientation == "quaternion"
                                    else ["roll_deg", "pitch_deg", "yaw_deg"])
                writer.writerow(["host_elapsed_s", *attitude_columns, "gx_rad_s", "gy_rad_s", "gz_rad_s",
                                 "ax_m_s2", "ay_m_s2", "az_m_s2", "sensor_timestamp_ms"])
            print(f"Testing {args.port} @ {ser.baudrate} baud, {args.orientation}, "
                  f"expected {1000/args.period_ms:g} Hz. Ctrl+C to stop.", flush=True)
            stats = receive(ser, args, writer)
            passed = stats.summary(args.stationary, ser.baudrate)
            if args.csv:
                print(f"Saved {stats.samples} samples: {args.csv}")
            return 0 if passed else 2
    except (OSError, serial.SerialException, RuntimeError) as exc:
        print(f"ERROR: {exc}")
        print("Check the port and permissions; close other serial readers before running.")
        return 1
    except KeyboardInterrupt:
        print("\nInterrupted.")
        return 130
    finally:
        if csv_file:
            csv_file.close()


if __name__ == "__main__":
    raise SystemExit(main())
