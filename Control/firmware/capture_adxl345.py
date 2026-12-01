"""Explicit, sensor-only commissioning capture to JSON Lines on stdout.

Run on the wired Pi after voltage/address checks. Does not enable I2C, install
packages, change GPIO modes or drive motors. Requires smbus2 on that host.
"""
import argparse
from dataclasses import asdict
import json
import math
import sys
import time
from adxl345 import ADXL345, SensorFault


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bus', type=int, required=True)
    parser.add_argument('--addresses', type=lambda x: int(x, 0), nargs='+',
                        default=[0x53, 0x1D])
    parser.add_argument('--seconds', type=float, default=10)
    args = parser.parse_args()
    if args.bus < 0 or not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('Nonnegative bus and positive finite duration required')
    if len(set(args.addresses)) != len(args.addresses) or any(a not in (0x53, 0x1D) for a in args.addresses):
        parser.error('Choose distinct addresses from 0x53 and 0x1D')
    try:
        from smbus2 import SMBus
    except ImportError:
        parser.error('smbus2 is required on the acquisition host')
    sensors = []
    counts = {address: 0 for address in args.addresses}
    with SMBus(args.bus) as bus:
        try:
            for address in args.addresses:
                sensor = ADXL345(bus, address)
                sensor.configure()
                sensors.append(sensor)
            deadline = time.monotonic() + args.seconds
            last_data = {address: time.monotonic() for address in args.addresses}
            while time.monotonic() < deadline:
                for sensor in sensors:
                    batch = sensor.read_batch()
                    if batch.raw_xyz:
                        counts[sensor.address] += len(batch.raw_xyz)
                        last_data[sensor.address] = time.monotonic()
                        print(json.dumps(asdict(batch)), flush=True)
                    elif time.monotonic() - last_data[sensor.address] > 0.25:
                        raise SensorFault(f'No new data for 250 ms at 0x{sensor.address:02x}')
                time.sleep(0.02)
            if not all(counts.values()):
                raise SensorFault('Capture finished without data from every configured sensor')
        finally:
            for sensor in sensors:
                try:
                    sensor.standby()
                except OSError as exc:
                    print(f'Failed to put 0x{sensor.address:02x} into standby: {exc}', file=sys.stderr)
    print(json.dumps({'sample_counts': counts, 'calibrated': False,
                      'timestamp_basis': 'host retrieval window; sensors are not synchronized'}), file=sys.stderr)


if __name__ == '__main__':
    try:
        main()
    except (SensorFault, OSError) as exc:
        print(str(exc), file=sys.stderr)
        raise SystemExit(1)
