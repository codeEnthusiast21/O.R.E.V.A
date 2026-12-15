#!/usr/bin/env python3

import argparse
import csv
import math
import os
import signal
import time
from datetime import datetime, timezone
from threading import Event

stop_event = Event()


def handle_signal(signum, frame):
    stop_event.set()


def sample_clocks():
    mono_before = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    realtime = time.clock_gettime_ns(time.CLOCK_REALTIME)
    mono_after = time.clock_gettime_ns(time.CLOCK_MONOTONIC)

    mono_midpoint = (mono_before + mono_after) // 2

    return {
        "realtime_ns": realtime,
        "monotonic_midpoint_ns": mono_midpoint,
        "offset_ns": realtime - mono_midpoint,
        "measurement_width_ns": mono_after - mono_before,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--interval", type=float, default=1.0)
    args = parser.parse_args()

    if not math.isfinite(args.interval) or args.interval <= 0:
        parser.error("--interval must be a positive finite number")

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    sample_number = 0
    next_sample = time.monotonic()

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)

    with open(args.output, "w", newline="") as file:
        writer = csv.writer(file)

        writer.writerow([
            "sample",
            "realtime_ns",
            "monotonic_midpoint_ns",
            "offset_ns",
            "measurement_width_ns",
            "utc_iso"
        ])

        def write_sample():
            nonlocal sample_number

            values = sample_clocks()

            utc = datetime.fromtimestamp(
                values["realtime_ns"] / 1e9,
                tz=timezone.utc
            ).isoformat()

            sample_number += 1

            writer.writerow([
                sample_number,
                values["realtime_ns"],
                values["monotonic_midpoint_ns"],
                values["offset_ns"],
                values["measurement_width_ns"],
                utc
            ])

            file.flush()
            os.fsync(file.fileno())

            print(
                f"Sample {sample_number}: "
                f"offset={values['offset_ns'] / 1e6:.3f} ms, "
                f"width={values['measurement_width_ns'] / 1e3:.2f} us",
                flush=True
            )

        print(f"Clock mapping output: {args.output}", flush=True)

        try:
            while not stop_event.is_set():
                write_sample()

                next_sample += args.interval
                delay = next_sample - time.monotonic()

                if delay > 0:
                    stop_event.wait(delay)

        finally:
            print("Writing final clock sample...", flush=True)
            write_sample()

    print(f"Saved {sample_number} clock samples.", flush=True)


if __name__ == "__main__":
    main()
