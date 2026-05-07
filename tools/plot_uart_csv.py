#!/usr/bin/env python3
"""Live plot STM32 Lab7 UART CSV data.

Expected serial format:

    timestamp,raw_z,filtered_z
    125,1.027606,0.001096

Example:

    python3 tools/plot_uart_csv.py --port /dev/ttyACM0
    python3 tools/plot_uart_csv.py --port COM5 --save lab7_capture.csv
"""

from __future__ import annotations

import argparse
import csv
from collections import deque
from pathlib import Path

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import serial


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Plot raw_z and filtered_z from STM32 UART CSV.")
    parser.add_argument("--port", required=True, help="Serial port, for example /dev/ttyACM0 or COM5.")
    parser.add_argument("--baud", type=int, default=115200, help="UART baud rate. Default: 115200.")
    parser.add_argument("--window", type=float, default=10.0, help="Visible time window in seconds.")
    parser.add_argument("--save", type=Path, help="Optional CSV file path to save captured samples.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    max_points = max(64, int(args.window * 100 * 2))

    times = deque(maxlen=max_points)
    raw_values = deque(maxlen=max_points)
    filtered_values = deque(maxlen=max_points)

    csv_file = None
    writer = None
    if args.save:
        csv_file = args.save.open("w", newline="")
        writer = csv.writer(csv_file)
        writer.writerow(["timestamp_ms", "raw_z", "filtered_z"])

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    ser.reset_input_buffer()

    fig, ax = plt.subplots()
    raw_line, = ax.plot([], [], label="raw_z", color="#d55e00", linewidth=1.4)
    filtered_line, = ax.plot([], [], label="filtered_z", color="#0072b2", linewidth=1.8)

    ax.set_title("STM32 Lab7 FIR Filter: Accelerometer Z-axis")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Acceleration (g)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")

    def read_available_samples() -> None:
        while ser.in_waiting:
            try:
                line = ser.readline().decode("utf-8", errors="ignore").strip()
            except UnicodeDecodeError:
                continue

            if not line or line.startswith("timestamp"):
                continue

            parts = line.split(",")
            if len(parts) != 3:
                continue

            try:
                timestamp_ms = int(parts[0])
                raw_z = float(parts[1])
                filtered_z = float(parts[2])
            except ValueError:
                continue

            t = timestamp_ms / 1000.0
            times.append(t)
            raw_values.append(raw_z)
            filtered_values.append(filtered_z)

            if writer:
                writer.writerow([timestamp_ms, raw_z, filtered_z])
                csv_file.flush()

    def update(_frame: int):
        read_available_samples()

        if not times:
            return raw_line, filtered_line

        raw_line.set_data(times, raw_values)
        filtered_line.set_data(times, filtered_values)

        latest_time = times[-1]
        left = max(times[0], latest_time - args.window)
        ax.set_xlim(left, max(left + 1.0, latest_time))

        y_values = list(raw_values) + list(filtered_values)
        y_min = min(y_values)
        y_max = max(y_values)
        margin = max(0.05, (y_max - y_min) * 0.15)
        ax.set_ylim(y_min - margin, y_max + margin)

        return raw_line, filtered_line

    try:
        anim = animation.FuncAnimation(
            fig,
            update,
            interval=50,
            blit=False,
            cache_frame_data=False,
        )
        # Keep a live reference so matplotlib does not delete the animation.
        fig._lab7_animation = anim
        plt.show()
    finally:
        ser.close()
        if csv_file:
            csv_file.close()


if __name__ == "__main__":
    main()
