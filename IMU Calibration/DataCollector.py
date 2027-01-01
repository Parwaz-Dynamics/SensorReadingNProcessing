"""Record raw and 10 Hz averaged MPU6050 readings from the Teensy."""

import argparse
import csv
from datetime import datetime
from pathlib import Path
from statistics import fmean

try:
    import serial
except ImportError as exc:
    raise SystemExit(
        "pyserial is required. Install it with: python -m pip install pyserial"
    ) from exc


CSV_HEADER = (
    "t_us",
    "ax_raw",
    "ay_raw",
    "az_raw",
    "gx_raw",
    "gy_raw",
    "gz_raw",
    "temp_c",
)
BAUD_RATE = 115200
SAMPLES_PER_AVERAGE = 20


def parse_reading(
    line: str,
) -> tuple[int, int, int, int, int, int, int, float] | None:
    """Return one valid Teensy reading, or None for other serial output."""
    try:
        values = next(csv.reader([line.strip()]))
        if len(values) != len(CSV_HEADER):
            return None
        return (
            int(values[0]),
            int(values[1]),
            int(values[2]),
            int(values[3]),
            int(values[4]),
            int(values[5]),
            int(values[6]),
            float(values[7]),
        )
    except (StopIteration, ValueError):
        return None


def average_readings(
    readings: list[tuple[int, int, int, int, int, int, int, float]],
) -> tuple[float, ...]:
    """Average each column in a complete batch of readings."""
    return tuple(
        fmean(reading[column] for reading in readings)
        for column in range(len(CSV_HEADER))
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Save raw MPU6050 readings and their 10 Hz averages to CSV."
    )
    parser.add_argument(
        "port",
        help="Teensy serial port (for example, COM5 on Windows or /dev/ttyACM0 on Linux)",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="CSV output path (default: Datasets/imu_readings_<timestamp>.csv)",
    )
    args = parser.parse_args()

    output_directory = Path(__file__).resolve().parent / "Datasets"
    output_path = args.output or output_directory / (
        f"imu_readings_{datetime.now():%Y%m%d_%H%M%S}.csv"
    )
    averaged_path = output_path.with_name(
        f"{output_path.stem}_10hz{output_path.suffix}"
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    records_written = 0
    averages_written = 0

    try:
        with serial.Serial(args.port, BAUD_RATE, timeout=1) as teensy:
            with (
                output_path.open("w", newline="", encoding="utf-8") as output_file,
                averaged_path.open("w", newline="", encoding="utf-8") as averaged_file,
            ):
                writer = csv.writer(output_file)
                averaged_writer = csv.writer(averaged_file)
                writer.writerow(CSV_HEADER)
                averaged_writer.writerow(CSV_HEADER)
                print(
                    f"Recording from {args.port} to {output_path} "
                    f"and {averaged_path}. Press Ctrl+C to stop."
                )

                batch = []
                while True:
                    line = teensy.readline().decode("utf-8", errors="replace")
                    reading = parse_reading(line)
                    if reading is None:
                        continue

                    writer.writerow(reading)
                    records_written += 1
                    batch.append(reading)

                    if len(batch) == SAMPLES_PER_AVERAGE:
                        averaged = average_readings(batch)
                        averaged_writer.writerow((round(averaged[0]), *averaged[1:]))
                        averages_written += 1
                        batch.clear()

                    if records_written % 200 == 0:
                        print(
                            f"Recorded {records_written} raw samples and "
                            f"{averages_written} averaged samples."
                        )
    except KeyboardInterrupt:
        print(
            f"\nStopped. Recorded {records_written} raw samples to {output_path} "
            f"and {averages_written} averaged samples to {averaged_path}. "
            "Any incomplete 20-sample batch was omitted."
        )


if __name__ == "__main__":
    main()