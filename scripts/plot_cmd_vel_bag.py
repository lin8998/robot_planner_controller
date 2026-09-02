#!/usr/bin/env python3

import argparse
import csv
import html
import math
from pathlib import Path
from typing import List, Sequence, Tuple

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


Sample = Tuple[int, float, float, float, float, float, float]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Export geometry_msgs/msg/Twist samples from a ROS2 bag and "
            "draw linear.x and angular.z against bag time."
        )
    )
    parser.add_argument("bag", type=Path, help="ROS2 bag directory")
    parser.add_argument(
        "--topic", default="/cmd_vel", help="Twist topic (default: /cmd_vel)"
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="output directory (default: <bag_name>_cmd_vel_report)",
    )
    parser.add_argument(
        "--storage-id", default="sqlite3", help="rosbag storage plugin"
    )
    return parser.parse_args()


def read_twist_samples(
    bag_path: Path, topic: str, storage_id: str
) -> List[Sample]:
    if not bag_path.is_dir():
        raise RuntimeError(f"bag directory does not exist: {bag_path}")
    if not (bag_path / "metadata.yaml").is_file():
        raise RuntimeError(f"metadata.yaml was not found in: {bag_path}")

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )

    topic_types = {
        metadata.name: metadata.type for metadata in reader.get_all_topics_and_types()
    }
    if topic not in topic_types:
        available = ", ".join(sorted(topic_types))
        raise RuntimeError(
            f"topic {topic} is not in the bag; available topics: {available}"
        )
    if topic_types[topic] != "geometry_msgs/msg/Twist":
        raise RuntimeError(
            f"topic {topic} has type {topic_types[topic]}, expected geometry_msgs/msg/Twist"
        )

    message_type = get_message(topic_types[topic])
    samples: List[Sample] = []
    while reader.has_next():
        topic_name, serialized_data, timestamp_ns = reader.read_next()
        if topic_name != topic:
            continue
        message = deserialize_message(serialized_data, message_type)
        samples.append(
            (
                timestamp_ns,
                message.linear.x,
                message.linear.y,
                message.linear.z,
                message.angular.x,
                message.angular.y,
                message.angular.z,
            )
        )

    if not samples:
        raise RuntimeError(f"topic {topic} contains no messages")
    return samples


def write_csv(samples: Sequence[Sample], output_path: Path) -> None:
    start_ns = samples[0][0]
    with output_path.open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(
            [
                "time_s",
                "bag_timestamp_ns",
                "linear_x_mps",
                "linear_y_mps",
                "linear_z_mps",
                "angular_x_degps",
                "angular_y_degps",
                "angular_z_degps",
            ]
        )
        for sample in samples:
            writer.writerow(
                [
                    f"{(sample[0] - start_ns) / 1e9:.9f}",
                    sample[0],
                    *sample[1:4],
                    *[math.degrees(value) for value in sample[4:7]],
                ]
            )


def padded_range(values: Sequence[float]) -> Tuple[float, float]:
    minimum = min(min(values), 0.0)
    maximum = max(max(values), 0.0)
    if math.isclose(minimum, maximum, abs_tol=1e-12):
        padding = max(0.1, abs(minimum) * 0.1)
    else:
        padding = 0.1 * (maximum - minimum)
    return minimum - padding, maximum + padding


def step_path(
    times: Sequence[float],
    values: Sequence[float],
    x_of,
    y_of,
) -> str:
    commands = [f"M {x_of(times[0]):.2f} {y_of(values[0]):.2f}"]
    for index in range(1, len(times)):
        x = x_of(times[index])
        commands.append(f"H {x:.2f}")
        commands.append(f"V {y_of(values[index]):.2f}")
    return " ".join(commands)


def make_panel(
    times: Sequence[float],
    values: Sequence[float],
    title: str,
    unit: str,
    top: float,
    color: str,
    width: float,
    left: float,
    right: float,
    panel_height: float,
) -> str:
    plot_width = width - left - right
    duration = max(times[-1], 1e-9)
    y_min, y_max = padded_range(values)
    y_span = y_max - y_min
    x_of = lambda time: left + time / duration * plot_width
    y_of = lambda value: top + panel_height - (value - y_min) / y_span * panel_height

    parts = [
        f'<rect x="{left}" y="{top}" width="{plot_width}" '
        f'height="{panel_height}" fill="#ffffff" stroke="#333333"/>',
        f'<text x="{left}" y="{top - 16}" class="panel-title">'
        f'{html.escape(title)}</text>',
    ]

    for tick in range(6):
        ratio = tick / 5.0
        x = left + ratio * plot_width
        time_value = ratio * duration
        parts.append(
            f'<line x1="{x}" y1="{top}" x2="{x}" y2="{top + panel_height}" '
            'class="grid"/>'
        )
        parts.append(
            f'<text x="{x}" y="{top + panel_height + 24}" '
            f'class="tick" text-anchor="middle">{time_value:.2f}</text>'
        )

        y = top + panel_height - ratio * panel_height
        value = y_min + ratio * y_span
        parts.append(
            f'<line x1="{left}" y1="{y}" x2="{left + plot_width}" y2="{y}" '
            'class="grid"/>'
        )
        parts.append(
            f'<text x="{left - 12}" y="{y + 4}" class="tick" '
            f'text-anchor="end">{value:.2f}</text>'
        )

    zero_y = y_of(0.0)
    parts.append(
        f'<line x1="{left}" y1="{zero_y}" x2="{left + plot_width}" '
        f'y2="{zero_y}" class="zero"/>'
    )
    path = step_path(times, values, x_of, y_of)
    parts.append(
        f'<path d="{path}" fill="none" stroke="{color}" stroke-width="2" '
        'stroke-linejoin="round"/>'
    )
    parts.append(
        f'<text x="22" y="{top + panel_height / 2}" class="axis-label" '
        f'text-anchor="middle" transform="rotate(-90 22 {top + panel_height / 2})">'
        f'{html.escape(unit)}</text>'
    )
    return "\n".join(parts)


def write_svg(
    samples: Sequence[Sample], topic: str, bag_name: str, output_path: Path
) -> None:
    start_ns = samples[0][0]
    times = [(sample[0] - start_ns) / 1e9 for sample in samples]
    linear_x = [sample[1] for sample in samples]
    angular_z = [math.degrees(sample[6]) for sample in samples]

    width = 1200.0
    height = 760.0
    left = 95.0
    right = 35.0
    panel_height = 250.0
    first_top = 95.0
    second_top = 445.0

    panels = [
        make_panel(
            times,
            linear_x,
            "Linear velocity",
            "linear.x (m/s)",
            first_top,
            "#1976d2",
            width,
            left,
            right,
            panel_height,
        ),
        make_panel(
            times,
            angular_z,
            "Angular velocity",
            "angular.z (deg/s)",
            second_top,
            "#d32f2f",
            width,
            left,
            right,
            panel_height,
        ),
    ]

    svg = f'''<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0f}" height="{height:.0f}"
     viewBox="0 0 {width:.0f} {height:.0f}">
  <style>
    text {{ font-family: sans-serif; fill: #222222; }}
    .title {{ font-size: 22px; font-weight: 600; }}
    .subtitle {{ font-size: 13px; fill: #555555; }}
    .panel-title {{ font-size: 16px; font-weight: 600; }}
    .tick {{ font-size: 12px; fill: #555555; }}
    .axis-label {{ font-size: 13px; }}
    .grid {{ stroke: #e2e5e9; stroke-width: 1; }}
    .zero {{ stroke: #777777; stroke-width: 1; stroke-dasharray: 5 4; }}
  </style>
  <rect width="100%" height="100%" fill="#f7f8fa"/>
  <text x="{left}" y="38" class="title">cmd_vel history</text>
  <text x="{left}" y="62" class="subtitle">bag={html.escape(bag_name)},
    topic={html.escape(topic)}, samples={len(samples)}, duration={times[-1]:.3f}s</text>
  {panels[0]}
  {panels[1]}
  <text x="{left + (width - left - right) / 2}" y="748" class="axis-label"
        text-anchor="middle">time from first cmd_vel message (s)</text>
</svg>
'''
    output_path.write_text(svg, encoding="utf-8")


def main() -> int:
    args = parse_args()
    bag_path = args.bag.expanduser().resolve()
    output_dir = args.output_dir
    if output_dir is None:
        output_dir = Path.cwd() / f"{bag_path.name}_cmd_vel_report"
    output_dir = output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    samples = read_twist_samples(bag_path, args.topic, args.storage_id)
    csv_path = output_dir / "cmd_vel.csv"
    svg_path = output_dir / "cmd_vel.svg"
    write_csv(samples, csv_path)
    write_svg(samples, args.topic, bag_path.name, svg_path)

    duration = (samples[-1][0] - samples[0][0]) / 1e9
    print(f"Exported {len(samples)} messages over {duration:.3f} s")
    print(f"CSV: {csv_path}")
    print(f"SVG: {svg_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
