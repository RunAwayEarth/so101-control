"""Plot a recorded elbow run as SVG, without extra dependencies."""

import argparse
import csv
import statistics
from pathlib import Path


def plot(source, output):
    with source.open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))

    if len(rows) < 2:
        raise ValueError("Need at least two elbow samples")

    t = [float(row["t_s"]) for row in rows]

    actual = [float(row["actual_deg"]) for row in rows]

    commands = [
        (float(row["command_t_s"]), float(row["target_deg"]))
        for row in rows
        if row["command_t_s"]
    ]

    target = [(t[0], float(rows[0]["target_deg"])), *commands]

    duration = max(t[-1], target[-1][0])

    if duration <= 0:
        raise ValueError("Recording must span a positive duration")

    target.append((duration, target[-1][1]))

    ys = actual + [val for _, val in target]

    low, high = min(ys) - 0.5, max(ys) + 0.5

    x = lambda stamp: 76 + 680 * stamp / duration

    y = lambda value: 380 - 310 * (value - low) / (high - low)

    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 800 446">',
        '<rect width="800" height="446" fill="white"/>',
        '<g font-family="sans-serif" font-size="13" fill="#182034">',
        '<text x="76" y="32" font-size="20">SO101 elbow: target vs actual</text>',
        '<text x="490" y="32" fill="#c04400">Target</text>',
        '<text x="560" y="32" fill="#1366b2">Actual</text>',
        '<text x="18" y="58">deg</text>',
        '<text x="377" y="431">Time (s)</text>',
    ]

    for i in range(6):
        stamp = duration * i / 5
        value = low + (high - low) * i / 5
        a, b = x(stamp), y(value)
        parts.extend(
            [
                f'<path d="M{a:.2f} 70V380 M76 {b:.2f}H756" stroke="#e0e4ea"/>',
                f'<text x="{a:.2f}" y="402" text-anchor="middle">{stamp:.2f}</text>',
                f'<text x="69" y="{b + 4:.2f}" text-anchor="end">{value:.2f}</text>',
            ]
        )

    target_path = f"M{x(target[0][0]):.2f} {y(target[0][1]):.2f}"

    target_path += "".join(
        f" H{x(stamp):.2f} V{y(val):.2f}" for stamp, val in target[1:]
    )

    points = " ".join(f"{x(stamp):.2f},{y(val):.2f}" for stamp, val in zip(t, actual))

    parts.extend(
        [
            f'<path d="{target_path}" fill="none" stroke="#c04400" stroke-width="2"/>',
            f'<polyline points="{points}" fill="none" stroke="#1366b2" stroke-width="2"/>',
            "</g></svg>",
        ]
    )

    with output.open("x", encoding="utf-8") as file:
        file.write("\n".join(parts))

    if len(commands) > 1:
        interval = statistics.median(
            b[0] - a[0] for a, b in zip(commands, commands[1:])
        )
        print(f"Median command interval: {interval * 1000:.1f} ms")

    if commands:
        latency = next(
            (
                stamp - commands[0][0]
                for stamp, val in zip(t, actual)
                if stamp >= commands[0][0] and abs(val - actual[0]) >= 0.2
            ),
            None,
        )
        if latency is not None:
            print(
                f"First observed motion (0.2 deg threshold): {latency * 1000:.1f} ms after first command"
            )
        error = abs(actual[-1] - commands[-1][1])
        print(
            f"Final error vs last sent target: {error:.2f} deg (within 0.5 deg: {error <= 0.5})"
        )

    print(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    plot(args.source, args.output)
