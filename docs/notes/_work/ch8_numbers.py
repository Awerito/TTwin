import json
import math

from ch6_code import BALL_RADIUS
from ch7_code import TABLE_HALF_WIDTH, TABLE_HEIGHT, gap_to_table
from ch8_code import NET_HEIGHT, NET_OVERHANG, step, touches_net

# usage: ch8_numbers.py
# Prints the numbers quoted in chapter 8 and writes the paths of Figure 8.2.
RPM = 2 * math.pi / 60

print("Table 8.1: does a ball at the plane of the net touch it")
top = TABLE_HEIGHT + NET_HEIGHT
edge = TABLE_HALF_WIDTH + NET_OVERHANG
cases = [
    ("lowest point 1 cm below the top", top - 0.01 + BALL_RADIUS, 0.0),
    ("lowest point 1 cm above the top", top + 0.01 + BALL_RADIUS, 0.0),
    ("10 cm outside the side line", TABLE_HEIGHT + 0.08, TABLE_HALF_WIDTH + 0.10),
    (
        "nearest point 1 cm inside the end of the net",
        TABLE_HEIGHT + 0.08,
        edge - 0.01 + BALL_RADIUS,
    ),
    (
        "nearest point 1 cm beyond the end of the net",
        TABLE_HEIGHT + 0.08,
        edge + 0.01 + BALL_RADIUS,
    ),
]
for name, height, across in cases:
    print(
        f"  {name:46s} centre y={height:.4f} z={across:.4f} ->",
        touches_net([0, height, across]),
    )

print("Table 8.2 and Figure 8.2: one shot into the net with three spins")
paths = {}
for name, spin_z in (("none", 0.0), ("topspin", -3000 * RPM), ("backspin", 3000 * RPM)):
    state = [
        -0.5,
        TABLE_HEIGHT + 0.12 + BALL_RADIUS,
        0.0,
        5.0,
        0.0,
        0.0,
        0.0,
        0.0,
        spin_z,
    ]
    path = [(state[0], state[1] - TABLE_HEIGHT - BALL_RADIUS)]
    told_net = told_table = False
    for count in range(450):
        before = state
        state = step(state, 0.001)
        path.append((state[0], state[1] - TABLE_HEIGHT - BALL_RADIUS))
        if not told_net and state[3] < 0:
            told_net = True
            print(
                f"  {name:9s} net at t={count / 1000:.3f}s, lowest point {before[1] - TABLE_HEIGHT - BALL_RADIUS:.3f} m above the table"
            )
            print(
                f"            arrives forward {before[3]:.2f}, up {before[4]:+.2f} m/s, spin {before[8] / RPM:+.0f} rpm"
            )
            print(
                f"            leaves  forward {state[3]:.2f}, up {state[4]:+.2f} m/s, spin {state[8] / RPM:+.0f} rpm"
            )
        on_table = abs(gap_to_table(state)) < 0.002
        if told_net and not told_table and on_table and state[4] > 0:
            told_table = True
            print(
                f"            first touches the table at x={state[0]:.3f} m, t={count / 1000:.3f}s"
            )
    paths[name] = path
json.dump(paths, open("ch8_paths.json", "w"))
