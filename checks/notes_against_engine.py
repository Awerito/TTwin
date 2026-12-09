import math
import random
import sys
from pathlib import Path

import tt_physics as tt

NOTES_CODE = Path(__file__).resolve().parent.parent / "docs" / "notes" / "_work"
sys.path.insert(0, str(NOTES_CODE))
from ch6_code import PADDLE_FRICTION, PADDLE_RESTITUTION, hit
from ch7_code import TABLE_HEIGHT
from ch8_code import step

# usage: python checks/notes_against_engine.py
# Flies the same shots with the code printed in the notes and with the engine,
# and prints the largest difference between the two.
BALL = tt.BallSpec.standard_40mm()
WORLD = tt.World()
RPM = 2 * math.pi / 60
FLOOR_OF_THE_NOTES = 0.5  # the notes have no floor: stop comparing below this


def largest_difference(start, steps):
    sim = tt.Simulation(BALL, WORLD)
    sim.set_ball_state(tuple(start[0:3]), tuple(start[3:6]), tuple(start[6:9]))
    state, worst, events = list(start), 0.0, []
    for _ in range(steps):
        state = step(state, 0.001)
        events += sim.step(0.001)
        position = sim.ball_position()
        if position[1] < FLOOR_OF_THE_NOTES:
            break
        worst = max(worst, max(abs(state[axis] - position[axis]) for axis in range(3)))
    return worst, events


low = TABLE_HEIGHT + 0.10 + BALL.radius
high = TABLE_HEIGHT + 0.40 + BALL.radius
shots = [
    ("clears the net, topspin", [-1.0, high, 0.0, 5.0, 1.0, 0.0, 0, 0, -3000 * RPM]),
    ("into the net, no spin", [-1.0, low, 0.0, 5.0, 0.0, 0.0, 0, 0, 0]),
    ("into the net, topspin", [-1.0, low, 0.0, 5.0, 0.0, 0.0, 0, 0, -3000 * RPM]),
    ("into the net, backspin", [-1.0, low, 0.0, 5.0, 0.0, 0.0, 0, 0, 3000 * RPM]),
    ("into the net from the far side", [1.0, low, 0.2, -6.0, 0.5, 0.3, 40, 0, 250]),
    ("into the overhang of the net", [-0.5, TABLE_HEIGHT + 0.08, 0.86, 5.0, 0.5, 0.0, 0, 0, 0]),
    ("past the end of the net", [-0.5, TABLE_HEIGHT + 0.08, 0.96, 5.0, 0.5, 0.0, 0, 0, 0]),
]
for name, start in shots:
    worst, events = largest_difference(start, 900)
    print(f"{name:32s} engine events {events[:4]} | largest difference {worst:.2e} m")

random.seed(8)
worst_of_all = 0.0
for _ in range(200):
    start = [
        random.uniform(-1.3, -0.2),
        TABLE_HEIGHT + random.uniform(0.04, 0.35),
        random.uniform(-0.9, 0.9),
        random.uniform(2, 12),
        random.uniform(-2, 2),
        random.uniform(-2, 2),
        random.uniform(-300, 300),
        random.uniform(-100, 100),
        random.uniform(-300, 300),
    ]
    worst, _ = largest_difference(start, 600)
    worst_of_all = max(worst_of_all, worst)
print(f"200 random shots towards the net: largest difference {worst_of_all:.2e} m")

# the paddle hit of chapter 6 against the engine's paddle
velocity, spin = [-5.0, 0.0, 0.0], [0.0, 0.0, 3000 * RPM]
normal, paddle_velocity = [0.8, -0.6, 0.0], [5.0, 5.0, 0.0]
new_velocity, new_spin = hit(
    velocity, spin, normal, paddle_velocity, PADDLE_RESTITUTION, PADDLE_FRICTION
)
sim = tt.Simulation(BALL, WORLD)
gap = BALL.radius + 1e-7
centre = [0.0 - gap * normal[0], 1.5 - gap * normal[1], 0.0]
paddle = sim.add_paddle(tuple(centre), tuple(normal))
sim.set_paddle(paddle, tuple(centre), tuple(normal), tuple(paddle_velocity))
sim.set_ball_state((0.0, 1.5, 0.0), tuple(velocity), tuple(spin))
sim.step(1e-7)
difference = max(abs(new_velocity[axis] - sim.ball_velocity()[axis]) for axis in range(3))
print(f"paddle hit, closed and swung: largest velocity difference {difference:.2e} m/s")
