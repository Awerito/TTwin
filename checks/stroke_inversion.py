import sys
from pathlib import Path

import numpy as np
import tt_physics as tt

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "viewer"))
from player import BALL, RADIUS, WORLD, spin_for, stroke

# usage: python checks/stroke_inversion.py
# Asks player.stroke for the paddle that turns an arriving ball into a wanted
# leaving ball, gives that paddle to the engine, and prints how far the
# engine's result is from what was asked.
cases = [
    ("arriving topspin, return with topspin", [-5.0, -1.0, 1.5], [60.0, 0.0, 200.0], [6.5, 2.0, -2.0]),
    ("arriving flat, slow", [-2.0, -1.5, 0.0], [0.0, 0.0, 0.0], [6.0, 2.5, -1.5]),
    ("dropped ball", [0.0, -1.5, 0.0], [0.0, 0.0, 0.0], [6.0, 2.0, -2.0]),
    ("mirror side", [5.5, -0.8, -1.6], [-50.0, 0.0, -210.0], [-6.5, 2.2, 2.0]),
]
for name, velocity_in, spin_in, velocity_out in cases:
    velocity_in, spin_in = np.array(velocity_in), np.array(spin_in)
    velocity_out = np.array(velocity_out)
    wanted_spin = spin_for(velocity_out, 250.0, 0.0)
    result = stroke(velocity_in, spin_in, velocity_out, wanted_spin)
    if result is None:
        print(f"{name:40s} no gripping stroke")
        continue
    normal, paddle_velocity, spin_out = result

    sim = tt.Simulation(BALL, WORLD)
    ball = np.array([0.0, 1.2, 0.0])
    # the paddle face starts a hair behind the surface of the ball
    centre = ball - (RADIUS + 1e-7) * normal
    paddle = sim.add_paddle(tuple(centre), tuple(normal))
    sim.set_paddle(paddle, tuple(centre), tuple(normal), tuple(paddle_velocity))
    sim.set_ball_state(tuple(ball), tuple(velocity_in), tuple(spin_in))
    events = sim.step(1e-7)

    velocity_error = np.linalg.norm(np.array(sim.ball_velocity()) - velocity_out)
    spin_error = np.linalg.norm(np.array(sim.ball_spin()) - spin_out)
    print(
        f"{name:40s} events {events} | paddle speed "
        f"{np.linalg.norm(paddle_velocity):5.2f} m/s | velocity error "
        f"{velocity_error:.1e} m/s | spin error {spin_error:.1e} rad/s"
    )
