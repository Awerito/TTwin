import random
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "viewer"))
import simulate
from drill import load_drill


# usage: python checks/rally.py <drill file>
# Runs a drill without a window for 60 s, stepping the engine by hand at several
# frame rates, and prints how many paddle hits it had, how many rallies were
# lost and where the ball landed on each side, at the instant of each bounce.
SECONDS = 60.0
DRILL = load_drill(sys.argv[1])


def run(frame, jitter):
    random.seed(3)
    rally = simulate.Rally(DRILL)
    landings = {-1: [], +1: []}
    elapsed = 0.0
    while elapsed < SECONDS:
        dt = frame * (random.uniform(0.6, 1.4) if jitter else 1.0)
        rally.sim.step(dt)
        elapsed += dt
        for event in rally.update(rally.sim.take_events()):
            if event.event == "bounce_table":
                side = +1 if event.pos[0] > 0 else -1
                landings[side].append((event.pos[0], event.pos[2]))
    return rally, landings


def spread(points):
    points = np.array(points)
    if len(points) == 0:
        return "none"
    return (
        f"x {points[:, 0].mean():+.3f}±{points[:, 0].std():.3f} "
        f"z {points[:, 1].mean():+.3f}±{points[:, 1].std():.3f}"
    )


print(DRILL.name)
runs = [
    ("30 fps", 1 / 30, False),
    ("60 fps", 1 / 60, False),
    ("120 fps", 1 / 120, False),
    ("144 fps", 1 / 144, False),
    ("120 fps with jitter", 1 / 120, True),
]
for label, frame, jitter in runs:
    rally, landings = run(frame, jitter)
    print(
        f"{label:20s} paddle hits {rally.hits:4d}, rallies lost {rally.misses} | "
        f"lands on +x: {spread(landings[+1])} | on -x: {spread(landings[-1])}"
    )
