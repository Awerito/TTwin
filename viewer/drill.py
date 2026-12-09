import math
import tomllib
from dataclasses import dataclass

RPM = 2 * math.pi / 60  # one turn per minute, in rad/s


@dataclass
class Shot:
    stroke: str  # the name the drill gives to the stroke
    pace: float  # average horizontal speed of the ball, m/s
    topspin: float  # spin the ball leaves with, rad/s; negative is backspin
    sidespin: float  # spin about the vertical axis, rad/s; positive turns left seen from above
    to: str  # the receiver's "forehand", "backhand" or "middle"
    depth: float  # how far from the net the shot lands, m
    serve: bool  # a serve bounces on the server's half before crossing the net


@dataclass
class Drill:
    name: str
    opens_from: str  # side player 1 hits the first ball from
    opening: list  # shots played once, before the cycle; player 1 hits the first
    cycle: list  # shots repeated without end after the opening

    def shot(self, number):
        """The shot hit in place `number` of the rally, counting from 0."""
        if number < len(self.opening):
            return self.opening[number]
        return self.cycle[(number - len(self.opening)) % len(self.cycle)]


def load_drill(path):
    """The drill written in a TOML file."""
    with open(path, "rb") as file:
        drill = tomllib.load(file)
    def shot(entry):
        stroke = drill["strokes"][entry["stroke"]]
        return Shot(
            entry["stroke"],
            stroke["pace"],
            stroke["topspin"] * RPM,
            stroke.get("sidespin", 0) * RPM,
            entry["to"],
            entry["depth"],
            entry.get("serve", False),
        )

    return Drill(
        drill["name"],
        drill["opens_from"],
        [shot(entry) for entry in drill["opening"]],
        [shot(entry) for entry in drill["cycle"]],
    )
