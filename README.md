# TTwin

A simulator of the flight, bounce and paddle hit of a table tennis ball, with a
rally between two players that decide each stroke from the ball they receive.

The engine is written in Rust and used from Python. Every equation it uses is
derived, step by step, in [docs/ttsim-physics-notes.pdf](docs/ttsim-physics-notes.pdf).

## Run it

Needs [uv](https://docs.astral.sh/uv/) and a Rust toolchain.

```bash
uv sync
uv run python viewer/simulate.py
```

`uv sync` builds the engine. The window shows two players exchanging topspin
along the diagonal, in a 3D view, a side view and a top view. Right-drag orbits
the camera, the wheel zooms.

## What is modelled

| Part | Model |
|------|-------|
| Flight | gravity, drag proportional to speed squared, Magnus force, spin decay, integrated with RK4 at 1 ms |
| Table, floor | restitution along the normal, Coulomb friction acting on the contact point, which couples speed and spin |
| Paddle | the same contact rule, on a moving one-sided disc |
| Net | a rigid wall of regulation height and width |
| Instant of contact | found inside the time step by bisection |

## What is not

- The net has no top edge and does not give. A ball that touches it never
  crosses.
- Rubber does not store tangential energy, so a stroke gives less spin than a
  real one.
- Restitution does not depend on impact speed.
- A ball at rest on a surface is not held there. Below 0.15 m/s it is declared
  settled.
- A paddle is checked for contact once per frame, so landing points move by a
  few centimetres with the frame rate.
- The coefficients of the net are estimates. No measurement of a table tennis
  ball striking a net was found.

## The rally

Nothing in the rally is scripted. When the ball leaves a paddle, the other
player runs the engine forward to see where the ball will arrive, then solves
the contact rule backwards for the paddle direction and velocity that send it
to the opposite corner over the net (`viewer/player.py`).

## From Python

```python
import tt_physics as tt

sim = tt.Simulation(tt.BallSpec.standard_40mm(), tt.World())
sim.set_ball_state(
    (-1.0, 1.18, 0.0),    # position, m
    (5.0, 1.0, 0.0),      # velocity, m/s
    (0.0, 0.0, -314.16),  # spin, rad/s: 3000 rpm of topspin for a ball going +x
)
for _ in range(600):
    events = sim.step(0.001)  # e.g. ["bounce_table"]
print(sim.ball_position(), sim.ball_velocity(), sim.ball_spin())
```

Axes: `x` along the table, `y` up, `z` across. The origin is on the floor under
the centre of the table, so the net is at `x = 0` and the table top at
`y = 0.76` m.

## Layout

```
tt-core/    the engine (Rust)
tt-py/      Python bindings, module tt_physics
viewer/     the player and the rally window
checks/     scripts that compare the engine, the player and the notes
docs/       the physics notes: PDF, chapter sources, build scripts
oak/        camera pose tracking, not connected to the simulator
```

## Checks

```bash
cd tt-core && cargo test --release
uv run python checks/notes_against_engine.py   # code printed in the notes vs engine
uv run python checks/stroke_inversion.py       # the solved stroke vs engine
uv run python checks/rally.py                  # 60 s of rally at several frame rates
```

## The notes

Eight chapters, each building on the previous one: gravity and a first loop,
drag, spin, a more accurate step, the bounce, the paddle, contact inside a step,
and the net. The code printed in them is in `docs/notes/_work/` and runs.

## Camera

`oak/` holds pose tracking for an OAK-D Pro W PoE camera. It does not feed the
simulator. See [oak/README.md](oak/README.md).

```bash
uv sync --group oak
```

## License

MIT
