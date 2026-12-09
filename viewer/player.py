import math

import numpy as np
import tt_physics as tt

BALL = tt.BallSpec.standard_40mm()
WORLD = tt.World()
RADIUS = BALL.radius
HALF_LENGTH, HALF_WIDTH, TABLE_HEIGHT, NET_HEIGHT = WORLD.table_dimensions()

# Rubber of the paddle, as in tt-core's Rubber::measured.
RESTITUTION_AT_REST = 0.878
RESTITUTION_SLOPE = -0.020  # s/m
RETURN_AT_REST = 0.819
RETURN_SLOPE = -0.010  # s/m
TWIST_KEPT = 0.805

UP = np.array([0.0, 1.0, 0.0])

# Distance from the net at which a player meets the ball, m.
HIT_PLANE = 1.55
# Lowest point of the ball above the top of the net when it crosses, m.
NET_MARGIN = 0.06



def fly(position, velocity, spin, duration):
    """Ball state after `duration` seconds in the air, as three arrays."""
    state = tt.flight(
        BALL, WORLD, tuple(position), tuple(velocity), tuple(spin), duration
    )
    return np.array(state[0]), np.array(state[1]), np.array(state[2])


def speed_for(change, at_rest, slope):
    """Speed x that solves (1 + at_rest + slope * x) * x = change, or None."""
    inside = (1 + at_rest) ** 2 + 4 * slope * change
    if inside < 0:
        return None
    return (-(1 + at_rest) + math.sqrt(inside)) / (2 * slope)


def stroke(velocity_in, spin_in, velocity_out, spin_wanted):
    """Paddle normal and velocity that turn the arriving ball into the leaving one.

    Returns (normal, paddle_velocity, spin_out), or None when no stroke does
    it. The spin that comes out is the wanted one without its part along the
    change of velocity, which no flat paddle can give.
    """
    change = velocity_out - velocity_in  # impulse per unit of mass
    size = np.linalg.norm(change)
    if size < 1e-9:
        return None

    # A hit changes the spin by -(3 / 2r) normal x change, so only the part of
    # the wanted change that is perpendicular to `change` can be produced.
    spin_change = spin_wanted - spin_in
    spin_change = spin_change - change * (spin_change @ change) / size**2

    # normal = along * unit(change) + across, with across perpendicular to change
    across = np.cross(change, -(2 * RADIUS / 3) * spin_change) / size**2
    if across @ across >= 1:
        return None
    normal = math.sqrt(1 - across @ across) * change / size + across

    normal_part = change @ normal
    friction_part = change - normal_part * normal
    friction_size = np.linalg.norm(friction_part)

    # Along the normal: the approach speed whose rebound gives normal_part.
    approach = speed_for(normal_part, RESTITUTION_AT_REST, RESTITUTION_SLOPE)
    # Along the face: the slip speed whose return gives friction_part.
    slip_speed = speed_for(2.5 * friction_size, RETURN_AT_REST, RETURN_SLOPE)
    if approach is None or slip_speed is None:
        return None

    # The rubber pushes against the slip, so the slip points against friction_part.
    slip = np.zeros(3)
    if friction_size > 0:
        slip = -slip_speed * friction_part / friction_size
    contact_velocity = velocity_in + np.cross(spin_in, -RADIUS * normal)
    along_face = contact_velocity - (contact_velocity @ normal) * normal
    paddle_velocity = (velocity_in @ normal + approach) * normal + along_face - slip

    spin_out = spin_in - (3 / (2 * RADIUS)) * np.cross(normal, change)
    spin_out = spin_out - (1 - TWIST_KEPT) * (spin_out @ normal) * normal
    return normal, paddle_velocity, spin_out


def spin_for(velocity, topspin, sidespin):
    """Spin vector, in rad/s, for a ball leaving with this velocity.

    `topspin` turns about the horizontal axis across the flight and
    `sidespin` about the vertical axis.
    """
    heading = np.array([velocity[0], 0.0, velocity[2]])
    heading = heading / np.linalg.norm(heading)
    return topspin * np.cross(UP, heading) + sidespin * UP


def landing_error(
    contact, velocity_in, spin_in, velocity_out, topspin, sidespin, target, duration
):
    """How far from `target` the ball is `duration` after leaving, or None."""
    wanted_spin = spin_for(velocity_out, topspin, sidespin)
    hit = stroke(velocity_in, spin_in, velocity_out, wanted_spin)
    if hit is None:
        return None
    position, _, _ = fly(contact, velocity_out, hit[2], duration)
    return position - target


def leaving_velocity(
    contact, velocity_in, spin_in, topspin, sidespin, target, duration
):
    """Velocity that lands the ball on `target` after `duration`, or None."""
    gravity = WORLD.gravity
    velocity = (target - contact) / duration
    velocity[1] += 0.5 * gravity * duration  # the guess: no air

    for _ in range(20):
        error = landing_error(
            contact, velocity_in, spin_in, velocity, topspin, sidespin, target, duration
        )
        if error is None:
            return None
        if np.linalg.norm(error) < 1e-7:
            return velocity

        # Newton step with the slope measured one direction at a time
        slope = np.zeros((3, 3))
        for axis in range(3):
            nudged = velocity.copy()
            nudged[axis] += 1e-4
            moved = landing_error(
                contact, velocity_in, spin_in, nudged, topspin, sidespin, target, duration
            )
            if moved is None:
                return None
            slope[:, axis] = (moved - error) / 1e-4
        velocity = velocity - np.linalg.solve(slope, error)
    return None


def clears_net(contact, velocity, spin, duration):
    """Whether the ball stays NET_MARGIN above the net while it crosses."""
    moments = np.linspace(0.0, duration, 60)
    previous = contact
    for moment in moments[1:]:
        position, _, _ = fly(contact, velocity, spin, moment)
        if previous[0] * position[0] <= 0:  # the net is the plane x = 0
            lowest = min(previous[1], position[1]) - RADIUS
            return lowest >= TABLE_HEIGHT + NET_HEIGHT + NET_MARGIN
        previous = position
    return False


def plan_stroke(contact, velocity_in, spin_in, target_xz, pace, topspin, sidespin):
    """The stroke that sends the arriving ball to `target_xz` over the net.

    `pace` is the average horizontal speed of the ball on its way, in m/s, and
    `topspin` and `sidespin` the spin it leaves with, in rad/s.

    Returns (normal, paddle_velocity), or None when none is found.
    """
    target = np.array([target_xz[0], TABLE_HEIGHT + RADIUS, target_xz[1]])
    distance = math.hypot(target[0] - contact[0], target[2] - contact[2])
    duration = distance / pace

    # A longer flight to the same spot is a higher arc: lengthen it until the
    # ball clears the net.
    for _ in range(40):
        velocity = leaving_velocity(
            contact, velocity_in, spin_in, topspin, sidespin, target, duration
        )
        if velocity is not None:
            normal, paddle_velocity, spin = stroke(
                velocity_in, spin_in, velocity, spin_for(velocity, topspin, sidespin)
            )
            if clears_net(contact, velocity, spin, duration):
                return normal, paddle_velocity
        duration *= 1.04
    return None


def serve_landing(contact, velocity, spin):
    """Where a served ball bounces on the receiver's half, as (x, z), or None.

    The ball has to bounce once on the server's half and then on the other.
    """
    probe = tt.Simulation(BALL, WORLD)
    probe.set_ball_state(tuple(contact), tuple(velocity), tuple(spin))
    step = 0.001
    bounces = 0
    before = (np.array(contact), np.array(velocity), np.array(spin))
    for _ in range(3000):
        events = probe.step(step)
        now = (
            np.array(probe.ball_position()),
            np.array(probe.ball_velocity()),
            np.array(probe.ball_spin()),
        )
        if events == ["bounce_table"]:
            bounces += 1
            on_own_half = now[0][0] * contact[0] > 0
            if on_own_half != (bounces == 1):
                return None
            if bounces == 2:
                # the bounce is inside this step: close in on it by halving
                early, late = 0.0, step
                for _ in range(30):
                    middle = (early + late) / 2
                    height = fly(*before, middle)[0][1]
                    if height <= TABLE_HEIGHT + RADIUS:
                        late = middle
                    else:
                        early = middle
                landed = fly(*before, late)[0]
                return np.array([landed[0], landed[2]])
        elif events:
            return None
        before = now
    return None


def serve_error(contact, velocity_in, spin_in, velocity_out, shot_spin, target_xz, pace):
    """Miss of a serve: (x, z) of its landing and its horizontal speed, or None."""
    topspin, sidespin = shot_spin
    wanted_spin = spin_for(velocity_out, topspin, sidespin)
    hit = stroke(velocity_in, spin_in, velocity_out, wanted_spin)
    if hit is None:
        return None
    landed = serve_landing(contact, velocity_out, hit[2])
    if landed is None:
        return None
    speed = math.hypot(velocity_out[0], velocity_out[2])
    return np.array([landed[0] - target_xz[0], landed[1] - target_xz[1], speed - pace])


def plan_serve(contact, velocity_in, spin_in, target_xz, pace, topspin, sidespin):
    """The serve that leaves at horizontal speed `pace` and lands on `target_xz`.

    Returns (normal, paddle_velocity), or None when none is found.
    """
    shot_spin = (topspin, sidespin)
    heading = np.array([target_xz[0] - contact[0], 0.0, target_xz[1] - contact[2]])
    heading = heading / np.linalg.norm(heading)

    # The downward speed decides where the ball bounces on the server's half.
    # Newton needs a start from which the ball lands on the table at all.
    for downward in np.arange(0.0, 4.0, 0.25):
        velocity = pace * heading - downward * UP
        for _ in range(20):
            error = serve_error(
                contact, velocity_in, spin_in, velocity, shot_spin, target_xz, pace
            )
            if error is None:
                break
            if np.linalg.norm(error) < 1e-6:
                wanted_spin = spin_for(velocity, topspin, sidespin)
                normal, paddle_velocity, _ = stroke(
                    velocity_in, spin_in, velocity, wanted_spin
                )
                return normal, paddle_velocity

            slope = np.zeros((3, 3))
            for axis in range(3):
                nudged = velocity.copy()
                nudged[axis] += 1e-4
                moved = serve_error(
                    contact, velocity_in, spin_in, nudged, shot_spin, target_xz, pace
                )
                if moved is None:
                    break
                slope[:, axis] = (moved - error) / 1e-4
            else:
                velocity = velocity - np.linalg.solve(slope, error)
                continue
            break
    return None


def predict_arrival(position, velocity, spin, side):
    """When and how the ball reaches the player on `side` (-1 or +1).

    The ball has to bounce once on that player's half. The player meets it
    where it crosses the hitting plane, or at the top of its bounce when it
    stops rising before that plane, which is a short ball. Returns (delay,
    position, velocity, spin) at that point, or None when the ball will not
    get there.
    """
    probe = tt.Simulation(BALL, WORLD)
    probe.set_ball_state(tuple(position), tuple(velocity), tuple(spin))
    step = 0.001
    bounced = False
    before = (np.array(position), np.array(velocity), np.array(spin))

    for count in range(3000):
        events = probe.step(step)
        now = (
            np.array(probe.ball_position()),
            np.array(probe.ball_velocity()),
            np.array(probe.ball_spin()),
        )
        for event in events:
            on_own_half = side * now[0][0] > 0
            if event == "bounce_table" and on_own_half and not bounced:
                bounced = True
            else:
                return None

        if bounced and side * now[0][0] >= HIT_PLANE:
            # the crossing is inside this step: close in on it by halving
            early, late = 0.0, step
            for _ in range(30):
                middle = (early + late) / 2
                reached = fly(*before, middle)[0][0]
                if side * reached >= HIT_PLANE:
                    late = middle
                else:
                    early = middle
            at_plane = fly(*before, late)
            if at_plane[0][1] < TABLE_HEIGHT:
                return None
            return (count * step + late, *at_plane)
        if bounced and now[1][1] <= 0:
            return ((count + 1) * step, *now)
        before = now
    return None
