import math

import numpy as np
import tt_physics as tt

BALL = tt.BallSpec.standard_40mm()
WORLD = tt.World()
RADIUS = BALL.radius
HALF_LENGTH, HALF_WIDTH, TABLE_HEIGHT, NET_HEIGHT = WORLD.table_dimensions()

# Rubber of the paddle, as in tt-core's Paddle::new.
RUBBER_RESTITUTION = 0.85
RUBBER_FRICTION = 0.80

UP = np.array([0.0, 1.0, 0.0])

# Distance from the net at which a player meets the ball, m.
HIT_PLANE = 1.55
# Lowest point of the ball above the top of the net when it crosses, m.
NET_MARGIN = 0.06
# Average horizontal speed of a shot, m/s. Sets how flat the arc starts out.
SHOT_PACE = 6.5
# Topspin a player puts on the ball, rad/s (about 2400 rpm).
TOPSPIN = 250.0


def fly(position, velocity, spin, duration):
    """Ball state after `duration` seconds in the air, as three arrays."""
    state = tt.flight(
        BALL, WORLD, tuple(position), tuple(velocity), tuple(spin), duration
    )
    return np.array(state[0]), np.array(state[1]), np.array(state[2])


def stroke(velocity_in, spin_in, velocity_out, spin_wanted):
    """Paddle normal and velocity that turn the arriving ball into the leaving one.

    Returns (normal, paddle_velocity, spin_out), or None when no gripping
    stroke does it. The spin that comes out is the wanted one without its
    part along the change of velocity, which no flat paddle can give.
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
    grips = np.linalg.norm(friction_part) <= RUBBER_FRICTION * normal_part
    if not grips:
        return None

    # Along the normal the paddle supplies what restitution alone does not.
    into_ball = velocity_in @ normal + normal_part / (1 + RUBBER_RESTITUTION)
    # Along the face it moves so that friction, stopping the slip, gives the rest.
    contact_velocity = velocity_in + np.cross(spin_in, -RADIUS * normal)
    along_face = contact_velocity - (contact_velocity @ normal) * normal
    paddle_velocity = into_ball * normal + along_face + 2.5 * friction_part

    spin_out = spin_in - (3 / (2 * RADIUS)) * np.cross(normal, change)
    return normal, paddle_velocity, spin_out


def topspin_for(velocity):
    """Topspin vector for a ball leaving with this velocity."""
    heading = np.array([velocity[0], 0.0, velocity[2]])
    heading = heading / np.linalg.norm(heading)
    return TOPSPIN * np.cross(UP, heading)


def landing_error(contact, velocity_in, spin_in, velocity_out, target, duration):
    """How far from `target` the ball is `duration` after leaving, or None."""
    hit = stroke(velocity_in, spin_in, velocity_out, topspin_for(velocity_out))
    if hit is None:
        return None
    position, _, _ = fly(contact, velocity_out, hit[2], duration)
    return position - target


def leaving_velocity(contact, velocity_in, spin_in, target, duration):
    """Velocity that lands the ball on `target` after `duration`, or None."""
    gravity = WORLD.gravity
    velocity = (target - contact) / duration
    velocity[1] += 0.5 * gravity * duration  # the guess: no air

    for _ in range(20):
        error = landing_error(contact, velocity_in, spin_in, velocity, target, duration)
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
                contact, velocity_in, spin_in, nudged, target, duration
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


def plan_stroke(contact, velocity_in, spin_in, target_xz):
    """The stroke that sends the arriving ball to `target_xz` over the net.

    Returns (normal, paddle_velocity), or None when none is found.
    """
    target = np.array([target_xz[0], TABLE_HEIGHT + RADIUS, target_xz[1]])
    distance = math.hypot(target[0] - contact[0], target[2] - contact[2])
    duration = distance / SHOT_PACE

    # A longer flight to the same spot is a higher arc: lengthen it until the
    # ball clears the net.
    for _ in range(40):
        velocity = leaving_velocity(contact, velocity_in, spin_in, target, duration)
        if velocity is not None:
            normal, paddle_velocity, spin = stroke(
                velocity_in, spin_in, velocity, topspin_for(velocity)
            )
            if clears_net(contact, velocity, spin, duration):
                return normal, paddle_velocity
        duration *= 1.04
    return None


def predict_arrival(position, velocity, spin, side):
    """When and how the ball reaches the player on `side` (-1 or +1).

    The ball has to bounce once on that player's half and then cross the
    plane where the player meets it. Returns (delay, position, velocity,
    spin) at that crossing, or None when the ball will not get there.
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
        before = now
    return None
