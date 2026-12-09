from math import sqrt

BALL_MASS = 0.0027  # m, in kg
BALL_RADIUS = 0.02  # r, in m
BALL_INERTIA = 2 / 3 * BALL_MASS * BALL_RADIUS**2  # I, equation (5.16)
TABLE_RESTITUTION = 0.90  # e
TABLE_FRICTION = 0.25  # mu


def bounce_on_table(velocity, spin):
    # vertical part, equation (5.9)
    vertical_impulse = -BALL_MASS * (1 + TABLE_RESTITUTION) * velocity[1]

    # slip of the bottom point over the table, equation (5.11)
    slip_x = velocity[0] + spin[2] * BALL_RADIUS
    slip_z = velocity[2] - spin[0] * BALL_RADIUS
    slip_speed = sqrt(slip_x**2 + slip_z**2)

    # friction, equations (5.20) to (5.22)
    impulse_to_stop_slip = 2 / 5 * BALL_MASS * slip_speed
    largest_friction_impulse = TABLE_FRICTION * vertical_impulse
    friction_impulse = min(impulse_to_stop_slip, largest_friction_impulse)

    # friction points against the slip
    friction_x, friction_z = 0, 0
    if slip_speed > 0:
        friction_x = -friction_impulse * slip_x / slip_speed
        friction_z = -friction_impulse * slip_z / slip_speed

    # an impulse changes the velocity of the centre, equation (5.2)
    new_velocity = [
        velocity[0] + friction_x / BALL_MASS,
        velocity[1] + vertical_impulse / BALL_MASS,
        velocity[2] + friction_z / BALL_MASS,
    ]
    # friction acts at the bottom of the ball, so it also changes the spin,
    # equation (5.13)
    new_spin = [
        spin[0] - BALL_RADIUS * friction_z / BALL_INERTIA,
        spin[1],
        spin[2] + BALL_RADIUS * friction_x / BALL_INERTIA,
    ]
    return new_velocity, new_spin
