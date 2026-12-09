from math import sqrt

BALL_MASS = 0.0027  # m, in kg
BALL_RADIUS = 0.02  # r, in m
BALL_INERTIA = 2 / 3 * BALL_MASS * BALL_RADIUS**2  # I, equation (5.16)

TABLE_RESTITUTION = 0.90  # e, ball on table
TABLE_FRICTION = 0.25  # mu, ball on table
PADDLE_RESTITUTION = 0.85  # e, ball on rubber
PADDLE_FRICTION = 0.80  # mu, ball on rubber


def add(first, second):
    return [first[axis] + second[axis] for axis in range(3)]


def subtract(first, second):
    return [first[axis] - second[axis] for axis in range(3)]


def scale(vector, factor):
    return [vector[axis] * factor for axis in range(3)]


def dot(first, second):
    return first[0] * second[0] + first[1] * second[1] + first[2] * second[2]


def cross(first, second):
    return [
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    ]


def length(vector):
    return sqrt(dot(vector, vector))


def hit(velocity, spin, normal, surface_velocity, restitution, friction):
    # the ball as seen by someone riding on the surface
    relative_velocity = subtract(velocity, surface_velocity)

    # the part of the push perpendicular to the surface
    approach_speed = dot(relative_velocity, normal)
    normal_impulse = -BALL_MASS * (1 + restitution) * approach_speed

    # velocity of the point of the ball that touches the surface
    centre_to_contact = scale(normal, -BALL_RADIUS)
    carried_by_spin = cross(spin, centre_to_contact)
    contact_velocity = add(relative_velocity, carried_by_spin)

    # slip: that velocity without its part along the normal
    along_normal = scale(normal, dot(contact_velocity, normal))
    slip = subtract(contact_velocity, along_normal)
    slip_speed = length(slip)

    # friction: enough to stop the slip, never more than the surface gives
    impulse_to_stop_slip = 2 / 5 * BALL_MASS * slip_speed
    largest_friction_impulse = friction * normal_impulse
    friction_size = min(impulse_to_stop_slip, largest_friction_impulse)

    # friction points against the slip
    friction_impulse = [0, 0, 0]
    if slip_speed > 0:
        friction_impulse = scale(slip, -friction_size / slip_speed)

    # the whole push changes the velocity of the centre
    impulse = add(scale(normal, normal_impulse), friction_impulse)
    new_velocity = add(velocity, scale(impulse, 1 / BALL_MASS))

    # only friction, acting at the contact point, changes the spin
    turning = cross(centre_to_contact, friction_impulse)
    new_spin = add(spin, scale(turning, 1 / BALL_INERTIA))

    return new_velocity, new_spin
