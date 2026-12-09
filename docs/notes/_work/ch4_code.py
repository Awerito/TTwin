from math import pi, sqrt

GRAVITY = 9.81  # g, in m/s²
AIR_DENSITY = 1.204  # rho, in kg/m³
BALL_RADIUS = 0.02  # r, in m
BALL_MASS = 0.0027  # m, in kg
BALL_AREA = pi * BALL_RADIUS**2  # A, in m²
DRAG_COEFFICIENT = 0.40  # C_D
LIFT_SLOPE = 0.25  # c_L of (3.4)
LIFT_CEILING = 0.35  # C_L,max of (3.4)
SPIN_DECAY = 0.12  # gamma, in 1/s

# k of chapter 2: every fixed factor of the drag, multiplied once
DRAG_CONSTANT = DRAG_COEFFICIENT * AIR_DENSITY * BALL_AREA / (2 * BALL_MASS)


def length(vector):
    # square root of the sum of squares
    return sqrt(vector[0] ** 2 + vector[1] ** 2 + vector[2] ** 2)


def cross(first, second):
    # equation (3.8)
    return [
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    ]


def rate(state):
    # state = [position x, y, z,  velocity x, y, z,  spin x, y, z]
    velocity, spin = state[3:6], state[6:9]
    speed, spin_rate = length(velocity), length(spin)

    # gravity, and drag in the form -k |v| v of (3.16)
    acceleration = [
        -DRAG_CONSTANT * speed * velocity[0],
        -GRAVITY - DRAG_CONSTANT * speed * velocity[1],
        -DRAG_CONSTANT * speed * velocity[2],
    ]

    # Magnus push
    if spin_rate > 0:
        spin_ratio = spin_rate * BALL_RADIUS / speed
        lift_coefficient = min(LIFT_CEILING, LIFT_SLOPE * spin_ratio)
        spin_direction = [spin[axis] / spin_rate for axis in range(3)]
        flight_direction = [velocity[axis] / speed for axis in range(3)]
        push_direction = cross(spin_direction, flight_direction)
        air_factor = AIR_DENSITY * BALL_AREA / (2 * BALL_MASS)
        push_size = lift_coefficient * air_factor * speed**2
        for axis in range(3):
            acceleration[axis] += push_size * push_direction[axis]

    spin_change = [-SPIN_DECAY * spin[axis] for axis in range(3)]

    # the nine rates, in the same order as the state
    return velocity + acceleration + spin_change


def advance(state, rates, duration):
    # state + rates * duration, entry by entry
    return [state[index] + rates[index] * duration for index in range(9)]


def euler_step(state, dt):
    return advance(state, rate(state), dt)


def rk4_step(state, dt):
    rate_at_start = rate(state)  # f1
    rate_at_middle = rate(advance(state, rate_at_start, dt / 2))  # f2
    rate_at_middle_again = rate(advance(state, rate_at_middle, dt / 2))  # f3
    rate_at_end = rate(advance(state, rate_at_middle_again, dt))  # f4
    average_rate = [
        (
            rate_at_start[index]
            + 2 * rate_at_middle[index]
            + 2 * rate_at_middle_again[index]
            + rate_at_end[index]
        )
        / 6
        for index in range(9)
    ]
    return advance(state, average_rate, dt)
