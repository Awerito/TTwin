from ch4_code import rk4_step
from ch6_code import BALL_RADIUS, TABLE_FRICTION, TABLE_RESTITUTION, hit

TABLE_HEIGHT = 0.76  # top of the table above the floor, m
TABLE_HALF_LENGTH = 1.37  # the table is 2.74 m long
TABLE_HALF_WIDTH = 0.7625  # and 1.525 m wide
TABLE_NORMAL = [0, 1, 0]  # it faces up
AT_REST = [0, 0, 0]  # and does not move

HALVINGS = 30  # steps of the bisection
CLEARANCE = 1e-6  # m, how far above the table a bounce leaves the ball


def gap_to_table(state):
    # height of the lowest point of the ball above the table
    return state[1] - TABLE_HEIGHT - BALL_RADIUS


def over_table(state):
    within_length = abs(state[0]) <= TABLE_HALF_LENGTH
    within_width = abs(state[2]) <= TABLE_HALF_WIDTH
    return within_length and within_width


def time_of_contact(state, duration):
    # the gap is positive after `early` and not positive after `late`
    early, late = 0.0, duration
    for _ in range(HALVINGS):
        middle = (early + late) / 2
        if gap_to_table(rk4_step(state, middle)) > 0:
            early = middle
        else:
            late = middle
    return late


def step(state, dt):
    after_flight = rk4_step(state, dt)

    # no contact inside this step: the flight is the whole answer
    starts_above = gap_to_table(state) > 0
    ends_below = gap_to_table(after_flight) <= 0
    if not (starts_above and ends_below):
        return after_flight

    # fly only up to the instant of contact
    contact_time = time_of_contact(state, dt)
    at_contact = rk4_step(state, contact_time)
    if not over_table(at_contact):
        return after_flight

    # the bounce: same position, new velocity and spin
    position = at_contact[0:3]
    velocity = at_contact[3:6]
    spin = at_contact[6:9]
    velocity, spin = hit(
        velocity, spin, TABLE_NORMAL, AT_REST, TABLE_RESTITUTION, TABLE_FRICTION
    )
    position[1] = position[1] + CLEARANCE

    # fly the rest of the step from there
    return rk4_step(position + velocity + spin, dt - contact_time)
