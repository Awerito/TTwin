from ch4_code import rk4_step
from ch6_code import BALL_RADIUS, TABLE_FRICTION, TABLE_RESTITUTION, hit
from ch7_code import AT_REST, CLEARANCE, HALVINGS, TABLE_HALF_WIDTH
from ch7_code import TABLE_HEIGHT, TABLE_NORMAL, gap_to_table, over_table

NET_HEIGHT = 0.1525  # h_N, top of the net above the table, in m
NET_OVERHANG = 0.1525  # reach of the net beyond each side line, in m
NET_RESTITUTION = 0.10  # e, ball on net: an estimate
NET_FRICTION = 0.30  # mu, ball on net: an estimate


def gap_to_net(state):
    # distance from the nearest point of the ball to the plane of the net
    return abs(state[0]) - BALL_RADIUS


def touches_net(state):
    lowest = state[1] - BALL_RADIUS
    highest = state[1] + BALL_RADIUS
    top_of_net = TABLE_HEIGHT + NET_HEIGHT
    within_height = lowest <= top_of_net and highest >= TABLE_HEIGHT
    nearest_to_centre_line = abs(state[2]) - BALL_RADIUS
    within_width = nearest_to_centre_line <= TABLE_HALF_WIDTH + NET_OVERHANG
    return within_height and within_width


def time_of_contact(state, duration, gap):
    # the gap is positive after `early` and not positive after `late`
    early, late = 0.0, duration
    for _ in range(HALVINGS):
        middle = (early + late) / 2
        if gap(rk4_step(state, middle)) > 0:
            early = middle
        else:
            late = middle
    return late


def contact_with(state, after_flight, dt, gap, reaches):
    # the instant the ball meets one surface inside this step, or None
    if not (gap(state) > 0 and gap(after_flight) <= 0):
        return None
    contact_time = time_of_contact(state, dt, gap)
    if not reaches(rk4_step(state, contact_time)):
        return None
    return contact_time


def step(state, dt):
    after_flight = rk4_step(state, dt)
    table_time = contact_with(state, after_flight, dt, gap_to_table, over_table)
    net_time = contact_with(state, after_flight, dt, gap_to_net, touches_net)
    if table_time is None and net_time is None:
        return after_flight

    # the surface that is reached first
    net_first = net_time is not None
    if net_first and table_time is not None:
        net_first = net_time < table_time
    if net_first:
        contact_time = net_time
        side = 1 if state[0] > 0 else -1
        normal = [side, 0, 0]  # back towards the side the ball came from
        restitution, friction = NET_RESTITUTION, NET_FRICTION
    else:
        contact_time = table_time
        normal = TABLE_NORMAL
        restitution, friction = TABLE_RESTITUTION, TABLE_FRICTION

    # the hit: same position, new velocity and spin
    at_contact = rk4_step(state, contact_time)
    position = at_contact[0:3]
    velocity = at_contact[3:6]
    spin = at_contact[6:9]
    velocity, spin = hit(velocity, spin, normal, AT_REST, restitution, friction)
    away = [CLEARANCE * normal[axis] for axis in range(3)]
    position = [position[axis] + away[axis] for axis in range(3)]

    # the rest of the step is a step of its own: it may hold another contact
    return step(position + velocity + spin, dt - contact_time)
