from math import atan2, degrees, pi, sqrt

from ch6_draft_code import cross, dot, length, paddle_hit, scale, subtract, add, BALL_RADIUS

RPM = 60 / (2 * pi)


def show(label, velocity, spin, normal, paddle_velocity):
    new_velocity, new_spin = paddle_hit(velocity, spin, normal, paddle_velocity)
    climb = degrees(atan2(new_velocity[1], abs(new_velocity[0])))
    print(
        f"{label:48s} v+ = ({new_velocity[0]:6.2f}, {new_velocity[1]:6.2f}, {new_velocity[2]:5.2f})"
        f"  leaves at {climb:5.1f} deg  w+ = ({new_spin[0]:7.1f}, {new_spin[1]:7.1f}, {new_spin[2]:7.1f}) rad/s"
        f" = {new_spin[2] * RPM:6.0f} rpm about z"
    )
    # slip after the hit, seen from the paddle, against slip before
    for name, v, w in (("before", velocity, spin), ("after", new_velocity, new_spin)):
        contact = add(subtract(v, paddle_velocity), cross(w, scale(normal, -BALL_RADIUS)))
        slip = subtract(contact, scale(normal, dot(contact, normal)))
        print(f"    slip {name}: ({slip[0]:6.2f}, {slip[1]:6.2f}, {slip[2]:5.2f})  size {length(slip):5.2f}")


print("Table 6.1: ball without spin at 5 m/s, vertical paddle")
ball, none, vertical = [-5, 0, 0], [0, 0, 0], [1, 0, 0]
show("held still", ball, none, vertical, [0, 0, 0])
show("4 m/s straight into the ball", ball, none, vertical, [4, 0, 0])
show("3 m/s into the ball and 4 m/s upward", ball, none, vertical, [3, 4, 0])

print("Table 6.2: ball with 3000 rpm of topspin at 5 m/s")
topspin = [0, 0, 3000 / RPM]
show("vertical, held still", ball, topspin, vertical, [0, 0, 0])
show("closed 37 deg, swung 5 forward 5 upward", ball, topspin, [0.8, -0.6, 0], [5, 5, 0])
show("closed 53 deg, swung 5 forward 5 upward", ball, topspin, [0.6, -0.8, 0], [5, 5, 0])
show("closed 53 deg, swung 6 forward 6 upward", ball, topspin, [0.6, -0.8, 0], [6, 6, 0])

print("twist: sidespin about the normal, paddle still")
show("spin 100 rad/s about the normal", ball, [100, 0, 0], vertical, [0, 0, 0])
