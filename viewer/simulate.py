#!/usr/bin/env python3
"""Real-time table tennis rally viewer (raylib).

Two players play the drill written in a TOML file (see viewer/drills/). Neither
follows a script of positions: each time the ball leaves a paddle, the other
player predicts where it will arrive and works out the stroke the drill asks
for (see player.py). The engine resolves every flight, bounce and hit.

Views: 3D (free camera) + side (x-y) + top (x-z). Resizable window.
The window opens paused.

Keys: a left click pauses and resumes, down and up halve and double the
speed, right advances one frame while paused, R starts the drill again. The
mouse turns the camera, WASD moves it, space and shift raise and lower it.

Usage:
    python viewer/simulate.py viewer/drills/top-vs-top.toml            # window
    python viewer/simulate.py viewer/drills/top-vs-top.toml shot.png   # a frame
"""

import math
import sys
from collections import deque

import numpy as np
import pyray as rl

import tt_physics as tt

from drill import load_drill


from player import (
    BALL,
    HIT_PLANE,
    RADIUS,
    TABLE_HEIGHT,
    WORLD,
    fly,
    plan_serve,
    plan_stroke,
    predict_arrival,
)

# --- the rally --------------------------------------------------------------
# Player -1 stands at negative x and player +1 at positive x. Both are
# right-handed, so the forehand side of player -1 is +z and that of +1 is -z.
LANDING_WIDTH = 0.30  # m from the centre line to a forehand or backhand spot
ACROSS = {"forehand": -1, "middle": 0, "backhand": +1}

# The ball that starts a rally is tossed up in front of player -1.
FEED_HEIGHT = TABLE_HEIGHT + 0.25
FEED_ACROSS = 0.50  # m from the centre line to where the first ball is tossed
FEED_VELOCITY = np.array([0.0, 2.0, 0.0])
FEED_TIME = 0.35  # s between the toss and the stroke
SWING_LEAD = 0.10  # s the paddle travels before contact
SWING_FOLLOW = 0.05  # s it keeps going after contact
# s before a swing starts from which only the engine moves that paddle. Longer
# than a frame, so a pose Python sets never lands on top of the swing's start
HANDOVER_MARGIN = 0.05
RECOVERY_TIME = 0.25  # s to return to the ready position after a stroke
# Where a player holds the paddle between strokes, and which way it faces.
READY_AT = {
    -1: np.array([-1.8, TABLE_HEIGHT + 0.20, 0.55]),
    +1: np.array([1.8, TABLE_HEIGHT + 0.20, -0.55]),
}
READY_FACING = {-1: np.array([1.0, 0.0, 0.0]), +1: np.array([-1.0, 0.0, 0.0])}
STILL = np.zeros(3)

TRAIL_LEN = 90
BALL_DRAW_R = 0.035

# --- colours ----------------------------------------------------------------
C_BG = rl.Color(22, 22, 28, 255)
C_PANEL = rl.Color(32, 32, 40, 255)
C_TABLE = rl.Color(38, 122, 66, 255)
C_TABLE_FILL = rl.Color(38, 122, 66, 90)
C_NET = rl.Color(210, 210, 220, 255)
C_BALL = rl.Color(255, 150, 40, 255)
C_MARK = rl.Color(40, 30, 20, 255)
C_TRAIL = rl.Color(255, 190, 110, 255)
C_PADDLE = rl.Color(205, 70, 70, 255)
C_VEL = rl.Color(90, 200, 255, 255)
C_SPIN = rl.Color(240, 220, 90, 255)
C_TEXT = rl.Color(220, 220, 225, 255)
C_DIM = rl.Color(90, 90, 105, 255)


def _t3(v):
    return (float(v[0]), float(v[1]), float(v[2]))


def _rodrigues(v, axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    return v * c + np.cross(axis, v) * s + axis * float(np.dot(axis, v)) * (1 - c)


class Rally:
    """Two players who each decide their stroke from the ball they receive.

    The engine keeps the time. Each stroke is handed to it in advance, as the
    paddle pose at the start and at the end of the swing, and the engine
    applies them at their exact times. The players read every collision from
    the engine's queue, with the time and the ball's state at that instant."""

    def __init__(self, drill):
        self.drill = drill
        self.sim = tt.Simulation(BALL, WORLD)
        self.paddle = {}
        self.waiting = {}
        for side in (-1, +1):
            self.waiting[side] = (READY_AT[side], READY_FACING[side])
            self.paddle[side] = self.sim.add_paddle(
                _t3(READY_AT[side]), _t3(READY_FACING[side])
            )
        self.trail = deque(maxlen=TRAIL_LEN)
        self.mark = np.array([0.0, 1.0, 0.0])
        self.hits = 0
        self.misses = 0
        self.elapsed = 0.0
        self._feed()

    def _feed(self):
        # player 1 is at negative x, so his forehand side is +z
        across = -ACROSS[self.drill.opens_from] * FEED_ACROSS
        toss = np.array([-HIT_PLANE, FEED_HEIGHT, across])
        # The engine's clock restarts at zero with the new ball
        self.sim.set_ball_state(_t3(toss), _t3(FEED_VELOCITY), _t3(STILL))
        self.now = 0.0
        self.swing = {-1: None, +1: None}
        self.shot_number = 0  # which shot of the drill is hit next
        self.serve_in_flight = False  # a serve is on its way to its first bounce
        self._plan(-1, FEED_TIME, *fly(toss, FEED_VELOCITY, STILL, FEED_TIME))

    def _plan(self, side, contact_time, contact, velocity, spin):
        """Plan the stroke of `side` for a ball arriving at `contact_time`, and
        hand the swing to the engine."""
        shot = self.drill.shot(self.shot_number)
        receiver = -side
        landing = (
            receiver * shot.depth,
            receiver * ACROSS[shot.to] * LANDING_WIDTH,
        )
        plan = plan_serve if shot.serve else plan_stroke
        planned = plan(
            contact, velocity, spin, landing, shot.pace, shot.topspin, shot.sidespin
        )
        if planned is None:
            self.swing[side] = None
            return
        normal, paddle_velocity = planned
        face_centre = contact - RADIUS * normal
        self.swing[side] = (contact_time, face_centre, normal, paddle_velocity)
        paddle = self.paddle[side]
        self.sim.schedule_paddle(
            paddle,
            contact_time - SWING_LEAD,
            _t3(face_centre - paddle_velocity * SWING_LEAD),
            _t3(normal),
            _t3(paddle_velocity),
        )
        self.sim.schedule_paddle(
            paddle,
            contact_time + SWING_FOLLOW,
            _t3(face_centre + paddle_velocity * SWING_FOLLOW),
            _t3(normal),
            _t3(STILL),
        )

    def _in_engine_hands(self, side):
        """Whether the engine moves this paddle now: from shortly before the
        swing starts, so Python never overwrites a pose about to be applied,
        until the swing ends."""
        swing = self.swing[side]
        if swing is None:
            return False
        since_contact = self.now - swing[0]
        return -SWING_LEAD - HANDOVER_MARGIN <= since_contact <= SWING_FOLLOW

    def paddle_pose(self, side):
        """Position, normal and velocity of the paddle of `side` right now."""
        swing = self.swing[side]
        if swing is not None:
            contact_time, face_centre, normal, velocity = swing
            since_contact = self.now - contact_time
            if -SWING_LEAD <= since_contact <= SWING_FOLLOW:
                return face_centre + velocity * since_contact, normal, velocity
        position, facing = self.waiting[side]
        return position, facing, STILL

    def _glide(self, side, dt):
        """Move the waiting paddle towards where its next swing starts."""
        position, facing = self.waiting[side]
        swing = self.swing[side]
        if swing is not None and self.now < swing[0]:
            contact_time, face_centre, normal, velocity = swing
            goal = face_centre - velocity * SWING_LEAD
            goal_facing = normal
            time_left = contact_time - SWING_LEAD - self.now
        else:
            goal, goal_facing = READY_AT[side], READY_FACING[side]
            time_left = RECOVERY_TIME
        share = min(1.0, dt / max(time_left, dt, 1e-9))
        position = position + (goal - position) * share
        facing = facing + (goal_facing - facing) * share
        self.waiting[side] = (position, facing / np.linalg.norm(facing))

    def _receive(self, event):
        """React to one collision, read at the instant it happened."""
        if event.event == "hit_paddle":
            self.hits += 1
            self.serve_in_flight = self.drill.shot(self.shot_number).serve
            self.shot_number += 1
        # The receiver reads the ball when it leaves the paddle, or, for a
        # serve, when it leaves the server's half of the table.
        served = self.serve_in_flight and event.event == "bounce_table"
        if served or (event.event == "hit_paddle" and not self.serve_in_flight):
            self.serve_in_flight = False
            receiver = +1 if event.vel[0] > 0 else -1
            arrival = predict_arrival(
                np.array(event.pos), np.array(event.vel), np.array(event.spin), receiver
            )
            if arrival is None:
                self.swing[receiver] = None
            else:
                delay, *ball = arrival
                self._plan(receiver, event.t + delay, *ball)

    def update(self, events):
        """Catch up with the engine: react to `events`, the collisions since
        the last update, and move the waiting paddles. Returns `events`."""
        for event in events:
            self._receive(event)

        now = self.sim.time
        dt = max(now - self.now, 0.0)
        self.now = now
        self.elapsed += dt
        for side in (-1, +1):
            if self._in_engine_hands(side):
                self.waiting[side] = self.paddle_pose(side)[:2]
            else:
                self._glide(side, dt)
                position, facing = self.waiting[side]
                self.sim.set_paddle(
                    self.paddle[side], _t3(position), _t3(facing), _t3(STILL)
                )

        position = np.array(self.sim.ball_position())
        spin = np.array(self.sim.ball_spin())
        self.trail.append(_t3(position))
        spin_rate = float(np.linalg.norm(spin))
        if spin_rate > 1e-6:
            self.mark = _rodrigues(self.mark, spin / spin_rate, spin_rate * dt) / max(
                np.linalg.norm(self.mark), 1e-9
            )

        out_of_play = (
            self.sim.settled()
            or abs(position[0]) > 3.0
            or abs(position[2]) > 2.0
            or position[1] < 0.3
        )
        if out_of_play:
            self.misses += 1
            self.trail.clear()
            self._feed()
        return events


CAMERA_SPEED = 2.0  # m/s while a movement key is held


class FreeCamera:
    """A first-person camera: the mouse turns it, the keys move it."""

    def __init__(self, target):
        # Starts 7 m from `target`, looking at it
        azimuth, elevation, distance = -1.05, 0.42, 7.0
        self.position = rl.Vector3(
            target.x + distance * math.cos(elevation) * math.cos(azimuth),
            target.y + distance * math.sin(elevation),
            target.z + distance * math.cos(elevation) * math.sin(azimuth),
        )
        self.yaw = azimuth + math.pi
        self.pitch = -elevation

    def forward(self):
        return (
            math.cos(self.pitch) * math.cos(self.yaw),
            math.sin(self.pitch),
            math.cos(self.pitch) * math.sin(self.yaw),
        )

    def update(self):
        d = rl.get_mouse_delta()
        self.yaw += d.x * 0.003
        self.pitch = max(-1.5, min(1.5, self.pitch - d.y * 0.003))
        # WASD along the ground in the direction looked at, space and shift
        # straight up and down
        ahead = rl.is_key_down(rl.KEY_W) - rl.is_key_down(rl.KEY_S)
        right = rl.is_key_down(rl.KEY_D) - rl.is_key_down(rl.KEY_A)
        up = rl.is_key_down(rl.KEY_SPACE) - rl.is_key_down(rl.KEY_LEFT_SHIFT)
        step = CAMERA_SPEED * rl.get_frame_time()
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        self.position = rl.Vector3(
            self.position.x + (ahead * cos_yaw - right * sin_yaw) * step,
            self.position.y + up * step,
            self.position.z + (ahead * sin_yaw + right * cos_yaw) * step,
        )

    def camera(self):
        fx, fy, fz = self.forward()
        p = self.position
        return rl.Camera3D(
            p,
            rl.Vector3(p.x + fx, p.y + fy, p.z + fz),
            rl.Vector3(0, 1, 0),
            45.0,
            rl.CAMERA_PERSPECTIVE,
        )


def make_proj(panel, wx0, wx1, wy0, wy1, margin=42):
    px, py, pw, ph = panel
    scale = min((pw - 2 * margin) / (wx1 - wx0), (ph - 2 * margin) / (wy1 - wy0))
    cx, cy = px + pw / 2, py + ph / 2
    wcx, wcy = (wx0 + wx1) / 2, (wy0 + wy1) / 2

    def proj(wx, wy):
        return (cx + (wx - wcx) * scale, cy - (wy - wcy) * scale)

    return proj


def _polyline(points, color):
    for a, b in zip(points, points[1:]):
        rl.draw_line(int(a[0]), int(a[1]), int(b[0]), int(b[1]), color)


def draw_3d(rt, camera, dims, rally):
    hl, hw, h, net_h = dims
    rl.begin_texture_mode(rt)
    rl.clear_background(C_BG)
    rl.begin_mode_3d(camera)
    rl.draw_grid(20, 0.5)
    rl.draw_cube(rl.Vector3(0, h - 0.02, 0), 2 * hl, 0.04, 2 * hw, C_TABLE)
    rl.draw_cube_wires(rl.Vector3(0, h - 0.02, 0), 2 * hl, 0.04, 2 * hw, C_NET)
    net_width = 2 * (hw + WORLD.net_overhang)
    rl.draw_cube(rl.Vector3(0, h + net_h / 2, 0), 0.01, net_h, net_width, C_NET)
    for side in (-1, +1):
        pos, n, _ = rally.paddle_pose(side)
        # Draw the paddle as an oriented quad whose face is perpendicular to n.
        # vert axis of the paddle = world-up projected into the paddle plane.
        n_hat = n / float(np.linalg.norm(n))
        world_up = np.array([0.0, 1.0, 0.0])
        v_edge = world_up - n_hat * float(np.dot(world_up, n_hat))
        v_norm = float(np.linalg.norm(v_edge))
        if v_norm < 1e-6:
            v_edge = np.array([1.0, 0.0, 0.0])
        else:
            v_edge /= v_norm
        h_edge = np.cross(n_hat, v_edge)
        h_edge /= float(np.linalg.norm(h_edge))
        W, H = 0.08, 0.085
        c1 = pos + h_edge * W + v_edge * H
        c2 = pos + h_edge * W - v_edge * H
        c3 = pos - h_edge * W - v_edge * H
        c4 = pos - h_edge * W + v_edge * H
        for a, b, c in ((c1, c2, c3), (c1, c3, c4), (c3, c2, c1), (c4, c3, c1)):
            rl.draw_triangle_3d(
                rl.Vector3(*a), rl.Vector3(*b), rl.Vector3(*c), C_PADDLE
            )
        rl.draw_line_3d(
            rl.Vector3(*pos),
            rl.Vector3(*(pos + n_hat * 0.14)),
            C_TEXT,
        )
    trail = list(rally.trail)
    for a, b in zip(trail, trail[1:]):
        rl.draw_line_3d(rl.Vector3(*a), rl.Vector3(*b), C_TRAIL)
    if trail:
        bp = np.array(trail[-1])
        rl.draw_sphere(rl.Vector3(*bp), BALL_DRAW_R, C_BALL)
        m = bp + rally.mark * BALL_DRAW_R
        rl.draw_sphere(rl.Vector3(*m), BALL_DRAW_R * 0.42, C_MARK)
        vel = np.array(rally.sim.ball_velocity())
        spin = np.array(rally.sim.ball_spin())
        tip = bp + vel * 0.045
        rl.draw_cylinder_ex(rl.Vector3(*bp), rl.Vector3(*tip), 0.012, 0.012, 8, C_VEL)
        sn = np.linalg.norm(spin)
        if sn > 1e-6:
            a = (spin / sn) * 0.13
            rl.draw_line_3d(rl.Vector3(*(bp - a)), rl.Vector3(*(bp + a)), C_SPIN)
    rl.end_mode_3d()
    rl.end_texture_mode()


def draw_side(panel, proj, dims, rally):
    hl, hw, h, net_h = dims
    px, py, pw, ph = panel
    rl.draw_rectangle(px, py, pw, ph, C_PANEL)
    f0, f1 = proj(-2.0, 0.0), proj(2.0, 0.0)
    rl.draw_line(int(f0[0]), int(f0[1]), int(f1[0]), int(f1[1]), C_DIM)
    t0, t1 = proj(-hl, h), proj(hl, h)
    rl.draw_line_ex(rl.Vector2(*t0), rl.Vector2(*t1), 4, C_TABLE)
    n0, n1 = proj(0, h), proj(0, h + net_h)
    rl.draw_line_ex(rl.Vector2(*n0), rl.Vector2(*n1), 3, C_NET)
    for side in (-1, +1):
        pos, _, _ = rally.paddle_pose(side)
        p0, p1 = proj(pos[0], pos[1] - 0.085), proj(pos[0], pos[1] + 0.085)
        rl.draw_line_ex(rl.Vector2(*p0), rl.Vector2(*p1), 6, C_PADDLE)
    pts = [proj(q[0], q[1]) for q in rally.trail]
    _polyline(pts, C_TRAIL)
    if pts:
        rl.draw_circle(int(pts[-1][0]), int(pts[-1][1]), 7, C_BALL)
    rl.draw_text("side  (x-y)", px + 14, py + 12, 18, C_TEXT)


def draw_top(panel, proj, dims, rally):
    hl, hw, h, net_h = dims
    px, py, pw, ph = panel
    rl.draw_rectangle(px, py, pw, ph, C_PANEL)
    c0, c1 = proj(-hl, -hw), proj(hl, hw)
    rl.draw_rectangle(
        int(c0[0]), int(c1[1]), int(c1[0] - c0[0]), int(c0[1] - c1[1]), C_TABLE_FILL
    )
    net_hw = hw + WORLD.net_overhang
    n0, n1 = proj(0, -net_hw), proj(0, net_hw)
    rl.draw_line_ex(rl.Vector2(*n0), rl.Vector2(*n1), 3, C_NET)
    for side in (-1, +1):
        pos, _, _ = rally.paddle_pose(side)
        p0, p1 = proj(pos[0], pos[2] - 0.08), proj(pos[0], pos[2] + 0.08)
        rl.draw_line_ex(rl.Vector2(*p0), rl.Vector2(*p1), 6, C_PADDLE)
    pts = [proj(q[0], q[2]) for q in rally.trail]
    _polyline(pts, C_TRAIL)
    if pts:
        rl.draw_circle(int(pts[-1][0]), int(pts[-1][1]), 7, C_BALL)
    rl.draw_text("top  (x-z)", px + 14, py + 12, 18, C_TEXT)


def draw_hud(panel_3d, rally, paused, speed_factor):
    px = panel_3d[0] + 16
    vel = np.array(rally.sim.ball_velocity())
    spin = np.array(rally.sim.ball_spin())
    speed = float(np.linalg.norm(vel))
    rpm = float(np.linalg.norm(spin)) * 60.0 / (2.0 * math.pi)
    rl.draw_rectangle(px, 14, 360, 206, rl.Color(0, 0, 0, 160))
    rl.draw_text(
        f"hits: {rally.hits}   misses: {rally.misses}", px + 14, 24, 22, C_TEXT
    )
    rl.draw_text(f"t: {rally.elapsed:5.2f} s", px + 14, 52, 20, C_TEXT)
    rl.draw_text(f"ball speed: {speed:5.1f} m/s", px + 14, 80, 20, C_VEL)
    rl.draw_text(f"spin: {rpm:5.0f} rpm", px + 14, 106, 20, C_SPIN)
    rl.draw_text(
        f"omega: ({spin[0]:+.0f}, {spin[1]:+.0f}, {spin[2]:+.0f}) rad/s",
        px + 14,
        132,
        18,
        C_SPIN,
    )
    shot = rally.drill.shot(rally.shot_number)
    hitter = 1 + rally.shot_number % 2
    rl.draw_text(
        f"next: player {hitter} {shot.stroke} to {shot.to}", px + 14, 160, 18, C_TEXT
    )
    state = "paused" if paused else "playing"
    rl.draw_text(f"{state}   speed: x{speed_factor:g}", px + 14, 186, 18, C_TEXT)
    sw = rl.get_screen_width()
    rl.draw_fps(sw - 100, 16)
    rl.draw_text(
        "click: pause  down/up: speed  right: one frame  R: restart",
        px + 14,
        rl.get_screen_height() - 48,
        16,
        C_DIM,
    )
    rl.draw_text(
        "mouse: look  WASD, space, shift: move  Esc: quit",
        px + 14,
        rl.get_screen_height() - 28,
        16,
        C_DIM,
    )


def layout(sw, sh):
    lw = int(sw * 0.36)
    return (
        (0, 0, lw, sh // 2),
        (0, sh // 2, lw, sh - sh // 2),
        (lw, 0, sw - lw, sh),
    )


def main():
    drill = load_drill(sys.argv[1])
    screenshot = sys.argv[2] if len(sys.argv) > 2 else None

    dims = WORLD.table_dimensions()
    paused = not screenshot
    speed_factor = 1.0

    def new_rally():
        rally = Rally(drill)
        # A screenshot is stepped frame by frame, so it is the same every time
        if not screenshot:
            rally.sim.set_paused(paused)
            rally.sim.set_speed(speed_factor)
            rally.sim.start_clock()
        return rally

    rally = new_rally()

    flags = rl.FLAG_VSYNC_HINT | rl.FLAG_MSAA_4X_HINT | rl.FLAG_WINDOW_RESIZABLE
    rl.set_config_flags(flags)
    rl.init_window(1600, 900, f"ttsim - {drill.name}")
    rl.set_target_fps(120)
    if not screenshot:
        rl.maximize_window()
        rl.disable_cursor()
    cam = FreeCamera(rl.Vector3(0, 0.85, 0))

    rt_size = (0, 0)
    rt = None
    frame = 0
    while not rl.window_should_close():
        if rl.is_mouse_button_pressed(rl.MOUSE_BUTTON_LEFT):
            paused = not paused
            rally.sim.set_paused(paused)
        if rl.is_key_pressed(rl.KEY_DOWN):
            speed_factor = max(speed_factor / 2, 1 / 16)
            rally.sim.set_speed(speed_factor)
        if rl.is_key_pressed(rl.KEY_UP):
            speed_factor = min(speed_factor * 2, 1.0)
            rally.sim.set_speed(speed_factor)
        if rl.is_key_pressed(rl.KEY_R):
            rally = new_rally()
        sw, sh = rl.get_screen_width(), rl.get_screen_height()
        panel_side, panel_top, panel_3d = layout(sw, sh)
        if (panel_3d[2], panel_3d[3]) != rt_size:
            if rt is not None:
                rl.unload_render_texture(rt)
            rt = rl.load_render_texture(max(panel_3d[2], 1), max(panel_3d[3], 1))
            rt_size = (panel_3d[2], panel_3d[3])
        side_proj = make_proj(panel_side, -2.7, 2.7, 0.0, 1.8)
        top_proj = make_proj(panel_top, -2.7, 2.7, -1.0, 1.0)

        # The engine runs on its own clock; the window only catches up with it
        if screenshot or (paused and rl.is_key_pressed(rl.KEY_RIGHT)):
            rally.sim.step(1 / 120 * speed_factor)
        rally.update(rally.sim.take_events())
        # A screenshot keeps the starting view, whatever the mouse does
        if not screenshot:
            cam.update()

        draw_3d(rt, cam.camera(), dims, rally)
        rl.begin_drawing()
        rl.clear_background(C_BG)
        rl.draw_texture_rec(
            rt.texture,
            rl.Rectangle(0, 0, panel_3d[2], -panel_3d[3]),
            rl.Vector2(panel_3d[0], panel_3d[1]),
            rl.WHITE,
        )
        draw_side(panel_side, side_proj, dims, rally)
        draw_top(panel_top, top_proj, dims, rally)
        draw_hud(panel_3d, rally, paused, speed_factor)
        rl.end_drawing()

        frame += 1
        if screenshot and frame >= 420:
            rl.take_screenshot(screenshot)
            print(f"saved -> {screenshot}  hits={rally.hits} misses={rally.misses}")
            break

    if rt is not None:
        rl.unload_render_texture(rt)
    rl.close_window()


if __name__ == "__main__":
    main()
