//! Continuous collision detection and impulse-based resolution.
//!
//! ## Detection
//!
//! Discrete "is the ball inside the table?" checks miss fast balls that cross
//! a surface entirely within one step (tunnelling). Instead, for each surface
//! we track a *gap* — the signed distance from the ball's surface to the
//! plane, positive before contact. When the gap goes from positive to
//! non-positive across a step, a crossing happened; we bisect **on the real
//! RK4 trajectory** for the contact time. No straight-line approximation.
//!
//! ## Resolution
//!
//! An impulse model derived from the impulse-momentum theorem, not tuned
//! coefficients. The normal impulse applies the restitution `e`; the
//! tangential impulse is Coulomb friction (`|J_t| ≤ μ|J_n|`) coupled to spin
//! through the contact point. Spin changes via the angular impulse `r_c × J_t`.
//! The rubber of a paddle has its own rule, `resolve_rubber`.

use crate::ball::{BallSpec, BallState};
use crate::integrator::rk4_step;
use crate::paddle::{Paddle, Rubber};
use crate::vector::Vec3;
use crate::world::{Surface, World};

/// Which surface a contact is with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceKind {
    Table,
    Net,
    Floor,
    /// A paddle, identified by its index in the paddle list.
    Paddle(usize),
}

/// A detected contact within a step.
#[derive(Debug, Clone, Copy)]
pub struct Contact {
    pub kind: SurfaceKind,
    /// Time from the start of the step at which contact occurs.
    pub time: f64,
    /// Unit normal, pointing from the surface toward the ball.
    pub normal: Vec3,
}

/// Bisection iterations for locating a contact time. 48 halvings of a ~1 ms
/// step resolve the contact to far below floating-point relevance.
const BISECT_ITERS: usize = 48;

/// Bisect for the earliest time in `[0, dt]` where `gap` becomes non-positive.
/// Assumes `gap(state0, 0.0) > 0` and `gap` is non-positive at `dt`.
///
/// The gap closure takes both the ball state at time `t` and `t` itself, so
/// surfaces that move within the step (e.g. paddles) can interpolate their
/// own position at `t`. Static surfaces simply ignore the time argument.
fn bisect<F: Fn(&BallState, f64) -> f64>(
    state0: &BallState,
    ball: &BallSpec,
    world: &World,
    dt: f64,
    gap: F,
) -> f64 {
    let mut lo = 0.0;
    let mut hi = dt;
    for _ in 0..BISECT_ITERS {
        let mid = 0.5 * (lo + hi);
        let s = rk4_step(state0, ball, world, mid);
        if gap(&s, mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    hi
}

/// Detect the earliest surface contact during a step of length `dt` starting
/// from `state0`. Returns `None` if the ball flies the whole step untouched.
pub fn detect(
    state0: &BallState,
    ball: &BallSpec,
    world: &World,
    paddles: &[Paddle],
    dt: f64,
) -> Option<Contact> {
    let state1 = rk4_step(state0, ball, world, dt);
    let r = ball.radius;
    let h = world.table.surface_y();
    let mut candidates: Vec<Contact> = Vec::new();

    // --- Table top: horizontal plane y = h, finite extent ---
    let gap_table = |s: &BallState, _t: f64| s.pos.y - (h + r);
    if gap_table(state0, 0.0) > 0.0 && gap_table(&state1, dt) <= 0.0 {
        let t = bisect(state0, ball, world, dt, gap_table);
        let at = rk4_step(state0, ball, world, t);
        if world.table.is_over_table(at.pos.x, at.pos.z) {
            candidates.push(Contact {
                kind: SurfaceKind::Table,
                time: t,
                normal: Vec3::new(0.0, 1.0, 0.0),
            });
        }
    }

    // --- Floor: horizontal plane y = 0, infinite extent ---
    let gap_floor = |s: &BallState, _t: f64| s.pos.y - r;
    if gap_floor(state0, 0.0) > 0.0 && gap_floor(&state1, dt) <= 0.0 {
        let t = bisect(state0, ball, world, dt, gap_floor);
        candidates.push(Contact {
            kind: SurfaceKind::Floor,
            time: t,
            normal: Vec3::new(0.0, 1.0, 0.0),
        });
    }

    // --- Net: vertical plane x = 0, only within the net's y/z extent ---
    let side = state0.pos.x.signum();
    if side != 0.0 {
        let gap_net = |s: &BallState, _t: f64| s.pos.x.abs() - r;
        if gap_net(state0, 0.0) > 0.0 && gap_net(&state1, dt) <= 0.0 {
            let t = bisect(state0, ball, world, dt, gap_net);
            let at = rk4_step(state0, ball, world, t);
            // The ball has a radius: it hits the net when its *surface*
            // overlaps the net band, not only when its centre does.
            let net_top = h + world.table.net_height;
            let in_band = at.pos.y - r <= net_top && at.pos.y + r >= h;
            let net_half_width = world.table.half_width + world.table.net_overhang;
            let in_width = at.pos.z.abs() - r <= net_half_width;
            if in_band && in_width {
                candidates.push(Contact {
                    kind: SurfaceKind::Net,
                    time: t,
                    // Normal points back toward the ball's side of the net.
                    normal: Vec3::new(side, 0.0, 0.0),
                });
            }
        }
    }

    // --- Paddles: a moving disk; the ball strikes the front face ---
    //
    // The paddle moves during the step (linearly at `paddle.vel`). The gap
    // function evaluates the ball surface against the paddle plane *at the
    // paddle's position at time t* — `paddle.pos + paddle.vel * t` — so the
    // bisection captures the contact even when the paddle is sweeping fast
    // enough to "pass" the ball within a single external step.
    for (i, paddle) in paddles.iter().enumerate() {
        let gap_paddle = |s: &BallState, t: f64| {
            let p = paddle.pos + paddle.vel * t;
            (s.pos - p).dot(paddle.normal) - r
        };
        if gap_paddle(state0, 0.0) > 0.0 && gap_paddle(&state1, dt) <= 0.0 {
            let t = bisect(state0, ball, world, dt, gap_paddle);
            let at = rk4_step(state0, ball, world, t);
            // The contact point, projected onto the face, must lie on the
            // disk — using the paddle's own position at the contact time.
            let paddle_at_t = paddle.pos + paddle.vel * t;
            let to_ball = at.pos - paddle_at_t;
            let lateral = (to_ball - paddle.normal * to_ball.dot(paddle.normal)).norm();
            if lateral <= paddle.radius + r {
                candidates.push(Contact {
                    kind: SurfaceKind::Paddle(i),
                    time: t,
                    normal: paddle.normal,
                });
            }
        }
    }

    candidates
        .into_iter()
        .min_by(|a, b| a.time.partial_cmp(&b.time).unwrap())
}

/// Resolve a contact: return the post-impact state (same position, new
/// velocity and spin). `normal` is the unit contact normal toward the ball.
///
/// Derivation. Let `n` be the normal, `m` the mass, `r` the radius,
/// `I = (2/3)mr²` the shell inertia, `r_c = -r·n` the centre-to-contact
/// vector.
///
/// - Normal impulse: to get `v_n' = -e·v_n`, `J_n = -m(1+e)·v_n` along `n`.
/// - A tangential impulse `J_t` changes the contact point's tangential
///   velocity by `J_t·(1/m + r²/I) = J_t·5/(2m)`. The impulse that would null
///   the slip (rolling) has magnitude `|v_t|·2m/5`; Coulomb caps it at
///   `μ·J_n`. Whichever is smaller is applied, opposing the slip.
/// - Spin updates by the angular impulse `r_c × J_t / I` (the normal part
///   contributes no torque since `n × n = 0`).
/// `surface_vel` is the surface's own velocity — zero for table, net and
/// floor; the swing velocity for a paddle.
pub fn resolve(
    state: &BallState,
    ball: &BallSpec,
    surface: &Surface,
    normal: Vec3,
    surface_vel: Vec3,
) -> BallState {
    let n = normal;
    let m = ball.mass;
    let r = ball.radius;
    let inertia = ball.inertia();

    // Work in the surface's frame: restitution and friction act on the
    // ball's velocity relative to the (possibly moving) surface.
    let v = state.vel - surface_vel;
    let omega = state.spin;

    let v_n = v.dot(n);
    if v_n >= 0.0 {
        // Already separating — nothing to resolve.
        return *state;
    }

    // Normal impulse (restitution).
    let jn = -m * (1.0 + surface.restitution) * v_n;

    // Tangential impulse (Coulomb friction coupled to spin).
    let r_c = n * (-r);
    let v_contact = v + omega.cross(r_c);
    let v_t = v_contact - n * v_contact.dot(n);
    let v_t_mag = v_t.norm();

    let jt = if v_t_mag < 1e-9 {
        Vec3::ZERO
    } else {
        let slip_dir = v_t / v_t_mag;
        let grip_impulse = v_t_mag * (2.0 * m / 5.0);
        let coulomb_cap = surface.friction * jn;
        slip_dir * (-grip_impulse.min(coulomb_cap))
    };

    // The impulse is frame-independent; apply it to the world-frame velocity.
    let impulse = n * jn + jt;
    BallState::new(
        state.pos,
        state.vel + impulse / m,
        omega + r_c.cross(jt) / inertia,
    )
}

/// Resolve a hit on the rubber of a paddle moving at `paddle_vel`.
///
/// Three rules, each on one part of the motion relative to the paddle:
///
/// - Along the normal, restitution `e = e_0 + e_1·|v_n|` falls with the
///   approach speed.
/// - Along the face, the rubber reverses the slip `u` of the contact point to
///   `-e_t·u`, with `e_t = e_t0 + e_t1·|u|`. The impulse that does it is
///   `-(2/5)·m·(1 + e_t)·u`, and it has no Coulomb cap.
/// - The spin about the normal is multiplied by `e_s`.
pub fn resolve_rubber(
    state: &BallState,
    ball: &BallSpec,
    rubber: &Rubber,
    normal: Vec3,
    paddle_vel: Vec3,
) -> BallState {
    let n = normal;
    let m = ball.mass;
    let r = ball.radius;

    let v = state.vel - paddle_vel;
    let omega = state.spin;

    let v_n = v.dot(n);
    if v_n >= 0.0 {
        // Already separating — nothing to resolve.
        return *state;
    }

    let restitution = rubber.restitution_at_rest + rubber.restitution_slope * v_n.abs();
    let jn = -m * (1.0 + restitution) * v_n;

    let r_c = n * (-r);
    let v_contact = v + omega.cross(r_c);
    let slip = v_contact - n * v_contact.dot(n);
    let slip_returned = rubber.return_at_rest + rubber.return_slope * slip.norm();
    let jt = slip * (-(2.0 * m / 5.0) * (1.0 + slip_returned));

    let impulse = n * jn + jt;
    let spin = omega + r_c.cross(jt) / ball.inertia();
    let twist_lost = n * ((1.0 - rubber.twist_kept) * spin.dot(n));
    BallState::new(state.pos, state.vel + impulse / m, spin - twist_lost)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ball::spin;

    fn ball() -> BallSpec {
        BallSpec::standard_40mm()
    }

    #[test]
    fn straight_bounce_applies_restitution() {
        let world = World::ittf();
        let h = world.table.surface_y();
        let state = BallState::new(
            Vec3::new(0.0, h + ball().radius, 0.0),
            Vec3::new(0.0, -2.0, 0.0),
            Vec3::ZERO,
        );
        let out = resolve(
            &state, &ball(), &world.table_surface, Vec3::new(0.0, 1.0, 0.0), Vec3::ZERO,
        );
        // e = 0.90 → rebound speed 1.8 m/s, no horizontal motion introduced.
        assert!((out.vel.y - 1.8).abs() < 1e-9);
        assert!(out.vel.x.abs() < 1e-12 && out.vel.z.abs() < 1e-12);
    }

    #[test]
    fn spin_dominant_topspin_kicks_forward() {
        let world = World::ittf();
        let b = ball();
        // Slow forward speed, heavy topspin: the contact point drags backward,
        // so friction pushes the ball forward.
        let state = BallState::new(
            Vec3::new(0.0, world.table.surface_y() + b.radius, 0.0),
            Vec3::new(3.0, -2.0, 0.0),
            spin::topspin(8000.0),
        );
        let out = resolve(
            &state, &b, &world.table_surface, Vec3::new(0.0, 1.0, 0.0), Vec3::ZERO,
        );
        assert!(out.vel.x > 3.0, "topspin should add forward speed, got {}", out.vel.x);
    }

    #[test]
    fn backspin_checks_forward_speed() {
        let world = World::ittf();
        let b = ball();
        let state = BallState::new(
            Vec3::new(0.0, world.table.surface_y() + b.radius, 0.0),
            Vec3::new(3.0, -2.0, 0.0),
            spin::backspin(8000.0),
        );
        let out = resolve(
            &state, &b, &world.table_surface, Vec3::new(0.0, 1.0, 0.0), Vec3::ZERO,
        );
        assert!(out.vel.x < 3.0, "backspin should reduce forward speed, got {}", out.vel.x);
    }

    #[test]
    fn detects_a_falling_ball_hitting_the_table() {
        let world = World::ittf();
        let b = ball();
        let state = BallState::new(
            Vec3::new(0.0, world.table.surface_y() + 0.05, 0.0),
            Vec3::new(0.0, -3.0, 0.0),
            Vec3::ZERO,
        );
        let c = detect(&state, &b, &world, &[], 0.05).expect("should detect table contact");
        assert_eq!(c.kind, SurfaceKind::Table);
        assert!(c.time > 0.0 && c.time < 0.05);
    }

    #[test]
    fn no_contact_for_a_ball_in_clear_air() {
        let world = World::ittf();
        let b = ball();
        let state = BallState::new(
            Vec3::new(0.0, world.table.surface_y() + 0.5, 0.0),
            Vec3::new(5.0, 1.0, 0.0),
            Vec3::ZERO,
        );
        assert!(detect(&state, &b, &world, &[], 1e-3).is_none());
    }

    #[test]
    fn moving_paddle_drives_the_ball() {
        let b = ball();
        // A ball drifting slowly toward -x; a paddle facing +x swings into it.
        let state = BallState::new(Vec3::ZERO, Vec3::new(-1.0, 0.0, 0.0), Vec3::ZERO);
        let mut paddle = Paddle::new(Vec3::new(-b.radius, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
        paddle.vel = Vec3::new(8.0, 0.0, 0.0);
        let out = resolve_rubber(&state, &b, &paddle.rubber, paddle.normal, paddle.vel);
        assert!(
            out.vel.x > 1.0,
            "paddle should drive the ball forward, got {}",
            out.vel.x
        );
    }

    #[test]
    fn net_contact_accounts_for_ball_radius() {
        let world = World::ittf();
        let b = ball();
        let net_top = world.table.surface_y() + world.table.net_height;
        // Centre half a radius above the net top: the underside dips into the
        // net, so this must register a hit — a centre-only check would wrongly
        // clear it.
        let grazing = BallState::new(
            Vec3::new(-0.05, net_top + 0.5 * b.radius, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::ZERO,
        );
        assert!(
            matches!(detect(&grazing, &b, &world, &[], 0.005),
                     Some(c) if c.kind == SurfaceKind::Net),
            "a ball grazing the net with its underside must hit it",
        );
        // Centre two radii above: the whole ball clears the net top.
        let clearing = BallState::new(
            Vec3::new(-0.05, net_top + 2.0 * b.radius, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::ZERO,
        );
        assert!(
            !matches!(detect(&clearing, &b, &world, &[], 0.005),
                      Some(c) if c.kind == SurfaceKind::Net),
            "a ball a clear radius above the net must sail over it",
        );
    }

    #[test]
    fn rubber_reverses_the_slip_and_gives_topspin() {
        // Chapter-style case: no spin, 5 m/s arriving, vertical paddle swung
        // 3 m/s into the ball and 4 m/s upward.
        let b = ball();
        let state = BallState::new(Vec3::ZERO, Vec3::new(-5.0, 0.0, 0.0), Vec3::ZERO);
        let out = resolve_rubber(
            &state, &b, &Rubber::measured(), Vec3::new(1.0, 0.0, 0.0), Vec3::new(3.0, 4.0, 0.0),
        );
        // e = 0.878 - 0.020*8 = 0.718, e_t = 0.819 - 0.010*4 = 0.779
        assert!((out.vel.x - (-5.0 + 1.718 * 8.0)).abs() < 1e-9);
        assert!((out.vel.y - 0.4 * 1.779 * 4.0).abs() < 1e-9);
        assert!((out.spin.z - (-30.0 * 1.779 * 4.0)).abs() < 1e-6);
        // slip seen from the paddle went from -4 to +0.779*4
        let slip_after = out.vel.y - 4.0 + out.spin.cross(Vec3::new(-b.radius, 0.0, 0.0)).y;
        assert!((slip_after - 0.779 * 4.0).abs() < 1e-9);
    }

    #[test]
    fn rubber_brakes_spin_about_the_normal() {
        let state = BallState::new(
            Vec3::ZERO, Vec3::new(-5.0, 0.0, 0.0), Vec3::new(100.0, 0.0, 0.0),
        );
        let out = resolve_rubber(
            &state, &ball(), &Rubber::measured(), Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO,
        );
        assert!((out.spin.x - 80.5).abs() < 1e-9);
        assert!((out.vel.x - 0.778 * 5.0).abs() < 1e-9);
    }
}
