//! Time integration of the ball state with classical Runge-Kutta 4 (RK4).
//!
//! ## Why RK4, and what it is *not*
//!
//! The forces here (drag, Magnus) depend on velocity, not just position. RK4
//! integrates a general first-order system `y' = f(y)` to fourth-order
//! accuracy `O(dt⁴)` and handles velocity-dependent `f` correctly.
//!
//! RK4 is **not** symplectic and we do not claim it is. Symplectic
//! integrators matter when energy must be conserved over millions of steps;
//! here a shot lasts under a couple of seconds and every bounce resets the
//! state through an explicit impulse, so per-step accuracy is what counts —
//! and that is exactly RK4's strength.
//!
//! The integrated state `y` is `(pos, vel, spin)`; its derivative is
//! `(vel, linear_acceleration, angular_acceleration)`. Both are carried in a
//! `BallState` value — see the arithmetic note in `ball.rs`.

use crate::ball::{BallSpec, BallState};
use crate::forces;
use crate::world::World;

/// Time derivative of the state: `dy/dt = (vel, a_linear, a_angular)`.
fn derivative(state: &BallState, ball: &BallSpec, world: &World) -> BallState {
    BallState::new(
        state.vel,
        forces::linear_acceleration(state, ball, world),
        forces::angular_acceleration(state),
    )
}

/// Advance the ball state by `dt` seconds with one RK4 step.
///
/// This is pure flight integration — it knows nothing about collisions. The
/// caller (`simulation`) detects surface crossings over the step and resolves
/// them; `collision` reuses this same function to bisect for contact times,
/// so the whole simulation integrates one consistent trajectory.
pub fn rk4_step(state: &BallState, ball: &BallSpec, world: &World, dt: f64) -> BallState {
    let k1 = derivative(state, ball, world);
    let k2 = derivative(&(*state + k1 * (dt / 2.0)), ball, world);
    let k3 = derivative(&(*state + k2 * (dt / 2.0)), ball, world);
    let k4 = derivative(&(*state + k3 * dt), ball, world);
    *state + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (dt / 6.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vector::Vec3;

    /// A ball with zero aerodynamic coefficients — gravity is then the only
    /// force, which lets tests check the integrator against exact analytics.
    fn ballistic_ball() -> BallSpec {
        BallSpec {
            mass: 0.0027,
            radius: 0.020,
            drag_coefficient: 0.0,
            cl_max: 0.0,
            cl_slope: 0.0,
        }
    }

    #[test]
    fn free_fall_from_1m_takes_expected_time() {
        // t = sqrt(2h/g) = sqrt(2/9.81) ≈ 0.45152 s
        let ball = ballistic_ball();
        let world = World::ittf();
        let mut state = BallState::new(Vec3::new(0.0, 1.0, 0.0), Vec3::ZERO, Vec3::ZERO);
        let dt = 1e-3;
        let mut t = 0.0;
        while state.pos.y > 0.0 {
            state = rk4_step(&state, &ball, &world, dt);
            t += dt;
        }
        assert!((t - 0.45152).abs() < 2e-3, "free fall took {t} s");
    }

    #[test]
    fn projectile_matches_analytic_trajectory() {
        // With gravity only, RK4 reproduces a parabola to near machine
        // precision (RK4 is exact for polynomials of low degree).
        let ball = ballistic_ball();
        let world = World::ittf();
        let v0 = Vec3::new(8.0, 5.0, 0.0);
        let mut state = BallState::new(Vec3::new(0.0, 1.0, 0.0), v0, Vec3::ZERO);
        let dt = 1e-3;
        let steps = 300;
        for _ in 0..steps {
            state = rk4_step(&state, &ball, &world, dt);
        }
        let t = dt * steps as f64;
        let exact_x = v0.x * t;
        let exact_y = 1.0 + v0.y * t - 0.5 * world.gravity * t * t;
        assert!((state.pos.x - exact_x).abs() < 1e-9);
        assert!((state.pos.y - exact_y).abs() < 1e-9);
    }

    #[test]
    fn no_forces_gives_straight_line() {
        // Gravity switched off via the world: motion must be uniform.
        let ball = ballistic_ball();
        let mut world = World::ittf();
        world.gravity = 0.0;
        let mut state = BallState::new(Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::ZERO);
        for _ in 0..1000 {
            state = rk4_step(&state, &ball, &world, 1e-3);
        }
        // 1 s at 10 m/s → x = 10, velocity unchanged.
        assert!((state.pos.x - 10.0).abs() < 1e-9);
        assert!((state.vel.x - 10.0).abs() < 1e-12);
    }
}
