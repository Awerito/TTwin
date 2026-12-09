//! Aerodynamic and gravitational forces on the ball in flight.
//!
//! Three linear forces — gravity, quadratic drag, Magnus lift — plus a slow
//! decay of spin. Each is a separate, individually testable function; the
//! integrator consumes their sum.
//!
//! The Magnus force is `F = ½ ρ C_L A |v|² (ω̂ × v̂)`. Using the cross product
//! of the *unit* vectors keeps both the direction and the `sin(angle)`
//! attenuation: spin parallel to velocity (pure gyro spin) produces no force,
//! which is physically correct.

use crate::ball::{BallSpec, BallState};
use crate::vector::Vec3;
use crate::world::World;

/// Spin decay rate `γ`, in 1/s: `dω/dt = -γ ω`. Empirical estimate — a ball
/// loses on the order of 10 % of its spin per second of flight. This is the
/// single spin-decay model; there is no second one.
const SPIN_DECAY_RATE: f64 = 0.12;

/// Gravitational acceleration, acting in -y.
pub fn gravity_acceleration(world: &World) -> Vec3 {
    Vec3::new(0.0, -world.gravity, 0.0)
}

/// Quadratic aerodynamic drag acceleration.
///
/// `F_drag = -½ ρ C_d A |v| v`, opposing the velocity and growing with `v²`.
pub fn drag_acceleration(state: &BallState, ball: &BallSpec, world: &World) -> Vec3 {
    let speed = state.vel.norm();
    if speed < 1e-9 {
        return Vec3::ZERO;
    }
    let force_per_speed =
        -0.5 * world.air_density * ball.drag_coefficient * ball.area() * speed;
    state.vel * (force_per_speed / ball.mass)
}

/// Magnus (lift) acceleration from spin.
///
/// `F_magnus = ½ ρ C_L A |v|² (ω̂ × v̂)`, with `C_L = min(cl_max, cl_slope·S)`
/// and the spin ratio `S = r|ω| / |v|`.
pub fn magnus_acceleration(state: &BallState, ball: &BallSpec, world: &World) -> Vec3 {
    let speed = state.vel.norm();
    let spin_rate = state.spin.norm();
    if speed < 1e-9 || spin_rate < 1e-9 {
        return Vec3::ZERO;
    }
    let spin_ratio = ball.radius * spin_rate / speed;
    let cl = ball.cl_max.min(ball.cl_slope * spin_ratio);
    // `direction` has magnitude sin(angle between ω and v) ≤ 1.
    let direction = state.spin.normalized().cross(state.vel.normalized());
    let force = 0.5 * world.air_density * cl * ball.area() * speed * speed;
    direction * (force / ball.mass)
}

/// Total linear acceleration: gravity + drag + Magnus.
pub fn linear_acceleration(state: &BallState, ball: &BallSpec, world: &World) -> Vec3 {
    gravity_acceleration(world)
        + drag_acceleration(state, ball, world)
        + magnus_acceleration(state, ball, world)
}

/// Angular acceleration: a slow exponential decay of spin.
pub fn angular_acceleration(state: &BallState) -> Vec3 {
    state.spin * (-SPIN_DECAY_RATE)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ball::spin;

    fn moving_ball(vel: Vec3, spin: Vec3) -> BallState {
        BallState::new(Vec3::new(0.0, 1.0, 0.0), vel, spin)
    }

    #[test]
    fn gravity_points_down() {
        let g = gravity_acceleration(&World::ittf());
        assert_eq!(g, Vec3::new(0.0, -9.81, 0.0));
    }

    #[test]
    fn drag_opposes_velocity() {
        let ball = BallSpec::standard_40mm();
        let world = World::ittf();
        let state = moving_ball(Vec3::new(10.0, 0.0, 0.0), Vec3::ZERO);
        let drag = drag_acceleration(&state, &ball, &world);
        assert!(drag.x < 0.0, "drag should oppose +x motion");
        assert!(drag.y.abs() < 1e-12 && drag.z.abs() < 1e-12);
    }

    #[test]
    fn drag_grows_with_speed_squared() {
        let ball = BallSpec::standard_40mm();
        let world = World::ittf();
        let slow = drag_acceleration(&moving_ball(Vec3::new(5.0, 0.0, 0.0), Vec3::ZERO), &ball, &world);
        let fast = drag_acceleration(&moving_ball(Vec3::new(10.0, 0.0, 0.0), Vec3::ZERO), &ball, &world);
        // Doubling speed quadruples drag.
        assert!((fast.x / slow.x - 4.0).abs() < 1e-6);
    }

    #[test]
    fn topspin_magnus_points_down_backspin_up() {
        let ball = BallSpec::standard_40mm();
        let world = World::ittf();
        let v = Vec3::new(12.0, 0.0, 0.0);
        let top = magnus_acceleration(&moving_ball(v, spin::topspin(4000.0)), &ball, &world);
        let back = magnus_acceleration(&moving_ball(v, spin::backspin(4000.0)), &ball, &world);
        assert!(top.y < -1e-6, "topspin Magnus must push down, got {}", top.y);
        assert!(back.y > 1e-6, "backspin Magnus must push up, got {}", back.y);
    }

    #[test]
    fn spin_parallel_to_velocity_produces_no_magnus() {
        let ball = BallSpec::standard_40mm();
        let world = World::ittf();
        // Spin axis along the velocity: pure gyro spin, no Magnus.
        let state = moving_ball(Vec3::new(10.0, 0.0, 0.0), Vec3::new(500.0, 0.0, 0.0));
        let m = magnus_acceleration(&state, &ball, &world);
        assert!(m.norm() < 1e-9, "parallel spin must give zero Magnus");
    }
}
