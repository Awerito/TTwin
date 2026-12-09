//! The ball: its fixed physical properties (`BallSpec`), its instantaneous
//! state (`BallState`), and named spin constructors (`spin`).
//!
//! Making `BallSpec` a plain value passed into the simulation — rather than a
//! hardcoded constant — is deliberate: the regulation ITTF ball may change
//! diameter, and we want to compare balls without recompiling.

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

use crate::vector::Vec3;

/// Fixed physical properties of a ball.
///
/// Aerodynamic coefficients are empirical approximations (see field docs);
/// the simulation is only as accurate as these, and we do not pretend
/// otherwise.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct BallSpec {
    /// Mass in kg.
    pub mass: f64,
    /// Radius in m.
    pub radius: f64,
    /// Drag coefficient `C_d`. Modelled as a constant — a simplification, the
    /// real `C_d` of a sphere varies with Reynolds number. ~0.40 for a table
    /// tennis ball in the relevant speed range.
    pub drag_coefficient: f64,
    /// Maximum lift coefficient `C_L` (the Magnus lift saturates at high spin).
    pub cl_max: f64,
    /// Slope of `C_L` versus the spin ratio `S = r·|ω| / |v|`, before
    /// saturation: `C_L = min(cl_max, cl_slope · S)`. Empirical.
    pub cl_slope: f64,
}

impl BallSpec {
    /// The standard ITTF 40 mm 3-star ball (2.7 g).
    pub fn standard_40mm() -> Self {
        BallSpec {
            mass: 0.0027,
            radius: 0.020,
            drag_coefficient: 0.40,
            cl_max: 0.35,
            cl_slope: 0.25,
        }
    }

    /// Cross-sectional area `π·r²`, used by the drag and Magnus models.
    pub fn area(&self) -> f64 {
        PI * self.radius * self.radius
    }

    /// Moment of inertia of a thin spherical shell, `I = (2/3)·m·r²`.
    /// A table tennis ball is hollow, so the shell model is the right one.
    pub fn inertia(&self) -> f64 {
        (2.0 / 3.0) * self.mass * self.radius * self.radius
    }
}

/// Instantaneous state of the ball.
///
/// `spin` is the angular velocity vector ω in rad/s (right-hand rule). Build
/// it with the [`spin`] constructors instead of writing axis signs by hand.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BallState {
    /// Position of the ball centre, m.
    pub pos: Vec3,
    /// Velocity of the ball centre, m/s.
    pub vel: Vec3,
    /// Angular velocity ω, rad/s.
    pub spin: Vec3,
}

impl BallState {
    /// Construct a state.
    pub fn new(pos: Vec3, vel: Vec3, spin: Vec3) -> Self {
        BallState { pos, vel, spin }
    }

    /// Translational + rotational kinetic energy, J.
    pub fn kinetic_energy(&self, ball: &BallSpec) -> f64 {
        let translational = 0.5 * ball.mass * self.vel.norm_squared();
        let rotational = 0.5 * ball.inertia() * self.spin.norm_squared();
        translational + rotational
    }
}

// `BallState` supports vector arithmetic so the RK4 integrator can treat it as
// a plain 9-component vector. When used this way the three fields hold a
// *tangent* (d-pos/dt, d-vel/dt, d-spin/dt), not a physical state — see
// `integrator.rs`.
impl std::ops::Add for BallState {
    type Output = BallState;
    fn add(self, o: BallState) -> BallState {
        BallState::new(self.pos + o.pos, self.vel + o.vel, self.spin + o.spin)
    }
}

impl std::ops::Mul<f64> for BallState {
    type Output = BallState;
    fn mul(self, s: f64) -> BallState {
        BallState::new(self.pos * s, self.vel * s, self.spin * s)
    }
}

/// Named spin constructors. They encode the sign convention **once**, so no
/// other code hand-writes a spin axis.
///
/// The convention assumes the ball travels in +x (the standard launch
/// direction). Each constructor is named by its *effect* on such a shot.
/// `rpm` is always given as a positive number.
pub mod spin {
    use super::Vec3;
    use std::f64::consts::PI;

    /// Convert revolutions per minute to rad/s.
    fn rad_per_s(rpm: f64) -> f64 {
        rpm * 2.0 * PI / 60.0
    }

    /// No spin.
    pub fn none() -> Vec3 {
        Vec3::ZERO
    }

    /// Topspin: the ball dips (Magnus force points down). ω about -z.
    pub fn topspin(rpm: f64) -> Vec3 {
        Vec3::new(0.0, 0.0, -rad_per_s(rpm))
    }

    /// Backspin: the ball floats (Magnus force points up). ω about +z.
    /// This is the "heavy"/cut ball — strong backspin drops fast off the table.
    pub fn backspin(rpm: f64) -> Vec3 {
        Vec3::new(0.0, 0.0, rad_per_s(rpm))
    }

    /// Sidespin curving the shot toward +z. ω about -y.
    pub fn sidespin_right(rpm: f64) -> Vec3 {
        Vec3::new(0.0, -rad_per_s(rpm), 0.0)
    }

    /// Sidespin curving the shot toward -z. ω about +y.
    pub fn sidespin_left(rpm: f64) -> Vec3 {
        Vec3::new(0.0, rad_per_s(rpm), 0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn topspin_and_backspin_are_opposite() {
        assert_eq!(spin::topspin(3000.0), -spin::backspin(3000.0));
    }

    #[test]
    fn rpm_converts_to_rad_per_s() {
        // 60 rpm = 1 rev/s = 2π rad/s
        let s = spin::backspin(60.0);
        assert!((s.z - 2.0 * std::f64::consts::PI).abs() < 1e-9);
    }

    #[test]
    fn shell_inertia() {
        let b = BallSpec::standard_40mm();
        assert!((b.inertia() - (2.0 / 3.0) * 0.0027 * 0.020 * 0.020).abs() < 1e-15);
    }
}
