//! The paddle: a moving surface that strikes the ball.
//!
//! Modelled as a flat circular disk with a position, a facing normal, and a
//! velocity (the swing). A ball-paddle hit is resolved in the paddle's moving
//! frame by `collision::resolve_rubber`, with the coefficients of its `Rubber`.

use serde::{Deserialize, Serialize};

use crate::vector::Vec3;

/// The rubber of a paddle, as five fitted coefficients.
///
/// Values and model from Conti et al., "Physics Models for Sim-to-Real
/// Transfer in Professional-Level Robot Table Tennis", arXiv:2606.28805,
/// Table IV. They belong to the rubber, blade and ball measured there.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Rubber {
    /// Normal restitution at zero approach speed, `e_0`.
    pub restitution_at_rest: f64,
    /// Change of normal restitution per m/s of approach speed, `e_1`, s/m.
    pub restitution_slope: f64,
    /// Fraction of the slip returned at zero slip speed, `e_t0`.
    pub return_at_rest: f64,
    /// Change of that fraction per m/s of slip speed, `e_t1`, s/m.
    pub return_slope: f64,
    /// Fraction of the spin about the normal that survives the hit, `e_s`.
    pub twist_kept: f64,
}

impl Rubber {
    pub fn measured() -> Self {
        Rubber {
            restitution_at_rest: 0.878,
            restitution_slope: -0.020,
            return_at_rest: 0.819,
            return_slope: -0.010,
            twist_kept: 0.805,
        }
    }
}

/// A paddle: a circular hitting face with a position, orientation and swing.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Paddle {
    /// Centre of the hitting face, m.
    pub pos: Vec3,
    /// Unit normal of the face — the direction it points / hits toward.
    pub normal: Vec3,
    /// Velocity of the paddle (the swing), m/s. Drives pace and, through
    /// friction, spin.
    pub vel: Vec3,
    /// Radius of the disk, m (a real blade is ~0.08 m in half-width).
    pub radius: f64,
    /// The rubber of the hitting face.
    pub rubber: Rubber,
}

impl Paddle {
    /// A paddle with the measured rubber, at rest.
    pub fn new(pos: Vec3, normal: Vec3) -> Self {
        Paddle {
            pos,
            normal: normal.normalized(),
            vel: Vec3::ZERO,
            radius: 0.08,
            rubber: Rubber::measured(),
        }
    }

    /// Set the paddle's pose and swing for this instant.
    pub fn set_state(&mut self, pos: Vec3, normal: Vec3, vel: Vec3) {
        self.pos = pos;
        self.normal = normal.normalized();
        self.vel = vel;
    }
}
