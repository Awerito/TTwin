//! The paddle: a moving surface that strikes the ball.
//!
//! Modelled as a flat circular disk with a position, a facing normal, and a
//! velocity (the swing). A ball-paddle hit is resolved by the *same* impulse
//! model as the table — evaluated in the paddle's moving frame — so the swing
//! drives the ball and the rubber's friction brushes spin onto it. There is
//! no separate paddle-collision physics.

use serde::{Deserialize, Serialize};

use crate::vector::Vec3;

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
    /// Coefficient of restitution of the rubber.
    pub restitution: f64,
    /// Coulomb friction of the rubber — high friction is what grips spin.
    pub friction: f64,
}

impl Paddle {
    /// A paddle with a typical inverted-rubber blade, at rest.
    ///
    /// `restitution` and `friction` are estimates for a fast, grippy rubber.
    pub fn new(pos: Vec3, normal: Vec3) -> Self {
        Paddle {
            pos,
            normal: normal.normalized(),
            vel: Vec3::ZERO,
            radius: 0.08,
            restitution: 0.85,
            friction: 0.80,
        }
    }

    /// Set the paddle's pose and swing for this instant.
    pub fn set_state(&mut self, pos: Vec3, normal: Vec3, vel: Vec3) {
        self.pos = pos;
        self.normal = normal.normalized();
        self.vel = vel;
    }
}
