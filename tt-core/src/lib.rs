//! # tt-core
//!
//! A physics engine for the **flight, bounce and paddle hit** of a table
//! tennis ball.
//!
//! ## What it models
//!
//! - Flight under gravity, quadratic aerodynamic drag, and the Magnus (lift)
//!   force from spin, integrated with RK4.
//! - Bounces off the table, the net, and the floor, resolved with an
//!   impulse-based collision model: a single coefficient of restitution and
//!   Coulomb friction coupled to spin through the contact point.
//! - Hits by paddles: moving one-sided discs, resolved with the same impulse
//!   model in the frame of the paddle.
//!
//! ## What it does NOT model
//!
//! - The net is a rigid wall. It has no top edge and does not give, so a
//!   ball that touches it never crosses.
//! - Rubber stores no tangential energy: friction can stop the slip between
//!   ball and paddle but not reverse it.
//! - A ball at rest on a surface. Below `SETTLE_SPEED` it is declared
//!   settled instead of being held by a resting contact.
//! - The collision model is impulse-based — there is no soft-body / Hertzian
//!   contact, and none is claimed.
//! - Drag and lift coefficients are constants / simple empirical fits, not
//!   Reynolds-number-resolved aerodynamics. See `ball::BallSpec`.
//!
//! Every documented behaviour is implemented; nothing implemented is
//! undocumented. The validation tests in `simulation` pin the engine to ITTF
//! specifications and known physics.
//!
//! ## Modules
//!
//! - [`vector`] — the `Vec3` type and the coordinate frame.
//! - [`ball`] — `BallSpec`, `BallState`, named spin constructors.
//! - [`world`] — table geometry, surface contact properties, environment.
//! - [`forces`] — gravity, drag, Magnus, spin decay.
//! - [`integrator`] — the RK4 flight integrator.
//! - [`collision`] — continuous detection and impulse resolution.
//! - [`simulation`] — the orchestrator and the sampled trajectory.

pub mod ball;
pub mod collision;
pub mod forces;
pub mod integrator;
pub mod paddle;
pub mod simulation;
pub mod vector;
pub mod world;

pub use ball::{spin, BallSpec, BallState};
pub use paddle::Paddle;
pub use simulation::{Event, Sample, Simulation};
pub use vector::Vec3;
pub use world::{Surface, TableSpec, World};
