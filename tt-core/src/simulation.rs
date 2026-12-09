//! The orchestrator: drives flight integration and collision handling, and
//! produces a sampled trajectory.
//!
//! Each internal step integrates the flight with RK4, then asks `collision`
//! whether a surface was crossed. A crossing is rolled back to its exact
//! contact time, resolved with an impulse, and the remainder of the step
//! continues from the post-impact state — so several bounces inside one step
//! are all handled, on one consistent trajectory.

use crate::ball::{BallSpec, BallState};
use crate::collision::{self, SurfaceKind};
use crate::integrator::rk4_step;
use crate::paddle::Paddle;
use crate::vector::Vec3;
use crate::world::{Surface, World};

/// Internal integration step. RK4 at 1 ms is well within accuracy for a
/// table tennis trajectory; collision times are refined far finer by bisection.
const INTERNAL_DT: f64 = 1e-3;

/// Speed below which a ball resting on a surface is treated as stopped.
///
/// The impulse model, left alone, micro-bounces a low-energy ball forever.
/// This is a documented *termination criterion*, not a physical force: below
/// 0.15 m/s on a surface we declare the ball at rest and stop.
const SETTLE_SPEED: f64 = 0.15;

/// A collision event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    BounceTable,
    HitNet,
    BounceFloor,
    HitPaddle,
}

fn event_of(kind: SurfaceKind) -> Event {
    match kind {
        SurfaceKind::Table => Event::BounceTable,
        SurfaceKind::Net => Event::HitNet,
        SurfaceKind::Floor => Event::BounceFloor,
        SurfaceKind::Paddle(_) => Event::HitPaddle,
    }
}

/// One sampled point of the trajectory.
#[derive(Debug, Clone, Copy)]
pub struct Sample {
    pub t: f64,
    pub state: BallState,
    /// Set when this sample is the exact instant of a collision.
    pub event: Option<Event>,
}

/// A table tennis ball-flight simulation.
pub struct Simulation {
    ball: BallSpec,
    world: World,
    state: BallState,
    paddles: Vec<Paddle>,
    time: f64,
}

impl Simulation {
    /// Create a simulation for a given ball and world. The ball starts at
    /// rest at the origin until [`Simulation::set_ball_state`] is called.
    pub fn new(ball: BallSpec, world: World) -> Self {
        Simulation {
            ball,
            world,
            state: BallState::new(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO),
            paddles: Vec::new(),
            time: 0.0,
        }
    }

    /// Set the ball's launch state and reset the clock to zero.
    pub fn set_ball_state(&mut self, pos: Vec3, vel: Vec3, spin: Vec3) {
        self.state = BallState::new(pos, vel, spin);
        self.time = 0.0;
    }

    pub fn ball(&self) -> &BallSpec {
        &self.ball
    }
    pub fn world(&self) -> &World {
        &self.world
    }
    pub fn time(&self) -> f64 {
        self.time
    }
    pub fn state(&self) -> BallState {
        self.state
    }

    /// Register a paddle in the simulation; returns its index.
    pub fn add_paddle(&mut self, paddle: Paddle) -> usize {
        self.paddles.push(paddle);
        self.paddles.len() - 1
    }

    /// Update a paddle's pose and swing velocity for the current instant.
    pub fn set_paddle(&mut self, index: usize, pos: Vec3, normal: Vec3, vel: Vec3) {
        if let Some(p) = self.paddles.get_mut(index) {
            p.set_state(pos, normal, vel);
        }
    }

    /// The registered paddles.
    pub fn paddles(&self) -> &[Paddle] {
        &self.paddles
    }

    /// Run the simulation for `duration` seconds, returning the trajectory
    /// sampled every `sample_dt` seconds plus a sample at every collision.
    ///
    /// `sample_dt` should be at least the 1 ms internal step.
    pub fn simulate(&mut self, duration: f64, sample_dt: f64) -> Vec<Sample> {
        let start = self.time;
        let end = start + duration;

        let mut samples = vec![Sample {
            t: self.time,
            state: self.state,
            event: None,
        }];
        let mut next_sample = start + sample_dt;

        while self.time < end - 1e-12 {
            let step = INTERNAL_DT.min(end - self.time);

            // Advance one internal step, resolving every collision inside it.
            for (t, state, event) in self.advance(step) {
                samples.push(Sample { t, state, event: Some(event) });
            }

            // Periodic sample.
            if self.time >= next_sample {
                samples.push(Sample { t: self.time, state: self.state, event: None });
                next_sample += sample_dt;
            }

            // Stop once the ball has come to rest on a surface.
            if self.is_settled() {
                self.state.vel = Vec3::ZERO;
                self.state.spin = Vec3::ZERO;
                break;
            }
        }

        // Always finish with a sample at the final state.
        if samples.last().map_or(true, |s| s.t < self.time - 1e-9) {
            samples.push(Sample { t: self.time, state: self.state, event: None });
        }
        samples
    }

    /// Advance the live simulation by `dt` seconds, resolving collisions.
    /// Returns the collision events that occurred during the step.
    ///
    /// This is the real-time entry point: a viewer calls it once per frame.
    /// It shares `advance` with `simulate`, so there is one physics path.
    pub fn step(&mut self, dt: f64) -> Vec<Event> {
        let mut events = Vec::new();
        let target = self.time + dt;
        // Sub-step at the internal dt, so collision detection never sees a
        // window large enough for a fast ball to tunnel through a thin
        // surface (the net). This matches the path `simulate` takes.
        while self.time < target - 1e-12 {
            let chunk = INTERNAL_DT.min(target - self.time);
            for (_, _, ev) in self.advance(chunk) {
                events.push(ev);
            }
        }
        events
    }

    /// Whether the ball has come to rest on a surface.
    pub fn settled(&self) -> bool {
        self.is_settled()
    }

    /// Advance the state by `remaining` seconds, resolving any collisions.
    /// Returns `(time, post-impact state, event)` for each collision.
    ///
    /// Each paddle drifts linearly at its `vel` over `remaining`: between
    /// `set_paddle` calls the engine integrates the paddle's pose, so a
    /// caller that calls `set_paddle` once per frame still gets correct
    /// collisions throughout that frame, not just at its leading edge.
    fn advance(&mut self, mut remaining: f64) -> Vec<(f64, BallState, Event)> {
        let mut events = Vec::new();
        // Guard against an unlikely chain of zero-time micro-collisions.
        for _ in 0..64 {
            if remaining <= 1e-12 {
                break;
            }
            match collision::detect(
                &self.state,
                &self.ball,
                &self.world,
                &self.paddles,
                remaining,
            ) {
                Some(c) => {
                    let at = rk4_step(&self.state, &self.ball, &self.world, c.time);
                    // table/net/floor are static; a paddle carries its own
                    // (e, μ) and swing velocity into the resolution. The
                    // paddle has drifted by `vel * c.time` up to the impact.
                    let (surface, surface_vel) = match c.kind {
                        SurfaceKind::Table => (self.world.table_surface, Vec3::ZERO),
                        SurfaceKind::Net => (self.world.net_surface, Vec3::ZERO),
                        SurfaceKind::Floor => (self.world.floor_surface, Vec3::ZERO),
                        SurfaceKind::Paddle(i) => {
                            let p = self.paddles[i];
                            (
                                Surface {
                                    restitution: p.restitution,
                                    friction: p.friction,
                                },
                                p.vel,
                            )
                        }
                    };
                    let resolved =
                        collision::resolve(&at, &self.ball, &surface, c.normal, surface_vel);
                    // Nudge clear of the surface so the next gap is positive.
                    self.state = BallState {
                        pos: resolved.pos + c.normal * 1e-6,
                        vel: resolved.vel,
                        spin: resolved.spin,
                    };
                    self.time += c.time;
                    remaining -= c.time;
                    // Advance every paddle by its drift up to the impact.
                    for p in self.paddles.iter_mut() {
                        p.pos = p.pos + p.vel * c.time;
                    }
                    events.push((self.time, self.state, event_of(c.kind)));
                }
                None => {
                    self.state = rk4_step(&self.state, &self.ball, &self.world, remaining);
                    self.time += remaining;
                    // Same drift, applied across the rest of the chunk.
                    for p in self.paddles.iter_mut() {
                        p.pos = p.pos + p.vel * remaining;
                    }
                    remaining = 0.0;
                }
            }
        }
        events
    }

    /// Whether the ball is at rest on the floor or the table.
    fn is_settled(&self) -> bool {
        let s = self.state;
        let r = self.ball.radius;
        let on_floor = (s.pos.y - r).abs() < 2e-3;
        let on_table = self.world.table.is_over_table(s.pos.x, s.pos.z)
            && (s.pos.y - (self.world.table.surface_y() + r)).abs() < 2e-3;
        (on_floor || on_table) && s.vel.norm() < SETTLE_SPEED
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ball::spin;

    /// Final ball height after `seconds` of bounce-free flight, launched well
    /// above the table so no surface is touched. Isolates the Magnus effect
    /// from any landing geometry.
    fn height_after_flight(spin_vec: Vec3, seconds: f64) -> f64 {
        let world = World::ittf();
        let mut sim = Simulation::new(BallSpec::standard_40mm(), world);
        sim.set_ball_state(
            Vec3::new(-1.4, world.table.surface_y() + 0.6, 0.0),
            Vec3::new(9.0, 2.0, 0.0),
            spin_vec,
        );
        let samples = sim.simulate(seconds, 1e-3);
        let last = samples.last().unwrap();
        assert!(
            last.state.pos.y > world.table.surface_y() + 0.1,
            "test flight must stay above the table, y = {}",
            last.state.pos.y,
        );
        last.state.pos.y
    }

    /// Peak height of the ball *bottom* above the table, after its first
    /// table bounce.
    fn first_bounce_height(samples: &[Sample], world: &World, radius: f64) -> f64 {
        let bounce_idx = samples
            .iter()
            .position(|s| s.event == Some(Event::BounceTable))
            .expect("expected a table bounce");
        let mut peak = 0.0_f64;
        for s in &samples[bounce_idx + 1..] {
            if s.event == Some(Event::BounceTable) || s.event == Some(Event::BounceFloor) {
                break;
            }
            peak = peak.max(s.state.pos.y);
        }
        (peak - radius) - world.table.surface_y()
    }

    #[test]
    fn ittf_drop_test_bounce_height() {
        // ITTF: a ball dropped from 30.5 cm bounces back to 24-26 cm.
        let world = World::ittf();
        let ball = BallSpec::standard_40mm();
        let mut sim = Simulation::new(ball, world);
        sim.set_ball_state(
            Vec3::new(0.0, world.table.surface_y() + ball.radius + 0.305, 0.0),
            Vec3::ZERO,
            Vec3::ZERO,
        );
        let samples = sim.simulate(3.0, 1e-3);
        let h = first_bounce_height(&samples, &world, ball.radius);
        assert!(
            (0.23..=0.26).contains(&h),
            "ITTF drop bounce height {h:.3} m outside 0.23-0.26 m",
        );
    }

    #[test]
    fn terminal_velocity_is_realistic() {
        // Far from the table, a long fall: drag caps the speed near
        // sqrt(2mg/(ρ C_d A)) ≈ 9.4 m/s for a 40 mm ball.
        let world = World::ittf();
        let ball = BallSpec::standard_40mm();
        let mut sim = Simulation::new(ball, world);
        sim.set_ball_state(Vec3::new(100.0, 50.0, 0.0), Vec3::ZERO, Vec3::ZERO);
        let samples = sim.simulate(5.0, 0.05);
        let final_speed = samples.last().unwrap().state.vel.norm();
        assert!(
            (8.5..=10.0).contains(&final_speed),
            "terminal speed {final_speed:.2} m/s outside 8.5-10 m/s",
        );
    }

    #[test]
    fn backspin_floats_higher_than_no_spin() {
        // Backspin's Magnus force points up: the ball ends a bounce-free
        // flight higher than an identical no-spin shot.
        let no_spin = height_after_flight(spin::none(), 0.3);
        let backspin = height_after_flight(spin::backspin(6000.0), 0.3);
        assert!(
            backspin > no_spin,
            "backspin y {backspin:.3} should exceed no-spin y {no_spin:.3}",
        );
    }

    #[test]
    fn topspin_dips_below_no_spin() {
        // Topspin's Magnus force points down: the ball ends lower.
        let no_spin = height_after_flight(spin::none(), 0.3);
        let topspin = height_after_flight(spin::topspin(6000.0), 0.3);
        assert!(
            topspin < no_spin,
            "topspin y {topspin:.3} should fall below no-spin y {no_spin:.3}",
        );
    }

    #[test]
    fn energy_is_conserved_in_drag_free_flight() {
        // Gravity-only ball: total mechanical energy is constant until the
        // first bounce.
        let world = World::ittf();
        let ball = BallSpec {
            drag_coefficient: 0.0,
            cl_max: 0.0,
            cl_slope: 0.0,
            ..BallSpec::standard_40mm()
        };
        let mut sim = Simulation::new(ball, world);
        sim.set_ball_state(
            Vec3::new(-1.5, world.table.surface_y() + 0.25, 0.0),
            Vec3::new(8.0, 5.0, 0.0),
            Vec3::ZERO,
        );
        let samples = sim.simulate(0.4, 1e-3);
        let energy = |s: &Sample| {
            s.state.kinetic_energy(&ball) + ball.mass * world.gravity * s.state.pos.y
        };
        let e0 = energy(&samples[0]);
        for s in &samples {
            assert!(
                (energy(s) - e0).abs() / e0 < 1e-6,
                "energy drifted: {} vs {}",
                energy(s),
                e0,
            );
        }
    }
}
