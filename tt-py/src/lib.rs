//! Python bindings for `tt-core`.
//!
//! The Python API speaks in plain 3-tuples `(x, y, z)` for vectors: they map
//! straight onto numpy arrays in the viewer and need no class to learn. The
//! Rust `Vec3` stays inside the core — this conversion is the one unavoidable
//! seam between the two languages.

use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use pyo3::prelude::*;

use tt_core::ball::{spin as core_spin, BallSpec as CoreBallSpec, BallState};
use tt_core::integrator::rk4_step;
use tt_core::paddle::Paddle;
use tt_core::simulation::{Event, Sample as CoreSample, Simulation as CoreSim};
use tt_core::vector::Vec3;
use tt_core::world::World as CoreWorld;

/// A 3D vector on the Python boundary: a plain `(x, y, z)` tuple.
type Vec3Tuple = (f64, f64, f64);

fn to_vec3(t: Vec3Tuple) -> Vec3 {
    Vec3::new(t.0, t.1, t.2)
}

fn from_vec3(v: Vec3) -> Vec3Tuple {
    (v.x, v.y, v.z)
}

fn event_name(event: Option<Event>) -> Option<String> {
    event.map(|e| {
        match e {
            Event::BounceTable => "bounce_table",
            Event::HitNet => "hit_net",
            Event::BounceFloor => "bounce_floor",
            Event::HitPaddle => "hit_paddle",
        }
        .to_string()
    })
}

/// Fixed physical properties of a ball.
#[pyclass]
#[derive(Clone)]
struct BallSpec {
    inner: CoreBallSpec,
}

#[pymethods]
impl BallSpec {
    #[new]
    fn new(mass: f64, radius: f64, drag_coefficient: f64, cl_max: f64, cl_slope: f64) -> Self {
        BallSpec {
            inner: CoreBallSpec {
                mass,
                radius,
                drag_coefficient,
                cl_max,
                cl_slope,
            },
        }
    }

    /// The standard ITTF 40 mm 3-star ball (2.7 g).
    #[staticmethod]
    fn standard_40mm() -> Self {
        BallSpec {
            inner: CoreBallSpec::standard_40mm(),
        }
    }

    #[getter]
    fn mass(&self) -> f64 {
        self.inner.mass
    }
    #[getter]
    fn radius(&self) -> f64 {
        self.inner.radius
    }
    #[getter]
    fn drag_coefficient(&self) -> f64 {
        self.inner.drag_coefficient
    }
    #[getter]
    fn cl_max(&self) -> f64 {
        self.inner.cl_max
    }
    #[getter]
    fn cl_slope(&self) -> f64 {
        self.inner.cl_slope
    }

    fn __repr__(&self) -> String {
        format!(
            "BallSpec(mass={}, radius={}, drag_coefficient={}, cl_max={}, cl_slope={})",
            self.inner.mass,
            self.inner.radius,
            self.inner.drag_coefficient,
            self.inner.cl_max,
            self.inner.cl_slope,
        )
    }
}

/// The table, its surfaces, and the environment.
#[pyclass]
#[derive(Clone)]
struct World {
    inner: CoreWorld,
}

#[pymethods]
impl World {
    /// An ITTF world. `air_density` and `gravity` override the defaults
    /// (sea-level air at 20 °C, 9.81 m/s²) — useful for play at altitude.
    #[new]
    #[pyo3(signature = (air_density=None, gravity=None))]
    fn new(air_density: Option<f64>, gravity: Option<f64>) -> Self {
        let mut inner = CoreWorld::ittf();
        if let Some(rho) = air_density {
            inner.air_density = rho;
        }
        if let Some(g) = gravity {
            inner.gravity = g;
        }
        World { inner }
    }

    /// `(half_length, half_width, table_height, net_height)`, all in metres.
    fn table_dimensions(&self) -> (f64, f64, f64, f64) {
        let t = self.inner.table;
        (t.half_length, t.half_width, t.height, t.net_height)
    }

    /// How far the net extends beyond each side line, m.
    #[getter]
    fn net_overhang(&self) -> f64 {
        self.inner.table.net_overhang
    }

    #[getter]
    fn air_density(&self) -> f64 {
        self.inner.air_density
    }
    #[getter]
    fn gravity(&self) -> f64 {
        self.inner.gravity
    }
}

/// One sampled point of a trajectory.
#[pyclass]
#[derive(Clone)]
struct Sample {
    #[pyo3(get)]
    t: f64,
    #[pyo3(get)]
    pos: Vec3Tuple,
    #[pyo3(get)]
    vel: Vec3Tuple,
    #[pyo3(get)]
    spin: Vec3Tuple,
    /// `"bounce_table"`, `"hit_net"`, `"bounce_floor"`, or `None`.
    #[pyo3(get)]
    event: Option<String>,
}

#[pymethods]
impl Sample {
    fn __repr__(&self) -> String {
        format!(
            "Sample(t={:.4}, pos={:?}, event={:?})",
            self.t, self.pos, self.event
        )
    }
}

/// What the simulation and its clock thread share.
struct Shared {
    sim: CoreSim,
    /// Collisions not yet taken by `take_events`, oldest first.
    events: Vec<CoreSample>,
    /// Simulated seconds per real second.
    speed: f64,
    paused: bool,
    /// Cleared to stop the clock thread.
    running: bool,
}

fn lock(shared: &Mutex<Shared>) -> MutexGuard<'_, Shared> {
    shared.lock().expect("the clock thread never panics while holding the lock")
}

fn to_sample(s: CoreSample) -> Sample {
    Sample {
        t: s.t,
        pos: from_vec3(s.state.pos),
        vel: from_vec3(s.state.vel),
        spin: from_vec3(s.state.spin),
        event: event_name(s.event),
    }
}

/// How often the clock thread wakes to advance the simulation. Each wake
/// advances by the real time that passed, so this sets only how fresh the
/// state is when read, not the physics, which always steps at 1 ms.
const CLOCK_TICK: Duration = Duration::from_micros(500);

/// Advance the simulation with real time until `running` is cleared.
fn run_clock(shared: Arc<Mutex<Shared>>) {
    let mut last = Instant::now();
    loop {
        thread::sleep(CLOCK_TICK);
        let now = Instant::now();
        let real = (now - last).as_secs_f64();
        last = now;
        let mut guard = lock(&shared);
        if !guard.running {
            return;
        }
        if !guard.paused {
            let dt = real * guard.speed;
            let events = guard.sim.step(dt);
            guard.events.extend(events);
        }
    }
}

/// A table tennis ball-flight simulation.
///
/// It advances either by `step`, or by itself in real time on its own thread
/// once `start_clock` is called. Either way every collision, with its exact
/// time and the ball's state right after it, waits in `take_events`.
#[pyclass]
struct Simulation {
    shared: Arc<Mutex<Shared>>,
    clock: Option<JoinHandle<()>>,
}

impl Drop for Simulation {
    fn drop(&mut self) {
        lock(&self.shared).running = false;
        if let Some(handle) = self.clock.take() {
            let _ = handle.join();
        }
    }
}

#[pymethods]
impl Simulation {
    #[new]
    fn new(ball: BallSpec, world: World) -> Self {
        Simulation {
            shared: Arc::new(Mutex::new(Shared {
                sim: CoreSim::new(ball.inner, world.inner),
                events: Vec::new(),
                speed: 1.0,
                paused: false,
                running: true,
            })),
            clock: None,
        }
    }

    /// Set the launch state and reset the clock to zero. `pos`, `vel`, `spin`
    /// are each `(x, y, z)` tuples; build `spin` with `topspin()` /
    /// `backspin()` / `sidespin_*()`. Scheduled paddle poses and collisions
    /// not yet taken belong to the old ball and are dropped.
    fn set_ball_state(&mut self, pos: Vec3Tuple, vel: Vec3Tuple, spin: Vec3Tuple) {
        let mut guard = lock(&self.shared);
        guard
            .sim
            .set_ball_state(to_vec3(pos), to_vec3(vel), to_vec3(spin));
        guard.events.clear();
    }

    /// Register a paddle — a hitting face at `pos` with unit `normal`.
    /// Returns its index, which `set_paddle` takes to move it.
    fn add_paddle(&mut self, pos: Vec3Tuple, normal: Vec3Tuple) -> usize {
        lock(&self.shared)
            .sim
            .add_paddle(Paddle::new(to_vec3(pos), to_vec3(normal)))
    }

    /// Update a paddle's pose and swing velocity for the current instant.
    fn set_paddle(
        &mut self,
        index: usize,
        pos: Vec3Tuple,
        normal: Vec3Tuple,
        vel: Vec3Tuple,
    ) {
        lock(&self.shared)
            .sim
            .set_paddle(index, to_vec3(pos), to_vec3(normal), to_vec3(vel));
    }

    /// Set a paddle's pose and swing velocity at simulation time `at`. The
    /// engine applies it at that exact time, whenever Python gets to run.
    fn schedule_paddle(
        &mut self,
        index: usize,
        at: f64,
        pos: Vec3Tuple,
        normal: Vec3Tuple,
        vel: Vec3Tuple,
    ) {
        lock(&self.shared).sim.schedule_paddle(
            index,
            at,
            to_vec3(pos),
            to_vec3(normal),
            to_vec3(vel),
        );
    }

    /// Run for `duration` seconds. Returns the trajectory as a list of
    /// `Sample`, taken every `sample_dt` seconds plus one at each collision.
    /// The loop releases the GIL, so other Python threads keep running.
    fn simulate(&mut self, py: Python<'_>, duration: f64, sample_dt: f64) -> Vec<Sample> {
        let shared = self.shared.clone();
        let raw = py.allow_threads(|| lock(&shared).sim.simulate(duration, sample_dt));
        raw.into_iter().map(to_sample).collect()
    }

    /// Advance by `dt` seconds. Returns the names of any collisions during
    /// the step; the collisions themselves also wait in `take_events`. Not
    /// for use while the clock runs unpaused.
    fn step(&mut self, dt: f64) -> Vec<String> {
        let mut guard = lock(&self.shared);
        let events = guard.sim.step(dt);
        let names = events
            .iter()
            .map(|e| event_name(e.event).expect("a collision always has an event"))
            .collect();
        guard.events.extend(events);
        names
    }

    /// Start advancing in real time on a thread of its own.
    fn start_clock(&mut self) {
        if self.clock.is_none() {
            let shared = self.shared.clone();
            self.clock = Some(thread::spawn(move || run_clock(shared)));
        }
    }

    /// Stop or restart the clock without losing its place.
    fn set_paused(&mut self, paused: bool) {
        lock(&self.shared).paused = paused;
    }

    /// Simulated seconds per real second; 1 is real time.
    fn set_speed(&mut self, speed: f64) {
        lock(&self.shared).speed = speed;
    }

    /// The collisions since the last call, oldest first, each with its exact
    /// time and the ball's state right after it.
    fn take_events(&mut self) -> Vec<Sample> {
        let events = std::mem::take(&mut lock(&self.shared).events);
        events.into_iter().map(to_sample).collect()
    }

    /// Current ball position (x, y, z).
    fn ball_position(&self) -> Vec3Tuple {
        from_vec3(lock(&self.shared).sim.state().pos)
    }

    /// Current ball velocity (x, y, z) in m/s.
    fn ball_velocity(&self) -> Vec3Tuple {
        from_vec3(lock(&self.shared).sim.state().vel)
    }

    /// Current ball spin (x, y, z) in rad/s.
    fn ball_spin(&self) -> Vec3Tuple {
        from_vec3(lock(&self.shared).sim.state().spin)
    }

    /// Current simulation time in seconds.
    #[getter]
    fn time(&self) -> f64 {
        lock(&self.shared).sim.time()
    }

    /// Whether the ball has come to rest on a surface.
    fn settled(&self) -> bool {
        lock(&self.shared).sim.settled()
    }
}

/// Spin vector (rad/s) for a ball travelling in +x. `rpm` is positive.
/// Topspin makes the shot dip.
#[pyfunction]
fn topspin(rpm: f64) -> Vec3Tuple {
    from_vec3(core_spin::topspin(rpm))
}

/// Backspin spin vector — the shot floats (the "heavy"/cut ball).
#[pyfunction]
fn backspin(rpm: f64) -> Vec3Tuple {
    from_vec3(core_spin::backspin(rpm))
}

/// Sidespin curving the shot toward +z.
#[pyfunction]
fn sidespin_right(rpm: f64) -> Vec3Tuple {
    from_vec3(core_spin::sidespin_right(rpm))
}

/// Sidespin curving the shot toward -z.
#[pyfunction]
fn sidespin_left(rpm: f64) -> Vec3Tuple {
    from_vec3(core_spin::sidespin_left(rpm))
}

/// The zero spin vector.
#[pyfunction]
fn no_spin() -> Vec3Tuple {
    from_vec3(core_spin::none())
}

/// Flight alone: the ball state `(pos, vel, spin)` after `duration` seconds
/// in the air, with no table, net, floor or paddle in the way.
#[pyfunction]
fn flight(
    ball: BallSpec,
    world: World,
    pos: Vec3Tuple,
    vel: Vec3Tuple,
    spin: Vec3Tuple,
    duration: f64,
) -> (Vec3Tuple, Vec3Tuple, Vec3Tuple) {
    let mut state = BallState::new(to_vec3(pos), to_vec3(vel), to_vec3(spin));
    let mut remaining = duration;
    while remaining > 1e-12 {
        let dt = remaining.min(1e-3);
        state = rk4_step(&state, &ball.inner, &world.inner, dt);
        remaining -= dt;
    }
    (from_vec3(state.pos), from_vec3(state.vel), from_vec3(state.spin))
}

#[pymodule]
fn tt_physics(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<BallSpec>()?;
    m.add_class::<World>()?;
    m.add_class::<Sample>()?;
    m.add_class::<Simulation>()?;
    m.add_function(wrap_pyfunction!(topspin, m)?)?;
    m.add_function(wrap_pyfunction!(backspin, m)?)?;
    m.add_function(wrap_pyfunction!(sidespin_right, m)?)?;
    m.add_function(wrap_pyfunction!(sidespin_left, m)?)?;
    m.add_function(wrap_pyfunction!(no_spin, m)?)?;
    m.add_function(wrap_pyfunction!(flight, m)?)?;
    Ok(())
}
