RustyRobots — Project Plan
A Rust robotics algorithms library with compile-time frame-of-reference and unit safety, best-in-class documentation, and a design ready to bridge into RustML for embodied AI.
Tagline: Robotics algorithms in Rust — where mismatched frames don't compile.

1. Vision and Identity
What RustyRobots is
A broad-coverage, framework-agnostic Rust robotics library covering spatial math, kinematics, dynamics, trajectory generation, planning, control, and SLAM. Inspired by Peter Corke's Robotics Toolbox for Python and AtsushiSakai/PythonRobotics — the two libraries that taught a generation of roboticists — but built natively for Rust with type-system guarantees those libraries cannot offer.
What RustyRobots is not

Not a framework (no runtime, no node graph, no middleware lock-in). It's a library: cargo add rustyrobots and use what you need.
Not a ROS replacement. It plays well with ROS2 via a bridge crate, but doesn't depend on it.
Not a competitor to HORUS, Copper, or dora-rs — those are frameworks; RustyRobots is the algorithms layer that any framework (or none) can sit on top of.

Why it should exist
The Rust robotics ecosystem in 2026 has frameworks (HORUS, Copper, dora-rs) and narrow tools (analytical IK for one robot family, ROS bindings, optimization crates). It has no equivalent of Corke's Toolbox or PythonRobotics — no single coherent, teaching-grade and research-grade algorithmic library. That's the gap. Rust's type system also makes possible something Python and C++ libraries cannot offer: compile-time guarantees that frame transformations and units are correct.
Differentiators (the moat)

Compile-time frame-of-reference safety. Transform<World, Robot> * Transform<Robot, EndEffector> type-checks; mismatched frames don't compile. No mainstream library offers this. A whole class of production bugs disappears.
Compile-time unit safety. Radians vs degrees, meters vs millimeters, are type-checked via uom. Pairs naturally with frame safety.
Best-in-class documentation. Every public item documented with a runnable example, conceptual guides with derivations in an mdBook, and a "rosetta stone" for users coming from Corke's toolbox or PythonRobotics.
RustML-ready design. Shared traits (DynamicsModel, Policy, etc.) in a neutral crate so classical controllers and learned policies are interchangeable. Implementation deferred to Year 2; design constraint enforced from day one.
no_std-aware design in the spatial core. Not a v1.0 promise, but the spatial and kinematics layers are designed to avoid hard barriers to embedded use later.


2. Workspace Structure
Cargo workspace with one crate per concern. Users cargo add rustyrobots for the umbrella crate, or pick individual crates for tighter dependency control.
rustyrobots/
├── Cargo.toml                       # workspace root
├── README.md
├── CONTRIBUTING.md
├── CODE_OF_CONDUCT.md
├── LICENSE-MIT
├── LICENSE-APACHE
├── CHANGELOG.md
├── .github/
│   ├── workflows/
│   │   ├── ci.yml                   # test, clippy, fmt, docs, MSRV, miri
│   │   ├── release.yml              # cargo-release automation
│   │   └── book.yml                 # mdBook deploy
│   └── ISSUE_TEMPLATE/
├── book/                            # mdBook source — the conceptual guide
├── docs/adr/                        # Architecture Decision Records
├── crates/
│   ├── rustyrobots/                 # umbrella re-export crate
│   ├── rustyrobots-core/            # traits, errors, units, frame markers
│   ├── rustyrobots-spatial/         # SE(3), SO(3), quaternions, twists
│   ├── rustyrobots-kinematics/      # URDF, FK, IK, Jacobians
│   ├── rustyrobots-dynamics/        # Newton-Euler, inertia, gravity comp
│   ├── rustyrobots-trajectory/      # quintic, trapezoid, min-jerk
│   ├── rustyrobots-planning/        # A*, RRT, RRT*, PRM, Dubins
│   ├── rustyrobots-control/         # PID, LQR, MPC, iLQR
│   ├── rustyrobots-slam/            # EKF, particle filter, ICP
│   ├── rustyrobots-viz/             # rerun.io integration
│   └── rustyrobots-models/          # URDF files + Panda, UR5e, Puma560
├── examples/                        # standalone runnable examples
└── benches/                         # criterion benchmarks

3. The Two Foundations: Frame Safety + Unit Safety
These are the differentiators, so they're designed first and built right. Everything else sits on top.
Frame safety
rust// In rustyrobots-core
pub trait Frame: 'static {
    const NAME: &'static str;  // for runtime debugging / viz
}

// Built-in frames
pub struct World;
pub struct RobotBase;
pub struct EndEffector;
pub struct Camera;
impl Frame for World     { const NAME: &'static str = "world"; }
impl Frame for RobotBase { const NAME: &'static str = "robot_base"; }

// Macro for user-defined frames
rustyrobots::define_frame!(LidarMount, "lidar_mount");

// In rustyrobots-spatial
pub struct Transform<From: Frame, To: Frame> {
    inner: nalgebra::Isometry3<f64>,
    _from: PhantomData<From>,
    _to: PhantomData<To>,
}

impl<A: Frame, B: Frame> Transform<A, B> {
    pub fn inverse(self) -> Transform<B, A> { ... }
}

// Composition only type-checks when frames align
impl<A: Frame, B: Frame, C: Frame> Mul<Transform<B, C>> for Transform<A, B> {
    type Output = Transform<A, C>;
    fn mul(self, rhs: Transform<B, C>) -> Transform<A, C> { ... }
}
Escape hatch for URDF loading, ROS bridges, and dynamic frames: DynTransform with runtime-checked string frame IDs and a try_into_typed::<A, B>() method. Users who don't care use DynTransform everywhere; users who do get the static guarantees.
Unit safety
Built on uom rather than rolling your own:
rustuse uom::si::f64::*;

pub type JointPosition = Angle;
pub type JointVelocity = AngularVelocity;
pub type Position = Length;
pub type Force_ = Force;
pub type Torque_ = Torque;

// Ergonomic constructors in prelude
use rustyrobots::prelude::*;
let q = jvec![deg(45.0), deg(-30.0), rad(0.5), ...];

4. What Users Can Do With It
rustuse rustyrobots::prelude::*;

// Spatial math with frame safety
let world_T_robot: Transform<World, RobotBase> = Transform::from_xyz_rpy(...);
let robot_T_ee: Transform<RobotBase, EndEffector> = panda.fkine(&q);
let world_T_ee = world_T_robot * robot_T_ee;  // type-checks

// Inverse kinematics
let target: Transform<World, EndEffector> = Pose::new(0.6, -0.3, 0.1).into();
let q = panda.ikine_lm(&target)?;

// Path planning
let path = RRTStar::new(&map).max_iter(5000).plan(start, goal)?;

// Trajectory generation
let traj = QuinticTrajectory::new(&path).duration(secs(5.0));

// Control
let mut mpc = MpcController::new(&model).horizon(20);
let u = mpc.step(&state, &reference)?;

// SLAM
let mut ekf = EkfSlam::new();
ekf.update(&imu_reading, &lidar_scan);

// Visualize everything
rustyrobots::viz::show(&panda, &q, &path);  // opens rerun viewer

5. Roadmap
Month 1 — Foundations and infrastructure
Workspace skeleton, dual MIT/Apache license, CI (test/clippy/fmt/docs/miri/MSRV), cargo-release, mdBook scaffold at the documentation domain. rustyrobots-core: Frame trait, frame macro, error types, unit aliases, prelude. Property-based testing infrastructure with proptest. First three ADRs (frame safety, unit safety, dependency policy). Publish rustyrobots-core 0.1.0. Announcement blog post.
Month 2 — rustyrobots-spatial
Bulletproof spatial math. SE(3), SO(3), unit quaternions, axis-angle, rotation matrices, Euler angles (explicitly named conventions — never just "Euler"). Twists, wrenches, adjoints. Interpolation: SLERP, screw interpolation. Frame-typed Transform, Point, Vector, Twist, Wrench. DynTransform escape hatch. Property tests for all roundtrips. Benchmarks vs raw nalgebra — overhead target: ~0% in release.
Month 3 — rustyrobots-kinematics part 1
ETS (Elementary Transform Sequence) representation — modern, cleaner than DH. URDF parser. Forward kinematics. Jacobians (geometric and analytical). Three robot models in rustyrobots-models: Franka Panda, UR5e, Puma560. Singularity detection via manipulability index.
Month 4 — rustyrobots-kinematics part 2 + first viz
Numerical IK: damped least squares, Levenberg-Marquardt, Newton-Raphson. One analytical IK for spherical-wrist 6DOF arms (with attribution to prior art). Joint limits, redundancy resolution for 7DOF. rustyrobots-viz MVP via rerun.io. First public release: rustyrobots 0.1.0 umbrella crate. Announcement post to r/rust, r/robotics, This Week in Rust.
Month 5 — rustyrobots-trajectory + rustyrobots-planning part 1
Trajectories: quintic, trapezoid, min-jerk, joint-space and Cartesian. Planning: A*, Dijkstra grid-based. RRT, RRT*, RRT-Connect. Dubins and Reeds-Shepp paths.
Month 6 — rustyrobots-planning part 2 + rustyrobots-control part 1
PRM, Hybrid A*. Coverage planning. Control: PID (production-quality: anti-windup, derivative filtering), LQR. Release 0.2.0.
Months 7–9 — rustyrobots-control part 2 + rustyrobots-dynamics
MPC (wrap optimization-engine, don't compete). iLQR. Newton-Euler dynamics, inertia matrix, gravity compensation, Coriolis. Inverse dynamics for torque control.
Months 10–12 — rustyrobots-slam
EKF localization, particle filter localization. FastSLAM, GraphSLAM (basic). ICP, NDT scan matching. Release 1.0.0 — API stability promise.
Year 2

rustyrobots-ml: shared DynamicsModel, Policy, Observation, Action traits via a neutral embodied-core crate co-owned with RustML.
rustyrobots-ros2: bridge crate using safe_drive.
Begin the textbook companion.
Revisit no_std as a v2.0 promise.


6. Documentation Standard
Enforced in CI:

Every public item has a doc comment — #![deny(missing_docs)] at every crate root.
Every public function has a runnable doc example — cargo test --doc in CI.
Every algorithm has a conceptual page in the mdBook explaining the math (LaTeX via KaTeX), linked from the rustdoc.
Every example in /examples has a README and produces a rerun visualization.
"Rosetta stone" page with side-by-side translations from Corke's Python toolbox and PythonRobotics. Marketing tool disguised as documentation.


7. RustML Coordination
Don't build integration crates in year one. Do this instead:

Send the coordination prompt (drafted separately) to the RustML project.
Reserve rustyrobots-ml on crates.io even as a placeholder to prevent squatting.
Agree with the RustML project on a neutral shared trait crate (proposed name: embodied-core) hosting DynamicsModel, Policy, Observation, Action, ValueFunction. Both libraries depend on it.
Maintain one shared design doc linked from both repos.


8. The First Ten GitHub Issues

[meta] Set up Cargo workspace with empty crates
[meta] CI: clippy, fmt, test, doc-build matrix on stable + MSRV + nightly
[meta] Set up mdBook, deploy via GitHub Pages
[meta] Choose and document MSRV policy (proposal: stable - 6 months)
[design] ADR-001: Compile-time frame safety design
[design] ADR-002: Unit safety via uom — naming and prelude
[design] ADR-003: Dependency policy (no_std-friendly preferred, no GPL)
[core] Implement Frame trait and define_frame! macro
[core] Error types and Result aliases
[docs] CONTRIBUTING.md with PR template, commit conventions, license decision


9. Working With Claude as Co-Developer

Per-crate kickoff sessions: paste the relevant ADRs and ask for API design review before writing code.
Pre-commit reviews: paste significant diffs before pushing for idiom and edge-case review.
Stuck-on-math sessions: walk through derivations together; kinematics and dynamics get gnarly.
API ergonomics gut-checks: before publishing a function, show three example usages. If they read awkwardly, redesign.
Don't outsource the core thinking. This is a learning project first. Use Claude to discuss tradeoffs, not to write the code.


10. Quality Bar
Robotics is one of the few domains where "MVP quality" is actively harmful — if IK silently returns a wrong solution at a singularity, somebody's robot arm slams into a table. Spatial math and kinematics need to be correct, not MVP. Breadth comes from many small correct pieces, never from rushing a single piece.
