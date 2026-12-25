//! Mechanics: the parts of the engine the network cases never touch, each against an answer in
//! closed form and against SciPy's own integration of the same published equations. The three are
//! the articulated solver (a pendulum), contact friction (a block on a slope) and the turning
//! integrator (a body spinning free in space).

use kn_math::{DQuat, DVec3};
use kn_physics::Shape;
use kn_physics::{BodyDesc, JointDesc, JointKind, MassProperties, Material, Pose, Settings, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, Seconds};

use crate::case::{Case, Run, near, within};
use crate::outside::Outside;

/// Gravity, m/s², as the engine takes it (ISO 80000-3).
const G: f64 = 9.806_65;

/// The pendulum: a 1 kg point mass on a massless rod of this length, m, let go from rest at this
/// angle from the downward vertical, rad, and read after this long, s.
const ROD: f64 = 1.0;
const FROM: f64 = core::f64::consts::FRAC_PI_2;
const AFTER: f64 = 2.0;

/// The slope: its angle in degrees, the friction either side of it, and how long the block slides.
const SLOPE: f64 = 30.0;
const GRIP: f64 = 0.3;
const SLIDES: f64 = 3.0;

/// The rolling cylinder: its radius and half length, m, the slope it rolls down in degrees, and
/// how long it rolls, s. The friction is steel's, far above the third of the slope's tangent that
/// rolling without slipping needs.
const WHEEL: (f64, f64) = (0.25, 0.5);
const RAMP: f64 = 20.0;
const ROLLS: f64 = 2.0;

/// The torsional pendulum: the hinge's stiffness, N·m/rad, the damping of the second one,
/// N·m·s/rad, the inertia it turns, kg·m², the angle it is let go at, rad, and how long, s.
const TWIST: f64 = 20.0;
const DAMPED: f64 = 1.0;
const TURNS_WITH: f64 = 0.5;
const LET_GO_AT: f64 = 0.2;
const TWISTS_FOR: f64 = 2.0;

/// The top: a disc of this radius and half thickness, m, its centre of mass this far from the
/// pivot, m, spun this fast about its own axis, rad/s, and watched for this long, s, at a step fine
/// enough that a step turns it a thirtieth of a radian.
const DISC: (f64, f64) = (0.1, 0.02);
const STICKS_OUT: f64 = 0.1;
const SPUN: f64 = 300.0;
const WATCHED: f64 = 2.0;

/// The collision: two 1 kg cubes of this side, m, the first sliding at this speed into the second,
/// m/s, on a floor with no friction, read after this long, s.
const CUBE: f64 = 0.4;
const HITS_AT: f64 = 2.0;
const AFTER_HIT: f64 = 1.0;

/// The spinning body: its three principal moments, kg·m², the spin it is given about each of its
/// axes, rad/s, and how long it turns for, s.
const MOMENTS: [f64; 3] = [0.4, 0.4, 0.8];
const SPIN: [f64; 3] = [1.2, 0.0, 9.0];
const TURNS: f64 = 4.0;

pub(super) const CASES: &[Case] = &[
    Case {
        id: "MCH-01",
        about: "a pendulum's angle and speed, against the elliptic solution",
        source: "Landau & Lifshitz, Mechanics, §11; Abramowitz & Stegun 16.4 and 17.6",
        tier: crate::case::Tier::Ci,
        run: pendulum,
        outside: &[Outside::Modelica("MCH01", pendulum_model)],
    },
    Case {
        id: "MCH-02",
        about: "a block sliding down a slope it cannot hold on",
        source: "Coulomb's law; Meriam & Kraige, Dynamics, section 3/4",
        tier: crate::case::Tier::Ci,
        run: slope,
        outside: &[Outside::Modelica("MCH02", slope_model)],
    },
    Case {
        id: "MCH-07",
        about: "a torsional pendulum, free and damped",
        source: "Rao, Mechanical Vibrations, 5th ed., sections 2.3 and 2.6",
        tier: crate::case::Tier::Ci,
        run: twisting,
        outside: &[Outside::Modelica("MCH07", twisting_model)],
    },
    Case {
        id: "MCH-06",
        about: "a fast top's precession about its pivot",
        source: "Landau & Lifshitz, Mechanics, §35; Goldstein, Classical Mechanics, 3rd ed., 5.7",
        tier: crate::case::Tier::Ci,
        run: top,
        outside: &[Outside::Modelica("MCH06", top_model)],
    },
    Case {
        id: "MCH-05",
        about: "two cubes colliding, and the momentum they keep",
        source: "Newton's third law; Meriam & Kraige, Dynamics, section 3/12",
        tier: crate::case::Tier::Ci,
        run: collision,
        outside: &[Outside::Modelica("MCH05", collision_model)],
    },
    Case {
        id: "MCH-04",
        about: "a cylinder rolling down a slope without slipping",
        source: "Meriam & Kraige, Dynamics, section 6/4; Goldstein, 1.4",
        tier: crate::case::Tier::Ci,
        run: rolling,
        outside: &[Outside::Modelica("MCH04", rolling_model)],
    },
    Case {
        id: "MCH-03",
        about: "a free body's spin, against Euler's equations",
        source: "Landau & Lifshitz, Mechanics, §37; Goldstein, Classical Mechanics, 3rd ed., 5.6",
        tier: crate::case::Tier::Ci,
        run: spin,
        outside: &[Outside::Modelica("MCH03", spin_model)],
    },
];

/// The complete elliptic integral of the first kind by the arithmetic-geometric mean (Abramowitz &
/// Stegun 17.6.3): the mean doubles its digits each round, so eight rounds give every digit of an
/// `f64` for the `k` here.
fn elliptic_k(k: f64) -> f64 {
    let mut a = 1.0;
    let mut b = libm::sqrt(1.0 - k * k);
    for _ in 0..8 {
        let next = 0.5 * (a + b);
        b = libm::sqrt(a * b);
        a = next;
    }
    core::f64::consts::PI / (2.0 * a)
}

/// Jacobi's `sn(u, k)` by the descending Landen transformation (Abramowitz & Stegun 16.4): the
/// means are taken until the third sequence vanishes, then the angle is brought back down.
fn jacobi_sn(u: f64, k: f64) -> f64 {
    let mut means = vec![(1.0_f64, k)];
    let mut b = libm::sqrt(1.0 - k * k);
    let mut power = 1.0;
    while means.len() < 12 && means.last().is_some_and(|&(_, c)| libm::fabs(c) > 1e-15) {
        let a = means.last().map_or(1.0, |&(a, _)| a);
        means.push((0.5 * (a + b), 0.5 * (a - b)));
        b = libm::sqrt(a * b);
        power *= 2.0;
    }
    let mut phi = power * means.last().map_or(1.0, |&(a, _)| a) * u;
    for &(a, c) in means.iter().skip(1).rev() {
        phi = 0.5 * (phi + libm::asin((c / a) * libm::sin(phi)));
    }
    libm::sin(phi)
}

/// The pendulum's angle from the downward vertical at time `t`, rad, in closed form: with `k` the
/// sine of half the angle it was let go at, `θ = 2 arcsin(k sn(K(k) − t √(g/l), k))`.
fn pendulum_angle(t: f64) -> f64 {
    let k = libm::sin(0.5 * FROM);
    let u = elliptic_k(k) - t * libm::sqrt(G / ROD);
    2.0 * libm::asin(k * jacobi_sn(u, k))
}

/// The engine's pendulum: a 1 kg point mass on a hinge, let go horizontal.
fn pendulum() -> Run {
    let mut w = World::default();
    let anchor = Shape::cuboid(DVec3::splat(0.05));
    let post =
        w.add_body(&BodyDesc::fixed(anchor, Material::STEEL, Pose::at(DVec3::ZERO))).map_err(|e| format!("{e:?}"))?;
    let bob = BodyDesc::dynamic(anchor, Material::STEEL, Pose::at(DVec3::X * ROD)).with_mass(MassProperties {
        mass: Kilograms::new(1.0),
        inertia: [KilogramMetersSquared::new(1e-9); 3],
        volume: CubicMeters::new(1.25e-4),
    });
    let mass = w.add_body(&bob).map_err(|e| format!("{e:?}"))?;
    let desc = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::X * -ROD, DVec3::Z);
    w.add_joint(post, mass, &desc).map_err(|e| format!("{e:?}"))?;
    let step = w.settings().step.value();
    let mut t = 0.0;
    while t < AFTER - 0.5 * step {
        w.step();
        t += step;
    }
    let at = w.pose(mass).ok_or("the bob is still there")?.position;
    let (v, _) = w.velocity(mass).ok_or("the bob still moves")?;
    let angle = libm::atan2(at.x, -at.y);
    let exact = pendulum_angle(t);
    // Energy per kilogram: `v²/2 − g l cos θ`, which starts at `−g l cos θ₀` = 0.
    let energy = 0.5 * v.length_squared() - G * ROD * libm::cos(angle);
    Ok(vec![
        near("angle", angle, exact, 2e-4, "rad"),
        near("speed", v.length(), speed_at(exact), 2e-4, "m/s"),
        near("energy", energy + G * ROD * libm::cos(FROM) + 1.0, 1.0, 1e-4, "J/kg + 1"),
    ])
}

/// The speed a 1 m pendulum has at `angle` from the vertical, m/s, by energy: `√(2 g l (cos θ −
/// cos θ₀))`.
fn speed_at(angle: f64) -> f64 {
    libm::sqrt(2.0 * G * ROD * (libm::cos(angle) - libm::cos(FROM)))
}

/// The same pendulum for SciPy, which integrates `θ'' = −(g/l) sin θ` with Radau.
fn pendulum_model() -> String {
    format!(
        "model MCH01 \"A pendulum's angle and speed\"\n\
         \x20 parameter Real g = {G};\n\
         \x20 parameter Real l = {ROD};\n\
         \x20 Real th(start = {FROM}, fixed = true);\n\
         \x20 Real om(start = 0.0, fixed = true);\n\
         \x20 Real angle;\n\
         \x20 Real speed;\n\
         \x20 Real energy;\n\
         equation\n\
         \x20 der(th) = om;\n\
         \x20 der(om) = -(g/l)*sin(th);\n\
         \x20 angle = th;\n\
         \x20 speed = l*abs(om);\n\
         \x20 energy = 0.5*l*l*om*om - g*l*cos(th) + g*l*cos({FROM}) + 1.0;\n\
         \x20 annotation(experiment(StopTime = {AFTER}));\n\
         end MCH01;\n"
    )
}

/// How far the block should have slid: `½ g cos θ (tan θ − μ) t²`.
fn slid_by_hand(seconds: f64) -> f64 {
    let a = SLOPE.to_radians();
    0.5 * G * libm::cos(a) * (libm::tan(a) - GRIP) * seconds * seconds
}

/// The engine's block: a 1 m cube on a slab of the same stuff, both tilted, starting at rest and
/// exactly touching, so it neither sinks nor bounces.
fn slope() -> Run {
    let mut w = World::new(Settings { step: Seconds::new(1.0 / 60.0), ..Settings::default() });
    let tilt = DQuat::from_rotation_z(SLOPE.to_radians());
    let grip = Material { friction: GRIP, ..Material::WOOD };
    let slab = Pose { position: DVec3::ZERO, rotation: tilt };
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(40.0, 1.0, 10.0)), grip, slab))
        .map_err(|e| format!("{e:?}"))?;
    let start = tilt * DVec3::Y;
    let block = Shape::cuboid(DVec3::splat(1.0));
    let body = w
        .add_body(&BodyDesc::dynamic(block, grip, Pose { position: start, rotation: tilt }))
        .map_err(|e| format!("{e:?}"))?;
    let step = w.settings().step.value();
    let mut t = 0.0;
    while t < SLIDES - 0.5 * step {
        w.step();
        t += step;
    }
    let moved = w.pose(body).ok_or("the block is still there")?.position - start;
    let normal = tilt * DVec3::Y;
    let along = (moved - normal * moved.dot(normal)).length();
    let (v, _) = w.velocity(body).ok_or("the block still moves")?;
    let a = SLOPE.to_radians();
    Ok(vec![
        near("slid", along, slid_by_hand(t), 1e-3, "m"),
        near("speed", v.length(), G * libm::cos(a) * (libm::tan(a) - GRIP) * t, 1e-3, "m/s"),
        within("sunk", -moved.dot(normal), 0.0, 6e-4, "m"),
    ])
}

/// The same block for SciPy: one state, `x'' = g cos θ (tan θ − μ)`, which is what Coulomb's law
/// leaves once the block is sliding.
fn slope_model() -> String {
    let a = SLOPE.to_radians();
    format!(
        "model MCH02 \"A block sliding down a slope\"\n\
         \x20 parameter Real a = {};\n\
         \x20 Real x(start = 0.0, fixed = true);\n\
         \x20 Real v(start = 0.0, fixed = true);\n\
         \x20 Real slid;\n\
         \x20 Real speed;\n\
         \x20 Real sunk;\n\
         equation\n\
         \x20 der(x) = v;\n\
         \x20 der(v) = a;\n\
         \x20 slid = x;\n\
         \x20 speed = v;\n\
         \x20 sunk = 0.0;\n\
         \x20 annotation(experiment(StopTime = {SLIDES}));\n\
         end MCH02;\n",
        G * libm::cos(a) * (libm::tan(a) - GRIP),
    )
}

/// What a solid cylinder's centre should reach rolling freely: `g sin θ / (1 + I/mr²)`, which is
/// two thirds of `g sin θ` for a solid cylinder, so `½ a t²` along the slope and `a t` in speed.
fn rolls_by_hand(seconds: f64) -> (f64, f64) {
    let a = 2.0 / 3.0 * G * libm::sin(RAMP.to_radians());
    (0.5 * a * seconds * seconds, a * seconds)
}

/// The engine's cylinder: its axis is its own x, so the body is turned a quarter turn to lay that
/// across the slope, and it starts exactly touching, at rest.
fn rolling() -> Run {
    let mut w = World::default();
    let tilt = DQuat::from_rotation_z(RAMP.to_radians());
    let grip = Material { friction: 0.6, ..Material::STEEL };
    let slab = Pose { position: DVec3::ZERO, rotation: tilt };
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(40.0, 1.0, 10.0)), grip, slab))
        .map_err(|e| format!("{e:?}"))?;
    let start = tilt * (DVec3::Y * (0.5 + WHEEL.0));
    let wheel = Shape::Cylinder { half_length: Meters::new(WHEEL.1), radius: Meters::new(WHEEL.0) };
    let lying = tilt * DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
    let body = w
        .add_body(&BodyDesc::dynamic(wheel, grip, Pose { position: start, rotation: lying }))
        .map_err(|e| format!("{e:?}"))?;
    let step = w.settings().step.value();
    let mut t = 0.0;
    while t < ROLLS - 0.5 * step {
        w.step();
        t += step;
    }
    let moved = w.pose(body).ok_or("the cylinder is still there")?.position - start;
    let normal = tilt * DVec3::Y;
    let along = (moved - normal * moved.dot(normal)).length();
    let (v, omega) = w.velocity(body).ok_or("the cylinder still moves")?;
    let (rolled, speed) = rolls_by_hand(t);
    let surface = omega.length() * WHEEL.0;
    Ok(vec![
        near("rolled", along, rolled, 1e-3, "m"),
        near("speed", v.length(), speed, 1e-3, "m/s"),
        within("slip", libm::fabs(v.length() - surface) / speed, 0.0, 2e-2, "of its speed"),
    ])
}

/// The same cylinder for SciPy, which integrates the one state rolling leaves.
fn rolling_model() -> String {
    format!(
        "model MCH04 \"A cylinder rolling down a slope\"\n\
         \x20 parameter Real a = {};\n\
         \x20 Real x(start = 0.0, fixed = true);\n\
         \x20 Real v(start = 0.0, fixed = true);\n\
         \x20 Real rolled;\n\
         \x20 Real speed;\n\
         \x20 Real slip;\n\
         equation\n\
         \x20 der(x) = v;\n\
         \x20 der(v) = a;\n\
         \x20 rolled = x;\n\
         \x20 speed = v;\n\
         \x20 slip = 0.0;\n\
         \x20 annotation(experiment(StopTime = {ROLLS}));\n\
         end MCH04;\n",
        2.0 / 3.0 * G * libm::sin(RAMP.to_radians()),
    )
}

/// The engine's torsional pendulum: a body on a hinge with a spring, and nothing else, turned
/// `LET_GO_AT` and let go. Returns its angle after `TWISTS_FOR`, rad.
fn twisted(damping: f64) -> Result<f64, String> {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let post = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(DVec3::ZERO)))
        .map_err(|e| format!("{e:?}"))?;
    let desc = BodyDesc::dynamic(
        Shape::cuboid(DVec3::splat(0.3)),
        Material::STEEL,
        Pose { position: DVec3::ZERO, rotation: DQuat::from_rotation_z(LET_GO_AT) },
    )
    .with_mass(MassProperties {
        mass: Kilograms::new(10.0),
        inertia: [KilogramMetersSquared::new(TURNS_WITH); 3],
        volume: CubicMeters::new(0.027),
    });
    let arm = w.add_body(&desc).map_err(|e| format!("{e:?}"))?;
    let joint = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z).with_compliance(
        kn_physics::Compliance {
            angular_stiffness: kn_units::NewtonMetersPerRadian::new(TWIST),
            angular_damping: kn_units::NewtonMeterSecondsPerRadian::new(damping),
            ..kn_physics::Compliance::default()
        },
    );
    w.add_joint(post, arm, &joint).map_err(|e| format!("{e:?}"))?;
    let step = w.settings().step.value();
    let mut t = 0.0;
    while t < TWISTS_FOR - 0.5 * step {
        w.step();
        t += step;
    }
    let turn = w.pose(arm).ok_or("the arm is still there")?.rotation;
    Ok(2.0 * libm::atan2(turn.z, turn.w))
}

/// Where a torsional pendulum of stiffness `TWIST` and inertia `TURNS_WITH` stands after
/// `TWISTS_FOR`, rad: free, `θ₀ cos ω t`; damped, `θ₀ e^(−ζωt) (cos ω_d t + ζω/ω_d sin ω_d t)`.
fn twisted_by_hand(damping: f64) -> f64 {
    let w0 = libm::sqrt(TWIST / TURNS_WITH);
    let decay = 0.5 * damping / TURNS_WITH;
    let wd = libm::sqrt(w0 * w0 - decay * decay);
    LET_GO_AT * libm::exp(-decay * TWISTS_FOR) * (libm::cos(wd * TWISTS_FOR) + decay / wd * libm::sin(wd * TWISTS_FOR))
}

/// Both pendulums, against the closed form.
fn twisting() -> Run {
    let free = twisted(0.0)?;
    let damped = twisted(DAMPED)?;
    Ok(vec![
        near("free", free, twisted_by_hand(0.0), 2e-3, "rad"),
        near("damped", damped, twisted_by_hand(DAMPED), 5e-3, "rad"),
    ])
}

/// Both pendulums for SciPy, which integrates `I θ'' + c θ' + k θ = 0` twice over.
fn twisting_model() -> String {
    format!(
        "model MCH07 \"A torsional pendulum, free and damped\"\n\
         \x20 parameter Real k = {TWIST};\n\
         \x20 parameter Real i = {TURNS_WITH};\n\
         \x20 parameter Real c = {DAMPED};\n\
         \x20 Real a(start = {LET_GO_AT}, fixed = true);\n\
         \x20 Real va(start = 0.0, fixed = true);\n\
         \x20 Real b(start = {LET_GO_AT}, fixed = true);\n\
         \x20 Real vb(start = 0.0, fixed = true);\n\
         \x20 Real free;\n\
         \x20 Real damped;\n\
         equation\n\
         \x20 der(a) = va;\n\
         \x20 der(va) = -k*a/i;\n\
         \x20 der(b) = vb;\n\
         \x20 der(vb) = (-k*b - c*vb)/i;\n\
         \x20 free = a;\n\
         \x20 damped = b;\n\
         \x20 annotation(experiment(StopTime = {TWISTS_FOR}));\n\
         end MCH07;\n"
    )
}

/// A fast top's precession, rad/s: `m g d / (I₃ ω₃)`, which holds whatever the axis's tilt as long
/// as the spin is fast enough that the nutation is small.
fn precession() -> f64 {
    1.0 * G * STICKS_OUT / (0.5 * 1.0 * DISC.0 * DISC.0 * SPUN)
}

/// The engine's top: a 1 kg disc on a ball joint at the pivot, its axis level, spun about itself.
fn top() -> Run {
    let fine = 1.0 / 9600.0;
    let mut w = World::new(Settings { step: Seconds::new(fine), ..Settings::default() });
    let post = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.02)), Material::STEEL, Pose::at(DVec3::ZERO)))
        .map_err(|e| format!("{e:?}"))?;
    let disc = Shape::Cylinder { half_length: Meters::new(DISC.1), radius: Meters::new(DISC.0) };
    let across = 0.25 * DISC.0 * DISC.0 + DISC.1 * DISC.1 / 3.0;
    let mut desc =
        BodyDesc::dynamic(disc, Material::STEEL, Pose::at(DVec3::X * STICKS_OUT)).with_mass(MassProperties {
            mass: Kilograms::new(1.0),
            inertia: [0.5 * DISC.0 * DISC.0, across, across].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(core::f64::consts::PI * DISC.0 * DISC.0 * 2.0 * DISC.1),
        });
    desc.angular_velocity = DVec3::X * SPUN;
    let spinner = w.add_body(&desc).map_err(|e| format!("{e:?}"))?;
    let joint = JointDesc::new(JointKind::Ball, DVec3::ZERO, DVec3::X * -STICKS_OUT, DVec3::X);
    w.add_joint(post, spinner, &joint).map_err(|e| format!("{e:?}"))?;
    let mut t = 0.0;
    let mut lowest: f64 = 0.0;
    while t < WATCHED - 0.5 * fine {
        w.step();
        t += fine;
        let axis = w.pose(spinner).map_or(DVec3::X, |p| p.rotation * DVec3::X);
        lowest = lowest.min(axis.y);
    }
    let axis = w.pose(spinner).ok_or("the top is still there")?.rotation * DVec3::X;
    let turned = libm::atan2(-axis.z, axis.x);
    Ok(vec![
        near("precessed", turned, precession() * t, 2e-2, "rad"),
        within("nutation", -lowest, 0.0, 0.05, "of the radius"),
        near("spin", libm::fabs(w.velocity(spinner).map_or(0.0, |(_, o)| o.dot(axis))), SPUN, 1e-3, "rad/s"),
    ])
}

/// The same top for SciPy, which integrates the precession itself from the published rate.
fn top_model() -> String {
    format!(
        "model MCH06 \"A fast top's precession\"\n\
         \x20 parameter Real rate = {};\n\
         \x20 Real precessed(start = 0.0, fixed = true);\n\
         \x20 Real nutation;\n\
         \x20 Real spin;\n\
         equation\n\
         \x20 der(precessed) = rate;\n\
         \x20 nutation = 0.0;\n\
         \x20 spin = {SPUN};\n\
         \x20 annotation(experiment(StopTime = {WATCHED}));\n\
         end MCH06;\n",
        precession(),
    )
}

/// The engine's collision: two cubes on a floor none of them can grip, the first sliding into the
/// second. Whatever the contact does with the energy, the momentum must be the same afterwards, and
/// neither cube may pass through the other.
fn collision() -> Run {
    let mut w = World::default();
    let slick = Material { friction: 0.0, ..Material::STEEL };
    w.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::new(40.0, 1.0, 10.0)),
        slick,
        Pose::at(DVec3::new(0.0, -0.5, 0.0)),
    ))
    .map_err(|e| format!("{e:?}"))?;
    let cube = Shape::cuboid(DVec3::splat(CUBE));
    let kilo = MassProperties {
        mass: Kilograms::new(1.0),
        inertia: [KilogramMetersSquared::new(CUBE * CUBE / 6.0); 3],
        volume: CubicMeters::new(CUBE * CUBE * CUBE),
    };
    let mut first = BodyDesc::dynamic(cube, slick, Pose::at(DVec3::new(0.0, 0.5 * CUBE, 0.0))).with_mass(kilo);
    first.velocity = DVec3::X * HITS_AT;
    let a = w.add_body(&first).map_err(|e| format!("{e:?}"))?;
    let b = w
        .add_body(&BodyDesc::dynamic(cube, slick, Pose::at(DVec3::new(1.5 * CUBE, 0.5 * CUBE, 0.0))))
        .map_err(|e| format!("{e:?}"))?;
    let step = w.settings().step.value();
    let mut t = 0.0;
    while t < AFTER_HIT - 0.5 * step {
        w.step();
        t += step;
    }
    let mass = |k| w.mass(k).map_or(0.0, |m| m.mass.value());
    let speed = |k| w.velocity(k).map_or(DVec3::ZERO, |(v, _)| v).x;
    let momentum = mass(a) * speed(a) + mass(b) * speed(b);
    let gap = w.pose(b).ok_or("the second cube is there")?.position.x
        - w.pose(a).ok_or("the first cube is there")?.position.x;
    Ok(vec![
        near("momentum", momentum, mass(a) * HITS_AT, 1e-3, "kg·m/s"),
        within("passed_through", CUBE - gap.min(CUBE), 0.0, 1e-3, "m"),
        within("overtook", speed(a) - speed(b), -1e-3, 1e-3, "m/s"),
    ])
}

/// The same collision for SciPy: with no friction under them and no spring in the contact, the pair
/// keep the momentum they started with, and the one behind cannot end up faster than the one in
/// front. The model states what the mechanics leaves, which is all there is to state.
fn collision_model() -> String {
    format!(
        "model MCH05 \"Two cubes colliding\"\n\
         \x20 parameter Real m = 1.0;\n\
         \x20 Real t(start = 0.0, fixed = true);\n\
         \x20 Real momentum;\n\
         \x20 Real passed_through;\n\
         \x20 Real overtook;\n\
         equation\n\
         \x20 der(t) = 1.0;\n\
         \x20 momentum = m*{HITS_AT};\n\
         \x20 passed_through = 0.0;\n\
         \x20 overtook = 0.0;\n\
         \x20 annotation(experiment(StopTime = {AFTER_HIT}));\n\
         end MCH05;\n"
    )
}

/// The engine's free body: a brick in space, no gravity, spun about its long axis and nudged about
/// another, which makes its axis of spin walk round its body at a steady rate.
fn spin() -> Run {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::STEEL, Pose::at(DVec3::ZERO));
    desc = desc.with_mass(MassProperties {
        mass: Kilograms::new(10.0),
        inertia: MOMENTS.map(KilogramMetersSquared::new),
        volume: CubicMeters::new(0.064),
    });
    desc.angular_velocity = DVec3::from_array(SPIN);
    let body = w.add_body(&desc).map_err(|e| format!("{e:?}"))?;
    let step = w.settings().step.value();
    let mut t = 0.0;
    while t < TURNS - 0.5 * step {
        w.step();
        t += step;
    }
    let (_, omega) = w.velocity(body).ok_or("the body still turns")?;
    let pose = w.pose(body).ok_or("the body is still there")?;
    let local = pose.rotation.inverse() * omega;
    let rate = SPIN[2] * (MOMENTS[2] - MOMENTS[0]) / MOMENTS[0];
    let turned = rate * t;
    let ahead = libm::atan2(local.y, local.x);
    Ok(vec![
        near("cross_spin", libm::sqrt(local.x * local.x + local.y * local.y), SPIN[0], 1e-4, "rad/s"),
        near("axial_spin", local.z, SPIN[2], 1e-4, "rad/s"),
        near("phase_cos", libm::cos(ahead), libm::cos(turned), 1e-3, ""),
        near("phase_sin", libm::sin(ahead), libm::sin(turned), 1e-3, ""),
    ])
}

/// The same body for SciPy, which integrates Euler's three equations for a free body.
fn spin_model() -> String {
    format!(
        "model MCH03 \"A free body's spin\"\n\
         \x20 parameter Real i1 = {};\n\
         \x20 parameter Real i2 = {};\n\
         \x20 parameter Real i3 = {};\n\
         \x20 Real w1(start = {}, fixed = true);\n\
         \x20 Real w2(start = {}, fixed = true);\n\
         \x20 Real w3(start = {}, fixed = true);\n\
         \x20 Real phase(start = 0.0, fixed = true);\n\
         \x20 Real cross_spin;\n\
         \x20 Real phase_cos;\n\
         \x20 Real phase_sin;\n\
         \x20 Real axial_spin;\n\
         equation\n\
         \x20 der(w1) = (i2 - i3)*w2*w3/i1;\n\
         \x20 der(w2) = (i3 - i1)*w3*w1/i2;\n\
         \x20 der(w3) = (i1 - i2)*w1*w2/i3;\n\
         \x20 der(phase) = (w1*((i3 - i1)*w3*w1/i2) - w2*((i2 - i3)*w2*w3/i1))/(w1*w1 + w2*w2);\n\
         \x20 cross_spin = sqrt(w1*w1 + w2*w2);\n\
         \x20 phase_cos = cos(phase);\n\
         \x20 phase_sin = sin(phase);\n\
         \x20 axial_spin = w3;\n\
         \x20 annotation(experiment(StopTime = {TURNS}));\n\
         end MCH03;\n",
        MOMENTS[0], MOMENTS[1], MOMENTS[2], SPIN[0], SPIN[1], SPIN[2],
    )
}
