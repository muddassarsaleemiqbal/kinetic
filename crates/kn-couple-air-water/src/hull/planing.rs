//! A free hull on the plane (`air-water-hydro.md` §4.3): Savitsky's lift, centre of pressure and friction at the trim and
//! wetted length it has at the moment, on whatever heading, taking over from its buoyancy as its transom runs dry.
//!
//! **When it planes.** A displacement hull's forces (its static pressure, its strip-theory lift and damping, its
//! resistance) are right while its transom is wet, Savitsky's once it is dry. The water behind a transom of draught `T` falls away by
//! the speed's head, `U²/2g`, and tank tests find it dry at `U/√(g T)` of about 2.5 (S. Robards and L. J. Doctors,
//! "Transom-hollow prediction for high-speed displacement vessels", FAST 2003), so planing's share is `(U²/g T)/2.5²`, at most
//! whole. That hand-over is a choice. A bow down to the water buries: the share goes from whole on an even keel
//! to nothing 3° down, where its buoyancy forward is what lifts it. An even keel is where a boat meets its hump: its lift
//! there is well forward, so with speed it is lifted by the bow, trims and climbs. Savitsky's wedge has its keel out of the
//! water ahead; what a hull displaces beyond it, its bow or its sides, is lifted as at rest, less what the dry transom
//! takes from it, and makes its waves.
//!
//! **Moving.** Savitsky's lift is for steady running, and following it from moment to moment porpoises: the lift that
//! comes and goes with the boat's own heaving and pitching acts where the water is being set moving. That part is
//! slender-body theory's (M. Martin, *Theoretical Determination of Porpoising Instability of High-Speed Planing Boats*,
//! DTNSRDC 76-0068, 1976): each strip of bottom sinking at `w` hands the water passing it momentum `m w`, so its lift is
//! `−U ∂(m w)/∂x`, with `m` the water a strip carries, growing from the keel's entry to the chines' and full from there
//! aft. The full `m` is Savitsky's own lift slope over `U²`, slender-body theory's answer for a steady trim. Sideways the
//! same law steers it: `m` there is its transom section's own, by the square of the draught it has left, falling the same
//! way to nothing where the keel comes in, so that a boat balanced well forward of its transom runs straight. They take the place of what
//! the physics makes of the hull's added inertia under way, Kirchhoff's `ω × p` and `v × p`, which is for a body the
//! water closes behind. The inertia itself stays, by the hull's share in the water.
//!
//! **Heeled.** Savitsky's bottom is upright. The lift acts square to the bottom, as far to the low side as the
//! hull's own centre of buoyancy goes, so a boat keeps the stiffness its shape gives it and is pushed round where it banks. That is a choice too. Rolling, it leaves water turning in its wake as it
//! leaves water sinking there: `U ρ π b⁴/256`, a flat plate's added roll inertia with one side wet (Newman 1977, table 4.3), still its roll.

use kn_hydro::planing::{Bottom, Stance, friction, lift_coefficient, pressure_centre, spray};
use kn_hydro::{Water, Wetted};
use kn_math::{DQuat, DVec3, det};
use kn_physics::AddedInertia;
use kn_units::{Meters, MetersPerSecond, Radians};

/// The transom's draught Froude number at which it runs dry (Robards and Doctors 2003).
const DRY: f64 = 2.5;
/// The least trim Savitsky's equations are read at, rad (0.5°), as in the equilibrium's search, and how far its bow may be
/// down to the water, rad (3°), before nothing planes.
const LEAST: f64 = 0.008_726_646;
const BURIED: f64 = 0.052_359_878;

/// What a dry transom leaves of the pressure at rest, over `√λ`: Savitsky's own static lift, `½ ρ g b³ 0.0055 τ^1.1 λ^2.5`,
/// over his wedge's buoyancy, `½ ρ g b³ λ² tan τ`, at 2°.
const RELIEVED: f64 = 0.34;

/// What the water does to a planing bottom.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Plane {
    /// How much of the hull's forces are these, none to one: the rest are a displacement hull's.
    pub share: f64,
    /// Its lift's force and its moment about the body's centre, world axes.
    pub force: DVec3,
    /// The moment.
    pub moment: DVec3,
    /// Its mean wetted length over its beam, `λ`.
    pub wetted: f64,
    /// What it displaces beyond Savitsky's wedge, over what it displaces at rest.
    pub beyond: f64,
    /// Its friction and spray drag over its speed, N·s/m, along the body's x axis.
    pub drag: f64,
    /// What its rolling is damped by, N·m·s/rad.
    pub roll: f64,
    /// Where on the bottom that acts, from the body's centre, body axes.
    pub at: DVec3,
}

/// How the hull moves, world axes: its speed over the water, its turning, and its mass's motion and added inertia now
/// for what the physics makes of them.
pub(super) struct Motion {
    /// Over the water.
    pub past: DVec3,
    /// Over the ground.
    pub speed: DVec3,
    /// Its turning.
    pub turn: DVec3,
    /// Its turning against the water's, which waves turn.
    pub round: DVec3,
    /// The added inertia it carries now.
    pub added: AddedInertia,
}

/// What `bottom` feels, a hull of `floating` m³ whose transom floats `draught` deep and carries `sway` kg of water a metre sideways there, its body at `(position, rotation)` moving as `motion` in `water` under `surface`, where its shell
/// alone would be pushed as `still`.
pub(super) fn plane(
    (bottom, draught, sway, floating): (&Bottom, Meters, f64, f64),
    (position, rotation): (DVec3, DQuat),
    motion: &Motion,
    (water, surface): (&Water, &impl Fn(DVec3) -> Meters),
    still: &Wetted,
) -> Plane {
    let (ahead, up, across) = (rotation * DVec3::X, rotation * DVec3::Y, rotation * DVec3::Z);
    let Some(way) = DVec3::new(ahead.x, 0.0, ahead.z).try_normalize() else { return Plane::default() };
    let speed = motion.past.dot(way);
    let foot = |x: f64| position + rotation * (bottom.keel + DVec3::X * x);
    let (stern, middle) = (foot(0.0), foot(0.5 * bottom.length.value()));
    // The water's slope under the bottom, the trim against it, and how deep the transom is.
    let rise = |p: DVec3| surface(p).value();
    let slope = (rise(middle) - rise(stern)) / det::max((middle - stern).dot(way), 1e-9);
    let trimmed = det::atan2(ahead.y, ahead.dot(way)) - slope;
    let depth = rise(stern) - stern.y;
    if speed <= 0.0 || depth <= 0.0 || trimmed <= -BURIED || up.y <= 0.0 {
        return Plane::default();
    }
    let g = water.gravity.value();
    let share = det::min(speed * speed / (g * depth * DRY * DRY), 1.0) * det::min(1.0 + trimmed / BURIED, 1.0);
    let trim = det::max(trimmed, LEAST);
    let stance = bottom.stance(depth, trim);
    let hull = &bottom.planing;
    let beam = hull.beam.value();
    let coefficient = speed / det::sqrt(g * beam);
    let pressure = 0.5 * water.density.value() * speed * speed * beam * beam;
    let lift = |trim: f64| {
        det::max(lift_coefficient(Radians::new(trim), stance.wetted, coefficient, hull.deadrise), 0.0) * pressure
    };
    let steady = lift(trim);
    // As far to the low side as the buoyancy it has goes, and square to the bottom.
    let aside = (still.centre - stern).dot(across);
    let arm = foot(pressure_centre(stance.wetted, coefficient) * stance.wetted * beam) + across * aside - position;
    let force = up * (steady / det::max(up.y, 0.5));
    let full = (lift(trim * 1.01) - steady) / (trim * 0.01 * speed * speed);
    let level = way.cross(DVec3::Y);
    let forward = -bottom.keel.x;
    // Sinking and pitching. The water falls away from a bottom that rises faster than it can follow, so it never pulls
    // down harder than the steady lift holds up.
    let (more, couple) = moving(stance.carried(full), (forward, speed), (motion.past.y, motion.round.dot(across)));
    let held = if more < -steady { steady / -more } else { 1.0 };
    // Slipping and yawing, on the keel's own wedge: its section's water goes by the square of its draught.
    let left = det::min(depth / draught.value(), 1.0);
    let wedge = Stance { dry: stance.keel, ..stance };
    let slip = (motion.past.dot(level), -motion.round.y);
    let (side, yaw) = moving(wedge.carried(sway * left * left), (forward, speed), slip);
    let push = level * side;
    // What it displaces beyond Savitsky's wedge, a bow or sides in the water, is lifted as at rest.
    let (volume, centre) = bottom.wedge(depth, trim);
    let counted = water.density.value() * g * volume;
    let (beyond, about) = if still.force.y > counted {
        let own = (foot(centre) + across * aside - position).cross(DVec3::Y) * counted;
        let left = det::min(RELIEVED * det::sqrt(stance.wetted), 1.0);
        ((still.force.y - counted) * left, ((still.centre - position).cross(DVec3::Y) * still.force.y - own) * left)
    } else {
        (0.0, DVec3::ZERO)
    };
    let low = up * (bottom.keel.y + 0.5 * depth);
    let (back, twist) = kirchhoff(motion, rotation);
    let along = MetersPerSecond::new(speed);
    let rubs = friction(hull, (Radians::new(trim), stance.wetted), along, water)
        + spray(hull, Radians::new(trim), along, water);
    Plane {
        share,
        force: force + DVec3::Y * (more * held + beyond) + push + back,
        moment: arm.cross(force) + level * (couple * held) - DVec3::Y * yaw + low.cross(push) + twist + about,
        wetted: stance.wetted,
        beyond: beyond / (water.density.value() * g * floating),
        drag: rubs.value() / speed,
        roll: speed * stance.carried(1.0)[0] * water.density.value() * core::f64::consts::PI * beam.powi(4) / 256.0,
        at: bottom.keel + DVec3::new(0.5 * stance.wetted * beam, 0.25 * beam * det::tan(hull.deadrise.value()), 0.0),
    }
}

/// Martin's force on a bottom moving across itself at `drift` and turning its bow that way at `turn` while it runs at
/// `speed`, its centre `forward` of the transom and its water summed as `[stern, whole, moment]` about the transom; and the
/// couple that turns its bow that way.
fn moving([stern, whole, moment]: [f64; 3], (forward, speed): (f64, f64), (drift, turn): (f64, f64)) -> (f64, f64) {
    let moment = moment - whole * forward;
    let force = -speed * stern * (drift - turn * forward);
    (force, -forward * force - speed * (whole * drift + moment * turn))
}

/// The force and moment, world axes, that take back what the physics makes of the added inertia under way.
fn kirchhoff(motion: &Motion, rotation: DQuat) -> (DVec3, DVec3) {
    let back = rotation.inverse();
    let (force, moment) = super::swept::kirchhoff(&motion.added, back * motion.speed, back * motion.turn);
    (rotation * force, rotation * moment)
}
