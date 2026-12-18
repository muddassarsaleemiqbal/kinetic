//! A flooded hull's stability: where it floats at a heel, and its righting arm `GZ` (§6.2, item 3).
//!
//! Two ways to count flood water, both exact on the built shells:
//! - **added weight**: a compartment holding a fixed volume of water adds its mass at the water's own centre at the
//!   pose, sounded with the free surface flat. That centre's move across is the free-surface moment, so it is
//!   counted once and holds at large heels (IMO 2008 Intact Stability Code, Part B §3.1);
//! - **lost buoyancy**: a compartment open to the sea below the waterline holds the sea's level, so the volume it
//!   encloses below the surface is taken out of the hull's displacement, its centre with it.
//!
//! At a heel the hull is sunk until its displacement carries its weight and trimmed until its buoyancy acts through
//! the same fore-and-aft line as its weight, each by bisection ([`float`]), or held at a set trim ([`float_at`]).
//! Water held across a whole hold is unstable in trim as well as in heel (its long free surface takes all of `BM_L`),
//! so free trim runs it to one end until the floor shows. `GZ` is the horizontal distance, across the hull, from
//! the weight's line to the buoyancy's (Rawson & Tupper, *Basic Ship Theory*, 5th ed., 2001): positive rights the
//! hull, and its slope at upright is the metacentric height `GM`. A hull that cannot carry its weight fully under
//! water sinks, and one that finds no trim within half a radian founders by the bow or stern: neither floats.

use kn_hydro::HydroMesh;
use kn_hydro::wet::wet;
use kn_math::{DQuat, DVec3};
use kn_units::{CubicMeters, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared};

use crate::sounding::Compartment;

/// A hull with its dry mass, the flood water it holds and the compartments open to the sea.
#[derive(Clone, Copy, Debug)]
pub struct Ship<'a> {
    /// The hull's watertight envelope, body axes.
    pub hull: &'a HydroMesh,
    /// Its mass without flood water.
    pub mass: Kilograms,
    /// That mass's centre, body axes.
    pub centre: DVec3,
    /// Compartments holding fixed volumes of water (added weight).
    pub holding: &'a [Compartment],
    /// Compartments open to the sea (lost buoyancy), their shells in body axes.
    pub open: &'a [HydroMesh],
}

/// Where a hull floats at a heel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Floating {
    /// The hull's origin, world axes, the sea's surface at `y = 0`.
    pub position: DVec3,
    /// Its rotation: the trim about `z`, then the heel about `x`.
    pub rotation: DQuat,
    /// The trim, rad (positive raises the bow at `+x`).
    pub trim: f64,
    /// The righting arm `GZ`.
    pub righting: Meters,
    /// The water displaced, after the open compartments' loss.
    pub displacement: CubicMeters,
}

/// The heave and trim bisections' halvings: a metre's range to 10⁻¹⁵ m and half a radian to 10⁻¹² rad.
const HEAVE_HALVINGS: usize = 52;
const TRIM_HALVINGS: usize = 40;
/// The largest trim tried, rad.
const MOST_TRIM: f64 = 0.5;

/// `ship` floating free in heave and trim at `heel` (rad, about the hull's `x`) in water of `density` under
/// `gravity`; `None` if it sinks or founders.
#[must_use]
pub fn float(
    ship: &Ship<'_>,
    heel: f64,
    (density, gravity): (KilogramsPerCubicMeter, MetersPerSecondSquared),
) -> Option<Floating> {
    let water = (density, gravity);
    let lever = |trim: f64| balance(ship, heel, trim, water).map(|s| s.pitch);
    let (mut low, mut high) = (-MOST_TRIM, MOST_TRIM);
    let (at_low, at_high) = (lever(low)?, lever(high)?);
    if at_low.signum() == at_high.signum() {
        return None;
    }
    for _ in 0..TRIM_HALVINGS {
        let mid = 0.5 * (low + high);
        if lever(mid)?.signum() == at_low.signum() {
            low = mid;
        } else {
            high = mid;
        }
    }
    float_at(ship, heel, 0.5 * (low + high), water)
}

/// `ship` floating free in heave at `heel` and the set `trim` (rad), as a GZ curve at a fixed trim is taken; `None`
/// if it sinks.
#[must_use]
pub fn float_at(
    ship: &Ship<'_>,
    heel: f64,
    trim: f64,
    water: (KilogramsPerCubicMeter, MetersPerSecondSquared),
) -> Option<Floating> {
    let state = balance(ship, heel, trim, water)?;
    Some(Floating {
        position: state.position,
        rotation: state.rotation,
        trim,
        righting: Meters::new(state.roll),
        displacement: CubicMeters::new(state.volume),
    })
}

/// The hull sunk to carry its weight at `heel` and `trim`.
struct Balanced {
    position: DVec3,
    rotation: DQuat,
    volume: f64,
    /// The buoyancy's lead over the weight along the hull, m.
    pitch: f64,
    /// The buoyancy's lead over the weight across the hull, toward the low side: `GZ`, m.
    roll: f64,
}

/// `ship` at `heel` and `trim`, sunk by bisection until its displacement carries its weight; `None` if it cannot.
fn balance(
    ship: &Ship<'_>,
    heel: f64,
    trim: f64,
    water: (KilogramsPerCubicMeter, MetersPerSecondSquared),
) -> Option<Balanced> {
    let rotation = DQuat::from_rotation_z(trim) * DQuat::from_rotation_x(heel);
    let reach = ship.hull.vertices().iter().map(|v| v.length()).fold(0.0, f64::max);
    let flood: f64 = ship.holding.iter().map(|c| c.water().value()).sum();
    let mass = ship.mass.value() + water.0.value() * flood;
    let excess = |y: f64| buoyancy(ship, (DVec3::new(0.0, y, 0.0), rotation), water).0 * water.0.value() - mass;
    let (mut deep, mut dry) = (-reach, reach);
    if excess(deep) < 0.0 {
        return None;
    }
    for _ in 0..HEAVE_HALVINGS {
        let mid = 0.5 * (deep + dry);
        if excess(mid) < 0.0 {
            dry = mid;
        } else {
            deep = mid;
        }
    }
    let position = DVec3::new(0.0, 0.5 * (deep + dry), 0.0);
    let (volume, buoyant) = buoyancy(ship, (position, rotation), water);
    let weight = weight_centre(ship, (position, rotation), water.0.value(), mass);
    let along = DVec3::new(rotation.mul_vec3(DVec3::X).x, 0.0, rotation.mul_vec3(DVec3::X).z).normalize_or_zero();
    let across = along.cross(DVec3::Y);
    let lead = buoyant - weight;
    Some(Balanced { position, rotation, volume, pitch: lead.dot(along), roll: lead.dot(across) })
}

/// The volume displaced at `pose` after the open compartments' loss, and its centre.
fn buoyancy(
    ship: &Ship<'_>,
    pose: (DVec3, DQuat),
    (density, gravity): (KilogramsPerCubicMeter, MetersPerSecondSquared),
) -> (f64, DVec3) {
    let surface = |_: DVec3| Meters::new(0.0);
    let hull = wet(ship.hull, pose, (density, gravity), &surface, pose.0);
    let (mut volume, mut first) = (hull.volume.value(), hull.centre * hull.volume.value());
    for room in ship.open {
        let lost = wet(room, pose, (density, gravity), &surface, pose.0);
        volume -= lost.volume.value();
        first -= lost.centre * lost.volume.value();
    }
    (volume, if volume > 0.0 { first / volume } else { pose.0 })
}

/// The centre of the dry mass and the held water together, world axes, at `pose`.
fn weight_centre(ship: &Ship<'_>, (position, rotation): (DVec3, DQuat), density: f64, mass: f64) -> DVec3 {
    let dry = (position + rotation * ship.centre) * ship.mass.value();
    let held = ship.holding.iter().fold(DVec3::ZERO, |sum, c| {
        let sounding = c.sound((position, rotation));
        sum + sounding.centre * (density * c.water().value())
    });
    if mass > 0.0 { (dry + held) / mass } else { position }
}

#[cfg(test)]
mod tests;
