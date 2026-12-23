//! The digger's pins in their bushes: the stick's, the bucket's and the rocker's two, which the arm's load and its swinging
//! wear ([`WornPin`]) and which knock once they are loose. The boom's foot has stops of its own, and the rams' ends are balls: they do not wear here.

use kn_couple_damage::WornPin;
use kn_physics::{JointId, World};
use kn_units::{Meters, Newtons, Radians};
use kn_wear::Bush;

/// Each pin's radius and its bush's length, m, the load it works under, N, and how far it turns each way in one load of the
/// bucket, rad: estimates of the 20 t class.
const PINS: [([f64; 2], f64, f64); 4] =
    [([0.045, 0.12], 150e3, 1.2), ([0.040, 0.10], 80e3, 2.0), ([0.035, 0.08], 60e3, 1.5), ([0.035, 0.08], 80e3, 1.0)];
/// A greased pin's wear, m²/N (3e-16 is a hardened pin's on a hardened bush, kept greased: an estimate that has it reach its limit, twice its
/// clearance as new, in a season), and its radial clearance as new, m.
const WEARS: f64 = 3e-16;
const FITS: f64 = 1.5e-4;
/// A season's loads: 2,500 h of two a minute.
const LOADS: f64 = 300e3;

/// New, greased bushes on the pins `joints`: the stick's, the bucket's, the rocker's and the link's on it.
pub fn new(joints: [JointId; 4]) -> Vec<WornPin> {
    let bush =
        |[radius, long]: [f64; 2]| Bush::new(Meters::new(2.0 * radius), Meters::new(long), WEARS, Meters::new(FITS));
    joints.into_iter().zip(PINS).map(|(joint, (size, ..))| WornPin::new(joint, bush(size))).collect()
}

/// Wears each by the step `world` has just taken.
pub fn step(pins: &mut [WornPin], world: &mut World) {
    for pin in pins {
        let _ = pin.step(world);
    }
}

/// A season's work, with their grease gun left in the shed or used every day.
pub fn season(pins: &mut [WornPin], greased: bool) {
    for (pin, (_, load, turn)) in pins.iter_mut().zip(PINS) {
        pin.bush.grease = if greased { 1.0 } else { 0.0 };
        let _ = pin.bush.turn(Newtons::new(load), Radians::new(2.0 * turn * LOADS));
    }
}
