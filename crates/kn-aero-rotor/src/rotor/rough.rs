//! The vortex ring state's roughness (§4.5): the wake recirculating through the disc makes the thrust and the hub's
//! moments unsteady at 1–3 Hz, which shakes the airframe and is the pilot's cue to fly out. The model is a
//! deterministic narrowband signal on the thrust and the two hub moments, each the mean of three sines in that band at
//! fixed incommensurate frequencies and phases, scaled by how deep the rotor sits in the ring ([`crate::wake::depth`])
//! and by its mean thrust. Its size is chosen, not measured (decision §280): at full depth the thrust swings by up to
//! 15 % of its mean and the thrust's centre wanders by up to 3 % of the radius, for the AERO-08 Gate to judge by feel.

use core::f64::consts::TAU;

use kn_math::{DVec3, det};

/// The thrust's swing at full depth, over its mean.
pub(super) const THRUST: f64 = 0.15;
/// How far the thrust's centre wanders at full depth, over the radius.
pub(super) const MOMENT: f64 = 0.03;

/// Each axis's three frequencies, Hz, and phases, rad: thrust, then the moments about `x` and `y`.
const BANDS: [[(f64, f64); 3]; 3] = [
    [(1.13, 0.0), (1.71, 2.1), (2.63, 4.4)],
    [(1.29, 1.0), (1.97, 3.7), (2.83, 5.3)],
    [(1.07, 2.6), (2.17, 0.4), (2.91, 3.1)],
];

/// The signal of one axis at `time`, s: the mean of its three sines, within ±1.
fn signal(band: &[(f64, f64); 3], time: f64) -> f64 {
    band.iter().map(|&(f, p)| det::sin(TAU * f * time + p)).sum::<f64>() / 3.0
}

/// The roughness to add at `time`, s, to a rotor of `radius`, m, making `thrust`, N, at `depth` in the ring: a force
/// along `z` and a moment in the disc's plane, hub axes.
pub(super) fn roughness(time: f64, depth: f64, thrust: f64, radius: f64) -> (DVec3, DVec3) {
    let [z, x, y] = BANDS.map(|band| signal(&band, time));
    let size = depth * det::max(thrust, 0.0);
    (DVec3::Z * size * THRUST * z, DVec3::new(x, y, 0.0) * size * MOMENT * radius)
}
