//! Wind and waves from ahead (`−x`) for the boats that lie to something: what a workboat's own shape catches of the one, and one train of the other.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, World};

use super::fleet::STEPS;

/// A workboat's windage from ahead and abeam, m² of plate, and its middle from her own, m: her wheelhouse is forward.
const WINDAGE: [f64; 2] = [6.0, 17.0];
const WHEELHOUSE: DVec3 = DVec3::new(0.7, 1.1, 0.0);
/// Air's density, kg/m³, and gravity, m/s².
const AIR: f64 = 1.225;
const GRAVITY: f64 = 9.806_65;

/// A train of waves, in deep water.
#[derive(Clone, Copy, Debug)]
pub(super) struct Seas {
    /// How high they stand from trough to crest, m.
    pub(super) high: f64,
    /// How far apart they come, s.
    pub(super) period: f64,
}

impl Seas {
    /// Their wavenumber, rad/m.
    pub(super) fn wavenumber(self) -> f64 {
        let omega = core::f64::consts::TAU / self.period;
        omega * omega / GRAVITY
    }

    /// With `share` of their height, after `clock` steps, at `x`: how high the water stands, how fast it gathers speed upward and its velocity, at the surface.
    pub(super) fn at(self, clock: u32, share: f64, x: f64) -> (f64, f64, DVec3) {
        let omega = core::f64::consts::TAU / self.period;
        let phase = self.wavenumber() * x + omega * f64::from(clock) / f64::from(STEPS);
        let a = 0.5 * self.high * share;
        let (sin, cos) = (det::sin(phase), det::cos(phase));
        (a * sin, -a * omega * omega * sin, DVec3::new(-a * omega * sin, a * omega * cos, 0.0))
    }
}

/// The push of `wind` m/s from ahead on the workboat `body`, for the coming step.
pub(super) fn blow(world: &mut World, body: BodyId, wind: f64) {
    let (Some(pose), Some((v, _))) = (world.pose(body), world.velocity(body)) else { return };
    let past = pose.rotation.inverse() * (DVec3::X * -wind - v);
    let [ahead, abeam] = WINDAGE;
    let blows = DVec3::new(ahead * past.x.abs() * past.x, 0.0, abeam * past.z.abs() * past.z);
    world.apply_force(body, pose.rotation * blows * (0.5 * AIR), pose.position + pose.rotation * WHEELHOUSE);
}
