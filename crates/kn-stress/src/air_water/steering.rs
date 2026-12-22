//! Rudders and the helm that turns them (`air-water-hydro.md` §5.2): each a balanced blade behind a screw, in that screw's slipstream, on the
//! lifting-line strips of `kn-aero-surface` in water, turned by a steering gear at its own speed. The helm is a proportional and derivative
//! autopilot on the heading.

use kn_aero_surface::{Section, Wing};
use kn_couple_air_water::Jet;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Pose, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians};

use super::boat::SEA;

/// Sound's speed in the sea, m/s.
const SOUND: f64 = 1_500.0;

/// A craft's steering gear.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gear {
    /// Each blade's height and chord, m.
    pub blade: (f64, f64),
    /// Hard over, rad.
    pub hard: f64,
    /// How fast it turns them, rad/s.
    pub speed: f64,
    /// The helm's gains: rudder per radian off course, and per radian a second of swing.
    pub helm: [f64; 2],
}

/// A craft's rudders, turned together.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Rudders {
    craft: BodyId,
    /// Each blade and its stock's place, the craft's own axes.
    blades: Vec<(Wing, DVec3)>,
    gear: Gear,
    /// Their angle, rad: positive turns the head to port.
    angle: f64,
    force: DVec3,
}

impl Rudders {
    /// Blades on `craft`, their stocks at `stocks` in its own axes, turned by `gear`.
    #[must_use]
    pub fn new(craft: BodyId, stocks: &[DVec3], gear: Gear) -> Self {
        let (span, chord) = gear.blade;
        let section = Section {
            lift_slope: 2.0 * core::f64::consts::PI,
            zero_lift: Radians::new(0.0),
            lift_max: 1.3,
            lift_min: -1.3,
            drag_min: 0.008,
            drag_lift: 0.01,
            moment: 0.0,
            thickness: 0.18,
            aspect: span / chord,
        };
        let wing = Wing::rectangular(Meters::new(span), Meters::new(chord), 8, section);
        Self {
            craft,
            blades: stocks.iter().map(|&at| (wing.clone(), at)).collect(),
            gear,
            angle: 0.0,
            force: DVec3::ZERO,
        }
    }

    /// Their angle, rad.
    #[must_use]
    pub const fn angle(&self) -> f64 {
        self.angle
    }

    /// The blades as boxes (size, m, and place) on their stocks, turned to their angle.
    #[must_use]
    pub fn seen(&self, world: &World) -> Vec<(DVec3, Pose)> {
        let Some(pose) = world.pose(self.craft) else { return Vec::new() };
        let (span, chord) = self.gear.blade;
        let size = DVec3::new(chord, span, 0.12 * chord);
        self.blades.iter().map(|&(_, stock)| (size, pose.compose(&Pose::new(stock, turned(self.angle))))).collect()
    }

    /// Their force on the craft, its own axes, N, at the last step.
    #[must_use]
    pub const fn force(&self) -> DVec3 {
        self.force
    }

    /// Steers for `dt` seconds with the craft's head `off` rad to starboard of its course and swinging to port at `swing` rad/s, and puts
    /// the water's force on them for the coming step: water under `surface` moving at `orbit` with the screws' `jets` in it. The strips of a
    /// blade that are out of the water feel nothing.
    pub fn steer(
        &mut self,
        world: &mut World,
        (off, swing): (f64, f64),
        surface: &impl Fn(DVec3) -> Meters,
        (orbit, jets): (DVec3, &[Jet]),
        dt: f64,
    ) {
        let Gear { hard, speed, helm, .. } = self.gear;
        let wanted = det::clamp(helm[0] * off - helm[1] * swing, -hard, hard);
        self.angle += det::clamp(wanted - self.angle, -speed * dt, speed * dt);
        self.force = DVec3::ZERO;
        let (Some(pose), Some((v, w))) = (world.pose(self.craft), world.velocity(self.craft)) else { return };
        let turn = turned(self.angle);
        let back = (pose.rotation * turn).inverse();
        for (wing, stock) in &mut self.blades {
            let water: Vec<DVec3> = wing
                .control_points()
                .map(|p| {
                    let at = pose.transform_point(*stock + turn * p);
                    if surface(at).value() <= at.y {
                        return DVec3::ZERO;
                    }
                    let wash: DVec3 = jets.iter().map(|j| j.at(at)).sum();
                    back * (orbit + wash - v - w.cross(at - pose.position))
                })
                .collect();
            let push = wing.solve(&water, KilogramsPerCubicMeter::new(SEA), MetersPerSecond::new(SOUND)).force;
            let push = turn * push;
            self.force += push;
            world.apply_force(self.craft, pose.rotation * push, pose.transform_point(*stock));
        }
    }
}

/// A blade's axes in the craft's at `angle`: the water comes at it along its own x, from ahead.
fn turned(angle: f64) -> DQuat {
    DQuat::from_rotation_y(core::f64::consts::PI - angle)
}
