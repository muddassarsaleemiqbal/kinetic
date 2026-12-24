//! Rudders and the helm that turns them (`air-water-hydro.md` §5.2): each a balanced blade behind a screw, in that screw's slipstream, on the
//! lifting-line strips of `kn-aero-surface` in water, turned by a steering gear at its own speed. The helm is a proportional and derivative
//! autopilot on the heading.
//!
//! The water's turning of a blade about its stock (`M_stock`, §5.2) is what the gear works against. The stock stands a little ahead of the quarter chord, where a blade that is not stalled
//! carries its lift, so the load is light until it stalls and its pressure moves aft; going astern the quarter chord is at the other end, and the load is many times that. A
//! gear asked for more than it has turns slower, stops, and past its relief valve's setting the water turns the blade.

use kn_aero_surface::{Section, Wing, WingLoads};
use kn_couple_air_water::Jet;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Burden, Pose, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Radians};

use super::boat::{SEA, VISCOSITY};

/// Sound's speed in the sea, m/s.
const SOUND: f64 = 1_500.0;

/// Where the blades' stocks stand, from their leading edges, in chords, against the quarter chord their lift is reckoned at.
const STOCK: f64 = 0.18;
const QUARTER: f64 = 0.25;
/// The last share of a gear's torque, over which it slows and its relief valve opens.
const EASES: f64 = 0.1;

/// The torque, N·m, that turns a blade with `load` on it, blade axes, to a greater angle about a stock [`STOCK`] into its `chord`, m.
#[must_use]
pub(super) fn stock_torque(load: &WingLoads, chord: f64) -> f64 {
    (QUARTER - STOCK) * chord * load.force.z - load.moment.y
}

/// A craft's steering gear.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gear {
    /// Each blade's height and chord, m.
    pub blade: (f64, f64),
    /// Hard over, rad.
    pub hard: f64,
    /// How fast it turns them, rad/s.
    pub speed: f64,
    /// The most torque it turns them all with, N·m.
    pub most: f64,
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
    /// The water's torque on the stocks, N·m, towards a greater angle.
    load: f64,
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
            reynolds: 3.0e6,
        };
        let mut wing = Wing::rectangular(Meters::new(span), Meters::new(chord), 8, section);
        wing.meets(PascalSeconds::new(VISCOSITY));
        Self {
            craft,
            blades: stocks.iter().map(|&at| (wing.clone(), at)).collect(),
            gear,
            angle: 0.0,
            force: DVec3::ZERO,
            load: 0.0,
        }
    }

    /// The water's torque on their stocks at the last step, N·m, towards a greater angle, and the most their gear has.
    #[must_use]
    pub const fn load(&self) -> [f64; 2] {
        [self.load, self.gear.most]
    }

    /// Turns them for `dt` seconds towards `wanted`, rad, as far as the gear has torque for.
    fn turns(&mut self, wanted: f64, dt: f64) {
        let Gear { hard, speed, most, .. } = self.gear;
        let off = wanted - self.angle;
        let against = -self.load * off.signum();
        let has = det::clamp((most - against) / (EASES * most), 0.0, 1.0);
        let gives = det::clamp((self.load.abs() - most) / (EASES * most), 0.0, 1.0) * self.load.signum();
        let turned = det::clamp(off, -speed * has * dt, speed * has * dt) + speed * gives * dt;
        self.angle = det::clamp(self.angle + turned, -hard, hard);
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
        world: &mut impl Burden,
        (off, swing): (f64, f64),
        surface: &impl Fn(DVec3) -> Meters,
        (orbit, jets): (DVec3, &[Jet]),
        dt: f64,
    ) {
        let Gear { hard, helm, blade: (_, chord), .. } = self.gear;
        let wanted = det::clamp(helm[0] * off - helm[1] * swing, -hard, hard);
        self.turns(wanted, dt);
        (self.force, self.load) = (DVec3::ZERO, 0.0);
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
            let push = wing.solve(&water, KilogramsPerCubicMeter::new(SEA), MetersPerSecond::new(SOUND));
            self.load += stock_torque(&push, chord);
            let push = turn * push.force;
            self.force += push;
            world.apply_force(self.craft, pose.rotation * push, pose.transform_point(*stock));
        }
    }
}

/// A blade's axes in the craft's at `angle`: the water comes at it along its own x, from ahead.
fn turned(angle: f64) -> DQuat {
    DQuat::from_rotation_y(core::f64::consts::PI - angle)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A gear goes over at its speed against a light load, half as fast on its last twentieth of torque, and one asked for more is driven back.
    #[test]
    fn a_gear_overloaded_gives_way() {
        let mut world = World::new(kn_physics::Settings::default());
        let craft = world
            .add_body(&kn_physics::BodyDesc::fixed(
                kn_physics::Shape::cuboid(DVec3::ONE),
                kn_physics::Material::STEEL,
                Pose::at(DVec3::ZERO),
            ))
            .unwrap();
        let gear = Gear { blade: (1.0, 0.5), hard: 0.6, speed: 0.1, most: 1000.0, helm: [1.0, 0.0] };
        let went = |load: f64| {
            let mut r = Rudders::new(craft, &[], gear);
            (r.angle, r.load) = (0.2, load);
            r.turns(0.5, 0.5);
            r.angle - 0.2
        };
        for (load, hand) in [(0.0, 0.05), (-950.0, 0.025), (-1000.0, 0.0), (-1100.0, -0.05), (1200.0, 0.1)] {
            assert!((went(load) - hand).abs() < 1e-12, "{load}: {} for {hand}", went(load));
        }
    }

    /// By hand: at 5° in 5 m/s of sea a blade 1 m by 0.5 m, of aspect 2, has a lift slope of `2π / (1 + 2/2)` and so 1.76 kN on it, whose place 7 % of the chord
    /// behind the stock turns it back with 61 N·m; from astern it stands 57 % ahead of it, eight times as far.
    #[test]
    fn the_water_turns_a_blade_from_astern_far_harder() {
        let chord = 0.5;
        let section = Section {
            lift_slope: 2.0 * core::f64::consts::PI,
            zero_lift: Radians::new(0.0),
            lift_max: 1.3,
            lift_min: -1.3,
            drag_min: 0.008,
            drag_lift: 0.01,
            moment: 0.0,
            thickness: 0.18,
            aspect: 2.0,
            reynolds: 3.0e6,
        };
        let load = |speed: f64| {
            let mut wing = Wing::rectangular(Meters::new(1.0), Meters::new(chord), 8, section);
            wing.meets(PascalSeconds::new(VISCOSITY));
            let (sin, cos) = det::sin_cos(5.0_f64.to_radians());
            let water = vec![DVec3::new(cos, 0.0, sin) * speed; 8];
            stock_torque(&wing.solve(&water, KilogramsPerCubicMeter::new(SEA), MetersPerSecond::new(SOUND)), chord)
        };
        let [ahead, astern] = [load(5.0), load(-5.0)];
        println!("{ahead} {astern}");
        assert!((ahead.abs() / 61.0 - 1.0).abs() < 0.15, "{ahead}");
        assert!(astern * ahead < 0.0 && astern.abs() > 4.0 * ahead.abs(), "{astern}");
    }
}
