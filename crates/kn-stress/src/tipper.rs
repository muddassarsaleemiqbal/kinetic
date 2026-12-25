//! A tipper's bed (`terrain.md` §6.5): on a hinge at its tail, raised at its front by a four-stage ram on a pump that the lorry's engine turns
//! ([`kn_net::fluid::Telescopic`]), with a load that hangs on or runs ([`BedLoad`]). The ram is a force between two points, which turns the hinge by its arm,
//! with no body of its own (its 200 kg beside 17 t).

use core::f64::consts::PI;

use kn_couple_terrain::{BedLoad, Floor};
use kn_math::{DQuat, DVec3};
use kn_net::fluid::{Check, HYDRAULIC_OIL, Orifice, Pump, Relief, Telescopic, Volume};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion, PortRates};
use kn_physics::{
    Assembly, BodyDesc, BodyId, Drive, JointId, JointKind, JointMotion, Material, Part, Pose, Shape, World,
};
use kn_terrain::Commit;
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Kilograms, Meters, MetersPerSecond,
    NewtonMeterSecondsPerRadian, NewtonMeters, Pascals, Radians, RadiansPerSecond, SquareMeters,
};

use crate::rig::Rig;

/// A bed: its length, its sides' height, its width and its plate, m, and how high its hinge stands.
pub(crate) const BED: [f64; 4] = [5.0, 1.1, 2.4, 6e-3];
pub(crate) const HINGE: f64 = 1.15;
/// The ram's foot on the frame and its eye on the bed's front, from the hinge with the bed down, m: ahead and up.
const FOOT: [f64; 2] = [5.05, -0.35];
const EYE: [f64; 2] = [5.05, 0.9];
/// Its plungers' diameters and the travel of each, m, the usual sizes of a front ram for such a bed.
const PLUNGERS: [f64; 4] = [0.160, 0.137, 0.115, 0.095];
const EACH: f64 = 0.95;
/// The highest it can go before the bed's stay stops it, degrees.
pub(crate) const STAY: f64 = 45.0;
/// Its pump, cm³ a turn at a speed, rpm, and what its lowering valve opens to, mm².
const PUMP: (f64, f64) = (63.0, 1_700.0);
const LOWERS: f64 = 120.0;
/// Which way the driver's lever stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) enum Lever {
    /// The pump on the ram.
    Up,
    /// Shut in.
    Hold,
    /// Open to the tank.
    Down,
}

/// The ram's length with the bed at `angle`, and how much that grows for each radian, m.
fn ram(angle: f64) -> (f64, f64) {
    let (sin, cos) = (kn_math::det::sin(angle), kn_math::det::cos(angle));
    let [ahead, up] = EYE;
    let eye = [ahead * cos - up * sin, ahead * sin + up * cos];
    let [x, y] = [eye[0] - FOOT[0], eye[1] - FOOT[1]];
    let long = kn_math::det::sqrt(x * x + y * y);
    (long, (y * eye[0] - x * eye[1]) / long.max(1e-9))
}

/// The ram's motion at a length and a rate.
fn sliding(long: f64, rate: f64) -> PortMotion {
    PortMotion::Sliding { travel: Meters::new(long - ram(0.0).0), rate: MetersPerSecond::new(rate) }
}

/// The pump's circuit, its relief valve open at so many bar.
fn circuit(relief: f64) -> (Network<f64>, Handle<Telescopic>, Handle<Pump>, Handle<Orifice>) {
    let mut oil = Network::<f64>::default();
    let tank = Node::REFERENCE;
    let [line, held] = [(); 2].map(|()| oil.node(Domain::Hydraulic));
    oil.add(Volume::new(line, CubicMeters::new(2e-4), HYDRAULIC_OIL));
    let (cc, rpm) = PUMP;
    let speed = rpm * PI / 30.0;
    let size = CubicMetersPerRadian::from_cc_per_rev(cc);
    let flow = CubicMetersPerSecond::new(size.value() * speed);
    let pump = oil.add(Pump::new(tank, line, size, 0.93, 0.05, Pascals::from_bar(relief), speed));
    oil.add(Relief::new(line, tank, Pascals::from_bar(relief), flow));
    oil.add(Check::new(line, held, Pascals::from_bar(0.5), flow).seated());
    let plungers = PLUNGERS.map(|wide| [Meters::new(wide), Meters::new(EACH)]);
    let ram = oil.add(Telescopic::new(held, &plungers, CubicMeters::new(1.5e-3), HYDRAULIC_OIL));
    let valve = oil.add(Orifice::new(held, tank, SquareMeters::new(0.0), HYDRAULIC_OIL));
    (oil, ram, pump, valve)
}

/// A bed on its ram.
#[derive(serde::Serialize, serde::Deserialize)]
pub(crate) struct Bed {
    /// Its load.
    pub load: BedLoad,
    body: BodyId,
    hinge: JointId,
    oil: Network<f64>,
    ram: Handle<Telescopic>,
    pump: Handle<Pump>,
    valve: Handle<Orifice>,
    /// The ram's length before the step under way, m, and whether that step's oil was solved.
    was: f64,
    begun: bool,
}

/// What a bed carries, how much of it, kg, its number in the terrain's commits, and what its relief valve opens at, bar.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Laden {
    pub kind: SoilKind,
    pub mass: f64,
    pub id: u32,
    pub relief: f64,
}

impl Bed {
    /// A bed down on `frame` of the collision group `group`, its hinge at `at` and its front along `turn`'s `−x`. `None` where it cannot be built.
    pub fn new(world: &mut World, (frame, group): (BodyId, u32), at: Pose, laden: Laden) -> Option<Self> {
        let [long, deep, wide, thick] = BED;
        let plate = |size: DVec3, at: DVec3| (Part::new(Shape::cuboid(size), at), Material::STEEL);
        let half = 0.5 * deep;
        let made = Assembly::of(&[
            plate(DVec3::new(long, 3.0 * thick, wide), DVec3::Y * -half),
            plate(DVec3::new(thick, deep, wide), DVec3::X * (-0.5 * long)),
            plate(DVec3::new(long, deep, thick), DVec3::Z * (-0.5 * wide)),
            plate(DVec3::new(long, deep, thick), DVec3::Z * (0.5 * wide)),
        ])?;
        let middle = at.compose(&Pose::new(DVec3::new(-0.5 * long, half, 0.0), DQuat::IDENTITY));
        let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::new(long, deep, wide)), Material::STEEL, middle);
        let bed = world.add_body(&desc).ok()?;
        if !world.reshape(bed, &made) {
            return None;
        }
        world.set_group(bed, group);
        let limits = Some([Radians::new(0.0), Radians::new(STAY.to_radians())]);
        let hinge = JointKind::Hinge { limits };
        let hinge = Rig::new(world, group).joint(hinge, frame, bed, at.position, at.rotation * DVec3::NEG_Z)?;
        // Its own centre lies low, so its floor is reckoned from where the hinge is now.
        let on_bed = world.pose(bed)?.inverse().transform_point(at.position);
        let floor = |x: f64| on_bed + DVec3::new(x, 1.5 * thick, 0.0);
        let floor = Floor { ends: [floor(-long), floor(0.0)], up: DVec3::Y, width: Meters::new(wide) };
        let mut load = BedLoad::new(laden.id, bed, group, floor)?;
        let mut soil = Ledger::new();
        if !(soil.add(laden.kind, ticks_in(Kilograms::new(laden.mass))?.0) && load.fill(world, &mut soil)) {
            return None;
        }
        let (oil, ram, pump, valve) = circuit(laden.relief);
        Some(Self { load, body: bed, hinge, oil, ram, pump, valve, was: self::ram(0.0).0, begun: false })
    }

    /// Its angle, and how fast it goes up.
    pub fn motion(&self, world: &World) -> (f64, f64) {
        match world.joint_motion(self.hinge) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => (0.0, 0.0),
        }
    }

    /// Its ram, to draw it: from the hinge, ahead and up on the frame, its foot and its eye, m; how long it is shut and each of its plungers' diameters and the travel they have, m.
    pub fn seen(&self, world: &World) -> ([[f64; 2]; 2], f64, ([f64; 4], f64)) {
        let (sin, cos) = (kn_math::det::sin(self.motion(world).0), kn_math::det::cos(self.motion(world).0));
        let [ahead, up] = EYE;
        ([FOOT, [ahead * cos - up * sin, ahead * sin + up * cos]], ram(0.0).0, (PLUNGERS, EACH))
    }

    /// The bed's body.
    pub const fn body(&self) -> BodyId {
        self.body
    }

    /// The ram's pressure, bar, which of its stages moves, and how far out it is, m.
    pub fn ram(&self) -> (f64, usize, f64) {
        let held = self.oil.get(self.ram);
        held.map_or((0.0, 0, 0.0), |r| (r.pressure().value() / 1e5, r.stage(), r.travel().value()))
    }

    /// Before a step, the lever standing at `lever`, its tailgate open unless that holds: the ram's push and its load.
    pub fn prepare(&mut self, world: &mut World, lever: Lever) {
        let (_, rpm) = PUMP;
        let turns = if lever == Lever::Up { rpm * PI / 30.0 } else { 0.0 };
        let turning = PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(turns) };
        self.oil.set_motion(self.pump, turning);
        let open = if lever == Lever::Down { LOWERS } else { 0.0 };
        if let Some(v) = self.oil.get_mut(self.valve) {
            v.set_area(SquareMeters::new(1e-6 * open));
        }
        let (angle, rate) = self.motion(world);
        let (long, arm) = ram(angle);
        self.oil.set_motion(self.ram, sliding(long, arm * rate));
        self.oil.set_rates(self.ram, PortRates::AtEnds);
        self.begun = self.oil.solve(world.settings().step).is_ok();
        self.was = long;
        if let Some(PortDrive::Force { force, damping }) = self.oil.drive(self.ram) {
            let torque = NewtonMeters::new(arm * force.value());
            let damping = NewtonMeterSecondsPerRadian::new(arm * arm * damping.value());
            world.set_joint_drive(self.hinge, Drive::Torque { torque, damping });
        }
        self.load.open(lever != Lever::Hold);
        let _ = self.load.prepare(world);
    }

    /// After it: the oil of the step just taken, at the rate the bed went on the mean, and what fell off its tail.
    pub fn finish(&mut self, world: &mut World) -> Vec<Commit> {
        if self.begun {
            let (long, _) = ram(self.motion(world).0);
            self.oil.set_motion(self.ram, sliding(long, (long - self.was) / world.settings().step.value()));
            self.oil.commit();
        }
        self.load.commits(world)
    }

    /// Its oil's state: the network's parts are saved apart ([`Network::save`]), and the rest of it by `serde`.
    pub fn oil(&self) -> Result<Vec<u8>, String> {
        self.oil.save().map_err(|e| format!("a tipper's oil: {e}"))
    }

    /// Reads [`Self::oil`]'s bytes into this bed, just read by `serde`, with the network's parts of `built`, another of the same.
    pub fn refill(&mut self, built: &mut Self, oil: &[u8]) -> Result<(), String> {
        std::mem::swap(&mut self.oil, &mut built.oil);
        self.oil.load(oil).map_err(|e| format!("a tipper's oil: {e}"))
    }
}
