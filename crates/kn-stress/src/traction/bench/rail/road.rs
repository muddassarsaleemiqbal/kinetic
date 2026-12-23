//! A road over a railway (`world-places-validator.md` §7.1; [`kn_rail::level`]): a train sets the crossing off, its lights change and its two half barriers come down, and a car waits, or does not.
//!
//! The barriers are machines of their own ([`Barrier`]): down by their weight, up by their pumps, each held by a coil on its battery. Their booms are bodies in the road, clamped at the
//! root in a bracket that lets them go before the post breaks. The train's driver sees what stands on the crossing from 300 m off and brakes at once, and no train stops in that.

use kn_align::Piece;
use kn_couple_traction::{Coupler, Rails};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointDesc, JointFriction, JointId, JointKind, JointMotion,
    MassProperties, Material, Pose, RowSide, Shape, World,
};
use kn_rail::creep::Railhead;
use kn_rail::level::{Crossing, Finds, Lights, strikes_in};
use kn_rail::table::ContactTable;
use kn_rail_network::{EdgeEnd, EdgeId, End, Network};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, MetersPerSecond, NewtonMeters, Newtons, Seconds};

use super::stock::level;
use crate::machines::barrier::{BOOM, Barrier, Order, UP};
use crate::traction::bench::car::{Cars, Hands, Kind, Test};
use crate::traction::train::consist::couple;
use crate::traction::train::profile::{RADIUS, table};
use crate::traction::train::vehicle::{Design, LOCOMOTIVE, Laid, Vehicle, WAGON, add};

/// The railway: how far ahead of where the car sets out it crosses, how long it is before the crossing and past it, m.
const AT: f64 = 100.0;
const LINE: [f64; 2] = [1_150.0, 650.0];
/// The train's speed, m/s, the fastest the line is worked at and how many wagons it has.
const SPEED: f64 = 100.0 / 3.6;
const WAGONS: usize = 3;
/// How hard it is hauled to hold it, N per m/s.
const HAUL: f64 = 2.0e5;
/// How far off its driver sees what stands on the crossing, m, how long they take, s, and how hard the train slows, m/s².
const SEES: f64 = 300.0;
const TAKES: f64 = 1.5;
const SLOWS: f64 = 0.9;
/// How long the crossing is across the road, and how far before and past the track's middle its barriers and its stop line are, m.
const LONG: f64 = 12.0;
const GATES: f64 = 4.5;
const LINE_AT: f64 = 7.5;
/// A boom's depth and thickness, m, how high its pivot stands and how far from the lane's middle, m: its end is 0.2 m short of the road's.
const SECTION: [f64; 2] = [0.12, 0.06];
const PIVOT: [f64; 2] = [0.95, 3.0];
/// The opposite lane's middle from the car's, m.
const OPPOSITE: f64 = 3.6;
/// How stiffly the machine turns the bracket, N·m/rad and N·m·s/rad; and what moment along the road slides the boom's clamp in it, N·m, and how far before it is out, rad (estimates).
const BRACKET: (f64, f64) = (2.0e5, 5.0e3);
const CLAMP: (f64, f64) = (3.0e3, 0.2);
/// The car's speed, m/s, what it brakes with for the line, m/s², and what a full pedal does.
const TOWN: f64 = 50.0 / 3.6;
const EASES: f64 = 2.5;
const FULL: f64 = 9.0;
/// How long one that ignores the lights waits before it sets out, s: to come as the barrier is down.
const LATE: f64 = 17.0;
/// The pilot over the locomotive's front coupler: its size and mass, m and kg, and how high its middle stands.
const PILOT: ([f64; 3], f64, f64) = ([0.3, 1.0, 2.8], 800.0, 0.65);
/// How long it goes on after a collision, or after the road is open again, s.
const AFTER: f64 = 12.0;

/// What the car's driver does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Driver {
    /// Stops at the line for the lights, and goes on when they are out.
    #[default]
    Waits,
    /// Breaks down on the track.
    Stuck,
    /// Drives through the barrier.
    Ignores,
}

impl Driver {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Waits => Self::Stuck,
            Self::Stuck => Self::Ignores,
            Self::Ignores => Self::Waits,
        }
    }
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// Time, s.
    pub time: f64,
    /// The road's lights.
    pub lights: Lights,
    /// Its barriers' booms up from level, rad, the car's side first, and whether each has been broken off.
    pub booms: [(f64, bool); 2],
    /// Its battery's voltage and its charge left, 0 to 1.
    pub battery: (f64, f64),
    /// The train's speed, m/s, and how far its front is from the road's middle, m; less than nothing once it is past.
    pub train: (f64, f64),
    /// Whether its brakes are on.
    pub braking: bool,
    /// The car's speed, m/s, and how far it is from the track's middle along its road, m.
    pub car: (f64, f64),
    /// The train's speed as it struck the car, where it has, m/s.
    pub struck: Option<f64>,
    /// How many of the train's wheelsets have derailed.
    pub derailed: usize,
}

/// A barrier's boom in the road.
struct Boom {
    machine: Barrier,
    hinge: JointId,
    /// Where it swings away from its bracket.
    swing: JointId,
    row: ExternalRowId,
}

/// The crossing, the car on its road and the train on its line.
pub struct Road {
    cars: Cars,
    network: Network,
    table: ContactTable,
    line: EdgeId,
    vehicles: Vec<Vehicle>,
    couplers: Vec<Coupler>,
    long: f64,
    law: Crossing,
    booms: Vec<Boom>,
    driver: Driver,
    seen: f64,
    ended: f64,
    was: DVec3,
    reading: Reading,
}

impl Road {
    /// A car 100 m before the crossing and a train 1.1 km off it, the barriers up, each on a battery charged to `charge`. `None` if it cannot be built.
    #[must_use]
    pub fn new(driver: Driver, charge: f64) -> Option<Self> {
        let table = table()?;
        let mut cars = Cars::new(Kind::Sedan, Test::Free)?;
        let mut network = Network::new();
        let [before, past] = LINE;
        let ahead = core::f64::consts::FRAC_PI_2;
        let line = level(&mut network, (AT, -before, ahead), &[Piece::Line { length: Meters::new(before + past) }])?;
        for end in [End::Start, End::Finish] {
            network.buffer(EdgeEnd { edge: line, end });
        }
        let mut designs: Vec<Design> = vec![LOCOMOTIVE];
        designs.extend([WAGON; WAGONS]);
        let long: f64 = designs.iter().map(|d| d.length).sum();
        let (ground, world) = cars.rig();
        let lift = table.at(Meters::new(0.0)).lift.value();
        let (mut vehicles, mut front) = (Vec::new(), long + 2.0);
        for d in &designs {
            let laid = Laid { network: &network, edge: line, mid: front - 0.5 * d.length, speed: SPEED, lift };
            front -= d.length;
            let first = world.bodies().count();
            vehicles.push(add(world, d, &laid)?);
            // Its wheels stand on their rails by their own rows, and not on the road.
            let made: Vec<BodyId> = world.bodies().skip(first).collect();
            for body in made {
                world.set_group(body, 2);
                world.ignore_contacts(body, ground);
            }
        }
        let couplers = couple(world, &vehicles, &designs)?;
        pilot(world, vehicles.first()?.body)?;
        let mut booms = Vec::new();
        for (x, side) in [(AT - GATES, -1.0), (AT + GATES, 1.0)] {
            let lane = if side < 0.0 { 0.0 } else { OPPOSITE };
            booms.push(boom(world, DVec3::new(x, PIVOT[0], lane + side * PIVOT[1]), -side, charge)?);
        }
        let was = DVec3::ZERO;
        let mut road = Self {
            cars,
            network,
            table,
            line,
            vehicles,
            couplers,
            long,
            law: Crossing::default(),
            booms,
            driver,
            seen: 0.0,
            ended: 0.0,
            was,
            reading: Reading::default(),
        };
        road.read();
        Some(road)
    }

    /// What its driver does.
    #[must_use]
    pub const fn driver(&self) -> Driver {
        self.driver
    }

    /// One step. True a while after it is over.
    pub fn step(&mut self) -> bool {
        let dt = self.cars.world().settings().step.value();
        self.reading.time += dt;
        self.signals(dt);
        self.drives();
        self.hauls(dt);
        self.lay();
        let _ = self.cars.step();
        let (_, world) = self.cars.rig();
        for v in &mut self.vehicles {
            for set in &mut v.sets {
                set.finish(world);
            }
            v.finish(world);
        }
        for c in &mut self.couplers {
            c.finish(world);
        }
        self.breaks();
        self.read();
        let open = self.reading.train.1 < -self.long && self.law.lights() == Lights::Dark;
        if self.reading.struck.is_some() || (open && self.reading.car.1 > 30.0) || self.reading.train.0 < 0.1 {
            self.ended += dt;
        }
        self.ended > AFTER
    }

    /// The crossing's treadles, its sequence and its two machines.
    fn signals(&mut self, dt: f64) {
        let (_, front) = self.reading.train;
        let on = front < strikes_in(MetersPerSecond::new(SPEED), Meters::new(LONG)).value() && front > -self.long;
        let raised = self.booms.iter().all(|b| b.machine.snapped() || b.machine.reading().boom.0 > 0.99 * UP);
        // A battery too flat to light a lamp leaves none whole.
        let whole = self.booms.iter().all(|b| b.machine.reading().battery.0 > 12.0) || self.reading.time < 1.0;
        self.law.step(&Finds { train: on, next: None, raised, whole }, Seconds::new(dt));
        let order = Order { up: self.law.up(), lit: self.law.lights() != Lights::Dark };
        for b in &mut self.booms {
            b.machine.step(order);
        }
    }

    /// Turns each boom with its machine, for the coming step.
    fn lay(&mut self) {
        let (_, world) = self.cars.rig();
        let rails = Rails {
            network: &self.network,
            table: &self.table,
            head: Railhead::Dry.adhesion(),
            flange: Railhead::FlangeDry.adhesion(),
        };
        for v in &mut self.vehicles {
            let _ = v.stand(world, |_| rails);
            let _ = v.prepare(world);
        }
        for c in &mut self.couplers {
            let _ = c.prepare(world);
        }
        for b in &self.booms {
            let Some(JointMotion::Turning { angle, .. }) = world.joint_motion(b.hinge) else { continue };
            let (stiffness, damping) = BRACKET;
            let kind = ExternalKind::Compliant {
                stiffness,
                damping,
                position: angle.value() - b.machine.reading().boom.0,
                least: f64::NEG_INFINITY,
                most: f64::INFINITY,
            };
            let _ = world.set_external_row(b.row, kind);
        }
    }

    /// Breaks a boom off that something has driven into.
    fn breaks(&mut self) {
        let (_, world) = self.cars.rig();
        for b in self.booms.iter_mut().filter(|b| !b.machine.snapped()) {
            let Some(JointMotion::Turning { angle, .. }) = world.joint_motion(b.swing) else { continue };
            if angle.value().abs() > CLAMP.1 {
                let _ = world.break_joint_now(b.swing);
                b.machine.snap();
            }
        }
    }

    /// The car's driver.
    fn drives(&mut self) {
        let (speed, short) = self.reading.car;
        // Where they mean to stop: the line, on the track, or nowhere.
        let line = -LINE_AT - 0.5 * LONG_CAR;
        let to = match self.driver {
            Driver::Waits if self.law.lights() != Lights::Dark && short < line + 0.5 => Some(line),
            Driver::Stuck => Some(0.0),
            _ => None,
        };
        let waits = self.driver == Driver::Ignores && self.reading.time < LATE;
        let asked = match to {
            _ if waits => 0.0,
            Some(at) => TOWN.min(libm::sqrt(2.0 * EASES * (at - short).max(0.0))),
            None => TOWN,
        };
        let more = asked - speed;
        let brake = if asked < 0.3 { 0.5 } else { (-1.5 * more).clamp(0.0, 0.5 * FULL) / FULL };
        self.cars.hands = Hands {
            throttle: if asked < 0.3 { 0.0 } else { (0.15 * more).clamp(0.0, 0.4) },
            brake,
            ..Hands::default()
        };
        if self.reading.struck.is_some() {
            self.cars.hands = Hands::default();
        }
    }

    /// The train's driver.
    fn hauls(&mut self, dt: f64) {
        let (speed, front) = self.reading.train;
        let blocked = self.reading.car.1.abs() < 4.0;
        if blocked && front < SEES && front > 0.0 {
            self.seen += dt;
        }
        let brakes = self.seen > TAKES || self.reading.struck.is_some();
        self.reading.braking = brakes;
        if brakes {
            for (v, d) in self.vehicles.iter_mut().zip([LOCOMOTIVE, WAGON, WAGON, WAGON]) {
                let each = SLOWS * d.mass() * RADIUS / f64::from(2 * d.axles);
                v.sets.iter_mut().for_each(|s| s.set_brake(NewtonMeters::new(each)));
            }
        } else if let Some(body) = self.vehicles.first().map(|v| v.body) {
            let (_, world) = self.cars.rig();
            if let Some(pose) = world.pose(body) {
                world.apply_force(body, DVec3::Z * (HAUL * (SPEED - speed)), pose.position);
            }
        }
    }

    fn read(&mut self) {
        let world = self.cars.world();
        let r = &mut self.reading;
        if let Some(body) = self.vehicles.first().map(|v| v.body)
            && let (Some(pose), Some((v, _))) = (world.pose(body), world.velocity(body))
        {
            r.train = (v.z, -(pose.position.z + 0.5 * LOCOMOTIVE.length));
        }
        let at = self.cars.at();
        let moves = self.cars.reading().speed;
        r.car = (moves, at.x - AT);
        // A car that a train has struck goes off along the line with it.
        let dt = world.settings().step.value();
        let aside = (at - self.was).z / dt;
        if r.struck.is_none() && r.time > dt && r.train.1 < 3.0 && aside > 0.2 * r.train.0 {
            r.struck = Some(r.train.0);
        }
        self.was = at;
        r.lights = self.law.lights();
        for (shown, b) in r.booms.iter_mut().zip(&self.booms) {
            *shown = (b.machine.reading().boom.0, b.machine.snapped());
        }
        r.battery = self.booms.first().map_or((0.0, 0.0), |b| {
            let (volts, _, charge) = b.machine.reading().battery;
            (volts, charge)
        });
        r.derailed = self.vehicles.iter().flat_map(|v| &v.sets).filter(|s| s.derailed()).count();
    }

    /// What it shows.
    #[must_use]
    pub const fn reading(&self) -> Reading {
        self.reading
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.cars.world()
    }

    /// Its wheelsets' bodies, to draw their wheels.
    #[must_use]
    pub fn axles(&self) -> Vec<BodyId> {
        self.vehicles.iter().flat_map(|v| &v.sets).map(|s| s.axle().body).collect()
    }

    /// The car's wheels' bodies with each tyre's free radius and width.
    #[must_use]
    pub fn wheels(&self) -> Vec<(BodyId, [f64; 2])> {
        self.cars.wheels()
    }

    /// The railway, to draw.
    #[must_use]
    pub const fn network(&self) -> &Network {
        &self.network
    }

    /// Where each side's lights stand, how high the barrier's pivot is, and which of its amber and two reds are lit.
    #[must_use]
    pub fn lamps(&self) -> [(DVec3, [bool; 3]); 2] {
        let lit = match self.law.lights() {
            Lights::Dark => [false; 3],
            Lights::Amber => [true, false, false],
            // One side and then the other, some eighty times a minute.
            Lights::Red => {
                let left = libm::fmod(self.reading.time, 0.75) < 0.375;
                [false, left, !left]
            }
        };
        let far = OPPOSITE + PIVOT[1];
        [(-GATES, -PIVOT[1]), (GATES, far)].map(|(x, z)| (DVec3::new(AT + x, PIVOT[0], z), lit))
    }

    /// Where the car is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.cars.at()
    }

    /// The line's edge.
    #[must_use]
    pub const fn line(&self) -> EdgeId {
        self.line
    }
}

/// The car's length, m, for where its nose stops.
const LONG_CAR: f64 = 4.6;

/// The pilot plate on the locomotive's front, which throws what it meets clear of its wheels.
fn pilot(world: &mut World, body: BodyId) -> Option<()> {
    let ([l, h, w], mass, high) = PILOT;
    let ahead = 0.5 * LOCOMOTIVE.length - 0.5;
    let at = DVec3::new(ahead, high - LOCOMOTIVE.deck, 0.0);
    let pose = world.pose(body)?;
    let (v, _) = world.velocity(body)?;
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [h * h + w * w, l * l + w * w, l * l + h * h].map(|s| KilogramMetersSquared::new(mass * s / 12.0)),
        volume: Shape::cuboid(DVec3::new(l, h, w)).volume(),
    };
    let place = Pose { position: pose.transform_point(at), rotation: pose.rotation };
    let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::new(l, h, w)), Material::STEEL, place).with_mass(props);
    desc.velocity = v;
    let plate = world.add_body(&desc).ok()?;
    world.set_group(plate, 2);
    world.add_joint(body, plate, &JointDesc::new(JointKind::Fixed, at, DVec3::ZERO, DVec3::X)).ok()?;
    Some(())
}

/// A barrier at `pivot`, its boom reaching `way` across the road, up.
fn boom(world: &mut World, pivot: DVec3, way: f64, charge: f64) -> Option<Boom> {
    let post = Shape::cuboid(DVec3::new(0.3, 2.0 * PIVOT[0], 0.3));
    let foot = Pose::at(DVec3::new(pivot.x, 0.0, pivot.z - 0.2 * way));
    let post = world.add_body(&BodyDesc::fixed(post, Material::STEEL, foot)).ok()?;
    let ((long, weighs), [deep, thick]) = (BOOM, SECTION);
    let shape = Shape::cuboid(DVec3::new(thick, deep, long));
    let props = MassProperties {
        mass: Kilograms::new(weighs),
        inertia: [long * long, long * long, 0.05].map(|s| KilogramMetersSquared::new(weighs * s / 12.0)),
        volume: shape.volume(),
    };
    // Turned up about the road's own way, its far end over the post.
    let turned = DQuat::from_rotation_x(-way * UP);
    let half = DVec3::Z * (0.5 * long * way);
    let place = Pose { position: pivot + turned * half, rotation: turned };
    let body = world.add_body(&BodyDesc::dynamic(shape, Material::ALUMINIUM, place).with_mass(props)).ok()?;
    // The bracket at its root turns up with the machine, and the boom is clamped in it.
    let own = DVec3::new(0.12, 0.12, 0.12);
    let clamp = BodyDesc::dynamic(Shape::cuboid(own), Material::STEEL, Pose { position: pivot, rotation: turned });
    let clamp = world.add_body(&clamp).ok()?;
    for part in [body, clamp] {
        world.set_group(part, 3);
        world.ignore_contacts(part, post);
    }
    let hinged = |at, own, axis| JointDesc::new(JointKind::Hinge { limits: None }, at, own, axis);
    // Its angle grows as the boom goes up.
    let hinge = hinged(DVec3::new(0.0, pivot.y, 0.2 * way), DVec3::ZERO, DVec3::X * -way);
    let hinge = world.add_joint(post, clamp, &hinge).ok()?;
    let held = JointFriction { torque: NewtonMeters::new(CLAMP.0), force: Newtons::new(0.0) };
    let swing = world.add_joint(clamp, body, &hinged(DVec3::ZERO, -half, DVec3::Y).with_friction(held)).ok()?;
    let row = world
        .add_external_row(
            &[RowSide::Joint { joint: hinge, j: DVec3::X }],
            ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 },
        )
        .ok()?;
    Some(Boom { machine: Barrier::new(true, charge), hinge, swing, row })
}
