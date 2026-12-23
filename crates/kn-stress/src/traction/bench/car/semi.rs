//! A semi-trailer on its tractor's fifth wheel: three axles on their own springs and tyres, its kingpin in a plate that rocks on the
//! tractor and drags as it turns, its brakes worked by air from the tractor (`lines.rs`).
//!
//! The pair is the common 40 t one: a 4 × 2 tractor of 7.6 t and a 13.6 m trailer, 22.4 t of it on three axles 1.31 m apart whose middle one is
//! 7.7 m behind the kingpin (Council Directive 96/53/EC, annex I: 40 t, 24 t on a triaxle at 1.3 to 1.4 m, 12 m from kingpin to rear, 2.04 m
//! round its front); what it weighs empty, its load's height and its springs are estimates of the class.
//!
//! A milk tanker is the same truck with a barrel in the box's place, no baffles in it, for they cannot be washed: 24.3 t of milk fill it to
//! half, on the same axles at the same loads, and slosh (`kn_couple_machines::CarriedTank`).

use kn_couple_machines::CarriedTank;
use kn_couple_traction::{Rolled, Tyre};
use kn_math::DVec3;
use kn_physics::{BodyId, JointDesc, JointFriction, JointId, JointKind, Shape, World};
use kn_storage::tank::{self, Tank, TankSpec};
use kn_tyre::size::{Designation, Generated};
use kn_units::{CubicMeters, Meters, NewtonMeters, Newtons, Radians, Seconds};

use super::build::{AIR, Corner, Place, barred, body, lump, shaped, spun};
use super::corner::corner;
use super::design::{Design, Kind, Spring};
use super::driver::Channel;
use super::lines::Lines;
use super::towed::{Pulled, Surge};

/// What it weighs loaded, kg, and its centre behind the kingpin and over the road, m.
pub(super) const MASS: f64 = 32_400.0;
pub(super) const BEHIND: f64 = 5.32;
const HEIGHT: f64 = 2.0;
/// Its axles behind the kingpin, m.
pub(super) const AXLES: [f64; 3] = [6.39, 7.7, 9.01];
/// Its body's length, height and width, m: its nose is 1.61 m ahead of the kingpin, 2.04 m round it to a corner.
const SIZE: [f64; 3] = [13.57, 1.7, 2.5];
/// Its drag beside its tractor's, m²: the rest of the 6 m² or so of a whole artic.
const DRAG: f64 = 1.0;
/// The plate the kingpin sits in: its mass, kg, its height over the road, how far it rocks either way, rad, and the mean radius
/// its load drags at, m, greased steel on steel.
const PLATE: f64 = 150.0;
const DECK: f64 = 1.15;
const ROCKS: f64 = 0.26;
const DRAGS: [f64; 2] = [0.3, 0.12];
/// m/s².
pub(super) const GRAVITY: f64 = 9.806_65;
/// The milk, kg, and what a cubic metre of it weighs; its barrel's inside, along and through, m; and where its middle stands behind the
/// kingpin and over the road, m.
pub(super) const MILK: [f64; 2] = [24_300.0, 1_030.0];
pub(super) const BARREL: [f64; 2] = [12.4, 2.2];
pub(super) const STANDS: [f64; 2] = [5.2, 2.45];
/// How high the barrel's own steel, its legs and its chassis have their centre, m.
pub(super) const SHELL: f64 = 1.9;
/// The room the coupling fills, m: past it the trailer can strike the cab.
const ROOM: f64 = 0.8;

/// What it carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Carries {
    /// A full box.
    Goods,
    /// A barrel half full.
    Milk,
}

/// The trailer on its tractor.
pub(super) struct Semi {
    pub body: BodyId,
    tractor: BodyId,
    /// The kingpin in its plate.
    pin: JointId,
    /// Its wheels, left and right, axle by axle.
    wheels: Vec<Corner>,
    bars: Vec<Rolled>,
    channels: Vec<Channel>,
    /// What each of its brakes holds its wheel with, N·m.
    brakes: f64,
    /// Its milk.
    milk: Option<CarriedTank>,
    /// The air that works its brakes.
    pub lines: Lines,
}

/// The body on its axles, which weigh `axles` at `hubs` over the road: its mass, its centre behind the kingpin and over the road, its inertia
/// and its shape. With what it `carries` the whole stands on its axles alike.
fn stands_on(carries: Carries, (axles, hubs): (f64, f64)) -> ([f64; 3], [f64; 3], Shape) {
    let about = axles / 3.0 * AXLES.iter().sum::<f64>();
    match carries {
        Carries::Goods => {
            let own = MASS - axles;
            let [l, h, w] = SIZE;
            let inertia = [h * h + w * w, l * l + w * w, l * l + h * h].map(|s| own * s / 12.0);
            let at = [(MASS * BEHIND - about) / own, (MASS * HEIGHT - axles * hubs) / own];
            ([own, at[0], at[1]], inertia, Shape::cuboid(DVec3::new(l, h, w)))
        }
        Carries::Milk => {
            let ([milk, _], [l, d]) = (MILK, BARREL);
            let own = MASS - milk - axles;
            let (round, long) = (0.25 * d * d, l * l / 12.0 + 0.125 * d * d);
            let shell = Shape::Cylinder { half_length: Meters::new(0.5 * l), radius: Meters::new(0.5 * d) };
            let back = (MASS * BEHIND - milk * STANDS[0] - about) / own;
            ([own, back, SHELL], [round, long, long].map(|s| own * s), shell)
        }
    }
}

/// The milk in its barrel on `trailer`, whose centre stands at `behind` and `over`, at rest on a road that leans by `tilt`.
fn milk(trailer: BodyId, [behind, over]: [f64; 2], tilt: kn_math::DQuat) -> CarriedTank {
    let ([mass, dense], [l, d]) = (MILK, BARREL);
    let spec = TankSpec {
        shape: tank::Shape::Lying,
        size: DVec3::new(l, d, d),
        density: dense,
        baffles: 0,
        walls: 0,
        pickup: DVec3::new(0.0, -0.45 * d, 0.0),
    };
    let mut full = Tank::new(spec, CubicMeters::new(mass / dense));
    full.settle(tilt.inverse() * DVec3::Y * GRAVITY);
    CarriedTank::new(full, trailer, DVec3::new(behind - STANDS[0], STANDS[1] - over, 0.0))
}

/// One of its axles, as the rear axle of a vehicle whose middle is over the origin.
fn axle(x: f64) -> Design {
    let load = MASS * BEHIND / AXLES.iter().sum::<f64>();
    let springs = [Spring::Leaf([1.6, 0.09, 0.018, 1.0, 5.0]); 2];
    Design { mass: load, front: 0.0, wheelbase: -2.0 * x, track: 2.05, springs, ..Kind::Truck.design() }
}

impl Semi {
    /// It behind the tractor whose frame is `tractor`, its kingpin over `pin` along the road, both rolling as `place` has them.
    pub fn new(world: &mut World, tractor: BodyId, (carries, pin): (Carries, f64), place: &Place) -> Option<Self> {
        let still = [place.tilt * DVec3::X * place.speed, DVec3::ZERO];
        let designs = AXLES.map(|x| axle(pin - x));
        let first = designs.first()?;
        let size = Generated::from(&Designation::parse(first.tyres[1])?, None)?;
        let each = 2.0 * first.corner.iter().sum::<f64>();
        let ([own, back, height], inertia, shape) = stands_on(carries, (3.0 * each, size.free.value()));
        let centre = DVec3::new(pin - back, height, 0.0);
        let trailer = shaped(world, (own, shape), inertia, place.pose(centre), still)?;
        let milk = (carries == Carries::Milk).then(|| milk(trailer, [back, height], place.tilt));
        let deck = DVec3::new(pin, DECK, 0.0);
        let plate = body(world, (PLATE, lump(PLATE)), [8.0; 3], place.pose(deck), still)?;
        let under = world.pose(tractor)?;
        let on = under.rotation.inverse() * (place.tilt * deck - under.position);
        let limits = Some([Radians::new(-ROCKS), Radians::new(ROCKS)]);
        world
            .add_joint(tractor, plate, &JointDesc::new(JointKind::Hinge { limits }, on, DVec3::ZERO, DVec3::Z))
            .ok()?;
        let turns = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, deck - centre, DVec3::Y);
        let pin = world.add_joint(plate, trailer, &turns).ok()?;
        world.set_joint_folding(pin, Some(Meters::new(ROOM)));
        let mut wheels = Vec::new();
        let mut bars = Vec::new();
        for d in &designs {
            let from = wheels.len();
            for side in [-1.0, 1.0] {
                wheels.push(corner(world, (trailer, centre), (d, &size), (false, side), (place, None))?);
            }
            bars.push(barred(world, trailer, wheels.get(from..)?, (d.track, d.bars[1]))?);
        }
        let lines = Lines::new(wheels.len());
        let channels = vec![Channel(1.0); wheels.len()];
        Some(Self { body: trailer, tractor, pin, wheels, bars, channels, brakes: 0.0, milk, lines })
    }

    /// Works its brakes by the air in its lines with the pedal `share` of the way down, and lets each go by its anti-lock where that works
    /// (`abs`), its valves as slow to fill it again as `filling` has them, at `speed` for `dt`.
    pub fn brake(&mut self, world: &World, (share, filling): (f64, f64), (abs, speed): (bool, f64), dt: f64) {
        let _ = self.lines.step(share, dt);
        self.brakes = 0.0;
        for (n, (c, channel)) in self.wheels.iter_mut().zip(&mut self.channels).enumerate() {
            let full = self.lines.torque(n).value();
            let pass =
                if abs && full > 0.0 { channel.pass((false, filling), [spun(world, c), speed], dt) } else { 1.0 };
            c.tyre.set_brake(NewtonMeters::new(full * pass));
            self.brakes += full * pass / 6.0;
        }
    }

    /// Sets its rows for a coming step on the road `under` each tyre. False where one could not be.
    pub fn prepare<R: kn_couple_traction::Road>(&mut self, world: &mut World, under: impl Fn(&Tyre) -> R) -> bool {
        let speed = world.velocity(self.body).map_or(0.0, |v| v.0.length());
        if let (Some((v, _)), Some(pose)) = (world.velocity(self.body), world.pose(self.body)) {
            world.apply_force(self.body, v * (-0.5 * AIR * DRAG * v.length()), pose.position);
        }
        // The plate drags by what lies on it, all but what the pin itself takes.
        let [radius, mu] = DRAGS;
        let lies = world.joint_load(self.pin).map_or(0.0, |l| l.force.x.abs());
        let friction = JointFriction { torque: NewtonMeters::new(mu * radius * lies), force: Newtons::new(0.0) };
        let mut fine = world.set_joint_friction(self.pin, friction);
        for bar in &mut self.bars {
            fine &= bar.prepare(world);
        }
        if let Some(milk) = &mut self.milk {
            fine &= milk.prepare(world);
        }
        let past = (kn_units::Kelvin::STANDARD_AMBIENT, kn_units::MetersPerSecond::new(speed));
        for c in &mut self.wheels {
            let road = under(&c.tyre);
            fine &= c.tyre.prepare(world, &road) && c.sprung.prepare(world, past);
        }
        fine
    }

    /// Reads its tyres after the world's step.
    pub fn finish(&mut self, world: &World) {
        for c in &mut self.wheels {
            c.tyre.finish(world);
        }
        if let Some(milk) = &mut self.milk {
            milk.finish(world, GRAVITY, Seconds::new(world.settings().step.value()));
        }
    }

    /// Its tyres.
    pub fn tyres(&self) -> impl Iterator<Item = &Tyre> {
        self.wheels.iter().map(|w| &w.tyre)
    }

    /// How it stands to its tractor, and what each side's tyres carry.
    pub fn reading(&self, world: &World) -> Pulled {
        let mut loads = [0.0; 2];
        for pair in self.wheels.chunks(2) {
            for (sum, c) in loads.iter_mut().zip(pair) {
                *sum += c.tyre.load().value();
            }
        }
        let surge = self.milk.as_ref().map(|m| {
            let [along, across] = m.slosh().push;
            let push = along.0 + across.0;
            Surge { push: [push.x, push.z], gone: m.tank.gone() }
        });
        Pulled {
            loads,
            brakes: self.brakes,
            surge,
            air: Some(self.lines.reading()),
            ..Pulled::between(world, self.body, self.tractor)
        }
    }

    /// How near its sides come to the point `middle` of the road, m.
    pub fn clears(&self, world: &World, middle: DVec3) -> f64 {
        let Some(pose) = world.pose(self.body) else { return 0.0 };
        let at = pose.rotation.inverse() * (middle - pose.position);
        let [l, _, w] = SIZE;
        libm::hypot((at.x.abs() - 0.5 * l).max(0.0), (at.z.abs() - 0.5 * w).max(0.0))
    }
}
