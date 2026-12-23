//! Bench 8's tipper: an 18 t lorry parked across a slope that puts its bed up (`terrain.md` §6.5: "the moving centre of mass of the sliding load drives
//! the real rollover hazard of tipping on a slope").
//!
//! The lorry is the bench's truck without its body: a frame and a cab on four leaf springs and its tyres. The bed is the tipper's (`crate::tipper`), its load
//! hanging on or running. As the bed goes up its load goes up with it, and across the slope: the low side's springs and tyres give, which leans the lorry
//! further, and past where they hold it, over it goes. A load that runs is out before the bed is high. Nothing here says when it falls.

use kn_couple_traction::Plane;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, World};
use kn_terrain_soil::SoilKind;
use kn_units::Radians;

use super::build::Car;
use super::design::{Design, Kind};
use crate::tipper::{Bed, HINGE, Laden, Lever};

/// What the lorry weighs without its bed, kg, how high that lies, m, and how much of it stands on its front axle.
const BARE: [f64; 3] = [6_300.0, 0.95, 0.66];
/// Its frame and cab, m.
const SIZE: [f64; 3] = [7.6, 0.6, 0.9];
/// How far behind its rear axle its bed's hinge is, m.
const BEHIND: f64 = 0.9;
/// What it carries, kg.
const LOAD: f64 = 10_000.0;
/// It settles for this long, s, and the driver holds the bed up for as long.
const SETTLES: f64 = 4.0;
/// It has gone over past this lean, rad, and lies there for so long before it is set up again, s.
const OVER: f64 = 0.8;
const LIES: f64 = 4.0;

/// How it is parked and loaded.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Parked {
    /// The slope across it, rad, its right side the low one.
    pub slope: f64,
    /// Whether its load is dry sand, which runs, or wet clay, which hangs on.
    pub runs: bool,
}

/// What it does.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tipped {
    /// Time since it was set down, s.
    pub time: f64,
    /// The bed's angle, rad.
    pub bed: f64,
    /// How far the lorry leans down the slope from standing square on it, rad.
    pub lean: f64,
    /// What stands on its low wheels and on its high ones, N.
    pub loads: [f64; 2],
    /// What is left in its bed, kg.
    pub left: f64,
    /// Whether it has gone over.
    pub over: bool,
}

/// Its ram: its foot and its eye in the frame's own axes, m from its middle; how long it is shut, its plungers' diameters and how far each comes out, m.
#[derive(Clone, Copy, Debug)]
pub struct Ram {
    /// Foot, then eye.
    pub ends: [DVec3; 2],
    /// Its length when it is shut.
    pub shut: f64,
    /// Widest first.
    pub plungers: [f64; 4],
    /// Each one's travel.
    pub each: f64,
}

/// What the tipper is drawn from.
#[derive(Clone, Copy, Debug)]
pub struct Seen {
    /// Its frame's body.
    pub frame: BodyId,
    /// How high the middle of that stands over the ground, m.
    pub stands: f64,
    /// Its bed's hinge from there, m.
    pub hinge: DVec3,
    /// Its bed's body.
    pub bed: BodyId,
    /// Its ram.
    pub ram: Ram,
    /// Its load while it lies in the bed: its middle there, how it is turned, and its size, m.
    pub load: Option<(DVec3, DQuat, DVec3)>,
}

/// The tipper on its slope.
pub struct Tipper {
    parked: Parked,
    car: Car,
    bed: Bed,
    lever: Lever,
    /// Where its frame's middle was built, from the ground under the middle of its wheels, m.
    built: DVec3,
    /// How long the bed has stood still, s, and since it fell.
    stood: f64,
    fell: f64,
    reading: Tipped,
}

impl Tipper {
    /// The tipper as `parked`. `None` if it cannot be built.
    #[must_use]
    pub fn new(parked: Parked) -> Option<Self> {
        let truck = Kind::Truck.design();
        let [mass, height, front] = BARE;
        let made_for = Some([truck.mass, truck.front]);
        let bare = Design { mass, height, front, size: SIZE, made_for, ..truck };
        // Its right is +z, the low side.
        let tilt = DQuat::from_rotation_x(parked.slope);
        let mut car = Car::new(bare, (tilt, None), 0.0)?;
        // The bed's front is its own −x, the lorry's ahead.
        let hinge = DVec3::new(-0.5 * bare.wheelbase - BEHIND, HINGE, 0.0);
        let at = Pose::new(tilt * hinge, tilt * DQuat::from_xyzw(0.0, 1.0, 0.0, 0.0));
        let kind = if parked.runs { SoilKind::Sand } else { SoilKind::Clay };
        let bed = Bed::new(&mut car.world, (car.body, 1), at, Laden { kind, mass: LOAD, id: 0, relief: 150.0 })?;
        let built = tilt.inverse() * car.world.pose(car.body)?.position;
        Some(Self { built, parked, car, bed, lever: Lever::Hold, stood: 0.0, fell: 0.0, reading: Tipped::default() })
    }

    /// How it is parked.
    #[must_use]
    pub const fn parked(&self) -> Parked {
        self.parked
    }

    /// Its world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.car.world
    }

    /// Its wheels' bodies with each tyre's free radius and width, to draw them.
    #[must_use]
    pub fn wheels(&self) -> Vec<(kn_physics::BodyId, [f64; 2])> {
        let size = |t: &kn_couple_traction::Tyre| [t.size().free.value(), t.size().width.value()];
        self.car.corners.iter().map(|c| (c.tyre.wheel(), size(&c.tyre))).collect()
    }

    /// What it is drawn from.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let ([foot, eye], shut, (plungers, each)) = self.bed.seen(&self.car.world);
        let hinge = DVec3::new(-0.5 * self.car.design.wheelbase - BEHIND, HINGE, 0.0);
        let up = |[ahead, up]: [f64; 2]| hinge + DVec3::new(ahead, up, 0.0) - self.built;
        let ram = Ram { ends: [up(foot), up(eye)], shut, plungers, each };
        let load = self.bed.load.lies();
        Seen { frame: self.car.body, stands: self.built.y, hinge: hinge - self.built, bed: self.bed.body(), ram, load }
    }

    /// Where it is.
    #[must_use]
    pub fn at(&self) -> DVec3 {
        self.car.pose().position
    }

    /// What it reads.
    #[must_use]
    pub const fn reading(&self) -> Tipped {
        self.reading
    }

    /// The ram's pressure, bar, and which of its stages moves.
    #[must_use]
    pub fn ram(&self) -> (f64, usize) {
        let (bar, stage, _) = self.bed.ram();
        (bar, stage)
    }

    /// One step. True once it has been up and down again, or has lain there.
    pub fn step(&mut self) -> bool {
        let dt = self.car.world.settings().step.value();
        let r = &mut self.reading;
        r.time += dt;
        let (angle, rate) = self.bed.motion(&self.car.world);
        self.stood = if rate.abs() < 3e-3 { self.stood + dt } else { 0.0 };
        self.lever = match self.lever {
            Lever::Hold if r.time > SETTLES && r.time < 2.0 * SETTLES => {
                self.stood = 0.0;
                Lever::Up
            }
            Lever::Up if self.stood > SETTLES => Lever::Down,
            same => same,
        };
        let done = self.lever == Lever::Down && self.stood > SETTLES && angle < 0.02;
        for c in &mut self.car.corners {
            c.tyre.set_brake(kn_units::NewtonMeters::new(30e3));
        }
        self.bed.prepare(&mut self.car.world, self.lever);
        let mut road = Plane::slope(Radians::new(0.0));
        road.road.normal = DQuat::from_rotation_x(self.parked.slope) * DVec3::Y;
        let _ = self.car.step(|_| road);
        // What runs off is out of the lab.
        let _ = self.bed.finish(&mut self.car.world);
        let r = &mut self.reading;
        r.bed = angle;
        let up = self.car.pose().rotation * DVec3::Y;
        let square = road.road.normal;
        r.lean = kn_math::det::atan2(square.cross(up).dot(DVec3::X), square.dot(up));
        let load = |n: usize| self.car.corners.get(n).map_or(0.0, |c| c.tyre.load().value());
        r.loads = [load(1) + load(3), load(0) + load(2)];
        r.left = self.bed.load.soil().mass().value();
        r.over |= r.lean.abs() > OVER;
        if r.over {
            self.fell += dt;
        }
        done || self.fell > LIES
    }
}
