//! A crash sled (UN ECE R16's and R94's test): two cabs side by side on rails, driven off and stopped as a car's front stops it against a wall, each with
//! somebody on its seat. One has a belt and an airbag as asked; the other has nothing.
//!
//! Since §1322 the belt runs off its own reel: free before the crash, locked on the cab's 0.45 g, and with the
//! pretensioner fired by the bag's own controller where there is a bag.
//!
//! The stop is a half sine of 100 ms at any speed, as a front that crushes like a spring gives (22 g at 50 km/h). The occupant is one rigid body
//! (`person-motion-interaction.md` §3.1, step 6), their belt PER-06's ([`belt`](kn_couple_person::belt)), the bag's controller on the cab's own deceleration
//! ([`airbag`](kn_couple_person::airbag)). What each of them went through is read off their own body.

use kn_couple_person::airbag::{Airbag, AirbagSpec, CrashSensor, cushion};
use kn_couple_person::belt::{Belt, buckle};
use kn_couple_person::column::{Column, ColumnSpec};
use kn_math::{DVec3, det};
use kn_person::body::hic15;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, Seconds};

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.806_65;
/// When the stop begins and how long it lasts, s.
const STOPS: (f64, f64) = (0.5, 0.1);
/// A cab's floor: its size, m, and mass, kg.
const FLOOR: DVec3 = DVec3::new(2.0, 0.3, 1.0);
const CAB: f64 = 1_400.0;
/// Its cushion, its backrest and its dash: each its size and its middle from the floor's; and their mass.
const TRIM: [(DVec3, DVec3); 3] = [
    (DVec3::new(0.5, 0.1, 0.5), DVec3::new(0.0, 0.20, 0.0)),
    (DVec3::new(0.1, 0.7, 0.5), DVec3::new(-0.30, 0.60, 0.0)),
    (DVec3::new(0.1, 0.4, 0.8), DVec3::new(0.65, 0.70, 0.0)),
];
const TRIMS: f64 = 30.0;
/// Who sits there: size, m, mass, kg, and their middle from the floor's as they sit.
const SEATED: (DVec3, f64, DVec3) = (DVec3::new(0.35, 0.8, 0.45), 75.0, DVec3::new(-0.06, 0.652, 0.0));
/// The airbag's housing on the dash's face.
const HOUSING: DVec3 = DVec3::new(0.60, 0.70, 0.0);
/// A steering wheel's hub from the floor's middle, and the way its column runs down from it: 25° under level.
const HUB: DVec3 = DVec3::new(0.41, 0.66, 0.0);
const DOWN: DVec3 = DVec3::new(0.906_308, -0.422_618, 0.0);
/// The cabs' lines, z.
const LINES: [f64; 2] = [-0.9, 0.9];

/// The steering wheel before them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Wheel {
    /// None: a passenger's place, the bag in the dash.
    #[default]
    None,
    /// On a column that folds, the bag in its boss.
    Folds,
    /// On a solid shaft, as cars had until about 1967.
    Solid,
}

impl Wheel {
    /// The next.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::None => Self::Folds,
            Self::Folds => Self::Solid,
            Self::Solid => Self::None,
        }
    }
}

/// What came of one of them.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rider {
    /// Whether they are belted, and have a bag.
    pub has: (bool, bool),
    /// How far forward they have been thrown, m, and whether they struck the dash.
    pub forward: f64,
    /// Whether they struck the dash.
    pub struck: bool,
    /// The head injury criterion over 15 ms so far (700 is the most a test allows).
    pub hic: f64,
    /// The hardest deceleration over any two steps, 8 ms, g. A blow that a step ends in the middle of is met half in it
    /// and half in the next, whichever way it falls: one step alone read the same blow 102 g or 70.
    pub peak: f64,
    /// The reel: whether it locked, the webbing that paid out after it did, mm, and whether the pretensioner fired.
    pub reel: (bool, f64, bool),
    /// The belt's most force in either webbing, kN.
    pub webbing: f64,
    /// The bag's pressure now, kPa, and whether it is spent.
    pub bag: (f64, bool),
    /// How far their steering column has folded, m.
    pub folded: f64,
}

struct Seat {
    cab: BodyId,
    dash: BodyId,
    occupant: BodyId,
    belt: Option<Belt>,
    bag: Option<(Airbag, CrashSensor)>,
    column: Option<Column>,
    /// The cab's and the occupant's forward speeds at the last step, m/s.
    last: [f64; 2],
    felt: Vec<f64>,
    reads: Rider,
}

/// The sled.
pub struct Sled {
    world: World,
    seats: Vec<Seat>,
    speed: f64,
    time: f64,
}

fn block(world: &mut World, (size, mass): (DVec3, f64), at: DVec3, material: Material, speed: f64) -> Option<BodyId> {
    let i = |a: f64, b: f64| KilogramMetersSquared::new(mass * (a * a + b * b) / 12.0);
    let own = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [i(size.y, size.z), i(size.x, size.z), i(size.x, size.y)],
        volume: CubicMeters::new(size.x * size.y * size.z),
    };
    let mut desc = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::at(at)).with_mass(own);
    desc.velocity = DVec3::X * speed;
    world.add_body(&desc).ok()
}

impl Seat {
    fn new(world: &mut World, (z, speed): (f64, f64), (belted, bagged): (bool, bool), wheel: Wheel) -> Option<Self> {
        let slick = Material { friction: 0.0, ..Material::STEEL };
        let trim = Material { friction: 0.5, ..Material::RUBBER };
        let middle = DVec3::new(0.0, 0.5 * FLOOR.y, z);
        let cab = block(world, (FLOOR, CAB), middle, slick, speed)?;
        let mut fixed = [cab; 3];
        for (slot, (size, at)) in fixed.iter_mut().zip(TRIM) {
            *slot = block(world, (size, TRIMS), middle + at, trim, speed)?;
            world.add_joint(cab, *slot, &JointDesc::new(JointKind::Fixed, at, DVec3::ZERO, DVec3::X)).ok()?;
        }
        let [_, _, dash] = fixed;
        let (size, mass, sits) = SEATED;
        let at = middle + sits;
        let occupant = block(world, (size, mass), at, trim, speed)?;
        let belt = if belted {
            let on = (at + DVec3::new(0.1, -0.3, 0.0), at + DVec3::new(0.1, 0.25, 0.0));
            Some(buckle(world, occupant, cab, on, DVec3::X).ok()?)
        } else {
            None
        };
        let folds = (wheel == Wheel::Folds).then_some(ColumnSpec::CAR);
        let column = match wheel {
            Wheel::None => None,
            _ => Some(Column::new(world, cab, (middle + HUB, DOWN), folds).ok()?),
        };
        let bag = bagged.then(|| (Airbag::new(AirbagSpec::DRIVER), CrashSensor::default()));
        let reads = Rider { has: (belted, bagged), ..Rider::default() };
        Some(Self { cab, dash, occupant, belt, bag, column, last: [speed; 2], felt: Vec::new(), reads })
    }

    fn forward(&self, world: &World) -> f64 {
        let x = |b: BodyId| world.pose(b).map_or(0.0, |p| p.position.x);
        x(self.occupant) - x(self.cab) - SEATED.2.x
    }

    /// Before the world's step: its brakes at `slows`, m/s², its belt's reel and its bag.
    fn stop(&mut self, world: &mut World, slows: f64) {
        let at = world.pose(self.cab).map_or(DVec3::ZERO, |p| p.position);
        world.apply_force(self.cab, DVec3::NEG_X * ((CAB + 3.0 * TRIMS) * slows), at);
        let now = world.velocity(self.cab).map_or(0.0, |v| v.0.x);
        let [was, _] = self.last;
        let dt = Seconds::new(DT);
        // The reel sees the cab's own slowing, and the pretensioner is wired to the bag's own controller.
        let firing = self.bag.is_some_and(|(_, sensor)| sensor.fired());
        if let Some(belt) = &mut self.belt {
            if firing {
                belt.fire();
            }
            belt.step(world, (was - now) / DT, dt);
        }
        if let Some((bag, sensor)) = &mut self.bag {
            if sensor.feel((was - now) / DT, dt) {
                bag.fire();
            }
            let front = DVec3::X * (0.5 * SEATED.0.x);
            let housing = self.column.map_or((self.cab, HOUSING), |c| (c.wheel, DVec3::NEG_X * 0.025));
            cushion(world, bag, housing, (self.occupant, front), dt);
        }
        let [cab, _] = &mut self.last;
        *cab = now;
    }

    /// After it: what the occupant went through.
    fn read(&mut self, world: &World) {
        let now = world.velocity(self.occupant).map_or(0.0, |v| v.0.x);
        let [_, was] = &mut self.last;
        let felt = (now - *was).abs() / DT / G;
        *was = now;
        let before = self.felt.last().copied().unwrap_or(0.0);
        self.felt.push(felt);
        let mut touches = Vec::new();
        world.touches(self.occupant, &mut touches);
        let forward = self.forward(world);
        let webbing = self.belt.map_or(0.0, |b| b.forces(world).iter().fold(0.0_f64, |m, f| m.max(f.abs())));
        let r = &mut self.reads;
        r.forward = r.forward.max(forward);
        r.struck |= touches.iter().any(|t| t.other == self.dash);
        r.peak = r.peak.max(0.5 * (before + felt));
        r.webbing = r.webbing.max(1e-3 * webbing);
        r.hic = hic15(&self.felt, Seconds::new(DT));
        r.folded = self.column.map_or(0.0, |c| c.folded(world).value());
        r.bag = self.bag.map_or((0.0, false), |(b, _)| (1e-3 * b.over(), b.spent()));
        r.reel = self.belt.map_or((false, 0.0, false), |b| (b.locked, 1e3 * b.slipped, b.fired));
    }
}

impl Sled {
    /// The sled at `kmh`, the first cab's occupant with a belt and an airbag as asked, the second's with neither. `None` if a body cannot be built.
    #[must_use]
    pub fn new(kmh: f64, has: (bool, bool)) -> Option<Self> {
        Self::behind(kmh, has, Wheel::None)
    }

    /// The same, each behind a steering wheel as `wheel` says.
    #[must_use]
    pub fn behind(kmh: f64, has: (bool, bool), wheel: Wheel) -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let slick = Material { friction: 0.0, ..Material::STEEL };
        let rails = Shape::cuboid(DVec3::new(120.0, 1.0, 6.0));
        world.add_body(&BodyDesc::fixed(rails, slick, Pose::at(DVec3::new(40.0, -0.5, 0.0)))).ok()?;
        let speed = kmh / 3.6;
        let mut seats = Vec::with_capacity(2);
        for (z, has) in LINES.into_iter().zip([has, (false, false)]) {
            seats.push(Seat::new(&mut world, (z, speed), has, wheel)?);
        }
        Some(Self { world, seats, speed, time: 0.0 })
    }

    /// The world, to read.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The time since it was let go, s, its stop's start, and its speed, m/s.
    #[must_use]
    pub const fn clock(&self) -> (f64, f64, f64) {
        (self.time, STOPS.0, self.speed)
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (from, long) = STOPS;
        let t = self.time - from;
        let peak = core::f64::consts::PI * self.speed / (2.0 * long);
        let slows = if (0.0..long).contains(&t) { peak * det::sin(core::f64::consts::PI * t / long) } else { 0.0 };
        for seat in &mut self.seats {
            seat.stop(&mut self.world, slows);
        }
        self.world.step();
        self.time += DT;
        if self.time < from + 2.0 {
            self.seats.iter_mut().for_each(|s| s.read(&self.world));
        }
    }

    /// One 60 fps frame of four steps.
    pub fn frame(&mut self) {
        (0..4).for_each(|_| self.step());
    }

    /// What came of the two, the one in the first cab first.
    pub fn riders(&self) -> impl Iterator<Item = &Rider> {
        self.seats.iter().map(|s| &s.reads)
    }

    /// The bags that stand out, as boxes: each its size, m, and its place.
    #[must_use]
    pub fn bags(&self) -> Vec<(DVec3, Pose)> {
        self.seats
            .iter()
            .filter_map(|s| {
                let (bag, _) = s.bag?;
                if let Some(c) = s.column {
                    let (wheel, out) = (self.world.pose(c.wheel)?, bag.stands_out().value());
                    let at = wheel.transform_point(DVec3::NEG_X * (0.025 + 0.5 * out));
                    return (out > 0.02).then(|| (DVec3::new(out, 0.45, 0.45), Pose::new(at, wheel.rotation)));
                }
                let cab = self.world.pose(s.cab)?;
                let gap = HOUSING.x - SEATED.2.x - 0.5 * SEATED.0.x - s.forward(&self.world);
                let out = bag.stands_out().value().min(gap.max(0.02));
                let at = HOUSING - DVec3::X * (0.5 * out);
                (out > 0.02).then(|| (DVec3::new(out, 0.45, 0.45), Pose::new(cab.transform_point(at), cab.rotation)))
            })
            .collect()
    }

    /// Its occupants' most forward place before the dash, m.
    #[must_use]
    pub const fn room() -> Meters {
        Meters::new(0.60 - SEATED.2.x - 0.5 * SEATED.0.x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// At 50 km/h, 22 g: whoever has nothing strikes the dash past what a test allows (HIC 700); a belt alone brings them
    /// down to a tenth of that head injury, though its reel's own slack and the 25 mm the regulation lets it pay out leave
    /// them just brushing the dash; an airbag alone lets them down on it under a quarter of bare; and with both, the
    /// pretensioner firing with the bag takes 100 mm of webbing in, and they stop short of the dash.
    #[test]
    fn a_belt_and_a_bag_at_fifty() {
        let run = |has| {
            let mut s = Sled::new(50.0, has).unwrap();
            (0..480).for_each(|_| s.step());
            let r: Vec<Rider> = s.riders().copied().collect();
            println!("{:.3?}", r[0]);
            (r[0], r[1])
        };
        let (belt, bare) = run((true, false));
        let (bag, _) = run((false, true));
        let (both, _) = run((true, true));
        println!("bare {bare:.3?}");
        assert!(bare.struck && bare.hic > 700.0);
        assert!(bag.hic < 0.25 * bare.hic && bag.bag.1);
        assert!(!both.struck && both.forward <= belt.forward && both.hic < 300.0);
        // The reel locks on the cab's own slowing, lets out no more than the 25 mm the regulation allows, and with a bag
        // wired to it the pretensioner fires with the bag and takes the slack out before the webbing is loaded.
        println!("belt alone: reel {:?}; with a bag: {:?}", belt.reel, both.reel);
        assert!(belt.reel.0 && belt.reel.1 <= 25.0 + 1e-9 && !belt.reel.2);
        assert!(both.reel.0 && both.reel.2 && both.forward <= belt.forward);
    }

    /// On a wheel, with no bag: at 30 km/h without a belt, and at 50 with one, whose limiter lets the chest reach it, a column that folds costs well under half the head
    /// injury a solid shaft does. At 50 without a belt it is folded to its end, and the dash is next.
    #[test]
    fn a_column_that_folds_spares_who_is_thrown_on_it() {
        let run = |kmh, belted, wheel| {
            let mut s = Sled::behind(kmh, (belted, false), wheel).unwrap();
            (0..480).for_each(|_| s.step());
            *s.riders().next().unwrap()
        };
        for (kmh, belted) in [(30.0, false), (50.0, true)] {
            let [folds, solid] = [Wheel::Folds, Wheel::Solid].map(|w| run(kmh, belted, w));
            println!("{kmh} km/h, belt {belted}: {folds:.3?}, solid {solid:.3?}");
            assert!(folds.hic < 0.5 * solid.hic && folds.peak < 0.7 * solid.peak);
            assert!((0.02..0.14).contains(&folds.folded) && solid.folded == 0.0);
        }
        let bare = run(50.0, false, Wheel::Folds);
        assert!(bare.folded > 0.149 && bare.struck, "{bare:?}");
    }

    /// At 10 km/h, 4.4 g, the bag stays where it is.
    #[test]
    fn a_bump_does_not_fire_it() {
        let mut s = Sled::new(10.0, (true, true)).unwrap();
        (0..480).for_each(|_| s.step());
        assert!(!s.riders().next().unwrap().bag.1);
    }
}
