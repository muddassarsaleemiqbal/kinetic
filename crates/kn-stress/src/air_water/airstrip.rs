//! Bench 2's aeroplane: AW5's light single comes down on a level runway (`air-water.md` §8.2): as it should, with its shimmy damper
//! worn out, with its nose leg folding under it as the nose comes down, or dropped on so hard that its legs bend.
//!
//! None of them is played. The nosewheel swings by its tyre's own lag (`kn_tyre::castor`), its damper stops that or does not, and an
//! aeroplane with no nose leg puts its propeller into the runway, which breaks its blades and jolts its crank (`kn_couple_air_water::crank`), and steel past its yield stays bent.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::Kelvin;

use super::aircraft::{Aircraft, CRANK};
use super::airframe::Parts;
use super::boat::GRAVITY;
use super::pilot::{Course, Pilot, STANDS, Sortie};
use super::ridge::Ridge;
use super::seen::Seen;

/// The height its wheels start at, m, and the wind it lands into, m/s.
const START: (f64, f64) = (8.0, 4.0);
/// The runway's box, m: from 100 m behind where it starts.
const RUNWAY: DVec3 = DVec3::new(1_000.0, 1.0, 24.0);
/// The height, m, and the sink, m/s, it is dropped on from: some twice what CS 23.473 has its legs take.
const DROPS: (f64, f64) = (1.0, 6.0);
/// What is left of a worn-out damper.
const WORN: f64 = 0.05;

/// When its elevator's cable parts, s; and a day in the far north, °C.
const PARTS: f64 = 1.0;
const FREEZING: f64 = -40.0;

/// How it comes down.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Arrival {
    /// As it should.
    #[default]
    Sound,
    /// With its nosewheel's shimmy damper worn out.
    Worn,
    /// With a nose leg that gives way as the nose comes down on it.
    Folds,
    /// Dropped on from too high, stalled: [`DROPS`].
    Dropped,
    /// With the cable that pulls its elevator up parted on the way down.
    Cut,
    /// As it should, on a day so cold that its control cables hang loose.
    Cold,
}

/// How it rolls.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rolling {
    /// Its speed over the runway, m/s.
    pub speed: f64,
    /// Its wheels' height, m.
    pub height: f64,
    /// Its nose's angle over the horizon, rad.
    pub nose: f64,
    /// How far its nosewheel is turned to port, rad, and the most it has been in the last half second.
    pub wheel: [f64; 2],
    /// The load on its nosewheel, N.
    pub load: f64,
    /// How far its main legs are bent for good, m.
    pub bent: [f64; 2],
    /// Its propeller's speed, rad/s.
    pub propeller: f64,
    /// Its elevator's angle, rad, down positive, and what the cables that pull it up and down carry, N.
    pub elevator: (f64, [f64; 2]),
    /// The blows its blades have struck, the most any twisted the crank, over what parts it, and whether it has parted.
    pub struck: (u32, f64, bool),
}

/// The bench.
pub struct Airstrip {
    /// How it comes down.
    pub arrival: Arrival,
    world: World,
    craft: Option<Aircraft>,
    ridge: Ridge,
    now: f64,
    /// The most the nosewheel has turned in this half second and the last.
    most: [f64; 2],
}

impl Default for Airstrip {
    fn default() -> Self {
        Self::new(Arrival::Sound)
    }
}

impl Airstrip {
    /// The aeroplane over the runway's end, to come down as `arrival` says.
    #[must_use]
    pub fn new(arrival: Arrival) -> Self {
        let mut world =
            World::new(kn_physics::Settings { gravity: DVec3::Y * -GRAVITY, ..kn_physics::Settings::default() });
        // The ridge a hundred kilometres off, so that the runway is level and its wind steady.
        let far = Ridge { origin: DVec3::X * 1.0e5, wind: DVec3::X * -START.1 };
        let ridge = Ridge { origin: DVec3::new(1.0e5, -far.ground(0.0), 0.0), ..far };
        let slab = Pose::at(DVec3::new(RUNWAY.x / 2.0 - 100.0, -RUNWAY.y / 2.0, 0.0));
        let _ = world.add_body(&BodyDesc::fixed(Shape::cuboid(RUNWAY), Material::CONCRETE, slab));
        let (high, sinks) = if arrival == Arrival::Dropped { DROPS } else { (START.0, 0.0) };
        let at = DVec3::Y * (high + STANDS);
        let pilot = Pilot::new(Sortie::Landing { course: Course { at, along: DVec3::X }, start: at.y });
        let pose = Pose::new(at, DQuat::from_rotation_z(0.03));
        let parts = Parts::add(&mut world, pose, DVec3::new(pilot.speed(), -sinks, 0.0) + ridge.wind(at), 1);
        let mut craft = parts.map(|parts| Aircraft::new(&world, parts, pilot));
        if let (Arrival::Worn, Some(craft)) = (arrival, &mut craft) {
            craft.wear_damper(WORN);
        }
        if let Some(craft) = &mut craft {
            craft.rig();
            craft.warm = if arrival == Arrival::Cold { Kelvin::from_celsius(FREEZING) } else { None };
        }
        Self { arrival, world, craft, ridge, now: 0.0, most: [0.0; 2] }
    }

    /// The bench's one act: the next way to come down, from the runway's end again.
    pub fn act(&mut self) {
        *self = Self::new(match self.arrival {
            Arrival::Sound => Arrival::Worn,
            Arrival::Worn => Arrival::Folds,
            Arrival::Folds => Arrival::Dropped,
            Arrival::Dropped => Arrival::Cut,
            Arrival::Cut => Arrival::Cold,
            Arrival::Cold => Arrival::Sound,
        });
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        for _ in 0..4 {
            self.step();
        }
    }

    /// One step.
    fn step(&mut self) {
        let dt = self.world.settings().step.value();
        if let Some(craft) = &mut self.craft {
            craft.fly(&mut self.world, (self.now, &self.ridge), &[], false);
            if self.arrival == Arrival::Folds && craft.legs[0] > 0.0 {
                craft.fold_nose();
            }
            if self.arrival == Arrival::Cut && self.now > PARTS {
                craft.cut_elevator();
            }
            self.most[0] = kn_math::det::max(self.most[0], craft.nosewheel().abs());
        }
        self.world.step();
        let half = |t: f64| (2.0 * t).floor();
        if half(self.now + dt) > half(self.now) {
            self.most = [0.0, self.most[0]];
        }
        self.now += dt;
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Its airframe.
    #[must_use]
    pub fn airframe(&self) -> Option<BodyId> {
        self.craft.as_ref().map(Aircraft::body)
    }

    /// Where it is.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        self.world.pose(self.airframe()?).map(|p| p.position)
    }

    /// Its propeller and its wheels, to draw.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let mut out = Seen::default();
        if let Some(craft) = &self.craft {
            craft.show(&self.world, &mut out);
        }
        out
    }

    /// How it rolls.
    #[must_use]
    pub fn rolling(&self) -> Option<Rolling> {
        let craft = self.craft.as_ref()?;
        let (pose, (v, _)) = (self.world.pose(craft.body())?, self.world.velocity(craft.body())?);
        let (blows, twist, parted) = craft.struck;
        Some(Rolling {
            speed: v.length(),
            height: pose.position.y - self.ridge.ground(pose.position.x) - STANDS,
            nose: kn_math::det::asin((pose.rotation * DVec3::X).y.clamp(-1.0, 1.0)),
            wheel: [craft.nosewheel(), kn_math::det::max(self.most[0], self.most[1])],
            load: craft.legs[0],
            bent: craft.bent(),
            propeller: match self.world.joint_motion(craft.propeller.shaft) {
                Some(kn_physics::JointMotion::Turning { rate, .. }) => rate.value(),
                _ => 0.0,
            },
            elevator: craft.elevator(&self.world),
            struck: (blows, twist / CRANK.parts_at().value(), parted),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn land(arrival: Arrival) -> Vec<Rolling> {
        let mut strip = Airstrip::new(arrival);
        let mut out = Vec::new();
        for k in 0..25 * 60 {
            strip.frame();
            if k % 15 == 14 {
                out.push(strip.rolling().unwrap());
            }
        }
        out
    }

    /// Its elevator's up cable parted, it noses over with nobody able to hold it and flies its propeller into the runway. On a day of −40 °C its cables hang loose
    /// where they are not pulling, and it lands all the same.
    #[test]
    fn a_parted_cable_noses_it_over_and_a_cold_day_does_not() {
        let near = |arrival: Arrival| {
            let mut strip = Airstrip::new(arrival);
            let (mut nose, mut slack) = (0.0_f64, 0);
            for _ in 0..7 * 60 {
                strip.frame();
                let r = strip.rolling().unwrap();
                nose = if r.load > 0.0 { nose } else { nose.min(r.nose) };
                slack += u32::from(r.elevator.1.iter().filter(|t| **t <= 0.0).count() > 0);
            }
            println!("{arrival:?}: {nose:.3} {slack} {:?}", strip.rolling().unwrap());
            (nose, slack, strip.rolling().unwrap())
        };
        let (nose, _, end) = near(Arrival::Cut);
        assert!(nose < -0.2 && end.struck.0 > 0 && end.elevator.1[0] == 0.0);
        let (nose, slack, end) = near(Arrival::Cold);
        assert!(nose > -0.1 && end.struck.0 == 0 && end.speed > 10.0 && slack > 400, "{end:?}");
    }

    /// Sound, it settles on three wheels, its nosewheel never a degree off straight, and stops, its engine idling. Its damper worn out, its
    /// nosewheel shimmies as it rolls, some ten degrees to either side at 15 to 25 m/s, and stops shimmying by itself before 5 m/s, as its
    /// tyre's lag has it. With no nose leg its blades strike the runway, each blow twists its crank, its nose lies on the ground and the runway
    /// stops it. Dropped on at twice the sink its legs were made for, it bends them for good and still stops on them.
    #[test]
    fn its_nosewheel_shimmies_only_with_its_damper_worn_out_and_its_propeller_strikes_only_with_no_leg() {
        let stopped = |rolls: &[Rolling]| rolls.last().is_some_and(|r| r.speed < 0.1);
        let sound = land(Arrival::Sound);
        let last = sound.last().unwrap();
        println!("{last:?}");
        assert!(stopped(&sound) && last.struck.0 == 0 && last.nose.abs() < 0.03, "{last:?}");
        assert!((last.propeller - 70.0).abs() < 10.0, "{last:?}");
        assert!(sound.iter().all(|r| r.wheel[1] < 0.017), "{sound:?}");

        let worn = land(Arrival::Worn);
        let swings = |at: std::ops::Range<f64>| {
            worn.iter().filter(|r| r.load > 0.0 && at.contains(&r.speed)).map(|r| r.wheel[1]).fold(0.0, f64::max)
        };
        println!("fast {}, slow {}", swings(15.0..25.0), swings(0.5..4.0));
        assert!((0.1..0.4).contains(&swings(15.0..25.0)) && swings(0.5..4.0) < 0.02 && stopped(&worn), "{worn:?}");

        let folds = land(Arrival::Folds);
        let last = folds.last().unwrap();
        println!("{last:?}");
        assert!(stopped(&folds) && last.struck.0 >= 2 && last.struck.1 > 0.05 && last.nose < -0.1, "{last:?}");

        let dropped = land(Arrival::Dropped);
        let last = dropped.last().unwrap();
        println!("{last:?}");
        assert!(
            [&sound, &worn].iter().all(|run| run.last().is_some_and(|r| r.bent == [0.0; 2])),
            "bent by a good landing"
        );
        assert!(stopped(&dropped) && last.bent.iter().all(|b| (0.03..0.4).contains(b)), "{last:?}");
    }
}
