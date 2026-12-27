//! Random people: of any build, walking, running, jumping, bent low or standing about on a slope with blocks on it, dry or in
//! water, blown on, pushed and struck.
//!
//! Whatever is done to them they stay in one piece: nothing about them is ever without a number, no part of them goes faster
//! than what struck them and their own limbs could make it, and none of them ends up in the ground. That they keep their feet
//! is not asked here.

use kn_couple_person::{Person, water::Water};
use kn_math::{DQuat, DVec3};
use kn_person::body::{Build, Layout, Segment};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond};

use super::Trial;
use super::physics::point_speed;
use crate::hash::Hasher;
use crate::rng::Rng;

/// Steps of the world to one of the case's, and how many of those what is asked of them holds.
const BEATS: u32 = 10;
const HOLDS: u32 = 18;
/// The ground's half length, m, and how far from its middle blocks stand on it. Longer than anybody slides in the longest run: ten
/// minutes down its steepest slope on ice, at the 15 m/s that the air lets them. Off the edge of one of 200 m they fell, and came to be
/// under it.
const HALF: f64 = 20_000.0;
const NEAR: f64 = 6.0;
/// The fastest any part of a person goes by themselves or in a fall, m/s: a sprinter's foot passes at 20 (estimate).
const LIMBS: f64 = 45.0;
/// How far into the ground the middle of a limb may be, m: a thigh is 80 mm thick.
const SUNK: f64 = 0.12;
const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.225);

/// A slope and the blocks on it.
#[derive(Clone, Debug)]
struct Yard {
    /// How it rises along x and z.
    rises: [f64; 2],
    /// Each block's middle, its half sides and its top's height.
    blocks: Vec<([f64; 2], [f64; 2], f64)>,
}

impl Yard {
    fn plane(&self, x: f64, z: f64) -> f64 {
        self.rises[0] * x + self.rises[1] * z
    }

    fn height(&self, x: f64, z: f64) -> f64 {
        let on = |([a, b], [l, w], _): &&([f64; 2], [f64; 2], f64)| (x - a).abs() <= *l && (z - b).abs() <= *w;
        self.blocks.iter().filter(on).map(|(.., top)| *top).fold(self.plane(x, z), kn_math::det::max)
    }

    fn normal(&self) -> DVec3 {
        DVec3::new(-self.rises[0], 1.0, -self.rises[1]).normalize()
    }

    fn draw(rng: &mut Rng) -> Self {
        let steep = if rng.chance(0.5) { 0.0 } else { rng.range(0.0, 0.25) };
        let way = rng.range(0.0, core::f64::consts::TAU);
        let mut yard = Self { rises: [steep * libm::cos(way), steep * libm::sin(way)], blocks: Vec::new() };
        for _ in 0..rng.below(9) {
            let at = [rng.range(-NEAR, NEAR), rng.range(-NEAR, NEAR)];
            let half = [rng.range(0.1, 1.5), rng.range(0.1, 1.5)];
            // The person starts in the middle, on clear ground.
            if at[0].abs() - half[0] > 0.4 || at[1].abs() - half[1] > 0.4 {
                let top = yard.plane(at[0], at[1]) + rng.range(0.02, 0.6);
                yard.blocks.push((at, half, top));
            }
        }
        yard
    }

    fn build(&self, world: &mut World, friction: f64) -> Result<(), String> {
        let floor = Material { friction, ..Material::CONCRETE };
        let up = self.normal();
        let pose = Pose { position: -up * 0.5, rotation: DQuat::from_rotation_arc(DVec3::Y, up) };
        let ground = Shape::cuboid(DVec3::new(2.0 * HALF, 1.0, 2.0 * HALF));
        world.add_body(&BodyDesc::fixed(ground, floor, pose)).map_err(|e| format!("no ground: {e:?}"))?;
        for ([x, z], [l, w], top) in &self.blocks {
            let shape = Shape::cuboid(DVec3::new(2.0 * l, 2.0, 2.0 * w));
            let at = Pose::at(DVec3::new(*x, top - 1.0, *z));
            world.add_body(&BodyDesc::fixed(shape, floor, at)).map_err(|e| format!("no block: {e:?}"))?;
        }
        Ok(())
    }
}

/// What is asked of them, and done to them, for a while.
#[derive(Clone, Copy, Debug, Default)]
struct Asked {
    way: DVec3,
    speed: f64,
    wind: DVec3,
    push: DVec3,
    /// Steps of the world the push lasts still.
    lasts: u32,
}

/// The person, their yard and what goes on.
pub(super) struct Someone {
    world: World,
    person: Person,
    yard: Yard,
    water: Option<Water>,
    rng: Rng,
    asked: Asked,
    /// The fastest thing thrown at them yet, m/s.
    thrown: f64,
    made: String,
}

/// A random person on a random yard.
pub(super) fn someone(rng: &mut Rng) -> Result<Someone, String> {
    let yard = Yard::draw(rng);
    let friction = rng.one(0.7, &[0.7, 0.5, 0.3, 0.1]);
    let mut world = World::new(Settings::default());
    yard.build(&mut world, friction)?;
    let build = (0..20)
        .find_map(|_| {
            let (tall, heavy) = (Meters::new(rng.range(1.5, 1.9)), Kilograms::new(rng.range(50.0, 110.0)));
            Build::new(tall, heavy).ok()
        })
        .unwrap_or(Build::REFERENCE);
    let person = Person::spawn(&mut world, Layout::standing(build), Pose::at(DVec3::ZERO), yard.normal(), 1)
        .map_err(|e| format!("no person: {e:?}"))?;
    let water = rng.chance(0.2).then(|| Water {
        level: rng.range(0.1, 2.2),
        density: kn_person::balance::water::FRESH_WATER,
        current: DVec3::new(rng.range(-1.0, 1.0), 0.0, rng.range(-1.0, 1.0)),
        jacket: if rng.chance(0.3) { kn_person::balance::water::LIFE_JACKET } else { 0.0 },
    });
    let made = format!("{build:?} on {yard:?}, friction {friction}, water {water:?}");
    let own = Rng::new(rng.next_u64());
    Ok(Someone {
        world,
        person,
        yard,
        water,
        rng: own,
        asked: Asked { way: DVec3::X, ..Asked::default() },
        thrown: 0.0,
        made,
    })
}

/// A level way.
fn way(rng: &mut Rng) -> DVec3 {
    let a = rng.range(0.0, core::f64::consts::TAU);
    DVec3::new(libm::cos(a), 0.0, libm::sin(a))
}

impl Someone {
    /// Something new to do, and something that happens to them.
    fn next(&mut self) -> Result<(), String> {
        let r = &mut self.rng;
        if r.chance(0.5) {
            self.asked.way = way(r);
        }
        let speed = r.range(0.2, 2.0);
        self.asked.speed = r.one(speed, &[0.0, speed, 1.4, 2.0 * speed + 2.0]);
        self.asked.wind = if r.chance(0.4) { way(r) * r.range(0.0, 35.0) } else { DVec3::ZERO };
        self.person.crouch(Meters::new(if r.chance(0.25) { r.range(0.0, 0.5) } else { 0.0 }));
        if r.chance(0.3) {
            self.person.jump(MetersPerSecond::new(r.range(0.5, 3.5)), MetersPerSecond::new(r.range(0.0, 2.0)));
        }
        if r.chance(0.25) {
            self.asked.push = (way(r) + DVec3::Y * r.range(-0.3, 0.5)) * r.log_range(50.0, 3000.0);
            self.asked.lasts = u32::try_from(5 + r.below(120)).unwrap_or(5);
        }
        if r.chance(0.05) {
            self.person.put_out(u64::try_from(200 + r.below(3000)).unwrap_or(200));
        }
        if r.chance(0.25) { self.throw() } else { Ok(()) }
    }

    /// Throws a ball or a box at them.
    fn throw(&mut self) -> Result<(), String> {
        let (c, v) = self.person.centre_of_mass(&self.world);
        let r = &mut self.rng;
        let half = r.range(0.04, 0.25);
        let shape = if r.chance(0.5) {
            Shape::Sphere { radius: Meters::new(half) }
        } else {
            Shape::cuboid(DVec3::splat(2.0 * half))
        };
        let from = (way(r) + DVec3::Y * r.range(0.2, 1.0)).normalize_or(DVec3::Y);
        let at = c + from * (1.5 + half);
        let speed = r.range(1.0, 25.0);
        let aim = c + DVec3::Y * r.range(-0.7, 0.7);
        let going = v + (aim - at).normalize_or(-from) * speed;
        let spins = way(r) * r.range(0.0, 20.0);
        let thrown = BodyDesc::dynamic(shape, Material::WOOD, Pose::at(at));
        let desc = BodyDesc { velocity: going, angular_velocity: spins, ..thrown };
        self.world.add_body(&desc).map_err(|e| format!("nothing thrown: {e:?}"))?;
        self.thrown = kn_math::det::max(self.thrown, going.length());
        Ok(())
    }

    /// One step of the world, and what must hold after it.
    fn beat(&mut self) -> Result<(), String> {
        let Self { world, person, yard, asked, .. } = self;
        if let Some(water) = &self.water {
            let _ = person.wet(world, water);
        }
        if asked.wind != DVec3::ZERO {
            let _ = person.in_wind(world, |_| asked.wind, AIR);
        }
        if let (1.., Some(chest)) = (asked.lasts, person.body(Segment::Torso)) {
            asked.lasts -= 1;
            let at = world.pose(chest).map_or(DVec3::ZERO, |p| p.position);
            world.apply_force(chest, asked.push, at);
        }
        let speed = MetersPerSecond::new(asked.speed);
        let ground = |x: f64, z: f64| yard.height(x, z);
        let posture = if asked.speed > 2.2 {
            person.running_posture(world, asked.way, speed, &ground)
        } else {
            person.walking_posture(world, asked.way, speed, &ground)
        };
        person.hold(world, &posture);
        world.step();
        self.whole()
    }

    /// They are in one piece, over the ground, and no part of them is flung.
    fn whole(&self) -> Result<(), String> {
        let limit = LIMBS + 2.0 * self.thrown;
        for s in Segment::ALL {
            let Some(b) = self.person.body(s) else { continue };
            let (Some(p), Some((v, w))) = (self.world.pose(b), self.world.velocity(b)) else {
                return Err(format!("their {s:?} is gone"));
            };
            if !(p.position.is_finite() && p.rotation.is_finite() && v.is_finite() && w.is_finite()) {
                return Err(format!("their {s:?} not finite: {p:?} {v} {w}"));
            }
            let fast = point_speed(&self.world, b);
            if fast > limit {
                return Err(format!("their {s:?} at {fast:.1} m/s, past {limit:.0}"));
            }
            let under = self.yard.plane(p.position.x, p.position.z) - p.position.y;
            let on = p.position.x.abs() < HALF - 5.0 && p.position.z.abs() < HALF - 5.0;
            if on && under > SUNK {
                return Err(format!("their {s:?} is {under:.2} m in the ground"));
            }
        }
        if self.world.faults() > 0 {
            return Err(format!("{} tree faults", self.world.faults()));
        }
        Ok(())
    }
}

impl Trial for Someone {
    fn step(&mut self, step: u32) -> Result<(), String> {
        let told = |s: &Self, e: String| format!("{e}; asked {:?}; {}", s.asked, s.made);
        if step.is_multiple_of(HOLDS) && step > 0 {
            self.next().map_err(|e| told(self, e))?;
        }
        for _ in 0..BEATS {
            self.beat().map_err(|e| told(self, e))?;
        }
        if std::env::var_os("KN_FZ_SAY").is_some() {
            if step == 0 {
                println!("{}", self.made);
            }
            let (c, v) = self.person.centre_of_mass(&self.world);
            println!("{step} {:?} at {c:.2} going {v:.2}, asked {:.2?}", self.person.fall_state(), self.asked);
        }
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.world(&self.world);
    }
}
