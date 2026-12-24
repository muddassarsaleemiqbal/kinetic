//! The people of the person lab's bench 10 (`docs/decisions.md` §1265 to §1267): one runs laps round a track and leaps on its long sides, one jumps on the spot, and one
//! goes back and forth under a beam that hangs lower than their head, bent under it and upright either side.

use kn_couple_person::Person;
use kn_math::DVec3;
use kn_person::balance::fall::State;
use kn_person::body::{Build, Layout, Segment};
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_units::{Meters, MetersPerSecond};

use super::walker::SiteError;

/// The track's corners, m from its middle, and how near one the runner turns for the next.
const TRACK: [(f64, f64); 4] = [(12.0, 5.0), (12.0, -5.0), (-12.0, -5.0), (-12.0, 5.0)];
const TURNS: f64 = 2.5;
/// How fast they run, m/s, the corners a rest takes the place of, and how long that is, s.
const RUNS: f64 = 3.5;
const SPELL: u32 = 8;
const RESTS: u32 = 6 * 240;
/// How hard the runner leaps and the jumper jumps off the ground, m/s, and how often the jumper does, steps.
const UP: f64 = 1.5;
const EVERY: u32 = 5 * 240;
/// How far behind their spot the jumper hops ahead again, m, and how fast, m/s.
const BEHIND: f64 = 0.2;
const HOPS: f64 = 0.4;
/// The beam's underside over the floor, its thickness and its length, m; a person here is 1.75 m tall.
const UNDER: f64 = 1.62;
const BEAM: DVec3 = DVec3::new(0.2, 0.2, 2.4);
/// How far past the beam the creeper turns round, m, how far ahead they look along the line under it, m, and the cosine of the way they
/// still have to turn on the spot from which they walk on.
const TURNS_ROUND: f64 = 4.0;
const LOOKS: f64 = 1.5;
const FACES: f64 = 0.8;
/// From how far before the beam to how far past it they go bent, m, and how low they are asked to go, m.
const BENDS: [f64; 2] = [-2.6, 0.7];
const LOW: f64 = 0.34;
/// How fast they walk, m/s.
const WALKS: f64 = 0.8;

/// Someone who runs laps.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Runner {
    /// The body.
    pub person: Person,
    middle: DVec3,
    corner: usize,
    /// Corners turned since the last rest, how long that has gone on, and whether they have leapt on this side.
    turned: u32,
    rested: u32,
    leapt: bool,
    /// Laps run.
    pub laps: u32,
}

/// Someone who jumps on the spot.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Leaper {
    /// The body.
    pub person: Person,
    stood: f64,
    at: f64,
    steps: u32,
    /// How high the centre of mass is over where it stood, and the most it has been, m.
    pub rise: [f64; 2],
}

/// Someone who goes under a beam.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Creeper {
    /// The body.
    pub person: Person,
    beam: DVec3,
    /// How high the middle of the head is as they stand, m.
    tall: f64,
    /// Which way they go under it along x, 1 or -1.
    way: f64,
    steps: u32,
    /// How often they have come through.
    pub through: u32,
}

/// The three.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Athletes {
    /// On the track.
    pub runner: Runner,
    /// On the spot.
    pub leaper: Leaper,
    /// At the beam.
    pub creeper: Creeper,
}

impl Athletes {
    /// The three on a level floor whose middle is `at`, in collision groups from `group`.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn new(world: &mut World, at: DVec3, mut group: impl FnMut() -> u32) -> Result<Self, SiteError> {
        let mut person = |world: &mut World, off: DVec3| {
            Person::spawn(world, Layout::standing(Build::REFERENCE), Pose::at(at + off), DVec3::Y, group())
                .map_err(|_| SiteError)
        };
        let runner = person(world, DVec3::new(-9.0, 0.0, 5.0))?;
        let leaper = person(world, DVec3::new(-7.0, 0.0, 0.0))?;
        let beam = at + DVec3::X * 3.0;
        let creeper = person(world, beam - at - DVec3::X * 5.0)?;
        let mut fixed = |size: DVec3, at: DVec3| {
            world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at))).map_err(|_| SiteError)
        };
        fixed(BEAM, beam + DVec3::Y * (UNDER + 0.5 * BEAM.y))?;
        for z in [-0.5, 0.5] {
            let post = DVec3::new(0.12, UNDER, 0.12);
            fixed(post, beam + DVec3::new(0.0, 0.5 * UNDER, z * (BEAM.z - post.z)))?;
        }
        let DVec3 { x: spot, y: stood, .. } = leaper.centre_of_mass(world).0;
        let tall = head(&creeper, world);
        Ok(Self {
            runner: Runner { person: runner, middle: at, corner: 0, turned: 0, rested: 0, leapt: false, laps: 0 },
            leaper: Leaper { person: leaper, stood, at: spot, steps: 0, rise: [0.0; 2] },
            creeper: Creeper { person: creeper, beam, tall, way: 1.0, steps: 0, through: 0 },
        })
    }

    /// The two corners of the ground they use, world.
    #[must_use]
    pub fn ground(&self) -> [DVec3; 2] {
        let [x, z] =
            [0, 1].map(|k| TRACK.iter().fold(0.0, |far, c| kn_math::det::max(far, if k == 0 { c.0 } else { c.1 })));
        let far = DVec3::new(x, 0.0, z);
        [self.runner.middle - far, self.runner.middle + far]
    }

    /// The people.
    pub fn people(&self) -> impl Iterator<Item = &Person> {
        [&self.runner.person, &self.leaper.person, &self.creeper.person].into_iter()
    }

    /// Before the world's step.
    pub fn control(&mut self, world: &mut World) {
        self.runner.control(world);
        self.leaper.control(world);
        self.creeper.control(world);
    }
}

impl Runner {
    fn control(&mut self, world: &mut World) {
        let (x, z) = TRACK.get(self.corner).copied().unwrap_or_default();
        let (c, _) = self.person.centre_of_mass(world);
        let to = (self.middle + DVec3::new(x, 0.0, z) - c).with_y(0.0);
        let resting = self.turned >= SPELL;
        if resting {
            self.rested += 1;
            if self.rested > RESTS {
                (self.turned, self.rested) = (0, 0);
            }
        } else if to.length() < TURNS {
            self.corner = (self.corner + 1) % TRACK.len();
            self.laps += u32::from(self.corner == 1);
            (self.turned, self.leapt) = (self.turned + 1, false);
        }
        // Half way along a long side, up to speed.
        if self.person.is_running() && !self.leapt && !resting && (c.x - self.middle.x).abs() < 0.5 {
            self.leapt = true;
            self.person.jump(MetersPerSecond::new(UP), MetersPerSecond::ZERO);
        }
        let floor = self.middle.y;
        let speed = MetersPerSecond::new(if resting { 0.0 } else { RUNS });
        let posture = self.person.running_posture(world, to.normalize_or(DVec3::X), speed, &|_, _| floor);
        self.person.hold(world, &posture);
    }

    /// How fast they go, m/s, and whether both feet are off the ground.
    #[must_use]
    pub fn goes(&self, world: &World) -> (f64, bool) {
        (self.person.centre_of_mass(world).1.with_y(0.0).length(), flies(&self.person, world))
    }
}

/// Whether neither foot is on the ground.
fn flies(person: &Person, world: &World) -> bool {
    [Segment::FootLeft, Segment::FootRight].iter().all(|f| person.ground_under(world, *f).is_none())
}

impl Leaper {
    fn control(&mut self, world: &mut World) {
        self.steps += 1;
        if self.steps.is_multiple_of(EVERY) && self.person.fall_state() == State::Standing {
            // Each jump lands a little behind where it left: they hop on again.
            let behind = self.at - self.person.centre_of_mass(world).0.x;
            let along = if behind > BEHIND { HOPS } else { 0.0 };
            self.person.jump(MetersPerSecond::new(UP), MetersPerSecond::new(along));
        }
        let posture = self.person.balance_posture(world, DVec3::X);
        self.person.hold(world, &posture);
        let now = self.person.centre_of_mass(world).0.y - self.stood;
        self.rise = [now, kn_math::det::max(self.rise[1], now)];
    }
}

/// How high the middle of the head is, m.
fn head(person: &Person, world: &World) -> f64 {
    person.body(Segment::HeadNeck).and_then(|b| world.pose(b)).map_or(0.0, |p| p.position.y)
}

impl Creeper {
    fn control(&mut self, world: &mut World) {
        self.steps += 1;
        let c = (self.person.centre_of_mass(world).0 - self.beam).with_y(0.0);
        // Straight on under the beam, and back once past it: the posts stand either side.
        if self.way * c.x > TURNS_ROUND {
            (self.way, self.through) = (-self.way, self.through + 1);
        }
        let [before, past] = BENDS;
        let on = self.way * c.x;
        self.person.crouch(Meters::new(if on > before && on < past { LOW } else { 0.0 }));
        let heading = DVec3::new(self.way * LOOKS, 0.0, -c.z).normalize_or(DVec3::X);
        let faces = self.person.heading().dot(heading) > FACES;
        let speed = MetersPerSecond::new(if self.steps < 240 || !faces { 0.0 } else { WALKS });
        let floor = self.beam.y;
        let posture = self.person.walking_posture(world, heading, speed, &|_, _| floor);
        self.person.hold(world, &posture);
    }

    /// How much lower than standing their head is, m.
    #[must_use]
    pub fn lower(&self, world: &World) -> f64 {
        self.tall - head(&self.person, world)
    }
}

#[cfg(test)]
mod tests {
    use crate::person::PersonBench;

    /// A minute and a half of bench 10: the runner runs laps and rests between them, the jumper rises what 1.5 m/s off the ground gives
    /// (`v² / 2g`, 11.5 cm) and the creeper goes back and forth under a beam their head would meet upright. Nobody falls or touches it.
    #[test]
    fn they_run_jump_and_crouch() {
        let mut site = PersonBench::Athletes.build(false).unwrap();
        let (mut fastest, mut flew, mut low, mut falls) = (0.0_f64, 0, 0.0_f64, 0);
        for k in 0..60 * 90 {
            let _ = site.frame();
            let (a, world) = (site.athletes().unwrap(), site.world());
            let (v, off) = a.runner.goes(world);
            fastest = fastest.max(v);
            flew += u32::from(off);
            low = low.max(a.creeper.lower(world));
            for (i, p) in a.people().enumerate() {
                let head = p.centre_of_mass(world).0.y;
                if head < 0.6 {
                    falls += 1;
                    if falls < 4 {
                        println!("{i} is down at {:.1} s, {:.2?}", f64::from(k) / 60.0, p.centre_of_mass(world));
                    }
                }
            }
        }
        let a = site.athletes().unwrap();
        println!(
            "{fastest:.2} m/s, {flew} frames in the air, {low:.2} m low, laps {}, rise {:.3?}, through {}",
            a.runner.laps, a.leaper.rise, a.creeper.through
        );
        assert!(
            falls == 0 && a.runner.laps >= 3 && a.creeper.through >= 4,
            "{falls} {} {}",
            a.runner.laps,
            a.creeper.through
        );
        assert!(fastest > 3.4 && flew > 600 && low > 0.2, "{fastest} {flew} {low}");
        assert!((a.leaper.rise[1] / 0.115 - 1.0).abs() < 0.15, "{:?}", a.leaper.rise);
    }
}
