//! The weather lab's wood (`weather.md` §8.2, bench 4; `world-buildings-vegetation.md` §2.4): trees that push back as wood and roots
//! do (`kn_couple_tree`). First, in light air, a pickup leaves its road among them at 40 km/h: a sapling goes under it, a birch
//! snaps across its bonnet and its front folds round an oak (WLD-15). Then a pine is sawn and wedged over its hinge across the road,
//! too near an 11 kV line: its top takes the three wires down with it. Then a gale
//! gets up for a minute, and of four spruces a stout one
//! stands, one on peaty ground is left crooked, a slender one on soaked soil turns out with its roots and its like on drained
//! soil snaps. At its edge three logs are cut up ([`Logs`](super::logs::Logs)) and three spruces felled
//! from the back ([`fells`](super::fells)). Behind the line's far span two more spruces stand, and a flash strikes them both
//! ([`struck`](super::struck)): the dry one splits down its trunk and goes over the wires, and the wet one is only scarred.

use kn_atmo::turbulence::{Drifting, FrozenField};
use kn_atmo::wind::Orography;
use kn_atmo::{Air as Atmosphere, AtmoQuery, Cloud, CloudDeck, SurfaceWeather, sample_atmo};
use kn_couple_traction::Decks;
use kn_couple_tree::{Air, Hangs, How, Look, Mover, Planted, Tree, Wire};
use kn_couple_weather::{Conductor, Overhead, Pole};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Drive, Material, Pose, Settings, Shape, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{CellPos, MacroMap, PATCH_CELLS, PatchKey, Strata};
use kn_tree::{Bed, Species, Stem};
use kn_units::{Kelvin, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

use super::fells::{self, Fells};
use super::logs::{Bit, Logs};
use super::struck::{self, Strikes};
use crate::terrain::steering::{Aim, stanley};
use crate::traction::mixed::PICKUP;
use crate::traction::rolling::{Rolling, standing};
use kn_weather_lightning::timber::Struck;

/// The ground's length and width, and the road's two sides across it, m.
const LONG: f64 = 128.0;
const WIDE: f64 = 48.0;
const ROAD: [f64; 2] = [14.0, 22.0];
/// The line the pickup goes among the trees on, where it starts, m, and how fast it goes, m/s (40 km/h).
const LINE: f64 = 34.0;
const FROM: f64 = 6.0;
const SPEED: f64 = 40.0 / 3.6;
/// Each driven wheel's hold on its speed, N·m·s/rad, as the mixed scene's hub motors have it.
const MOTOR: f64 = 5.0e3;
/// Its front folds round a trunk at 220 kN, N: half the 450 kN that its 2.2 t stopped from 56 km/h in 0.6 m come to over its whole
/// width (an estimate, a trunk between its rails meeting its bumper and radiator and not the rails); and for 0.9 m, to its engine.
const FRONT: (Newtons, Meters) = (Newtons::new(220e3), Meters::new(0.9));
/// Under this it has been stopped, and its driver lets off, m/s.
const STOPPED: f64 = 1.0;
/// When the pine is sawn, how high and which way it is sent, when the gale gets up, how long it takes to, and when it is over, s.
const SAWN: f64 = 9.0;
const SAW: Meters = Meters::new(0.4);
const WAY: DVec3 = DVec3::new(-0.3, 0.0, 1.0);
const GALE: f64 = 18.0;
const RISES: f64 = 60.0;
const OVER: f64 = 110.0;
/// The wind 10 m over open ground before the gale and at its height, m/s, square across the road; the ground's roughness, m
/// (a clearing's scrub, Wieringa 1992's 0.25); and its gusts' scale, m, as the weather's gauges have it.
const WINDS: [f64; 2] = [3.0, 40.0];
const ROUGH: Meters = Meters::new(0.25);
const SCALE: Meters = Meters::new(116.0);
const GUSTY: MetersPerSecond = MetersPerSecond::new(6.0);
/// The line: where its two poles stand along the ground, where its three wires hang across it, m (0.8 m apart on their crossarm), and
/// how warm it is, K.
const POLES: [f64; 2] = [88.0, 126.0];
const WIRES: [f64; 3] = [23.6, 24.4, 25.2];
const WARM: Kelvin = Kelvin::STANDARD_AMBIENT;
/// How deep the trees' roots reach, m.
const DEEP: Meters = Meters::new(0.6);
/// The collision group of the pickup and the ground's slab: it stands on its tyres' own rows.
const GROUP: u32 = 1;
/// 240 Hz steps a beat.
const PER_BEAT: u32 = 4;

/// What a tree of the wood is there for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// The pickup meets it.
    Met,
    /// It is sawn.
    Felled,
    /// It stands in the gale.
    Blown,
    /// It is felled from the back.
    Notched,
    /// A flash strikes it.
    Struck,
}

/// What a part of the pickup is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rig {
    /// Its body.
    Body,
    /// Its cab.
    Cab,
    /// A wheel on its tyre.
    Wheel,
}

/// A tree of the wood.
#[derive(Clone, Debug)]
pub struct Stands {
    /// What it is there for.
    pub part: Part,
    /// The tree.
    pub tree: Tree,
    /// How it went and when, s from the start.
    pub went: Option<(How, f64)>,
}

impl Stands {
    /// What it is, in a word or two.
    #[must_use]
    pub fn name(&self) -> String {
        let planted = &self.tree.planted;
        let wide = planted.stem.breast().value() * 100.0;
        let bed = match planted.bed {
            Bed::Mineral if planted.soaked > 0.5 => "soaked soil",
            Bed::Mineral => "drained soil",
            Bed::Peaty => "peaty soil",
            Bed::Peat => "deep peat",
        };
        format!(
            "{} {wide:.0} cm thick and {:.0} m tall on {bed}",
            planted.stem.species.name(),
            planted.stem.height.value()
        )
    }
}

/// The wood.
pub struct Woods {
    world: World,
    terrain: Terrain,
    trees: Vec<Stands>,
    logs: Logs,
    fells: Fells,
    /// The flash and what it left of the two spruces behind the line.
    strikes: Strikes,
    /// The line's span, as each of its wires was strung, and the wires.
    span: Overhead,
    wires: [Wire; 3],
    rig: Rolling,
    /// Whether the pickup's driver still drives.
    drives: bool,
    field: FrozenField,
    /// How far the wind has carried its gusts, m.
    carried: DVec3,
    steps: u32,
    /// How far the pickup's front has folded.
    folded: Meters,
}

/// A tree to plant: what for, its species, how wide at breast height and tall, m, where it stands, m, and in what, how far soaked.
type Plan = (Part, Species, [f64; 2], [f64; 2], (Bed, f64));

/// Every tree.
const TREES: [Plan; 8] = [
    (Part::Met, Species::Birch, [0.06, 6.0], [24.0, LINE], (Bed::Mineral, 0.0)),
    (Part::Met, Species::Birch, [0.16, 14.0], [40.0, LINE - 0.3], (Bed::Mineral, 0.0)),
    (Part::Met, Species::Oak, [0.70, 22.0], [58.0, LINE], (Bed::Mineral, 0.0)),
    (Part::Felled, Species::Pine, [0.3, 20.0], [112.0, 9.0], (Bed::Mineral, 0.0)),
    (Part::Blown, Species::Spruce, [0.36, 22.0], [16.0, 6.0], (Bed::Mineral, 0.0)),
    (Part::Blown, Species::Spruce, [0.28, 22.0], [38.0, 6.0], (Bed::Peaty, 0.5)),
    (Part::Blown, Species::Spruce, [0.20, 20.0], [60.0, 6.0], (Bed::Mineral, 1.0)),
    (Part::Blown, Species::Spruce, [0.20, 20.0], [82.0, 6.0], (Bed::Mineral, 0.0)),
];

impl Woods {
    /// The ground's length and width, m.
    pub const SIZE: [f64; 2] = [LONG, WIDE];
    /// The road's two sides across it, m.
    pub const ROAD: [f64; 2] = ROAD;
    /// Where the pickup's line lies across it, m.
    pub const LINE: f64 = LINE;

    /// The wood in light air, its pickup on its way; none where a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let slab = Shape::cuboid(DVec3::new(3.0 * LONG, 1.0, 3.0 * LONG));
        let under = Pose::at(DVec3::new(0.5 * LONG, -0.5, 0.5 * WIDE));
        let slab = world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, under)).ok()?;
        world.set_group(slab, GROUP);
        let mut trees: Vec<_> = TREES
            .map(|(part, species, [breast, height], [x, z], (bed, soaked))| {
                let stem = Stem::new(species, Meters::new(breast), Meters::new(height));
                let tree = Tree::new(Planted { stem, bed, deep: DEEP, soaked, foot: DVec3::new(x, 0.0, z) });
                Stands { part, tree, went: None }
            })
            .into();
        let stem = Stem::new(fells::SPECIES, Meters::new(fells::SIZE[0]), Meters::new(fells::SIZE[1]));
        for (x, lean) in fells::ALONG.into_iter().zip(fells::LEANS) {
            let foot = DVec3::new(x, 0.0, fells::ACROSS);
            let mut tree = Tree::new(Planted { stem, bed: Bed::Mineral, deep: DEEP, soaked: 0.0, foot });
            // As it grew: towards −z it turns about −x.
            tree.anchorage.set = [-lean.to_radians(), 0.0];
            trees.push(Stands { part: Part::Notched, tree, went: None });
        }
        let fells = Fells::new(&trees, TREES.len())?;
        // After the felled ones, so that their places among the wood's trees do not move.
        let stem = Stem::new(struck::SPECIES, Meters::new(struck::SIZE[0]), Meters::new(struck::SIZE[1]));
        for x in struck::ALONG {
            let foot = DVec3::new(x, 0.0, struck::ACROSS);
            let tree = Tree::new(Planted { stem, bed: Bed::Mineral, deep: DEEP, soaked: 0.0, foot });
            trees.push(Stands { part: Part::Struck, tree, went: None });
        }
        let span = Overhead::new(Conductor::RABBIT, Meters::new(POLES[1] - POLES[0]));
        let high = Pole::eleven_kilovolt(0, true).height.value();
        let rig = Rolling::new(&mut world, GROUP, &PICKUP, (standing((FROM, LINE), PICKUP.height()?, 0.0), SPEED))?;
        let logs = Logs::new(&mut world)?;
        Some(Self {
            logs,
            fells,
            strikes: Strikes::default(),
            world,
            terrain: land(),
            trees,
            wires: WIRES.map(|z| Wire::new(POLES.map(|x| DVec3::new(x, high, z)), span.conductor.strength)),
            span,
            rig,
            drives: true,
            field: FrozenField::new(1, SCALE),
            carried: DVec3::ZERO,
            steps: 0,
            folded: Meters::ZERO,
        })
    }

    /// Seconds since the start.
    #[must_use]
    pub fn clock(&self) -> f64 {
        f64::from(self.steps) * self.world.settings().step.value()
    }

    /// Whether the gale has blown itself out and nothing more happens.
    #[must_use]
    pub fn over(&self) -> bool {
        self.clock() >= OVER
    }

    /// The mean wind 10 m over open ground.
    #[must_use]
    pub fn wind(&self) -> MetersPerSecond {
        let risen = ((self.clock() - GALE) / RISES).clamp(0.0, 1.0);
        MetersPerSecond::new(WINDS[0] + (WINDS[1] - WINDS[0]) * risen)
    }

    /// The trees.
    #[must_use]
    pub fn trees(&self) -> &[Stands] {
        &self.trees
    }

    /// What the flash left of the two spruces behind the line, the dry one first: none until it has struck.
    #[must_use]
    pub fn struck(&self) -> [Option<Struck>; 2] {
        self.strikes.read
    }

    /// The logs that are cut up, in words.
    #[must_use]
    pub fn logs(&self) -> Vec<String> {
        self.logs.told()
    }

    /// How tree `n` gets on, where it is one that is felled from the back and still stands.
    #[must_use]
    pub fn felled(&self, n: usize) -> Option<String> {
        self.fells.told(n)
    }

    /// Their parts as they are seen, and the saws, notches and wedges of the trees that are felled.
    #[must_use]
    pub fn cut(&self) -> Vec<Bit> {
        let mut out = self.logs.seen(&self.world);
        self.fells.seen(&self.trees, &mut out);
        out
    }

    /// How far tree `n` leans, rad.
    #[must_use]
    pub fn lean(&self, n: usize) -> f64 {
        self.trees.get(n).map_or(0.0, |s| {
            let [x, z] = s.tree.lean(&self.world);
            libm::hypot(x, z)
        })
    }

    /// The pickup's place along and across the ground, m, and its speed, m/s.
    #[must_use]
    pub fn pickup(&self) -> Option<([f64; 2], f64)> {
        let (pose, (v, _)) = (self.world.pose(self.rig.body)?, self.world.velocity(self.rig.body)?);
        Some(([pose.position.x, pose.position.z], v.dot(pose.rotation * DVec3::X)))
    }

    /// The line's wires, in the wind.
    #[must_use]
    pub const fn wires(&self) -> &[Wire; 3] {
        &self.wires
    }

    /// How far a wire's middle hangs under its poles' tops with nothing on it.
    #[must_use]
    pub fn sag(&self) -> Meters {
        self.span.sag(WARM, self.wind())
    }

    /// How far the pickup's front has folded round a trunk.
    #[must_use]
    pub const fn folded(&self) -> Meters {
        self.folded
    }

    /// Tree `n`'s parts as they are seen.
    #[must_use]
    pub fn seen(&self, n: usize) -> Vec<(Look, Shape, Pose)> {
        self.trees.get(n).map_or_else(Vec::new, |s| s.tree.seen(&self.world))
    }

    /// The pickup's.
    #[must_use]
    pub fn rig(&self) -> Vec<(Rig, Shape, Pose)> {
        let Some(body) = self.world.pose(self.rig.body) else { return Vec::new() };
        let cab = DVec3::new(1.9, 0.75, 1.7);
        let up = Pose::new(body.transform_point(DVec3::new(0.3, 0.5 * (PICKUP.body.y + cab.y), 0.0)), body.rotation);
        let mut out = vec![(Rig::Body, Shape::cuboid(PICKUP.body), body), (Rig::Cab, Shape::cuboid(cab), up)];
        let across = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
        let wide = PICKUP.tyre().map_or(Meters::new(0.25), |t| t.width);
        for wheel in &self.rig.wheels {
            let shape = Shape::Cylinder { half_length: wide * 0.5, radius: Meters::new(wheel.radius) };
            let pose = self.world.pose(wheel.body);
            out.extend(pose.map(|p| (Rig::Wheel, shape, Pose { rotation: p.rotation * across, ..p })));
        }
        out
    }

    /// One 60 Hz beat; nothing once it is over.
    pub fn beat(&mut self) {
        for _ in 0..PER_BEAT {
            if !self.over() {
                self.step();
            }
        }
    }

    /// One step.
    fn step(&mut self) {
        let h = self.world.settings().step;
        let (clock, blows) = (self.clock(), self.wind());
        let wind = DVec3::Z * self.wind().value();
        self.carried += wind * h.value();
        let Self { world, terrain, trees, fells, span, wires, rig, field, carried, folded, .. } = self;
        if clock >= SAWN {
            for sawn in trees.iter_mut().filter(|s| s.part == Part::Felled && s.went.is_none()) {
                if sawn.tree.fell(world, SAW, WAY) {
                    sawn.went = Some((How::Sawn(SAW), clock));
                }
            }
        }
        fells.before(world, trees, clock);
        self.strikes.before(world, trees, clock);
        let air = Atmosphere {
            weather: SurfaceWeather::default(),
            humidity: 0.7,
            wind10: wind,
            roughness: ROUGH,
            // Aloft it is as gusty as the wind is strong.
            high_sigma: GUSTY * (wind.z / WINDS[1]),
            cloud: Cloud::default(),
            decks: [CloudDeck::default(); 2],
            shelters: &[],
            gusts: &[],
            bursts: &[],
            field: Some(Drifting { field, by: *carried }),
            emitters: &[],
            vortices: &[],
        };
        let sampled = |pos: DVec3| {
            let query = AtmoQuery {
                pos,
                terrain_y: Meters::ZERO,
                orography: Orography::default(),
                char_span: Meters::ZERO,
                exclude_emitter: None,
            };
            sample_atmo(&air, &query, Seconds::new(clock))
        };
        let around = Air { density: sampled(DVec3::Y * 10.0).density, wind: &|at| sampled(at).wind_vel };
        // What could run into one: the pickup, and each tree that is down.
        let pickup = Mover { body: rig.body, front: Some(FRONT) };
        let logs = trees.iter().filter_map(|s| Some(Mover::hard(s.tree.down()?.log)));
        let movers: Vec<Mover> = core::iter::once(pickup).chain(logs).collect();
        for stands in trees.iter_mut() {
            let _ = stands.tree.before(world, &movers, &around);
        }
        if self.drives {
            self.drives = clock < 1.0 || world.velocity(rig.body).is_some_and(|(v, _)| v.length() > STOPPED);
        }
        drive(world, rig, self.drives);
        rig.prepare_over(world, terrain.world(), &Decks::default().look(world));
        let pull = |more: Meters| span.pull(WARM, blows, Meters::ZERO - more);
        let hangs = Hangs { sag: span.sag(WARM, blows), pull: &pull };
        // The tree that is nearest is the one that was sawn: the others are out of the line's reach.
        for felled in trees.iter().filter(|s| s.part == Part::Felled) {
            for wire in wires.iter_mut() {
                let _ = wire.before(world, &felled.tree, &hangs);
            }
        }
        world.step();
        for wire in wires.iter_mut() {
            let _ = wire.after(world);
        }
        for stands in trees.iter() {
            *folded = folded.max(stands.tree.folded(rig.body));
        }
        self.logs.after(world, clock);
        let mut commits = Vec::new();
        rig.commits(world, terrain.world(), &mut commits);
        if !commits.is_empty() {
            let _ = terrain.step(commits, &Weather::default(), h);
        }
        for stands in trees.iter_mut() {
            if let Some(how) = stands.tree.after(world) {
                stands.went = stands.went.or(Some((how, clock)));
            }
        }
        self.steps += 1;
    }
}

/// Steers the pickup along its line and turns its wheels at its speed, or lets them roll once something has stopped it.
fn drive(world: &mut World, rig: &mut Rolling, on: bool) {
    let Some(pose) = world.pose(rig.body) else { return };
    let ahead = pose.transform_point(DVec3::X * PICKUP.axles[1]).x;
    let (angle, _) = stanley(pose, PICKUP.axles, Aim { x: ahead, z: LINE, heading: 0.0, turn: 0.0 }, SPEED);
    let _ = rig.steer(world, &PICKUP, if on { angle } else { 0.0 });
    let damping = if on { MOTOR } else { 0.0 };
    for wheel in &rig.wheels {
        let torque = NewtonMeters::new(-damping * SPEED / wheel.radius);
        world.set_joint_drive(wheel.hub, Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(damping) });
    }
    rig.brake(PICKUP.mass, 0.0);
}

/// Level ground, as hard as a road: the pickup's own ruts are the terrain scenes' matter.
fn land() -> Terrain {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
    let patches =
        |metres: f64| (0..64_i64).take_while(move |&n| f64::from(i32::try_from(n).unwrap_or(0)) * 4.0 < metres);
    for (x, z) in patches(LONG).flat_map(|x| patches(WIDE).map(move |z| (x, z))) {
        terrain.make(PatchKey::of(CellPos::new(x * PATCH_CELLS, z * PATCH_CELLS)));
    }
    terrain
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The sapling and the birch break at the foot and the oak stands, the pickup stopped before it. The pine lies across the
    /// road. In the gale the stout spruce stands as it was and the one on peaty ground is left crooked. Of two slender ones
    /// the one on soaked soil turns out with its roots and the other's stem snaps.
    #[test]
    fn the_pickup_the_saw_and_the_gale_each_take_their_trees() {
        let mut woods = Woods::new().unwrap();
        while !woods.over() {
            woods.beat();
        }
        let went: Vec<_> = woods.trees().iter().map(|s| s.went).collect();
        for (n, s) in woods.trees().iter().enumerate() {
            println!("{}: {:?}, {:.3} rad over", s.name(), s.went, woods.lean(n));
        }
        let ([x, z], v) = woods.pickup().unwrap();
        println!("the pickup at {x:.2}, {z:.2}, {v:.3} m/s, folded {:.3} m", woods.folded().value());
        let foot = |n: usize| matches!(went[n], Some((How::Snapped(up), _)) if up.value() < 0.1);
        let folds = PICKUP.mass * SPEED * SPEED / (2.0 * FRONT.0.value());
        assert!(foot(0) && foot(1) && went[2].is_none(), "{went:?}");
        assert!((50.0..58.0).contains(&x) && v.abs() < 0.1 && (woods.folded().value() / folds - 1.0).abs() < 0.15);
        println!("{:?}", woods.wires());
        assert!(woods.wires().iter().all(|w| w.touched && w.parted));
        let log = woods.trees()[3].tree.down().unwrap().log;
        let lies = woods.world.pose(log).unwrap().position;
        assert!(lies.y < 0.8 && (ROAD[0]..ROAD[1]).contains(&lies.z), "{lies:?}");
        let set = |n: usize| {
            let [x, z] = woods.trees()[n].tree.anchorage.set;
            x.hypot(z)
        };
        println!("left {:.3} and {:.3} rad over", set(4), set(5));
        assert!(went[4].is_none() && went[5].is_none() && set(4) < 0.01 && set(5) > 0.02, "{went:?}");
        println!("{:?}", [8, 9, 10].map(|n| woods.felled(n)));
        assert!(matches!((went[8], went[10]), (Some((How::Sawn(_), a)), Some((How::Sawn(_), b))) if a > b));
        assert!(matches!(went[9], Some((How::Split(_, far), _)) if far.value() > 1.0), "{:?}", went[9]);
        assert!(
            matches!(went[6], Some((How::Uprooted, _))) && matches!(went[7], Some((How::Snapped(_), _))),
            "{went:?}"
        );
        // The flash splits the dry spruce down its trunk and throws its bark, and it goes over the line and the road; the
        // wet one carries the current down its outside and stands, scarred.
        let [dry, wet] = woods.struck();
        let (dry, wet) = (dry.unwrap(), wet.unwrap());
        println!(
            "dry: {:.2} MPa, {:.2} kg boiled, split {:.1} m, bark {:.1} m², burning {}; wet: {:.3} MPa, split {:.1} m",
            dry.pressure.value() * 1e-6,
            dry.boiled.value(),
            dry.split.value(),
            dry.bark.value(),
            dry.burning,
            wet.pressure.value() * 1e-6,
            wet.split.value()
        );
        assert!(dry.split.value() > 20.0 && dry.bark.value() > 20.0 && wet.split.value() == 0.0);
        assert!(matches!(went[11], Some((How::Sawn(_), _))) && went[12].is_none(), "{:?}", (went[11], went[12]));
        let lies = woods.world.pose(woods.trees()[11].tree.down().unwrap().log).unwrap().position;
        println!("the struck spruce lies at {:.1}, {:.1}, {:.1}", lies.x, lies.y, lies.z);
        assert!(lies.y < 1.5 && lies.z < struck::ACROSS - 5.0, "{lies:?}");
    }
}
