//! A walker's lane on the site: a strip of ground along +x, level, a ramp, a flight of stairs, or soft soil, built
//! of fixed boxes in the world, with the ground's height the walk plans its footfalls over.

use kn_couple_person::BOOT;
use kn_couple_person::mantle::Edge;
use kn_math::{DQuat, DVec3, det};
use kn_person::motion::gait::Ground;
use kn_physics::{BodyDesc, Film, Material, Pose, Shape, World};
use kn_terrain_soil::{Bekker, SoilKind, wetted};

use super::pusher::ICE;

/// A lane's half width across, m.
pub const HALF_WIDTH: f64 = 0.8;
/// How far a lane runs from its start before the walker stops, m.
pub const RUN: f64 = 12.0;
/// Where a flight's first riser stands after the lane's start, m: PER-05's 1 m.
const LEAD_IN: f64 = 1.0;
/// The river bank's length, m: a slope of 1 in 10 into [`RIVER_DEPTH`] (estimate, §637); down 1 in 5 a walk falls.
const BANK: f64 = 6.0;
/// The stairs' rise and tread, m: PER-05's 180 mm on 280 mm, and their count.
pub const RISE: f64 = 0.18;
/// The stairs' tread, m.
pub const TREAD: f64 = 0.28;
/// The stairs' count.
pub const STAIRS: u32 = 6;
/// The ford's depth, m, and its current against the walker, m/s: PER-07 (b)'s river that leaves a person wading
/// (`h v` 0.3 m²/s, under Abt et al.'s 0.7–1.2).
pub const RIVER_DEPTH: f64 = 0.6;
/// The ford's current, m/s.
pub const RIVER_SPEED: f64 = 0.5;
/// The pool's depth, m, past where a person swims (`docs/decisions.md` §960), where its bank begins after the start, m, and the
/// bank's rise.
pub const POOL_DEPTH: f64 = 1.7;
const POOL_BANK: f64 = 2.0;
const POOL_RISE: f64 = 0.1;
/// The walled pool's deck over the water, m, and how far after the start its wall stands, m (`docs/decisions.md` §963).
pub const DECK_OVER: f64 = 0.12;
const POOL_WALL: f64 = 3.0;
/// The trench's depth, m: within what a person climbs out of (`docs/decisions.md` §957), and its length before the wall
/// they climb and behind them, m.
pub const TRENCH_DEPTH: f64 = 1.0;
/// How far behind the start the trench's other wall stands, m.
const TRENCH_BACK: f64 = 1.0;
/// Where the ice on an icy yard begins after the start and ends, m.
const ICE_LIES: [f64; 2] = [4.0, 7.0];
/// The floor's friction against a boot's 0.7: the pair's 0.7, dry concrete (§2.4).
pub(super) const FLOOR: Material = Material { friction: 0.7, ..Material::CONCRETE };

/// What a lane is made of.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum LaneKind {
    /// Level concrete.
    Level,
    /// Level, carrying a 20 kg crate in both hands.
    Carrying,
    /// 40 % moisture clay mud (saturation 0.88, as PER-04 (c)) that the boots sink into and print ([`super::Mire`]).
    Mud,
    /// Snow [`super::boots::SNOW`] deep on a firm yard, likewise.
    Snow,
    /// A ramp of this many degrees, up for positive, the whole lane at its grade (as the walk's slope tests: the
    /// crease where a slope meets the level is not walked yet, `docs/decisions.md` §497).
    Ramp(f64),
    /// A flight of [`STAIRS`] stairs of [`RISE`] on [`TREAD`].
    Stairs,
    /// One step this high, m, [`LEAD_IN`] ahead, up onto a level that goes on to the lane's end: a truck's 380 mm is walked up, a block of 480 mm not (PER-05).
    Step(f64),
    /// From [`LEAD_IN`] on, down a bank [`BANK`] long into a river [`RIVER_DEPTH`] deep flowing at [`RIVER_SPEED`]
    /// against the walker, over a level bed (PER-07 (b)'s wading river).
    River,
    /// The same river over the whole lane: a wader standing in it from the start (PER-07 (b)'s stance).
    Ford,
    /// A level yard with 3 m of ice across it: walked up to, crossed a careful step at a time, and walked on from (§966).
    Icy,
    /// From the bottom of a trench [`TRENCH_DEPTH`] deep, its wall [`LEAD_IN`] ahead: up to it, out over the edge, and on over
    /// the level ground above (PER-21 (a)).
    Trench,
    /// From still water [`POOL_DEPTH`] deep, swimming, up a bank of 1 in 10 and out of it on foot.
    Pool,
    /// From water as deep to a wall, and by the arms out over its edge, [`DECK_OVER`] above it.
    WalledPool,
}

impl LaneKind {
    /// The speed walked on it, m/s: 1.0 on the level and ramps (the walk's tested speed, `docs/decisions.md` §428),
    /// 0.6 up stairs (PER-05's, §441), and through the river the 0.3 its depth and current let anyone wade at (§637).
    #[must_use]
    pub fn speed(self) -> f64 {
        match self {
            Self::Stairs | Self::Pool | Self::WalledPool | Self::Step(_) => 0.6,
            Self::River | Self::Ford => 0.3,
            _ => 1.0,
        }
    }

    /// What its strip is of: concrete, or its soil as heavy as that lies.
    #[must_use]
    pub fn ground(self) -> Material {
        let soil = match self {
            Self::Mud => SoilKind::Clay,
            Self::Snow => SoilKind::Snow,
            _ => return FLOOR,
        };
        Material { density: soil.params().bank_density, ..FLOOR }
    }

    /// Its soil's pressure–sinkage law, for soft ground.
    #[must_use]
    pub fn soil(self) -> Option<Bekker> {
        match self {
            Self::Mud => Some(wetted(SoilKind::Clay, super::boots::WET)),
            Self::Snow => Some(SoilKind::Snow.params().sinkage),
            _ => None,
        }
    }
}

/// A lane: its kind, where it starts along x, and its centre line across, at a floor height.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lane {
    /// What it is.
    pub kind: LaneKind,
    /// Its start along x, m.
    pub start: f64,
    /// Its centre line along z, m.
    pub z: f64,
    /// The floor's height, m.
    pub floor: f64,
}

impl Lane {
    /// The ground's height under `x` along the lane, m.
    #[must_use]
    pub fn height_at(&self, x: f64) -> f64 {
        let along = x - self.start - LEAD_IN;
        let over = match self.kind {
            LaneKind::Ramp(deg) => det::tan(deg.to_radians()) * (x - self.start),
            LaneKind::Stairs => {
                if along < 0.0 {
                    0.0
                } else {
                    RISE * ((along / TREAD).floor() + 1.0).min(f64::from(STAIRS))
                }
            }
            LaneKind::River => -RIVER_DEPTH * det::clamp(along / BANK, 0.0, 1.0),
            LaneKind::Trench if along < 0.0 => -TRENCH_DEPTH,
            LaneKind::Pool => det::clamp(POOL_RISE * (x - self.start - POOL_BANK) - POOL_DEPTH, -POOL_DEPTH, 0.0),
            LaneKind::WalledPool if x - self.start < POOL_WALL => -DECK_OVER - POOL_DEPTH,
            LaneKind::Step(high) if along >= 0.0 => high,
            _ => 0.0,
        };
        self.floor + over
    }

    /// The edge its worker climbs over, if it starts in a trench or a walled pool.
    #[must_use]
    pub fn edge(&self) -> Option<Edge> {
        let wall = match self.kind {
            LaneKind::Trench => LEAD_IN,
            LaneKind::WalledPool => POOL_WALL,
            _ => return None,
        };
        Some(Edge { at: DVec3::new(self.start + wall, self.floor, self.z), over: DVec3::X, bears: None })
    }

    /// The stretch of it that is ice, along x, m.
    #[must_use]
    pub fn ice(&self) -> Option<[f64; 2]> {
        (self.kind == LaneKind::Icy).then(|| ICE_LIES.map(|x| self.start + x))
    }

    /// The river or the pool the lane goes through, if it does: level with its bank, or over the ford.
    #[must_use]
    pub fn water(&self) -> Option<kn_couple_person::water::Water> {
        let (level, speed) = match self.kind {
            LaneKind::River => (self.floor, RIVER_SPEED),
            LaneKind::Ford => (self.floor + RIVER_DEPTH, RIVER_SPEED),
            LaneKind::Pool => (self.floor, 0.0),
            LaneKind::WalledPool => (self.floor - DECK_OVER, 0.0),
            _ => return None,
        };
        Some(kn_couple_person::water::Water {
            level,
            density: kn_person::balance::water::FRESH_WATER,
            current: DVec3::new(-speed, 0.0, 0.0),
            jacket: 0.0,
        })
    }

    /// How far a lap goes, m: [`RUN`], and out of a pool past its bank.
    #[must_use]
    pub fn run(&self) -> f64 {
        match self.kind {
            LaneKind::Pool => POOL_BANK + POOL_DEPTH / POOL_RISE + 3.0,
            LaneKind::WalledPool => POOL_WALL + 5.0,
            _ => RUN,
        }
    }

    /// The water of [`Self::water`] as a box, for a picture: its middle and its size, world, m; from the bank's edge to the
    /// strip's end, over the strip's width, down to the bed.
    #[must_use]
    pub fn water_box(&self) -> Option<(DVec3, DVec3)> {
        let level = self.water()?.level;
        let far = self.start + self.run() + 4.0;
        let (from, to, deep) = match self.kind {
            LaneKind::River => (self.start + LEAD_IN, far, RIVER_DEPTH),
            LaneKind::Pool => (self.start - 2.0, self.start + POOL_BANK + POOL_DEPTH / POOL_RISE, POOL_DEPTH),
            LaneKind::WalledPool => (self.start - 2.0, self.start + POOL_WALL, POOL_DEPTH),
            _ => (self.start - 2.0, far, RIVER_DEPTH),
        };
        let middle = DVec3::new(0.5 * (from + to), level - 0.5 * deep, self.z);
        Some((middle, DVec3::new(to - from, deep, 2.0 * self.half_width() + 0.4)))
    }

    /// Its half width across, m: [`HALF_WIDTH`], and a pool twice that and more, for a swimmer keeps no line to the centimetre.
    #[must_use]
    pub fn half_width(&self) -> f64 {
        if matches!(self.kind, LaneKind::Pool | LaneKind::WalledPool) { 2.5 * HALF_WIDTH } else { HALF_WIDTH }
    }

    /// The ground's normal at the start, world.
    #[must_use]
    pub fn normal(&self) -> DVec3 {
        match self.kind {
            LaneKind::Ramp(deg) => {
                let a = deg.to_radians();
                DVec3::new(-det::sin(a), det::cos(a), 0.0)
            }
            _ => DVec3::Y,
        }
    }

    /// Where the middle of its strip is; a ramp is the strip, and a flight or a step stands on it.
    pub(super) fn strip(&self) -> Pose {
        let x = self.start - 2.0 + 0.5 * (RUN + 6.0);
        let level =
            if matches!(self.kind, LaneKind::Stairs | LaneKind::Step(_)) { self.floor } else { self.height_at(x) };
        let position = DVec3::new(x, level, self.z) - self.normal() * 0.5;
        Pose { position, rotation: DQuat::from_rotation_arc(DVec3::Y, self.normal()) }
    }

    /// Its shape.
    pub(super) fn shape(&self) -> Shape {
        Shape::cuboid(DVec3::new((self.run() + 6.0) / self.normal().y, 1.0, 2.0 * HALF_WIDTH + 0.4))
    }

    /// Builds its ground in `world`: a floor strip from 2 m before its start to 4 m past its run (tilted, for a
    /// ramp), and its stairs on it to the strip's end.
    ///
    /// # Errors
    ///
    /// A box the world refuses.
    pub fn build(&self, world: &mut World) -> Result<(), kn_physics::BodyError> {
        let length = self.run() + 6.0;
        if matches!(self.kind, LaneKind::River | LaneKind::Pool) {
            return self.build_bed(world, length);
        }
        if self.kind == LaneKind::Trench {
            let back = self.start - TRENCH_BACK;
            let sides = [
                (back, self.start + LEAD_IN, -TRENCH_DEPTH),
                (self.start - 3.0, back, 0.0),
                (self.start + LEAD_IN, self.start - 2.0 + length, 0.0),
            ];
            return self.build_walls(world, &sides, TRENCH_DEPTH);
        }
        if let Some([from, to]) = self.ice() {
            self.build_walls(world, &[(self.start - 2.0, from, 0.0), (to, self.start - 2.0 + length, 0.0)], 0.0)?;
            let size = DVec3::new(to - from, 1.0, 2.0 * self.half_width() + 0.4);
            let at = DVec3::new(0.5 * (from + to), self.floor - 0.5, self.z);
            let ice = world.add_body(&BodyDesc::fixed(Shape::cuboid(size), ICE, Pose::at(at)))?;
            world.set_film(ice, Film::ICED);
            return Ok(());
        }
        if self.kind == LaneKind::WalledPool {
            let wall = self.start + POOL_WALL;
            let deep = DECK_OVER + POOL_DEPTH;
            let sides = [(self.start - 2.0, wall, -deep), (wall, self.start - 2.0 + length, 0.0)];
            return self.build_walls(world, &sides, deep);
        }
        world.add_body(&BodyDesc::fixed(self.shape(), self.kind.ground(), self.strip()))?;
        if let LaneKind::Step(high) = self.kind {
            let x = self.start + LEAD_IN;
            let size = DVec3::new(self.start - 2.0 + length - x, high, 2.0 * HALF_WIDTH);
            let at = DVec3::new(x + 0.5 * size.x, self.floor + 0.5 * high, self.z);
            world.add_body(&BodyDesc::fixed(Shape::cuboid(size), FLOOR, Pose::at(at)))?;
        }
        if self.kind == LaneKind::Stairs {
            let x0 = self.start + LEAD_IN;
            for k in 1..=STAIRS {
                let x = x0 + TREAD * f64::from(k - 1);
                let rise = RISE * f64::from(k);
                // Each to the strip's end, so the run's last metres are on the flight's top.
                let size = DVec3::new(self.start - 2.0 + length - x, rise, 2.0 * HALF_WIDTH);
                let at = DVec3::new(x + 0.5 * size.x, self.floor + 0.5 * rise, self.z);
                world.add_body(&BodyDesc::fixed(Shape::cuboid(size), FLOOR, Pose::at(at)))?;
            }
        }
        Ok(())
    }

    /// The ground of a lane with a wall in it, `deep` m deep: blocks from one x to another, each with its top over the floor.
    fn build_walls(
        &self,
        world: &mut World,
        blocks: &[(f64, f64, f64)],
        deep: f64,
    ) -> Result<(), kn_physics::BodyError> {
        for &(from, to, top) in blocks {
            // All stand on one level, a metre under the bottom.
            let size = DVec3::new(to - from, top + deep + 1.0, 2.0 * self.half_width() + 0.4);
            let at = DVec3::new(0.5 * (from + to), self.floor + top - 0.5 * size.y, self.z);
            world.add_body(&BodyDesc::fixed(Shape::cuboid(size), FLOOR, Pose::at(at)))?;
        }
        Ok(())
    }

    /// The river's or the pool's strip, `length` long: level to where the bank begins, the bank, and level on.
    fn build_bed(&self, world: &mut World, length: f64) -> Result<(), kn_physics::BodyError> {
        let (bank, over) = if self.kind == LaneKind::Pool {
            (self.start + POOL_BANK, POOL_DEPTH / POOL_RISE)
        } else {
            (self.start + LEAD_IN, BANK)
        };
        for (from, to) in [(self.start - 2.0, bank), (bank, bank + over), (bank + over, self.start - 2.0 + length)] {
            let [a, b] = [from, to].map(|x| DVec3::new(x, self.height_at(x), self.z));
            let along = b - a;
            let normal = DVec3::new(-along.y, along.x, 0.0).normalize_or(DVec3::Y);
            let shape = Shape::cuboid(DVec3::new(along.length(), 1.0, 2.0 * self.half_width() + 0.4));
            let position = (a + b) * 0.5 - normal * 0.5;
            let rotation = DQuat::from_rotation_arc(DVec3::Y, normal);
            world.add_body(&BodyDesc::fixed(shape, FLOOR, Pose { position, rotation }))?;
        }
        Ok(())
    }
}

impl Ground for Lane {
    fn height(&self, x: f64, _z: f64) -> f64 {
        self.height_at(x)
    }

    fn grip(&self, x: f64, _z: f64) -> Option<f64> {
        self.ice()
            .filter(|[from, to]| (*from..*to).contains(&x))
            .map(|_| kn_physics::friction((&BOOT, &Film::DRY), (&ICE, &Film::ICED)))
    }
}

#[cfg(test)]
mod tests {
    use kn_physics::{Settings, World};

    use super::{Lane, LaneKind, RISE, STAIRS};
    use crate::person::Walker;

    /// The stairs rise a riser a tread from their foot and stop at the top; a ramp's height is its grade's.
    #[test]
    fn heights() {
        let stairs = Lane { kind: LaneKind::Stairs, start: 0.0, z: 0.0, floor: 0.0 };
        assert!(stairs.height_at(0.9) == 0.0 && (stairs.height_at(1.01) - RISE).abs() < 1e-12);
        assert!((stairs.height_at(30.0) - RISE * f64::from(STAIRS)).abs() < 1e-12);
        let ramp = Lane { kind: LaneKind::Ramp(5.0), start: 0.0, z: 0.0, floor: 1.0 };
        assert!((ramp.height_at(4.0) - 1.0 - 4.0 * 5.0_f64.to_radians().tan()).abs() < 1e-12);
    }

    /// A worker walks a whole run of every lane on foot, on its feet to the end and at the height the lane says: the
    /// ground they walk is the ground their walk plans over.
    #[test]
    fn every_lane_is_walked_to_its_end() {
        for kind in [
            LaneKind::Level,
            LaneKind::Stairs,
            LaneKind::Mud,
            LaneKind::Snow,
            LaneKind::Ramp(5.0),
            LaneKind::Ramp(10.0),
            LaneKind::River,
            LaneKind::Icy,
            LaneKind::Trench,
            LaneKind::Pool,
            LaneKind::WalledPool,
            LaneKind::Step(0.38),
        ] {
            let lane = Lane { kind, start: 0.0, z: 0.0, floor: 0.0 };
            let mut world = World::new(Settings::default());
            lane.build(&mut world).expect("lane");
            let mut w = Walker::new(&mut world, lane, 2, 0).expect("walker");
            let standing = w.person.pelvis(&world).expect("pelvis").y - lane.height_at(0.0);
            let (mut far, mut over) = (0.0_f64, 0.0);
            let climb = if matches!(kind, LaneKind::Icy | LaneKind::Trench | LaneKind::Pool | LaneKind::WalledPool) {
                25.0
            } else {
                0.0
            };
            for _ in 0..crate::person::walker::steps(lane.run() / kind.speed() + 16.0 + climb) {
                w.control(&mut world);
                world.step();
                let p = w.person.pelvis(&world).expect("pelvis");
                if p.x > far {
                    (far, over) = (p.x, (p.y - lane.height_at(p.x)) / standing);
                }
                w.advance(&mut world).expect("advanced");
                if w.laps + w.falls > 0 {
                    break;
                }
            }
            eprintln!("{kind:?}: {} laps, {} falls, {far:.1} m, the pelvis at {over:.2} there", w.laps, w.falls);
            assert!(w.laps == 1 && w.falls == 0 && far > lane.run() && over > 0.8, "{kind:?}");
        }
    }

    /// A site of one worker on `kind`'s lane, stepped `seconds`, with `at` done to it after the first eight.
    fn lone(kind: LaneKind, seconds: u32, at: impl Fn(&mut crate::person::Site)) -> crate::person::Site {
        let mut site = crate::person::Site::new();
        let lane = Lane { kind, start: 0.0, z: 0.0, floor: 0.0 };
        lane.build(site.world_mut()).expect("lane");
        let w = Walker::new(site.world_mut(), lane, 2, 0).expect("walker");
        site.add_walker(w);
        for n in 0..seconds * 60 {
            if n == 8 * 60 {
                at(&mut site);
            }
            let _ = site.frame();
        }
        site
    }

    /// A block on the head puts a swimmer out: they sink to the bottom and breathe water in.
    #[test]
    fn a_swimmer_struck_on_the_head_sinks() {
        let site = lone(LaneKind::Pool, 40, |s| s.drop_on(0));
        let w = site.walkers().next().expect("swimmer");
        let low = w.person.centre_of_mass(site.world()).0.y;
        let (gone, water, _) = w.breath().expect("under");
        eprintln!("at {low:.2} m, breath {gone:.2} gone, lungs {water:.2} full");
        assert!(w.person.is_out() && low < -1.2 && water > 0.3, "{low}, {gone}, {water}");
    }

    /// A walker pushed over gets up, and walks the lane to its end.
    #[test]
    fn a_walker_pushed_over_walks_on() {
        let site = lone(LaneKind::Level, 45, |s| s.push(0, kn_math::DVec3::new(0.0, 0.0, 260.0)));
        let w = site.walkers().next().expect("walker");
        eprintln!("{} falls, {} laps", w.falls, w.laps);
        assert!(w.falls == 1 && w.laps >= 1, "{} falls, {} laps", w.falls, w.laps);
    }
}
