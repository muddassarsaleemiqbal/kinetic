//! Two bridges in one flood (`air-water-hydro.md` §2.5, bench 5): each two spans of concrete over a river 30 m wide, on a pier in its middle. The river rises 3.6 m in six hours and
//! digs its bed away round both piers ([`kn_water_surface::Hole`]). The old bridge's footing lies 1.6 m under the bed: the hole gets under its upstream end, it leans that way into the hole
//! ([`kn_couple_terrain::Spread`]), sinks, and the road over it breaks its back. The other's lies 4 m down, and it stands,
//! though the wood that the river brings lodges at its pier and the hole there goes a third deeper for it ([`Raft`]).
//!
//! A third, laid out like the old one, has stone round its pier to the highway authority's own rule ([`kn_water_surface::riprap`]): 0.43 m
//! stone, 2.4 m out all round and 1.9 m thick, tipped in under water. The river digs nothing at that pier. The hole moves out to the
//! apron's own edge, which is where such an apron goes, and the edge holds because it is thick enough to stand the bed falling round it.
//!
//! A minute and a half of the flood go by in a frame, but while something moves.

use kn_couple_terrain::{Bearing, Spread};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{Assembly, BodyDesc, BodyId, Material, Part, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians, Seconds};
use kn_water_surface::riprap::{Apron, Place};
use kn_water_surface::{Hole, Nose, Pier, Raft, Stream, manning};

use super::boat::GRAVITY;
use super::fleet::PER_FRAME;

/// The river's banks along the bridges, m, its bed under the roads, its roughness, its slope and its gravelly sand's median grain, m.
const BANK: f64 = 15.0;
const BED: f64 = -6.0;
const ROUGH: f64 = 0.030;
const FALL: f64 = 0.0015;
const GRAIN: Meters = Meters::new(0.002);
/// Where across the river's run the bridges lie, m, the first upstream, how deep each pier's footing lies under the bed, and whether stone
/// is laid round its pier.
const BRIDGES: [(f64, f64, bool); 3] = [(-11.3, 1.6, false), (11.3, 4.0, false), (0.0, 1.6, true)];
/// How far the apron's stone stands proud of the bed where it is drawn, m: the authority's own tested aprons stood 10 to 15 % of a stone
/// out of the bed.
const PROUD: f64 = 0.05;
/// The spans: how long, thick and wide, m; and a pier's stem and footing: across the river's run, up and along it.
const SPAN: DVec3 = DVec3::new(15.6, 0.8, 7.0);
const STEM: DVec3 = DVec3::new(1.2, 0.0, 6.0);
const FOOTING: DVec3 = DVec3::new(2.4, 1.0, 7.0);
/// What the spans' box girders rest on, on top of the stem: as far apart as such a girder's webs stand.
const PLINTH: DVec3 = DVec3::new(1.2, 0.3, 2.4);
/// Concrete, kg/m³, and its friction on concrete.
const HEAVY: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(2_400.0);
const GRIPS: f64 = 0.6;
/// The bed's soil: dense gravelly sand under water at 33°, 25 MN/m³ under a footing this wide (Terzaghi, *Géotechnique* 5, 1955, table 1, for dense sand); and how steep a hole's sides stand
/// along the water's way from the nose; by its flanks, half as steep (estimate).
const SAND: Bearing = Bearing {
    cohesion: Pascals::new(0.0),
    friction: Radians::new(0.576),
    weight: PascalsPerMeter::new(10_000.0),
    subgrade: PascalsPerMeter::new(25e6),
};
const FLANK: f64 = 0.5;
/// How deep the river runs before and in the flood, m, and when it has risen, begins to fall and has fallen, h.
const DEPTHS: [f64; 2] = [1.0, 4.6];
const HOURS: [f64; 3] = [6.0, 12.0, 22.0];
/// The flood that goes by in a frame, s.
const FRAME: f64 = 90.0;
/// A bridge that moves faster than this holds the flood's clock, m/s, for so many frames after.
const MOVES: f64 = 0.02;
const WATCHED: u32 = 60;
/// How far a road hangs down in its middle before it is shut, m.
const SHUT: f64 = 0.15;
/// How high over a body's middle its mark is, m.
const MARK: f64 = 3.0;
/// The drag of a square block across the water, and the water, kg/m³.
const DRAG: f64 = 1.4;
const WATER: f64 = 1_000.0;
/// How deep the ground under the river goes that the holes can dig, m, how far to either side of the piers it is drawn in columns, and their side.
const DEEP: f64 = 4.0;
const COLUMNS: f64 = 4.0;
const COLUMN: f64 = 1.0;
/// Where the ground is drawn along the river, m.
const REACH: f64 = 24.0;

/// The wood that lodges at the deep bridge's pier: from when until when it comes, h, how many logs, how long the longest is, how far they reach up the river and how deep they lie, m.
const COMES: [f64; 2] = [3.0, 7.0];
const LOGS: u32 = 22;
const LONGEST: f64 = 8.0;
const RAFT: [f64; 2] = [3.0, 1.2];

/// A hole at a pier: where the footing's nose is along the river, and how deep it is there, m.
#[derive(Clone, Copy)]
struct Dug {
    nose: f64,
    deep: f64,
}

impl Dug {
    /// The bed's height at `(x, z)`. The hole's sides rise away from the nose and the flanks, and go in under the footing as steeply.
    fn bed(&self, x: f64, z: f64) -> f64 {
        let steep = det::tan(SAND.friction.value());
        let (past, inward) = (z - self.nose, 0.5 * FOOTING.x - x.abs());
        let along = past.clamp(0.0, FOOTING.z);
        let rises = if past > 0.0 && past < FOOTING.z && inward > 0.0 {
            past.min(FLANK * past + inward)
        } else {
            det::hypot((-past).max(0.0), (-inward).max(0.0)) + FLANK * along + (past - FOOTING.z).max(0.0)
        };
        BED - (self.deep - steep * rises).max(0.0)
    }
}

/// One bridge.
struct Bridge {
    along: f64,
    base: f64,
    pier: BodyId,
    spans: [BodyId; 2],
    /// Whether driftwood lodges at it.
    catches: bool,
    footing: Spread,
    hole: Hole,
    /// The stone round its pier, if it has any, and the hole the river digs in the bed round that stone.
    apron: Option<Apron>,
    around: Hole,
    /// Where a mark over each of its bodies was a frame ago, to see it move.
    marks: [DVec3; 3],
    /// When its road gave way, h.
    gave: Option<f64>,
}

/// How a bridge gets on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stands {
    /// How deep its pier's footing lies under the bed, and the hole at the pier.
    pub base: Meters,
    /// That hole.
    pub hole: Meters,
    /// The share of its footing that has ground under it, and how hard the hardest pressed of that is, over what it bears.
    pub share: f64,
    /// That pressure's share.
    pub pressed: f64,
    /// How far its pier leans, degrees.
    pub leans: f64,
    /// How far its road hangs down over the pier.
    pub sags: Meters,
    /// Whether driftwood lies at its pier.
    pub wood: bool,
    /// The stone laid round its pier, if any, and how much of that apron has gone.
    pub stone: Option<Meters>,
    /// That share.
    pub gone: f64,
    /// When that was too far for a car, h into the flood.
    pub gave: Option<f64>,
}

/// The river and its bridges.
pub struct Washout {
    world: World,
    bridges: Vec<Bridge>,
    /// The flood's clock.
    flood: Seconds,
    /// Frames its clock still waits.
    waits: u32,
}

/// How deep the river runs `hours` into the flood, m.
fn runs(hours: f64) -> f64 {
    let ease = |t: f64| {
        let t = t.clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    };
    let [up, down, over] = HOURS;
    let share = ease(hours / up) - ease((hours - down) / (over - down));
    DEPTHS[0] + (DEPTHS[1] - DEPTHS[0]) * share
}

/// The apron the highway authority's rule asks for at a pier of this bridge's, at the flood's deepest, tipped in under water.
fn apron() -> Apron {
    let depth = Meters::new(DEPTHS[1]);
    let speed = MetersPerSecond::new(manning(Meters::new(2.0 * BANK), depth, ROUGH, FALL));
    let flood = Stream { depth, speed, grain: GRAIN };
    let pier =
        Pier { wide: Meters::new(STEM.x), long: Meters::new(STEM.z), nose: Nose::Round, skew: Radians::new(0.0) };
    Apron::asked(&flood, &pier, Place::Open, true)
}

impl Bridge {
    fn new(world: &mut World, (along, deep, stoned): (f64, f64, bool)) -> Option<Self> {
        let base = BED - deep;
        let concrete = Material { density: HEAVY, friction: GRIPS, ..Material::CONCRETE };
        // From its footing's top to under the spans.
        let (foot, top) = (base + FOOTING.y, -SPAN.y);
        let stem = DVec3::new(STEM.x, top - foot - PLINTH.y, STEM.z);
        let parts = [
            (Part::new(Shape::cuboid(FOOTING), DVec3::Y * (0.5 * FOOTING.y)), concrete),
            (Part::new(Shape::cuboid(stem), DVec3::Y * (FOOTING.y + 0.5 * stem.y)), concrete),
            (Part::new(Shape::cuboid(PLINTH), DVec3::Y * (FOOTING.y + stem.y + 0.5 * PLINTH.y)), concrete),
        ];
        let at = Pose::at(DVec3::new(0.0, base, along));
        let like = BodyDesc::dynamic(Shape::cuboid(FOOTING), concrete, at);
        let (pier, frame) = world.add_assembly(&Assembly::of(&parts)?, &like).ok()?;
        let under = frame.inverse().transform_point(DVec3::ZERO);
        let size = [FOOTING.x, FOOTING.z].map(Meters::new);
        let footing = Spread::new(world, pier, (under, size), [4, 10], SAND)?;
        let mut span = |side: f64| {
            let at = Pose::at(DVec3::new(side * (0.5 * SPAN.x + 0.05), -0.5 * SPAN.y, along));
            world.add_body(&BodyDesc::dynamic(Shape::cuboid(SPAN), concrete, at)).ok()
        };
        let spans = [span(-1.0)?, span(1.0)?];
        let catches = along > 0.0;
        Some(Self {
            along,
            base,
            pier,
            spans,
            catches,
            footing,
            hole: Hole::default(),
            apron: stoned.then(apron),
            around: Hole::default(),
            marks: [DVec3::ZERO; 3],
            gave: None,
        })
    }

    /// Its apron of stone as a slab on the bed, standing a little proud of it, to draw.
    fn stones(&self) -> Option<(DVec3, Pose)> {
        let apron = self.apron.filter(|apron| apron.gone < 1.0)?;
        let (out, thick) = (2.0 * apron.reach.value(), apron.thick.value());
        let size = DVec3::new(FOOTING.x + out, thick, FOOTING.z + out);
        Some((size, Pose::at(DVec3::new(0.0, BED + PROUD - 0.5 * thick, self.along))))
    }

    /// The hole at its pier.
    const fn dug(&self) -> Dug {
        Dug { nose: self.along - 0.5 * FOOTING.z, deep: self.hole.deep.value() }
    }

    /// What of the bed still lies over its footing's underside, at the nose.
    fn cover(&self) -> Meters {
        Meters::new((BED - self.hole.deep.value() - self.base).max(0.0))
    }

    /// The wood at its pier's nose, `hours` into the flood.
    fn raft(&self, hours: f64) -> Raft {
        if !self.catches || hours <= COMES[0] {
            return Raft::default();
        }
        // The first long logs make it wide, and the rest fill it up.
        let share = ((hours - COMES[0]) / (COMES[1] - COMES[0])).clamp(0.0, 1.0);
        let [long, thick] = RAFT.map(|m| Meters::new(m * share));
        Raft { wide: Meters::new(LONGEST * det::sqrt(share)), long, thick }
    }

    /// `dt` of `stream` at its pier: its stem's width counts until its footing is bare, and then that one's. Where stone lies round it, the
    /// river digs the bed round the apron instead, taken at half the depth it would dig at the pier itself because the apron is flat and not
    /// a pier, which is an estimate; and the apron goes as that bed falls below its own thickness.
    fn washes(&mut self, stream: &Stream, raft: &Raft, dt: Seconds) {
        let bare = BED - self.hole.deep.value() < self.base + FOOTING.y;
        let wide = raft.widens(stream, Meters::new(if bare { FOOTING.x } else { STEM.x }));
        let pier = Pier { wide, long: Meters::new(STEM.z), nose: Nose::Round, skew: Radians::new(0.0) };
        if let Some(apron) = &mut self.apron {
            self.around.step(stream, &pier, dt);
            let around = Meters::new(0.5 * self.around.deep.value());
            apron.step(stream, &pier, Place::Open, around, dt);
            apron.lets(&mut self.hole, stream, &pier, dt);
        } else {
            self.hole.step(stream, &pier, dt);
        }
        self.hole.deep = Meters::new(self.hole.deep.value().min(DEEP + 0.5));
    }

    /// The water's push and lift on what of it is in the water.
    fn wades(&self, world: &mut World, level: f64, speed: f64) {
        let pier = DVec3::new(STEM.x, -SPAN.y - self.base, STEM.z);
        for (body, size) in [(self.pier, pier), (self.spans[0], SPAN), (self.spans[1], SPAN)] {
            let (Some(pose), Some((v, _))) = (world.pose(body), world.velocity(body)) else { continue };
            let tall = (pose.rotation * (DVec3::X * size.x)).y.abs()
                + (pose.rotation * (DVec3::Y * size.y)).y.abs()
                + (pose.rotation * (DVec3::Z * size.z)).y.abs();
            let wet = ((level - (pose.position.y - 0.5 * tall)) / tall).clamp(0.0, 1.0);
            if wet <= 0.0 {
                continue;
            }
            let past = DVec3::Z * speed - v;
            let faces =
                size.x * size.y * past.z.abs() + size.y * size.z * past.x.abs() + size.x * size.z * past.y.abs();
            let push = past * (0.5 * DRAG * WATER * faces * wet);
            let lift = DVec3::Y * (WATER * GRAVITY * size.x * size.y * size.z * wet);
            world.apply_force(body, push + lift, pose.position);
        }
    }

    /// How far the quickest of it has gone since it was last asked, m. A resting body's own velocity is no measure of it: the contacts that hold it up leave some in it.
    fn moves(&mut self, world: &World) -> f64 {
        let marks = [self.pier, self.spans[0], self.spans[1]]
            .map(|b| world.pose(b).map_or(DVec3::ZERO, |p| p.transform_point(DVec3::Y * MARK)));
        let gone = marks.iter().zip(self.marks).map(|(now, was)| now.distance(was)).fold(0.0, f64::max);
        self.marks = marks;
        gone
    }

    /// How far its road hangs down over the pier, m: twice as far as its spans' middles have gone down.
    fn sags(&self, world: &World) -> f64 {
        let down = |b: &BodyId| world.pose(*b).map_or(0.0, |p| -0.5 * SPAN.y - p.position.y);
        self.spans.iter().map(down).sum()
    }

    /// How far its pier leans, rad.
    fn leans(&self, world: &World) -> f64 {
        world.pose(self.pier).map_or(0.0, |p| (p.rotation * DVec3::Y).angle_between(DVec3::Y))
    }
}

impl Default for Washout {
    fn default() -> Self {
        Self::new()
    }
}

impl Washout {
    /// How far from the middle the river goes across and along, m.
    pub const HALF: [f64; 2] = [BANK, REACH];

    /// The bridges over the river before the flood.
    #[must_use]
    pub fn new() -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        // The banks with a seat for the spans in them, the bed either side of the piers, and what lies under the piers' ground.
        let (seat, back) = (0.6, 14.0);
        // The labs tell what a body is made of by its density, and what stands fixed needs none.
        let earth = Material { density: KilogramsPerCubicMeter::new(700.0), ..Material::CONCRETE };
        for side in [-1.0, 1.0] {
            let low = DVec3::new(back + seat, 10.0, 2.0 * REACH);
            let of = |stuff: Material, size: DVec3, x: f64, top: f64| {
                BodyDesc::fixed(Shape::cuboid(size), stuff, Pose::at(DVec3::new(side * x, top - 0.5 * size.y, 0.0)))
            };
            let _ = world.add_body(&of(earth, low, BANK + 0.5 * low.x, -SPAN.y));
            let road = DVec3::new(back - 0.15, SPAN.y - 0.02, 2.0 * REACH);
            let _ = world.add_body(&of(Material::CONCRETE, road, BANK + seat + 0.15 + 0.5 * road.x + 0.3, 0.0));
            let bed = DVec3::new(BANK - COLUMNS, 5.0, 2.0 * REACH);
            let _ = world.add_body(&of(earth, bed, COLUMNS + 0.5 * bed.x, BED));
        }
        let under = DVec3::new(2.0 * COLUMNS, 2.0, 2.0 * REACH);
        let at = Pose::at(DVec3::Y * (BED - DEEP - 0.6 - 0.5 * under.y));
        let _ = world.add_body(&BodyDesc::fixed(Shape::cuboid(under), earth, at));
        let bridges = BRIDGES.into_iter().filter_map(|b| Bridge::new(&mut world, b)).collect();
        Self { world, bridges, flood: Seconds::new(0.0), waits: 0 }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The flood's clock, h.
    #[must_use]
    pub fn hours(&self) -> f64 {
        self.flood.value() / 3_600.0
    }

    /// The river as it comes at the piers.
    #[must_use]
    pub fn stream(&self) -> Stream {
        let depth = Meters::new(runs(self.hours()));
        let speed = MetersPerSecond::new(manning(Meters::new(2.0 * BANK), depth, ROUGH, FALL));
        Stream { depth, speed, grain: GRAIN }
    }

    /// The water's height at `(x, z)`, m, and under the ground where the river is not.
    #[must_use]
    pub fn water(&self, x: f64) -> f64 {
        if x.abs() <= BANK { BED + runs(self.hours()) } else { BED - 1.0 }
    }

    /// The bed round the piers with its holes, as columns: how big, m, and where.
    #[must_use]
    pub fn columns(&self) -> Vec<(DVec3, Pose)> {
        let size = DVec3::new(COLUMN, DEEP + 0.55, COLUMN);
        let steps = |far: f64| {
            (0..64_u32)
                .map(move |n| (f64::from(n) + 0.5) * COLUMN - far)
                .take_while(move |x| *x < far)
                .collect::<Vec<_>>()
        };
        let bed = |x: f64, z: f64| self.bridges.iter().map(|b| b.dug().bed(x, z)).fold(BED, f64::min);
        let columns = steps(COLUMNS)
            .into_iter()
            .flat_map(|x| steps(REACH).into_iter().map(move |z| (x, z)))
            // A little along, so that no column's side lies in one plane with a pier's end.
            .map(|(x, z)| (size, Pose::at(DVec3::new(x, bed(x, z) - 0.5 * size.y, z + 0.04))));
        columns.chain(self.bridges.iter().filter_map(Bridge::stones)).collect()
    }

    /// The driftwood at the piers: each log and where it lies.
    #[must_use]
    pub fn drift(&self) -> Vec<(Shape, Pose)> {
        let level = BED + runs(self.hours());
        let lodged = |b: &Bridge| {
            let raft = b.raft(self.hours());
            let full = raft.thick.value() / RAFT[1];
            let nose = b.along - 0.5 * STEM.z;
            // Where each lies follows from its number alone, so a log that has lodged stays where it is.
            let log = move |n: u32| {
                let (k, turn) = (f64::from(n), f64::from(n) * 2.4);
                let up = (k + 0.5) / f64::from(LOGS);
                let (long, thick) = (LONGEST * (1.0 - 0.6 * up), 0.13 + 0.07 * libm::sin(turn).abs());
                let away = 0.3 + RAFT[0] * libm::fmod(k * 0.618, 1.0);
                let low = RAFT[1] * libm::fmod(k * 0.382, 1.0);
                let place = DVec3::new(0.25 * long * libm::sin(turn), level + 0.15 - low, nose - away);
                let lies = DQuat::from_rotation_y(0.5 * libm::cos(turn)) * DQuat::from_rotation_z(0.08 * libm::sin(k));
                let shape = Shape::Cylinder { half_length: Meters::new(0.5 * long), radius: Meters::new(thick) };
                (shape, Pose::new(place, lies))
            };
            (0..LOGS).take_while(move |n| (f64::from(*n) + 0.5) / f64::from(LOGS) < full).map(log)
        };
        self.bridges.iter().flat_map(lodged).collect()
    }

    /// One 60 fps frame: four steps.
    pub fn frame(&mut self) {
        let stream = self.stream();
        let level = BED + stream.depth.value();
        if self.waits > 0 {
            self.waits -= 1;
        } else if self.hours() < HOURS[2] {
            let (dt, hours) = (Seconds::new(FRAME), self.hours());
            self.flood += dt;
            for bridge in &mut self.bridges {
                let raft = bridge.raft(hours);
                bridge.washes(&stream, &raft, dt);
            }
        }
        let hours = self.hours();
        for _ in 0..PER_FRAME {
            for bridge in &mut self.bridges {
                let (dug, cover) = (bridge.dug(), bridge.cover());
                let _ = bridge.footing.prepare(&mut self.world, &|x, z| dug.bed(x, z).min(bridge.base), cover);
                bridge.wades(&mut self.world, level, stream.speed.value());
                let drags = bridge.raft(hours).drags(&stream).value();
                let nose = DVec3::new(0.0, level - 0.5 * RAFT[1], bridge.along - 0.5 * STEM.z);
                self.world.apply_force(bridge.pier, DVec3::Z * drags, nose);
            }
            self.world.step();
        }
        for bridge in &mut self.bridges {
            if bridge.moves(&self.world) > MOVES / 60.0 {
                self.waits = WATCHED;
            }
            if bridge.sags(&self.world) > SHUT {
                bridge.gave = bridge.gave.or(Some(hours));
            }
        }
    }

    /// How each bridge gets on, the old one first.
    #[must_use]
    pub fn bridges(&self) -> Vec<Stands> {
        let read = |b: &Bridge| {
            let (share, hardest) = b.footing.stands();
            Stands {
                base: Meters::new(BED - b.base),
                hole: b.hole.deep,
                share,
                pressed: hardest.value() / b.footing.bears(b.cover()).value(),
                leans: b.leans(&self.world).to_degrees(),
                sags: Meters::new(b.sags(&self.world)),
                wood: b.raft(self.hours()).wide > Meters::ZERO,
                stone: b.apron.map(|apron| apron.stone),
                gone: b.apron.map_or(0.0, |apron| apron.gone),
                gave: b.gave,
            }
        };
        self.bridges.iter().map(read).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The river comes up to 4.6 m. The hole gets under the old bridge's footing, which leans up the river into it and sinks, and the road hangs down over it; the other's, its hole as deep as
    /// the first's before that got its wider footing into the stream, stands as it did.
    #[test]
    fn the_old_bridge_gives_way_and_the_deep_one_stands() {
        let mut flood = Washout::new();
        let mut frames = 0;
        while flood.hours() < HOURS[2] && frames < 60 * 90 {
            flood.frame();
            frames += 1;
        }
        let now = flood.bridges();
        println!("{now:.2?}");
        let [old, deep, stoned] = [0, 1, 2].map(|k| now.get(k).copied().unwrap_or_else(|| panic!("no bridge {k}")));
        assert!(old.gave.is_some_and(|h| (6.0..14.0).contains(&h)) && deep.gave.is_none());
        assert!((0.4..1.5).contains(&old.sags.value()) && (1.0..10.0).contains(&old.leans) && old.share < 0.95);
        let lean = flood.world.pose(flood.bridges[0].pier).unwrap().rotation * DVec3::Y;
        assert!(lean.z < 0.0 && lean.x.abs() < 0.01);
        assert!(deep.leans < 0.1 && deep.sags.value() < 0.02);
        // With no wood at it the hole would be some 2 m deep.
        assert!((2.2..3.8).contains(&deep.hole.value()) && flood.drift().len() == 22);
        // The stone keeps the bed at the third bridge's pier, though it is laid as shallow as the old one.
        println!("{:.2?} m of stone, {:.2} of it gone", stoned.stone, stoned.gone);
        assert!(stoned.gave.is_none() && stoned.hole.value().abs() < 1e-9 && stoned.gone < 0.5);
        assert!(stoned.stone.is_some_and(|stone| (0.40..0.46).contains(&stone.value())));
        assert!(stoned.leans < 0.1 && stoned.sags.value() < 0.02 && stoned.share > 0.99);
    }
}
