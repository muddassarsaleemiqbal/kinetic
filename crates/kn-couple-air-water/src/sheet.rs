//! Ice on a lake that vehicles go over, and through (`kn_weather_surface::bearing`): a sheet in tiles a quarter of its characteristic length across.
//!
//! - **Whole**, it is a level that wheels stand on, sagging under them as a plate on water does ([`IceSheet::top`]). It has no body, so a
//!   lake costs nothing.
//! - **Overloaded**, it breaks under the wheel that asks too much, half its characteristic length all round, where a loaded sheet's cracks run
//!   round it (an estimate: a loaded sheet cracks out from the load first and round it at a fraction of that length after). The tiles there go as
//!   floes, bodies the water carries, and what stood on them goes in.
//! - **Beside a hole** the tiles are bodies too, fixed ones, so that a vehicle in the water has an edge to come up against; and the sheet bends
//!   twice as much there, so the edge breaks away under wheels that try to climb on to it.
//! - **Under a load left standing** it creeps, sagging on for hours until the water is level with its top and lies on it in a pool, which
//!   weighs on it in its turn ([`kn_weather_surface::creep`]). Driving on starts its hours again.
//! - **Cracks** open from half its strength, and are counted, one each time a load comes to that: what a driver hears.

use std::collections::{BTreeMap, BTreeSet};

use kn_hydro::HydroMesh;
use kn_math::{DVec3, det};
use kn_physics::{AddedInertia, BodyDesc, BodyId, MassProperties, Material, Pose, Shape, World};
use kn_units::{
    KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Pascals, Seconds,
};
use kn_weather_surface::bearing::{CRACKS, Load, STRENGTH, Sheet};
use kn_weather_surface::creep::Standing;

use crate::hull::HullBody;

/// Ice's density and fresh water's, kg/m³, and cold water's viscosity, Pa·s.
const ICE: f64 = 917.0;
const WATER: f64 = 1_000.0;
const VISCOSITY: f64 = 1.8e-3;
/// A tile's side and a hole's radius, shares of the sheet's characteristic length.
const TILE: f64 = 0.25;
const HOLE: f64 = 0.5;
/// How far apart floes are cut, a share of a tile, so that they do not start touching.
const CUT: f64 = 0.04;

/// How far apart its pieces are drawn, m, a crack's width.
const APART: f64 = 0.02;
/// Fresh ice: its bending strength for a strength, and ice on ice at a slow slide (F. E. Kennedy and others, *J. Glaciology* 46, 2000: 0.05 to 0.1 near
/// melting).
const FROZEN: Material = Material {
    density: KilogramsPerCubicMeter::new(ICE),
    youngs_modulus: Pascals::new(9.0e9),
    yield_strength: STRENGTH,
    ultimate_strength: STRENGTH,
    poissons_ratio: 0.33,
    crushes: None,
    friction: 0.1,
};

/// A tile, by its place along `x` and `z`.
type Tile = (u32, u32);

/// A sheet of ice on level water.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct IceSheet {
    /// Its corner nearest the origin and its size, m along `x` and `z`; the water's level, m.
    pub corner: [f64; 2],
    /// That size.
    pub size: [f64; 2],
    /// That level.
    pub level: f64,
    /// Its thickness.
    pub thick: Meters,
    /// The water's depth under it.
    pub deep: Meters,
    /// How many times it has cracked under a load without breaking.
    pub cracks: u32,
    /// The greatest share of its strength that was asked of it at the last step.
    pub asked: f64,
    /// Whether the water lies over it round what stands on it, so that the load is to come off.
    pub flooded: bool,
    /// How long what stands on it has stood.
    pub stood: Standing,
    side: f64,
    broken: BTreeSet<Tile>,
    edges: BTreeMap<Tile, BodyId>,
    floes: Vec<HullBody>,
    /// What stood on it at the last step, and whether it was cracking.
    loads: Vec<Load>,
    cracking: bool,
}

impl IceSheet {
    /// A whole sheet `thick` over water `deep`, its top a little out of water that stands at `level`.
    #[must_use]
    pub fn new((corner, size): ([f64; 2], [f64; 2]), level: f64, [thick, deep]: [Meters; 2]) -> Self {
        let side = det::max(TILE * Sheet { thick, deep, soft: 1.0 }.length().value(), 0.05);
        Self {
            corner,
            size,
            level,
            thick,
            deep,
            cracks: 0,
            asked: 0.0,
            flooded: false,
            stood: Standing::new(),
            side,
            broken: BTreeSet::new(),
            edges: BTreeMap::new(),
            floes: Vec::new(),
            loads: Vec::new(),
            cracking: false,
        }
    }

    /// The plate it is to a load that comes and goes in seconds, with none of the creep under what stands on it: what it bears is
    /// measured against this, and the creep then asks more of its strength.
    #[must_use]
    pub const fn fresh(&self) -> Sheet {
        Sheet { thick: self.thick, deep: self.deep, soft: 1.0 }
    }

    /// The plate it is now, softened by whatever has stood on it: how far it sags.
    #[must_use]
    pub fn sheet(&self) -> Sheet {
        Sheet { thick: self.thick, deep: self.deep, soft: self.stood.soft() }
    }

    /// The tile at `(x, z)`, if the sheet reaches there.
    fn tile(&self, x: f64, z: f64) -> Option<Tile> {
        let (a, b) = (x - self.corner[0], z - self.corner[1]);
        let within = (0.0..self.size[0]).contains(&a) && (0.0..self.size[1]).contains(&b);
        let whole = |v: f64| whole_under(v / self.side);
        within.then(|| (whole(a), whole(b)))
    }

    /// A tile's middle, `(x, z)`.
    fn middle(&self, (i, j): Tile) -> [f64; 2] {
        [self.corner[0] + (f64::from(i) + 0.5) * self.side, self.corner[1] + (f64::from(j) + 0.5) * self.side]
    }

    /// Whether whole ice lies at `(x, z)`.
    #[must_use]
    pub fn whole(&self, x: f64, z: f64) -> bool {
        self.tile(x, z).is_some_and(|t| !self.broken.contains(&t))
    }

    /// The height of its top at `(x, z)`, sagging under what stood on it at the last step; none where it is broken or ends.
    #[must_use]
    pub fn top(&self, x: f64, z: f64) -> Option<f64> {
        let sag = self.sheet().sag([x, z], &self.loads).value();
        self.whole(x, z).then(|| self.level + self.thick.value() * (1.0 - ICE / WATER) - sag)
    }

    /// The floes broken out of it, to draw.
    pub fn floes(&self) -> impl Iterator<Item = BodyId> {
        self.floes.iter().map(|f| f.body)
    }

    /// Its whole ice as boxes to draw, each a run of tiles along `x`, its size, m, and where it lies; the tiles beside a hole are bodies and
    /// not among them.
    #[must_use]
    pub fn runs(&self) -> Vec<(DVec3, Pose)> {
        let [long, wide] = self.size.map(|m| whole_under(m / self.side));
        let mut out = Vec::new();
        for j in 0..=wide {
            let mut from = None;
            for i in 0..=long + 1 {
                let [x, z] = self.middle((i, j));
                let lies = self.whole(x, z) && !self.edges.contains_key(&(i, j));
                match (lies, from) {
                    (true, None) => from = Some(i),
                    (false, Some(first)) => {
                        from = None;
                        let (a, b) = (self.lies((first, j)).position, self.lies((i.saturating_sub(1), j)).position);
                        let size = DVec3::new(b.x - a.x + self.side, self.thick.value(), self.side);
                        out.push((size - DVec3::new(APART, 0.0, APART), Pose::at((a + b) * 0.5)));
                    }
                    _ => {}
                }
            }
        }
        out
    }

    /// How far `(x, z)` is from the nearest broken tile's edge.
    fn clear(&self, [x, z]: [f64; 2]) -> Meters {
        let off = |&t: &Tile| {
            let [a, b] = self.middle(t);
            let [dx, dz] = [(x - a).abs(), (z - b).abs()].map(|d| det::max(d - 0.5 * self.side, 0.0));
            det::hypot(dx, dz)
        };
        Meters::new(self.broken.iter().map(off).fold(f64::MAX, det::min))
    }

    /// Before a step of `dt`: the water carries the floes, and the sheet bears `loads`, each going at its speed. Where it broke, m, if it did.
    pub fn step(&mut self, world: &mut World, loads: &[(Load, MetersPerSecond)], dt: Seconds) -> Option<[f64; 2]> {
        let level = Meters::new(self.level);
        for floe in &mut self.floes {
            let _ = floe.load(world, KilogramsPerCubicMeter::new(WATER), &|_| level);
        }
        let on: Vec<(Load, MetersPerSecond)> =
            loads.iter().filter(|(l, _)| self.whole(l.at[0], l.at[1]) && l.force.value() > 0.0).copied().collect();
        self.loads = on.iter().map(|&(l, _)| l).collect();
        let fastest = on.iter().map(|&(_, s)| s.value().abs()).fold(0.0, det::max);
        self.stood.step(MetersPerSecond::new(fastest), dt);
        self.pools();
        let sheet = self.fresh();
        let asks = |(n, &(load, speed)): (usize, &(Load, MetersPerSecond))| {
            let bent = sheet.stress(n, &self.loads) * (sheet.driven(speed) * sheet.edge(self.clear(load.at)));
            (bent * self.stood.grown() / STRENGTH, load.at)
        };
        let most = on.iter().enumerate().map(asks).max_by(|a, b| a.0.total_cmp(&b.0));
        let (asked, at) = most.unwrap_or((0.0, [0.0; 2]));
        self.asked = asked;
        let cracking = asked >= CRACKS;
        self.cracks += u32::from(cracking && !self.cracking);
        self.cracking = cracking;
        if asked < 1.0 {
            return None;
        }
        self.gives(world, at);
        Some(at)
    }

    /// The water that has come up over it lies in a pool round the heaviest of its loads and weighs on it there, once it has sagged by its
    /// freeboard. One pool is taken for all of them, a vehicle's wheels sagging one dish between them.
    fn pools(&mut self) {
        let sheet = self.sheet();
        let heaviest = |(n, load): (usize, &Load)| (load.force.value(), n);
        let under = self.loads.iter().enumerate().map(heaviest).max_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, n)| n);
        let pool = under.and_then(|n| {
            let force = sheet.pool(n, &self.loads);
            let at = self.loads.get(n)?.at;
            (force.value() > 0.0).then_some(Load { at, force, foot: sheet.length() })
        });
        self.flooded = pool.is_some();
        self.loads.extend(pool);
    }

    /// It breaks round `at`.
    fn gives(&mut self, world: &mut World, at: [f64; 2]) {
        let reach = det::max(HOLE * self.fresh().length().value(), self.side);
        let near = |t: Tile, reach: f64| {
            let [x, z] = self.middle(t);
            det::hypot(x - at[0], z - at[1]) <= reach && self.whole(x, z)
        };
        let [long, wide] = self.size.map(|m| whole_under(m / self.side));
        let tiles = || (0..=long).flat_map(move |i| (0..=wide).map(move |j| (i, j)));
        let goes: Vec<Tile> = tiles().filter(|&t| near(t, reach)).collect();
        // Every tile beside one of those is within a tile and its corner of them.
        let edges: Vec<Tile> = tiles().filter(|&t| near(t, reach + 1.5 * self.side) && !near(t, reach)).collect();
        for tile in goes {
            self.broken.insert(tile);
            if let Some(edge) = self.edges.remove(&tile) {
                let _ = world.remove_body(edge);
            }
            self.floes.extend(self.floe(world, tile));
        }
        for tile in edges.into_iter().filter(|t| !self.edges.contains_key(t)).collect::<Vec<_>>() {
            let slab = Shape::cuboid(DVec3::new(self.side, self.thick.value(), self.side));
            let edge = world.add_body(&BodyDesc::fixed(slab, FROZEN, self.lies(tile)));
            self.edges.extend(edge.ok().map(|edge| (tile, edge)));
        }
    }

    /// Where a tile lies in the whole sheet, afloat.
    fn lies(&self, tile: Tile) -> Pose {
        let [x, z] = self.middle(tile);
        let h = self.thick.value();
        Pose::at(DVec3::new(x, self.level + h * (0.5 - ICE / WATER), z))
    }

    /// A tile as a floe.
    fn floe(&self, world: &mut World, tile: Tile) -> Option<HullBody> {
        let (side, h) = (self.side * (1.0 - CUT), self.thick.value());
        let size = DVec3::new(side, h, side);
        let mass = ICE * side * side * h;
        let [flat, round] = [mass * (side * side + h * h) / 12.0, mass * side * side / 6.0];
        let mut desc = BodyDesc::dynamic(Shape::cuboid(size), FROZEN, self.lies(tile));
        desc.mass = Some(MassProperties {
            mass: Kilograms::new(mass),
            inertia: [flat, round, flat].map(KilogramMetersSquared::new),
            volume: Shape::cuboid(size).volume(),
        });
        let body = world.add_body(&desc).ok()?;
        let shell = HydroMesh::block(size * -0.5, size * 0.5);
        let floating = kn_units::CubicMeters::new(mass / WATER);
        let hull = HullBody::new(body, shell, AddedInertia::NONE, floating);
        Some(hull.dragged(PascalSeconds::new(VISCOSITY)))
    }

    /// The most that is asked of it as a pressure, to read.
    #[must_use]
    pub fn bent(&self) -> Pascals {
        STRENGTH * self.asked
    }
}

/// The whole number at or under `v`, from 0 to 65,535, bit by bit.
fn whole_under(v: f64) -> u32 {
    let mut out = 0_u32;
    for bit in (0..16).rev() {
        let more = out | 1 << bit;
        if f64::from(more) <= v {
            out = more;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use kn_physics::Settings;
    use kn_units::Newtons;

    use super::*;

    /// A step of the world.
    const DT: Seconds = Seconds::new(1.0 / 60.0);

    fn load(x: f64, kilograms: f64) -> (Load, MetersPerSecond) {
        let force = Newtons::new(kilograms * 9.806_65);
        (Load { at: [x, 5.0], force, foot: Meters::new(0.15) }, MetersPerSecond::new(1.0))
    }

    /// 0.15 m of ice bears 600 kg on one foot and cracks under 1.5 t; under 3 it breaks, and floes as wide as a quarter of
    /// its 3.9 m of characteristic length float in the hole, nine tenths of them under. Its edge, twice as weak, does not bear the 1.5 t any more.
    #[test]
    fn it_cracks_then_breaks_and_its_floes_float() {
        let mut world = World::new(Settings::default());
        let thick = Meters::new(0.15);
        let mut ice = IceSheet::new(([0.0, 0.0], [20.0, 10.0]), 0.0, [thick, Meters::new(4.0)]);
        assert!(ice.step(&mut world, &[load(10.0, 600.0)], DT).is_none() && ice.cracks == 0, "{}", ice.asked);
        assert!(ice.top(10.0, 5.0).unwrap() < ice.top(10.0, 9.0).unwrap());
        assert!(ice.step(&mut world, &[load(10.0, 1_500.0)], DT).is_none() && ice.cracks == 1, "{}", ice.asked);
        assert!(ice.step(&mut world, &[load(10.0, 3_000.0)], DT).is_some());
        let floes: Vec<BodyId> = ice.floes().collect();
        println!("{} floes {:.2} m across, {:.2} asked", floes.len(), ice.side, ice.asked);
        assert!(ice.top(10.0, 5.0).is_none() && floes.len() > 6);
        for _ in 0..10 * 240 {
            assert!(ice.step(&mut world, &[], DT).is_none());
            world.step();
        }
        for floe in floes {
            let y = world.pose(floe).unwrap().position.y;
            assert!((y - 0.15 * (0.5 - 0.917)).abs() < 0.01, "{y}");
        }
        assert!(ice.step(&mut world, &[load(10.0 + 2.6, 1_500.0)], DT).is_some(), "{}", ice.asked);
    }

    /// The ice that bears a load driving over it lets it through when it stands there. 0.15 m of it takes Gold's own allowable load for that
    /// thickness, 790 kg on one foot: parked, it sinks the ice to the water's level after an hour and a half, and the ice gives way under it
    /// after four hours. The two hours in one place that the ice-road guides allow lie between the two.
    #[test]
    fn a_parked_load_goes_through_the_ice_that_bore_it_driving() {
        let mut world = World::new(Settings::default());
        let thick = Meters::new(0.15);
        let mut ice = IceSheet::new(([0.0, 0.0], [20.0, 10.0]), 0.0, [thick, Meters::new(4.0)]);
        let parked = |x: f64, kilograms: f64| {
            let (load, _) = load(x, kilograms);
            [(load, MetersPerSecond::new(0.0))]
        };
        assert!(ice.step(&mut world, &parked(10.0, 790.0), DT).is_none());
        let (mut floods, mut gives) = (None, None);
        let minute = Seconds::new(60.0);
        for minutes in 1..=24 * 60 {
            let broke = ice.step(&mut world, &parked(10.0, 790.0), minute);
            let hours = f64::from(minutes) / 60.0;
            if ice.flooded {
                floods = floods.or(Some(hours));
            }
            if broke.is_some() {
                gives = Some(hours);
                break;
            }
            if minutes % 30 == 0 {
                println!(
                    "{hours:.1} h: {:.2} asked, flooded {}, sag {:.1} mm",
                    ice.asked,
                    ice.flooded,
                    1e3 * (ice.thick.value() * (1.0 - ICE / WATER) - ice.top(10.0, 5.0).unwrap_or_default())
                );
            }
        }
        println!("flooded at {floods:?} h, gave way at {gives:?} h");
        assert!(matches!(floods, Some(h) if (1.0..2.0).contains(&h)), "{floods:?}");
        assert!(matches!(gives, Some(h) if (3.0..6.0).contains(&h)), "{gives:?}");
        assert!(ice.floes().count() > 0);
    }
}
