//! Bench 13 (`terrain.md` §3.12): a stream in flood under a hillside, in rain that has gone on for days. The slope lets go and dams the stream. Below, the bed falls dry; above, a lake rises behind loose soil that nobody
//! compacted, until it runs over the dam. Spread over its whole width the water takes little of it along, so the dam holds for hours; a channel dug through its top, as engineers dig one, gathers the water, which cuts it
//! deeper and draws the lake down.
//!
//! The rain's hours pass in seconds, as on bench 11, until the hill goes; the stream runs at its own pace.

use kn_couple_terrain::{Going, Landslide};
use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Hillside, Ledger, SoilKind};
use kn_terrain_world::{CELL, CellPos, MacroCell, MacroMap, MacroTile, Strata, World as Ground};
use kn_units::{Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians};

use super::super::{Machine, Site};
use super::ground::f64_of;
use super::hillside::{NODE, NODES, PER_METER, millimetres};
use super::pick::Wetness;
use crate::Hasher;
use crate::save::part;
use crate::seen::Moving;

/// The slide's number in the terrain's commits.
const ID: u32 = 953;
/// Across the valley, m, well in from the edge of the ground, which is a cliff there: where the slope comes down to its floor, where the stream's bed begins and ends in that, and where the far bank begins.
const FOOT: f64 = 36.0;
const BED: [f64; 2] = [38.0, 40.0];
const BANK: f64 = 42.0;
/// How steep the slope is, degrees, how high it goes, m, how deep the bed lies in the floor, m, and how steep the far bank and the whole valley are.
const STEEP: f64 = 30.0;
const TOP: f64 = 6.0;
const DEEP: f64 = 0.5;
const RISES: f64 = 0.6;
const FALLS: f64 = 0.06;
/// Down the valley the ground begins and ends, m, and it lies so high at its head.
const LONG: [f64; 2] = [12.0, 40.0];
/// Where the piece that slides lies, across and along, and the ground it may reach: its low corner, m, and its squares.
const PIECE: [[f64; 2]; 2] = [[26.0, 35.0], [27.0, 34.0]];
const CORNER: [f64; 2] = [24.0, 16.0];
const REACH: [usize; 2] = [48, 52];
/// The soil on the slope, m deep, and how far the water stands in it as the bench opens, of that.
const SOIL: f64 = 1.0;
/// The stream's flood, m³/s, and where it comes in: cells across and along the bed from the valley's head.
const FLOOD: f64 = 0.5;
const COMES: [i64; 2] = [8, 6];
const RAIN: f64 = 0.05 / 86_400.0;
const FASTER: f64 = 3_600.0;
/// The middle of the ground whose water runs, m.
const MIDDLE: [f64; 2] = [39.0, 14.0];

/// From over the stream below the dam, up the valley: the slope to the left, and the lake behind; and how much of the ground is drawn, m across.
pub(super) const LOOKS: ([DVec3; 2], f64) = ([DVec3::new(46.0, 12.0, 48.0), DVec3::new(37.0, 1.0, 28.0)], 48.0);

/// The bench, its slope with as much water in it as `wet` says.
pub(super) fn bench(wet: Wetness) -> Site {
    let water = match wet {
        Wetness::Dry => 0.0,
        Wetness::Moist => 0.25,
        Wetness::Saturated => 0.63,
    };
    under(water)
}

/// The valley, `water` of the slope's soil full. Its ground is moist however the bench starts: full of water the sand would run by itself.
fn under(water: f64) -> Site {
    let hill = Hillside {
        slope: Radians::new(STEEP.to_radians()),
        deep: Meters::new(SOIL),
        long: Meters::new(40.0),
        cohesion: Pascals::new(2_000.0),
        roots: Pascals::new(0.0),
        friction: Radians::new(33.0_f64.to_radians()),
        weight: PascalsPerMeter::new(18_000.0),
        lets: MetersPerSecond::new(5e-5),
        pores: 0.2,
        water: Meters::new(water * SOIL),
    };
    let goes = |x: f64, z: f64| {
        let [across, along] = PIECE;
        (across[0]..across[1]).contains(&x) && (along[0]..along[1]).contains(&z)
    };
    let slide = Landslide::new(ID, (Meters::new(CORNER[0]), Meters::new(CORNER[1])), REACH, hill, goes);
    let machines: Vec<Box<dyn Machine>> = vec![Box::new(Slope { slide, hours: 0.0 })];
    let rain = Weather { rain: MetersPerSecond::new(RAIN), ..Weather::default() };
    let site = Site::new(World::new(Settings::default()), Terrain::new(map(Wetness::Moist)), rain, machines);
    let site = site.draining(Meters::new(MIDDLE[0]), Meters::new(MIDDLE[1]));
    let [across, along] = COMES;
    let head = CellPos::under(Meters::new(BED[0] + 0.5), Meters::new(LONG[0] + 1.0));
    let cells = (0..along).flat_map(|z| (0..across).map(move |x| CellPos::new(head.x + x, head.z + z)));
    let count = f64_of(across * along);
    let each = nanometres(FLOOD / (count * CELL.value() * CELL.value()) / 240.0);
    cells.fold(site, |site, cell| site.pouring(cell, each))
}

/// `metres` in whole nanometres, for a step's water.
fn nanometres(metres: f64) -> u32 {
    (0..31).rev().fold(0, |nm: u32, bit| {
        let more = nm | (1 << bit);
        if f64::from(more) <= metres * 1e9 { more } else { nm }
    })
}

/// The valley, its stream's bed in firm clay, which neither drinks the flood nor goes with it.
fn map(wet: Wetness) -> MacroMap {
    let sand = || Strata::new(&[(SoilKind::Sand, 4 * PER_METER)]);
    let mut map = MacroMap::flat(0, sand());
    let soil = map.add_strata(sand());
    let clay = map.add_strata(Strata::new(&[(SoilKind::Clay, 4 * PER_METER)]));
    let mut tile = MacroTile::filled(MacroCell { strata: soil, base_moisture: wet.byte(), ..MacroCell::default() });
    for (i, j) in (0..NODES).flat_map(|i| (0..NODES).map(move |j| (i, j))) {
        let (x, z) = (NODE * f64_of(i), NODE * f64_of(j));
        if let Some(cell) = tile.cell_mut(i, j) {
            cell.elevation_mm = millimetres(high(x, z));
            if (BED[0] - 0.1..=BED[1] + 0.1).contains(&x) {
                cell.strata = clay;
            }
        }
    }
    map.set_tile(0, 0, tile);
    map
}

/// How high the ground lies at `(x, z)`, m.
fn high(x: f64, z: f64) -> f64 {
    let slope = ((FOOT - x) * kn_math::det::tan(STEEP.to_radians())).clamp(0.0, TOP);
    let bank = ((x - BANK) * RISES).clamp(0.0, 5.0);
    let bed = if (BED[0] - 0.1..=BED[1] + 0.1).contains(&x) { DEEP } else { 0.0 };
    slope + bank - bed + DEEP + (LONG[1] - z).max(0.0) * FALLS
}

/// The hillside.
#[derive(serde::Serialize, serde::Deserialize)]
struct Slope {
    slide: Landslide,
    /// The rain's hours so far.
    hours: f64,
}

impl Machine for Slope {
    fn prepare(&mut self, world: &mut World, _ground: &Ground) {
        let dt = world.settings().step;
        if self.slide.going() == Going::Stands {
            self.hours += dt.value() * FASTER / 3_600.0;
            self.slide.rains(MetersPerSecond::new(RAIN), dt * FASTER);
        }
        self.slide.step(dt);
    }

    fn commits(&mut self, _world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.slide.commits(ground));
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.slide.fill(id, soil)
    }

    fn carried(&self) -> Ledger {
        self.slide.carried()
    }

    fn describe(&self) -> String {
        let hill = match self.slide.going() {
            Going::Stands => {
                format!("holds {:.2} times over", self.slide.hill.map_or(0.0, |hill| hill.holds()))
            }
            Going::Runs => format!("runs, {:.0} t of it", self.slide.carried().mass().value() / 1e3),
            Going::Lies => "lies across the stream".to_owned(),
        };
        format!("{:.0} h of rain, 50 mm a day; the hillside {hill}", self.hours)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a hillside over a stream")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a hillside over a stream")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.hours);
        h.f64(self.slide.flow().map_or(0.0, kn_terrain_soil::Debris::volume));
    }

    fn show(&self, _world: &World, out: &mut Moving) {
        out.flows.extend(self.slide.slabs().into_iter().map(|(n, at, size)| ([0, n], at, size)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How high the water stands over the ground at `(x, z)`, m, and the ground there.
    fn at(site: &Site, x: f64, z: f64) -> [f64; 2] {
        let cell = CellPos::under(Meters::new(x), Meters::new(z));
        let ground = site.terrain().world();
        let nm = ground.patch(kn_terrain_world::PatchKey::of(cell)).and_then(|p| p.puddle_nm(cell)).unwrap_or(0);
        [f64::from(nm) * 1e-9, ground.surface(cell)]
    }

    /// Digs a channel 0.75 m wide through the dam's top, its bottom at most `over` above where it is to end.
    fn channel(site: &mut Site, over: f64) {
        for (k, x) in (0..28).flat_map(|k| [(k, 38.8), (k, 39.2)]) {
            let z = 25.0 + 0.375 * f64::from(k);
            if at(site, x, z)[1] > 1.1 - 0.07 * (z - 25.0) + over {
                site.dig(CellPos::under(Meters::new(x), Meters::new(z)));
            }
        }
    }

    /// The slide lies across the stream a metre high: for half a minute next to nothing comes out below, while a lake as deep as a person's knee rises above. Then it runs over, and once a channel is dug through its top
    /// more comes out than the stream brings. No soil is lost.
    #[test]
    fn a_slide_dams_the_stream_and_a_channel_lets_the_lake_out() {
        let mut site = under(0.63);
        let left = |site: &Site| site.drainage().unwrap().left().water;
        let [_, bed] = at(&site, 39.0, 30.5);
        let mut last = left(&site);
        let mut most = 0.0_f64;
        for second in 1..=72_u32 {
            for step in 0..240 {
                site.step();
                if (48..52).contains(&second) && step % 4 == 0 {
                    channel(&mut site, 0.2 * f64::from(52 - second));
                }
            }
            let now = left(&site);
            let out = metres_cubed(now - last);
            last = now;
            if second == 42 {
                let ([deep, _], [_, top]) = (at(&site, 39.0, 24.0), at(&site, 39.0, 30.5));
                assert!((0.8..1.3).contains(&(top - bed)), "the dam is {:.2} m high", top - bed);
                assert!(deep > 0.3, "the lake is {deep:.2} m deep");
                assert!(metres_cubed(now) < 0.05 * FLOOD * 42.0, "{:.2} m³ came through", metres_cubed(now));
            }
            most = most.max(out);
            if most > 1.1 * FLOOD {
                break;
            }
        }
        assert!(most > 1.1 * FLOOD, "{most:.2} m³/s at the most, and the stream brings {FLOOD}");
        assert!(site.balanced());
    }

    /// `water`, nanometres over a cell, in m³.
    fn metres_cubed(water: u64) -> f64 {
        f64::from(u32::try_from(water / 1_000_000).unwrap()) * 1e-3 * CELL.value() * CELL.value()
    }
}
