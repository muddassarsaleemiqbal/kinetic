//! Bench 14 (`terrain.md` §3.13): two pieces of one clay bank over a gravel road, in rain that has gone on for days, a hut on the crest over each. At the foot of the one lies a berm of gravel, as road builders lay one on
//! a bank that moves. An hour of the rain passes in a second. The water behind both rises alike, until the bare one slips on a round surface deep in the clay: its head goes down and leaves a step behind the hut, which goes
//! down with it and leans back, and its toe comes out over the road. The one with the berm, as wet, stands.

use kn_couple_terrain::{Clay, Going, Rest, Slump, Strip};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Holds, Ledger, SoilKind};
use kn_terrain_world::{CellPos, MacroCell, MacroMap, MacroTile, Strata, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond};

use super::super::{Machine, Site};
use super::ground::f64_of;
use super::hillside::{NODE, NODES, PER_METER, millimetres};
use super::pick::Wetness;
use crate::Hasher;
use crate::save::part;

/// The banks' numbers in the terrain's commits.
const IDS: [u32; 2] = [954, 955];
/// Where the bank comes down to the flat, m, how far along it falls a metre, and how high its top stands.
const FOOT: f64 = 40.0;
const RUN: f64 = 2.5;
const TOP: f64 = 7.0;
/// The road's sides along x, m.
const ROAD: [f64; 2] = [42.0, 50.0];
/// Where along z each piece begins and ends, m, and where along x both do.
const ACROSS: [[f64; 2]; 2] = [[8.0, 24.0], [30.0, 46.0]];
const PIECE: [f64; 2] = [8.0, 54.0];
/// The berm over the second one's foot: how high, m, where along x its level top ends and where it comes down to the flat, and between which z it lies.
const BERM: f64 = 2.0;
const ENDS: [f64; 2] = [44.0, 48.0];
const LIES: [f64; 2] = [28.0, 48.0];
/// The clay: its cohesion, Pa, its friction, degrees, its weight, N/m³, what is left of the first two once it slips, how fast water goes through its cracks, m/s, and the share of it that takes water in.
const COHESION: f64 = 11_000.0;
const FRICTION: f64 = 10.0;
const WEIGHT: f64 = 19_500.0;
const LEFT: [f64; 2] = [0.45, 0.9];
const LETS: f64 = 1e-7;
const PORES: f64 = 0.05;
/// The rain, m/s: 50 mm a day, and how many seconds of it pass in one.
const RAIN: f64 = 0.05 / 86_400.0;
const FASTER: f64 = 3_600.0;
/// The huts, m, how dense they are on the whole, kg/m³, how they grip the ground, and where along x their middles stand: clear of where the bank breaks off, or its step behind now and then holds a hut's back up.
const HUT: DVec3 = DVec3::new(2.4, 2.4, 5.0);
const LIGHT: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(80.0);
const GRIPS: f64 = 0.6;
const STANDS: f64 = 20.8;

/// From over the road, both banks in sight; and how much of the ground is drawn, m across.
pub(super) const LOOKS: ([DVec3; 2], f64) = ([DVec3::new(66.0, 15.0, 27.0), DVec3::new(32.0, 2.0, 27.0)], 64.0);

/// The bench, with as much water behind its banks as `wet` says.
pub(super) fn bench(wet: Wetness) -> Site {
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    if let Some(banks) = Banks::new(&mut world, wet) {
        machines.push(Box::new(banks));
    }
    let rain = Weather { rain: MetersPerSecond::new(RAIN), ..Weather::default() };
    Site::new(world, Terrain::new(map(wet)), rain, machines)
}

/// The bank over the flat, its berm and the road.
fn map(wet: Wetness) -> MacroMap {
    let clay = || Strata::new(&[(SoilKind::Clay, 12 * PER_METER)]);
    let mut map = MacroMap::flat(0, clay());
    let soil = map.add_strata(clay());
    let road = map.add_strata(Strata::new(&[(SoilKind::Gravel, PER_METER / 2), (SoilKind::Clay, 11 * PER_METER)]));
    let berm = map.add_strata(Strata::new(&[(SoilKind::Gravel, 2 * PER_METER), (SoilKind::Clay, 11 * PER_METER)]));
    // The tiles before the bank's own go on as it begins, or its top would end in a cliff there that crumbles for ever.
    for (east, south) in [(0, 0), (-1, 0), (0, -1), (-1, -1)] {
        let mut tile = MacroTile::filled(MacroCell { strata: soil, base_moisture: wet.byte(), ..MacroCell::default() });
        for (i, j) in (0..NODES).flat_map(|i| (0..NODES).map(move |j| (i, j))) {
            let (x, z) = (NODE * f64_of(i + east * NODES), NODE * f64_of(j + south * NODES));
            if let Some(cell) = tile.cell_mut(i, j) {
                cell.elevation_mm = millimetres(high(x).max(laid(x, z)));
                if laid(x, z) > high(x) {
                    cell.strata = berm;
                } else if (ROAD[0]..ROAD[1]).contains(&x) {
                    cell.strata = road;
                }
            }
        }
        map.set_tile(east, south, tile);
    }
    map
}

/// How high the bank lies at `x`, m.
fn high(x: f64) -> f64 {
    ((FOOT - x) / RUN).clamp(0.0, TOP)
}

/// How high the berm's gravel lies there; 0 away from it.
fn laid(x: f64, z: f64) -> f64 {
    let [level, ends] = ENDS;
    let there = (LIES[0]..=LIES[1]).contains(&z);
    if there { BERM * ((ends - x) / (ends - level)).clamp(0.0, 1.0) } else { 0.0 }
}

/// Which cell `metres` lies in.
fn cell(x: f64, z: f64) -> CellPos {
    CellPos::under(Meters::new(x), Meters::new(z))
}

/// The two banks and their huts.
#[derive(serde::Serialize, serde::Deserialize)]
struct Banks {
    banks: Vec<Slump>,
    huts: Vec<(BodyId, Rest)>,
    /// The rain's hours so far.
    hours: f64,
}

impl Banks {
    fn new(world: &mut World, wet: Wetness) -> Option<Self> {
        let soil = Holds { cohesion: COHESION, friction: kn_math::det::tan(FRICTION.to_radians()), weight: WEIGHT };
        let clay = Clay { soil, left: LEFT, lets: MetersPerSecond::new(LETS), pores: PORES };
        let water = match wet {
            Wetness::Dry => 0.0,
            Wetness::Moist => 3.0,
            Wetness::Saturated => 6.0,
        };
        let [far, near] = PIECE;
        let banks = IDS.into_iter().zip(ACROSS).map(|(id, [from, to])| {
            let (low, high) = (cell(near, from), cell(far, to));
            let foot = near - FOOT;
            let crest = foot + RUN * TOP;
            let strip = Strip {
                from: CellPos::new(low.x - 1, low.z),
                up: [-1, 0],
                long: low.x - high.x,
                wide: high.z - low.z,
                toes: [foot - 8.0, foot + 2.0],
                heads: [crest - 2.0, crest + 12.0],
                seeps: [foot, 0.0],
            };
            Slump::new(id, clay, strip, Meters::new(water))
        });
        let banks = banks.collect();
        let shape = Shape::cuboid(HUT);
        let made = Material { density: LIGHT, ..Material::WOOD };
        let hut = |[from, to]: [f64; 2]| {
            let at = Pose::at(DVec3::new(STANDS, TOP + 0.5 * HUT.y, 0.5 * (from + to)));
            let hut = world.add_body(&BodyDesc::dynamic(shape, made, at)).ok()?;
            Some((hut, Rest::new(hut, shape, GRIPS)?))
        };
        let huts = ACROSS.map(hut).into_iter().collect::<Option<_>>()?;
        Some(Self { banks, huts, hours: 0.0 })
    }
}

impl Machine for Banks {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let dt = world.settings().step;
        for ((hut, rest), bank) in self.huts.iter_mut().zip(&self.banks) {
            rest.ride(world.pose(*hut).map_or(DVec3::ZERO, |p| bank.moves(p.position.x, p.position.z)));
            let _ = rest.prepare(world, ground);
        }
        // The clock of the rain stops while something slips.
        let slips = self.banks.iter().any(|s| s.going() == Going::Runs);
        if !slips {
            self.hours += dt.value() * FASTER / 3_600.0;
        }
        for bank in &mut self.banks {
            if !slips {
                bank.rains(MetersPerSecond::new(RAIN), dt * FASTER);
            }
            bank.step(dt);
        }
    }

    fn commits(&mut self, _world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.banks.iter_mut().flat_map(|s| s.commits(ground)));
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.banks.iter_mut().any(|s| s.fill(id, soil))
    }

    fn carried(&self) -> Ledger {
        self.banks.iter().fold(Ledger::default(), |mut all, s| {
            let _ = all.absorb(&mut s.carried());
            all
        })
    }

    fn show(&self, _: &World, _: &mut crate::seen::Moving) {}

    fn describe(&self) -> String {
        let one = |s: &Slump| match (s.going(), s.slips()) {
            (_, Some((circle, turn))) => {
                format!(
                    "slips {:.1} m along its circle, at {:.1} m/s",
                    turn.angle * circle.radius,
                    turn.rate * circle.radius
                )
            }
            (Going::Lies, _) => "has slipped".to_owned(),
            _ => format!("holds {:.2} times over with {:.1} m of water behind it", s.holds().unwrap_or(0.0), s.water),
        };
        let mut each = self.banks.iter().map(one);
        let (bare, berm) = (each.next().unwrap_or_default(), each.next().unwrap_or_default());
        format!("{:.0} h of rain, 50 mm a day; the bare bank {bare}; the one with the berm {berm}", self.hours)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "two banks")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "two banks")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.hours);
        for bank in &self.banks {
            h.f64(bank.water);
            h.f64(bank.slips().map_or(0.0, |(_, turn)| turn.angle));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The bare bank slips inside its two minutes and takes its hut down with it, leaning back; the one with a berm on its foot, as wet, stands, and so does its hut. No soil is lost.
    #[test]
    fn a_berm_holds_the_bank_that_slips_without_it() {
        let mut site = bench(Wetness::Moist);
        let huts: Vec<BodyId> = site.world.bodies().collect();
        let mut second = 0;
        while second < 150 && !(site.describe()[0].contains("has slipped")) {
            for _ in 0..240 {
                site.step();
            }
            second += 1;
            if second % 5 == 0 || site.describe()[0].contains("slips") {
                println!("{second} s: {}", site.describe()[0]);
            }
        }
        for _ in 0..480 {
            site.step();
        }
        let pose = |hut: BodyId| site.world.pose(hut).unwrap();
        let [down, stands] = [pose(huts[0]), pose(huts[1])];
        // Its lean back into the bank, degrees: its own up, seen towards −x.
        let lean = |p: Pose| (p.rotation * DVec3::Y).x.asin().to_degrees();
        let road = site.terrain().world().loose_deep(cell(43.0, 16.0)).value();
        println!(
            "{second} s: huts at {:.2} and {:.2}, leaning {:.1} and {:.1}°, {road:.2} m over the road's edge",
            down.position,
            stands.position,
            lean(down),
            lean(stands)
        );
        println!("{}", site.describe()[0]);
        assert!(second < 150 && site.balanced() && site.describe()[0].contains("berm holds"));
        assert!(down.position.y < TOP + 0.5 * HUT.y - 0.8 && lean(down) < -4.0);
        assert!((stands.position.y - TOP - 0.5 * HUT.y).abs() < 0.05 && lean(stands).abs() < 0.5);
    }
}
