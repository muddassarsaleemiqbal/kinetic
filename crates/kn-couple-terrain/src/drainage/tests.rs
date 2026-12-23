use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CELL, CellPos, MacroMap, PatchKey, Strata};
use kn_units::{Meters, MetersPerSecond, Seconds};
use kn_water_surface::runoff::TICK_RATE;

use super::Drainage;
use super::site::EVERY;

const DT: Seconds = Seconds::new(1.0 / 240.0);
/// A litre on one cell, nm.
const LITRE: u32 = 64_000_000;
/// The pit's low corner and its size, cells: 3 m by 2 m, and its depth, 40 µm units: 1 m.
const PIT: (i64, i64) = (8, -8);
const PIT_SIZE: (i64, i64) = (24, 16);
const DEEP: i64 = 25_000;
/// The water's level in the flooded pit, m.
const LEVEL: f64 = -0.5;
/// The heap's middle, 2 m west of the pit's edge: its spoil runs back towards it.
const HEAP: CellPos = CellPos { x: -8, z: 0 };

/// A worked site: a pit in loam with its spoil heaped beside it.
struct Site {
    terrain: Terrain,
    drainage: Drainage,
    /// Steps run in the rain.
    step: u64,
}

impl Site {
    fn dug() -> Self {
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 100_000)])));
        let mut cuts = Vec::new();
        for z in 0..PIT_SIZE.1 {
            for x in 0..PIT_SIZE.0 {
                let cell = CellPos::new(PIT.0 + x, PIT.1 + z);
                cuts.push(Commit { body: 0, sub: 0, edit: Edit::Cut { cell, units: DEEP } });
            }
        }
        let calm = Weather::default();
        let _ = terrain.step(cuts, &calm, DT);
        // Its spoil goes down round the heap's middle, as a bucket would leave it.
        let mut spoil: u64 = terrain.take_cut().iter().map(|(_, l)| l.total()).sum();
        let mut heap = Vec::new();
        for z in -8..8 {
            for x in -8..8 {
                let ticks = u32::try_from(spoil.min(spoil_a_cell())).unwrap();
                spoil -= u64::from(ticks);
                let cell = CellPos::new(HEAP.x + x, HEAP.z + z);
                heap.push(Commit { body: 0, sub: 0, edit: Edit::Deposit { cell, kind: SoilKind::Loam, ticks } });
            }
        }
        assert_eq!(spoil, 0);
        let _ = terrain.step(heap, &calm, DT);
        for _ in 0..480 {
            let _ = terrain.step(Vec::new(), &calm, DT);
        }
        Self { terrain, drainage: Drainage::new(Meters::ZERO, Meters::ZERO), step: 0 }
    }

    /// One step of a cloudburst, 100 mm/h, with a ditch bringing 2 L/s onto the heap's top.
    fn step(&mut self) {
        let weather = Weather { rain: MetersPerSecond::new(0.1 / 3600.0), ..Weather::default() };
        let _ = self.terrain.step(Vec::new(), &weather, DT);
        let top = self.water(HEAP);
        assert!(self.terrain.set_water(HEAP, top + 2 * LITRE / 240));
        let (stood, left) = (self.standing(), self.drainage.left().water);
        let _ = self.drainage.step(&mut self.terrain, &weather);
        if self.step.is_multiple_of(80) {
            assert_eq!(self.standing() + self.drainage.left().water, stood + left, "water at {}", self.step);
        }
        self.step += 1;
    }

    fn water(&self, cell: CellPos) -> u32 {
        self.terrain.world().patch(PatchKey::of(cell)).and_then(|p| p.puddle_nm(cell)).unwrap_or(0)
    }

    /// All the water standing on the ground, nm on one cell.
    fn standing(&self) -> u64 {
        let w = self.terrain.world();
        w.patch_keys().iter().filter_map(|&k| w.patch(k)).flat_map(|p| p.puddles()).map(|&nm| u64::from(nm)).sum()
    }

    /// The soil out of the ground against the soil lying on it, in the water and gone with it, by kind.
    fn soil_closes(&self) {
        let mut found = self.terrain.world().total();
        for held in [self.drainage.carried(), self.drainage.left().soil] {
            for (kind, ticks) in SoilKind::ALL.into_iter().zip(held) {
                assert!(found.add(kind, ticks));
            }
        }
        assert_eq!(Some(found), self.terrain.world().dug(), "soil at {}", self.step);
    }

    /// Loose soil lying on the pit's floor, ticks.
    fn in_pit(&self) -> u64 {
        let mut sum = Ledger::default();
        for z in 4..PIT_SIZE.1 - 4 {
            for x in 4..PIT_SIZE.0 - 4 {
                let loose = self.terrain.world().loose_ticks(CellPos::new(PIT.0 + x, PIT.1 + z));
                for (kind, n) in SoilKind::ALL.into_iter().zip(loose) {
                    assert!(sum.add(kind, u64::from(n)));
                }
            }
        }
        sum.total()
    }
}

/// The pit's spoil shared over the heap's 16 × 16 cells, rounded up, ticks: a unit of loam's bank weighs its density.
fn spoil_a_cell() -> u64 {
    let units = u64::try_from(PIT_SIZE.0 * PIT_SIZE.1 * DEEP).unwrap();
    (units * 2_000).div_ceil(256)
}

/// A ditch let out on a heap in a cloudburst cuts a gully down it and washes mud into the pit beside it; and neither the
/// water nor the soil loses a unit.
#[test]
fn a_ditch_cuts_a_gully_in_a_spoil_heap_and_fills_the_pit() {
    let mut site = Site::dug();
    let before = |c: i64, s: &Site| s.terrain.world().surface(CellPos::new(HEAP.x + c, HEAP.z));
    let heap: Vec<f64> = (0..12).map(|c| before(c, &site)).collect();
    let floor = site.in_pit();
    for _ in 0..240 * 12 {
        site.step();
        if site.step.is_multiple_of(960) {
            site.soil_closes();
        }
    }
    site.soil_closes();
    let cut = heap.iter().zip(0..).map(|(h, c)| h - before(c, &site)).fold(0.0, f64::max);
    // 2 L/s down a heap at its angle of repose: tens of millimetres of rill in seconds.
    assert!((0.02..0.10).contains(&cut), "{cut} m");
    // Over 10 kg of mud has come to lie on the pit's floor, and some hangs in the water still.
    assert!(site.in_pit() - floor > 16_000_000, "{} on {floor}", site.in_pit());
    assert!(site.drainage.carried().iter().sum::<u64>() > 0);
}

/// A site saved in the middle of a storm goes on as the one it was saved from.
#[test]
fn a_restored_site_goes_on_as_the_one_it_was_saved_from() {
    let mut site = Site::dug();
    for _ in 0..500 {
        site.step();
    }
    let saved = site.drainage.save();
    let mut again = Site {
        terrain: Terrain::restore(site.terrain.world().ground().clone(), &site.terrain.save().unwrap()).unwrap(),
        drainage: Drainage::restore(&saved).unwrap(),
        step: site.step,
    };
    for _ in 0..240 {
        site.step();
        again.step();
    }
    assert_eq!(site.drainage, again.drainage);
    assert_eq!(site.terrain, again.terrain);
}

/// The site follows the player: the water left behind stands still, its soil on the ground, and nothing is lost.
#[test]
fn a_site_follows_the_player_and_loses_nothing() {
    let mut site = Site::dug();
    for _ in 0..960 {
        site.step();
    }
    let held: u64 = site.drainage.carried().iter().sum();
    assert!(held > 0);
    let run = site.drainage.velocity(CellPos::new(HEAP.x + 4, HEAP.z));
    // Six metres on is within the site's slack; 12 m on moves it, with the heap's water still on it.
    let Site { terrain, drainage, .. } = &mut site;
    let was = drainage.clone();
    drainage.follow(terrain, Meters::new(6.0), Meters::ZERO);
    assert_eq!(*drainage, was);
    drainage.follow(terrain, Meters::new(12.0), Meters::ZERO);
    assert_ne!(*drainage, was);
    assert_eq!(drainage.velocity(CellPos::new(HEAP.x + 4, HEAP.z)), run);
    assert_eq!(drainage.carried().iter().sum::<u64>(), held);
    // Eighty metres on leaves all of it.
    drainage.follow(terrain, Meters::new(80.0), Meters::ZERO);
    assert_eq!(drainage.carried(), [0; 8]);
    site.soil_closes();
}

/// A flooded pit holds more than a puddle: half a metre of water stood in it stands level there.
#[test]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "a depth under a metre in nanometres"
)]
fn a_pit_holds_half_a_metre_of_water() {
    let mut site = Site::dug();
    for z in 0..PIT_SIZE.1 {
        for x in 0..PIT_SIZE.0 {
            let cell = CellPos::new(PIT.0 + x, PIT.1 + z);
            let deep = (LEVEL - site.terrain.world().surface(cell)).max(0.0) * 1e9;
            assert!(site.terrain.set_water(cell, deep as u32));
        }
    }
    let stood = site.standing();
    for _ in 0..480 {
        let _ = site.drainage.step(&mut site.terrain, &Weather::default());
    }
    assert_eq!(site.standing(), stood);
    let level = |c: CellPos| site.terrain.world().surface(c) + f64::from(site.water(c)) * 1e-9;
    let middle = level(CellPos::new(PIT.0 + 12, PIT.1 + 8));
    assert!(site.water(CellPos::new(PIT.0 + 12, PIT.1 + 8)) > 400_000_000);
    for x in 2..PIT_SIZE.0 - 2 {
        let off = level(CellPos::new(PIT.0 + x, PIT.1 + 4)) - middle;
        assert!(off.abs() < 1e-4 && (middle - LEVEL).abs() < 1e-4, "{off} m at {x}, {middle}");
    }
}

/// The water's ticks come as often as its own rate says.
#[test]
fn it_ticks_at_the_runoffs_rate() {
    assert_eq!(EVERY * u64::from(TICK_RATE), 240);
    assert!((CELL.value() - 0.125).abs() < f64::EPSILON);
}

/// A ditch lets 60 L out on the heap's side towards the pit in half a minute, on a drowned site, which takes nothing in, and they have another half to run: the pit holds
/// as much of them, to a tenth, as when they are waited through at once.
#[test]
fn a_wait_leaves_the_water_where_it_would_have_run() {
    let calm = Weather { water_table: Some(Meters::new(10.0)), ..Weather::default() };
    let ditch = CellPos::new(HEAP.x + 6, HEAP.z);
    let in_pit = |s: &Site| -> f64 {
        let cells = (0..PIT_SIZE.1).flat_map(|z| (0..PIT_SIZE.0).map(move |x| CellPos::new(PIT.0 + x, PIT.1 + z)));
        cells.map(|c| f64::from(s.water(c)) / f64::from(LITRE)).sum()
    };
    let (mut ran, mut waited) = (Site::dug(), Site::dug());
    assert!(waited.terrain.set_water(ditch, 60 * LITRE));
    waited.drainage.wait(&mut waited.terrain, &calm, Seconds::new(60.0));
    for step in 0..60 * 240 {
        let _ = ran.terrain.step(Vec::new(), &calm, DT);
        if step < 30 * 240 {
            let stands = ran.water(ditch);
            assert!(ran.terrain.set_water(ditch, stands + 2 * LITRE / 240));
        }
        let _ = ran.drainage.step(&mut ran.terrain, &calm);
    }
    let (a, b) = (in_pit(&ran), in_pit(&waited));
    assert!(b > 50.0 && (a / b - 1.0).abs() < 0.1, "{a} {b}");
}

/// A site at the foot of a clay hillside that falls one in ten to it from the north. By hand: 256 m of hill above its 52 m of edge is 13,312 m²; its water takes `0.6 · 0.0195 · L^0.77 ·
/// 0.1^−0.385` minutes, 2.0 of them; and in two hours of 20 mm/h on wet clay all but the 0.3 mm/h that it takes in runs onto the site, but for what is still on its way.
#[test]
fn a_hillsides_rain_runs_onto_the_site_below_it() {
    let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 100_000)])).with_moisture(255);
    for (tx, tz) in (-2..2).flat_map(|x| (-2..2).map(move |z| (x, z))) {
        let mut tile = kn_terrain_world::MacroTile::filled(map.node(0, 0));
        for (i, j) in (0..128).flat_map(|i| (0..128).map(move |j| (i, j))) {
            let cell = tile.cell_mut(i, j).unwrap();
            // Nodes 2 m apart, 200 mm up for each.
            cell.elevation_mm = i32::try_from(100_000 - 200 * (tz * 128 + j)).unwrap();
        }
        map.set_tile(tx, tz, tile);
    }
    let mut terrain = Terrain::new(map);
    let mut site = Drainage::new(Meters::new(2.0), Meters::new(2.0));
    let weather = Weather { rain: MetersPerSecond::new(0.02 / 3_600.0), ..Weather::default() };
    for _ in 0..120 {
        site.wait(&mut terrain, &weather, Seconds::new(60.0));
    }
    let slow = super::above::takes(Meters::new(256.0), 0.1);
    assert!((slow - 122.0).abs() < 3.0, "{slow} s");
    assert!((site.drains().value() - 13_312.0).abs() < 1.0, "{}", site.drains().value());
    let came = kn_math::det::max(crate::landslide::float(site.came()), 0.0) * 1e-9 * CELL.value() * CELL.value();
    let should = 13_312.0 * 0.0197 / 3_600.0 * (7_200.0 - slow);
    assert!((came / should - 1.0).abs() < 0.03, "{came} m³ of {should}");
}

/// A creek of 50 L/s let in at a pit in the open: in a minute its 3 m³ are on the site, all of them, and it stops when it is told to.
#[test]
fn a_creek_fills_the_pit_it_runs_into() {
    let mut site = Site::dug();
    let calm = Weather::default();
    let cell = CellPos::new(PIT.0 + 4, PIT.1 + 4);
    site.drainage.stream(&site.terrain, cell, kn_units::CubicMetersPerSecond::new(0.05));
    site.drainage.wait(&mut site.terrain, &calm, Seconds::new(60.0));
    let cubic = |nm: u64| crate::landslide::float(nm) * 1e-9 * CELL.value() * CELL.value();
    assert!((cubic(site.drainage.came()) - 3.0).abs() < 1e-4, "{}", cubic(site.drainage.came()));
    assert!((cubic(site.standing() + site.drainage.left().water) - 3.0).abs() < 0.2, "{}", cubic(site.standing()));
    site.drainage.stream(&site.terrain, cell, kn_units::CubicMetersPerSecond::new(0.0));
    let came = site.drainage.came();
    site.drainage.wait(&mut site.terrain, &calm, Seconds::new(60.0));
    assert_eq!(site.drainage.came(), came);
}
