use kn_terrain_soil::{SoilKind, ticks_in};
use kn_terrain_world::{CellPos, MacroMap, PatchKey, Strata};
use kn_units::{Kilograms, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds};

use crate::{Commit, Edit, Front, Terrain, Weather};

/// Units in a metre: 1 m / 40 µm.
const PER_METER: i64 = 25_000;
const DT: Seconds = Seconds::new(1.0 / 240.0);

fn ground(kind: SoilKind) -> MacroMap {
    MacroMap::flat(0, Strata::new(&[(kind, 5 * PER_METER)]))
}

/// A trench 1.5 m deep, two bodies dropping soil beside it and one throwing some, every edit numbered.
fn work(step: u64) -> Vec<Commit> {
    let mut out = Vec::new();
    if step == 0 {
        for z in -12..12 {
            for x in 0..6 {
                let units = i32::try_from(-3 * PER_METER / 2).unwrap();
                out.push(Commit {
                    body: 1,
                    sub: u32::try_from(x + 6 * (z + 12)).unwrap(),
                    edit: Edit::Bank { cell: CellPos::new(x, z), units },
                });
            }
        }
    }
    if step < 40 {
        let s = u32::try_from(step).unwrap();
        out.push(Commit {
            body: 2,
            sub: s,
            edit: Edit::Deposit { cell: CellPos::new(-3, 0), kind: SoilKind::Sand, ticks: 190_000 },
        });
        out.push(Commit {
            body: 3,
            sub: s,
            edit: Edit::Deposit { cell: CellPos::new(-3, 0), kind: SoilKind::Clay, ticks: 170_000 },
        });
    }
    if step.is_multiple_of(10) && step < 100 {
        out.push(Commit {
            body: 4,
            sub: 0,
            edit: Edit::Launch {
                kind: SoilKind::Loam,
                ticks: 50_000,
                position: [Meters::new(-1.0), Meters::new(1.0), Meters::new(0.5)],
                velocity: [MetersPerSecond::new(-2.0), MetersPerSecond::new(1.0), MetersPerSecond::new(0.0)],
            },
        });
    }
    out
}

/// Runs steps `from..to`; returns the bank ticks caved.
fn run(terrain: &mut Terrain, from: u64, to: u64, reversed: bool) -> u64 {
    let weather = Weather { rain: MetersPerSecond::new(2e-6), ..Weather::default() };
    let mut caved = 0;
    for step in from..to {
        let mut commits = work(step);
        if reversed {
            commits.reverse();
        }
        caved += terrain.step(commits, &weather, DT).caved;
    }
    caved
}

#[test]
fn edits_apply_in_one_order_however_they_arrive() {
    let mut a = Terrain::new(ground(SoilKind::Sand));
    let mut b = Terrain::new(ground(SoilKind::Sand));
    let caved = run(&mut a, 0, 300, false);
    let _ = run(&mut b, 0, 300, true);
    assert_eq!(a, b);
    // Every tick dropped, thrown or caved off the trench's sand walls is on the ground, in the air or held.
    let total = a.world().total();
    assert!(caved > 0);
    assert_eq!(total.ticks(SoilKind::Sand), 40 * 190_000 + caved);
    assert_eq!(total.ticks(SoilKind::Clay), 40 * 170_000);
    assert_eq!(total.ticks(SoilKind::Loam), 10 * 50_000);
}

#[test]
fn one_and_ten_threads_step_the_same() {
    let go = |threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut t = Terrain::new(ground(SoilKind::Sand));
            let _ = run(&mut t, 0, 500, false);
            t
        })
    };
    assert_eq!(go(1), go(10));
}

#[test]
fn a_restored_terrain_goes_on_as_the_saved_one() {
    let mut a = Terrain::new(ground(SoilKind::Sand));
    let _ = run(&mut a, 0, 250, false);
    let mut b = Terrain::restore(ground(SoilKind::Sand), &a.save().unwrap()).unwrap();
    assert_eq!(a, b);
    let _ = run(&mut a, 250, 600, false);
    let _ = run(&mut b, 250, 600, false);
    assert_eq!(a, b);
    assert_eq!(a.steps(), 600);
}

/// One weather tick over a dug cell of `kind`, under `weather`: the moisture byte and the standing water in nm.
fn one_tick(kind: SoilKind, weather: Weather) -> (u8, u32) {
    let mut t = Terrain::new(ground(kind));
    let cell = CellPos::new(5, 5);
    let units = i32::try_from(-PER_METER / 10).unwrap();
    let _ = t.step(vec![Commit { body: 0, sub: 0, edit: Edit::Bank { cell, units } }], &weather, DT);
    let p = t.world().patch(PatchKey::of(cell)).unwrap();
    (p.moisture_frost(cell).unwrap().0, p.puddle_nm(cell).unwrap())
}

#[test]
fn rain_the_soil_cannot_take_in_stands_as_water() {
    // 36 mm/h (1e-5 m/s) for one second: 10,000 nm. Clay takes in 1e-7 m/s, 100 nm (terrain.md §3.6); sand takes
    // in 1e-4 m/s, so all of it, and evaporation of 1e-6 m/s takes 1,000 nm more off the clay.
    let rain = Weather { rain: MetersPerSecond::new(1e-5), ..Weather::default() };
    assert_eq!(one_tick(SoilKind::Clay, rain), (0, 9_900));
    assert_eq!(one_tick(SoilKind::Sand, rain), (0, 0));
    let drying = Weather { evaporation: MetersPerSecond::new(1e-6), ..rain };
    assert_eq!(one_tick(SoilKind::Clay, drying), (0, 8_900));
    // Under the water table the ground saturates and takes in nothing.
    let wet = Weather { water_table: Some(Meters::new(0.5)), ..rain };
    assert_eq!(one_tick(SoilKind::Sand, wet), (255, 10_000));
}

/// Two bodies cutting a trench through sand into clay, body 2 a cell row ahead and body 1 cutting deeper where it
/// has been, each dropping what it cut beside the trench a step later: `(cut by body 1, cut by body 2)` over the run.
fn dig(terrain: &mut Terrain, steps: u64, reversed: bool) -> (u64, u64) {
    let weather = Weather::default();
    let mut carried = (0, 0);
    let mut drop = Vec::new();
    for step in 0..steps {
        let mut commits = core::mem::take(&mut drop);
        let row = i64::try_from(step / 4).unwrap();
        for body in [1u32, 2] {
            for z in 0..6 {
                let x = row + i64::from(body) - 1;
                if x < 24 {
                    let sub = u32::try_from(z).unwrap();
                    commits.push(Commit { body, sub, edit: Edit::Cut { cell: CellPos::new(x, z), units: 10_000 } });
                }
            }
        }
        if reversed {
            commits.reverse();
        }
        let _ = terrain.step(commits, &weather, DT);
        for (body, soil) in terrain.take_cut() {
            if body == 1 {
                carried.0 += soil.total()
            } else {
                carried.1 += soil.total()
            }
            for (sub, kind) in (0u32..).zip(SoilKind::ALL) {
                let ticks = soil.ticks(kind);
                if ticks > 0 {
                    let cell = CellPos::new(i64::from(body) * 4, -4);
                    let edit = Edit::Deposit { cell, kind, ticks: u32::try_from(ticks).unwrap() };
                    drop.push(Commit { body, sub, edit });
                }
            }
        }
        // Every tick the bank lost, to the cut or to caving, is cut soil about to be dropped or loose on the ground.
        let mut held = terrain.world().total();
        for c in &drop {
            if let Edit::Deposit { kind, ticks, .. } = c.edit {
                assert!(held.add(kind, u64::from(ticks)));
            }
        }
        assert_eq!(Some(held), terrain.world().dug(), "step {step}");
    }
    carried
}

#[test]
fn a_cut_carries_the_bank_to_the_tick_whichever_way_its_commits_arrive() {
    let layered = || MacroMap::flat(0, Strata::new(&[(SoilKind::Sand, PER_METER), (SoilKind::Clay, 4 * PER_METER)]));
    let mut a = Terrain::new(layered());
    let mut b = Terrain::new(layered());
    let (one, two) = dig(&mut a, 120, false);
    assert_eq!(dig(&mut b, 120, true), (one, two));
    assert_eq!(a, b);
    // Both cut, and into the clay under the sand.
    assert!(one > 0 && two > 0);
    assert!(a.world().dug().unwrap().ticks(SoilKind::Clay) > 0);
    // A save keeps the soil cut and not yet taken.
    let cell = CellPos::new(30, 2);
    let _ = a.step(vec![Commit { body: 7, sub: 0, edit: Edit::Cut { cell, units: 5_000 } }], &Weather::default(), DT);
    assert_eq!(a.cut().len(), 1);
    let restored = Terrain::restore(layered(), &a.save().unwrap()).unwrap();
    assert_eq!(restored, a);
}

#[test]
fn a_front_rains_only_on_the_cells_under_it() {
    // A band from 0.5 m to 1.5 m east raining 36 mm/h (1e-5 m/s): cell 5's centre, 0.6875 m east, is under it and
    // its clay keeps 10,000 - 100 nm (as above); with the band moved to end at 0.5 m, the cell gets nothing.
    let front = |lead| Weather {
        front: Some(Front { lead: Meters::new(lead), width: Meters::new(1.0), rain: MetersPerSecond::new(1e-5) }),
        ..Weather::default()
    };
    assert_eq!(one_tick(SoilKind::Clay, front(1.5)), (0, 9_900));
    assert_eq!(one_tick(SoilKind::Clay, front(0.5)), (0, 0));
}

#[test]
fn ground_put_away_and_brought_back_ends_as_ground_kept() {
    // A dug patch on clay under a front that moves on across it at 1 m/s; one terrain keeps it made, the other puts
    // it away while every machine is far, runs on, and brings it back: the weather it missed is run on it then.
    let ground = || MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 5 * PER_METER)]));
    let (mut kept, mut away) = (Terrain::new(ground()), Terrain::new(ground()));
    let cell = CellPos::new(5, 5);
    let units = i32::try_from(-PER_METER / 10).unwrap();
    let dig = || vec![Commit { body: 0, sub: 0, edit: Edit::Bank { cell, units } }];
    let far = [(Meters::new(9_000.0), Meters::new(0.0))];
    let here = [(Meters::new(0.0), Meters::new(0.0))];
    let mut stowed = false;
    for step in 0..240 * 12 {
        let seconds = f64::from(u32::try_from(step).unwrap()) / 240.0;
        let weather = Weather {
            rain: MetersPerSecond::new(2e-6),
            front: Some(Front {
                lead: Meters::new(seconds - 2.0),
                width: Meters::new(3.0),
                rain: MetersPerSecond::new(1e-5),
            }),
            ..Weather::default()
        };
        let work = if step == 0 { dig() } else { Vec::new() };
        let _ = kept.step(work.clone(), &weather, DT);
        let _ = away.step(work, &weather, DT);
        let at = if (240..240 * 9).contains(&step) { &far } else { &here };
        let done = away.stream(at).unwrap();
        stowed |= done.stowed > 0;
    }
    assert!(stowed, "the patch never went away");
    assert_eq!(away.world().stowed_regions(), Vec::new());
    assert_eq!(away, kept);
    // The front crossed the cell while it was away: more stands than the plain rain left.
    let p = kept.world().patch(PatchKey::of(cell)).unwrap();
    assert!(p.puddle_nm(cell).unwrap() > 12 * 1_900);
}

/// 200 g of snow thrown up on one cell loses 5 kg/m² of it to a thaw, 78 g off its 0.0156 m², which stand on the
/// ground as 5 mm of water; the cell beside it has none to lose.
#[test]
fn a_bank_of_snow_melts_into_water_where_it_lies() {
    let mut terrain = Terrain::new(ground(SoilKind::Loam));
    let cell = CellPos::new(3, 5);
    let (ticks, _) = ticks_in(Kilograms::new(0.2)).unwrap();
    let edit = Edit::Deposit { cell, kind: SoilKind::Snow, ticks: u32::try_from(ticks).unwrap() };
    let _ = terrain.step(vec![Commit { body: 0, sub: 0, edit }], &Weather::default(), Seconds::new(1.0 / 240.0));
    let key = PatchKey::of(cell);
    terrain.make(key);
    let snow = |t: &Terrain| t.world().total().ticks(SoilKind::Snow);
    let before = snow(&terrain);
    terrain.thaw(key, KilogramsPerSquareMeter::new(5.0));
    assert_eq!(before - snow(&terrain), 125_000);
    let water = |c| terrain.world().patch(key).unwrap().puddle_nm(c).unwrap();
    assert_eq!((water(cell), water(CellPos::new(4, 5))), (5_000_000, 0));
}
