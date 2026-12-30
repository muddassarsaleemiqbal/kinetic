use kn_terrain_soil::{SoilKind, ticks_in};
use kn_terrain_world::{Caster, CellPos, MacroMap, PATCH_CELLS, PatchKey, Roof, Strata};
use kn_units::{Kilograms, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds};

use crate::{Commit, Edit, Front, Shades, Terrain, Weather};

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
    let mut work = vec![Commit { body: 0, sub: 0, edit: Edit::Bank { cell, units } }];
    // A second, in which each patch has its one tick.
    for _ in 0..240 {
        let _ = t.step(core::mem::take(&mut work), &weather, DT);
    }
    let p = t.world().patch(PatchKey::of(cell)).unwrap();
    (p.moisture_frost(cell).unwrap().0, p.puddle_nm(cell).unwrap())
}

#[test]
fn rain_the_soil_cannot_take_in_stands_as_water() {
    // 36 mm/h (1e-5 m/s) for one second: 10,000 nm. Dry clay draws in 6,343 of them (`weather/ground`); sand all of it, and
    // evaporation of 1e-6 m/s takes 1,000 nm more off the clay.
    let rain = Weather { rain: MetersPerSecond::new(1e-5), ..Weather::default() };
    assert_eq!(one_tick(SoilKind::Clay, rain), (0, 3_657));
    assert_eq!(one_tick(SoilKind::Sand, rain), (0, 0));
    let drying = Weather { evaporation: MetersPerSecond::new(1e-6), ..rain };
    assert_eq!(one_tick(SoilKind::Clay, drying), (0, 2_657));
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
    // its clay keeps 3,657 nm (as above); with the band moved to end at 0.5 m, the cell gets nothing.
    let front = |lead| Weather {
        front: Some(Front { lead: Meters::new(lead), width: Meters::new(1.0), rain: MetersPerSecond::new(1e-5) }),
        ..Weather::default()
    };
    assert_eq!(one_tick(SoilKind::Clay, front(1.5)), (0, 3_657));
    assert_eq!(one_tick(SoilKind::Clay, front(0.5)), (0, 0));
}

#[test]
fn ground_put_away_and_brought_back_ends_as_ground_kept() {
    // A dug patch on clay under a front that moves on across it at 1 m/s; one terrain keeps it made, the other puts
    // it away while every machine is far, runs on, and brings it back: the weather it missed is run on it then. A third, whose
    // machine comes back to 400 m, runs what it missed a little each step, behind the other two till something changes the ground there.
    let ground = || MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 5 * PER_METER)]));
    let [mut kept, mut away, mut slow] = [(); 3].map(|()| Terrain::new(ground()));
    let cell = CellPos::new(5, 5);
    let units = i32::try_from(-PER_METER / 10).unwrap();
    let dig = |units| vec![Commit { body: 0, sub: 0, edit: Edit::Bank { cell, units } }];
    let far = [(Meters::new(9_000.0), Meters::new(0.0))];
    let here = [(Meters::new(0.0), Meters::new(0.0))];
    let nearing = [(Meters::new(-400.0), Meters::new(0.0))];
    let (mut stowed, mut behind) = ([false; 2], 0);
    for step in 0..240 * 12 {
        let seconds = f64::from(u32::try_from(step).unwrap()) / 240.0;
        let weather = Weather {
            rain: MetersPerSecond::new(2e-6),
            front: Some(Front {
                lead: Meters::new(seconds - 2.0),
                width: Meters::new(3.0),
                rain: MetersPerSecond::new(5e-5),
            }),
            ..Weather::default()
        };
        let work = if [0, 240 * 9 + 4].contains(&step) { dig(units * (1 + step / 2_000)) } else { Vec::new() };
        let _ = kept.step(work.clone(), &weather, DT);
        let _ = away.step(work.clone(), &weather, DT);
        let off = (240..240 * 9).contains(&step);
        let done = away.stream(if off { &far } else { &here }).unwrap();
        stowed[0] |= done.stowed > 0;
        let _ = slow.step(work, &weather, DT);
        let done = slow.stream_on(if off { &far } else { &nearing }).unwrap();
        stowed[1] |= done.stowed > 0;
        if step == 240 * 9 + 2 {
            // Saved, it is up to date.
            assert_eq!(Terrain::restore(ground(), &slow.save().unwrap()).unwrap(), kept);
        }
        behind += u32::from(!off && slow != kept);
    }
    assert_eq!(stowed, [true; 2], "the patch never went away");
    assert_eq!(away.world().stowed_regions(), Vec::new());
    assert_eq!(away, kept);
    assert_eq!(slow, kept);
    // Of the eight ticks it missed it had run one a step, till the step it was dug in.
    assert_eq!(behind, 4);
    // The front crossed the cell while it was away: the plain rain alone soaks in whole.
    let p = kept.world().patch(PatchKey::of(cell)).unwrap();
    assert!(p.puddle_nm(cell).unwrap() > 0);
}

/// A region of 625 patches that was away for two seconds and is come near to 400 m has five more seconds of weather to run while it catches up, 625 patches' each second:
/// it is abreast within the five all the same. At the pace of what it had missed alone, two patches a step, it would fall behind by 145 a second.
#[test]
fn a_region_soon_back_catches_up_in_five_seconds() {
    let mut terrain = Terrain::new(ground(SoilKind::Clay));
    for z in 0..25 {
        for x in 0..25 {
            terrain.make(PatchKey::of(CellPos::new(x * PATCH_CELLS, z * PATCH_CELLS)));
        }
    }
    let rain = Weather { rain: MetersPerSecond::new(2e-6), ..Weather::default() };
    let at = |x: f64| [(Meters::new(x), Meters::new(0.0))];
    assert_eq!(terrain.stream_on(&at(9_000.0)).unwrap().stowed, 1);
    for _ in 0..480 {
        let _ = terrain.step(Vec::new(), &rain, DT);
    }
    assert_eq!(terrain.stream_on(&at(-400.0)).unwrap().brought, 1);
    let _ = terrain.step(Vec::new(), &rain, DT);
    assert_eq!(terrain.behind.len(), 1);
    for _ in 1..1_200 {
        let _ = terrain.step(Vec::new(), &rain, DT);
    }
    assert!(terrain.behind.is_empty());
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

/// Under a roof 1 m wide and 1 m up, drowned clay, which takes nothing in, in 36 mm/h of rain that drives in 0.5 m for each metre it falls: the cell under its lee half stays dry
/// and the one under its windward half does not; and with the rain over, what stands there dries at the roof's own rate and not the sun's.
#[test]
fn a_roof_keeps_the_rain_and_the_sun_off() {
    let mut terrain = Terrain::new(ground(SoilKind::Clay));
    terrain.make(PatchKey::of(CellPos::new(5, 5)));
    terrain.set_roofs(vec![Roof::new([1.5, 1.0], [0.5, 0.5], 0.0, Meters::new(1.0))]);
    let [open, windward, lee] = [2, 9, 14].map(|x| CellPos::new(x, 8));
    let stands =
        |t: &Terrain| [open, windward, lee].map(|c| t.world().patch(PatchKey::of(c)).unwrap().puddle_nm(c).unwrap());
    let shades = Shades { rain: [0.5, 0.0], ..Shades::default() };
    let drowned = Weather { water_table: Some(Meters::new(1.0)), shades, ..Weather::default() };
    let rain = Weather { rain: MetersPerSecond::new(1e-5), ..drowned };
    for _ in 0..240 {
        let _ = terrain.step(Vec::new(), &rain, DT);
    }
    let [a, b, c] = stands(&terrain);
    assert!(a > 0 && a == b && c == 0, "{a} {b} {c}");
    let drying = Weather { evaporation: MetersPerSecond::new(1e-6), ..drowned };
    for _ in 0..240 {
        let _ = terrain.step(Vec::new(), &drying, DT);
    }
    let [a, b, c] = stands(&terrain);
    assert!(a < b && c == 0, "{a} {b} {c}");
}

/// A wall 1 m high beside a puddle on drowned clay, the sun 45° up over it: 0.5 m behind it the water dries at the shade's rate, half the sun's, and 1.5 m behind it at the sun's own: a second of rain and one after it leave 8 and 6 µm of its 10.
#[test]
fn a_wall_s_shadow_dries_slower() {
    let mut terrain = Terrain::new(ground(SoilKind::Clay));
    terrain.make(PatchKey::of(CellPos::new(5, 5)));
    terrain.set_casters(vec![Caster::wall([1.0, 2.0], [0.05, 5.0], 0.0, Meters::new(1.0))]);
    let shaded = crate::Shade { evaporation: MetersPerSecond::new(1e-6), skin: None };
    let shades = Shades { light: Some([1.0, 0.0]), shaded, ..Shades::default() };
    let evaporation = MetersPerSecond::new(2e-6);
    let dry = Weather { water_table: Some(Meters::new(1.0)), evaporation, shades, ..Weather::default() };
    let days = [Weather { rain: MetersPerSecond::new(1e-5), ..dry }, dry];
    for day in days {
        for _ in 0..240 {
            let _ = terrain.step(Vec::new(), &day, DT);
        }
    }
    let of = |x: i64| {
        terrain.world().patch(PatchKey::of(CellPos::new(5, 5))).unwrap().puddle_nm(CellPos::new(x, 8)).unwrap()
    };
    // Cells of 0.125 m: 1.56 m and 2.56 m along, and one before the wall.
    assert_eq!([of(12), of(20), of(4)], [8_000, 6_000, 6_000]);
}

/// An hour's wait in 9 mm/h of rain and an hour's drying after it, a minute at a time, against the same hours second by second: what soaked in, to one part in a hundred
/// of what the ground holds, and what stands, to 0.1 mm.
#[test]
fn a_wait_does_what_the_seconds_would_have() {
    let cell = CellPos::new(5, 5);
    for kind in [SoilKind::Sand, SoilKind::Loam, SoilKind::Clay] {
        let make = || {
            let mut t = Terrain::new(ground(kind));
            t.make(PatchKey::of(cell));
            t
        };
        let (mut waited, mut lived) = (make(), make());
        let rain = Weather { rain: MetersPerSecond::new(2.5e-6), ..Weather::default() };
        let sun = Weather { evaporation: MetersPerSecond::new(1.5e-7), ..Weather::default() };
        for weather in [rain, sun] {
            waited.wait(&weather, Seconds::new(3_600.0));
            for _ in 0..3_600 {
                lived.wait(&weather, Seconds::new(1.0));
            }
        }
        let holds = |t: &Terrain| {
            let p = t.world().patch(PatchKey::of(cell)).unwrap();
            (f64::from(p.moisture_frost(cell).unwrap().0) / 255.0, f64::from(p.puddle_nm(cell).unwrap()) * 1e-9)
        };
        let ((a, stands), (b, stood)) = (holds(&waited), holds(&lived));
        assert!((a - b).abs() < 0.01 && (stands - stood).abs() < 1e-4, "{kind:?}: {a} {b}, {stands} {stood}");
    }
}

/// Ground that stands as the air leaves it is not read again every turn: once a patch's turn has changed nothing, its
/// next turns are left out until something stirs it (`docs/decisions.md` §1651). Here a bare patch of loam under a
/// steady drying wind settles within a few of its own turns, and each of the three things that can stir it does.
#[test]
fn a_patch_the_weather_cannot_change_is_left_out_until_something_stirs_it() {
    let dry = Weather { evaporation: MetersPerSecond::new(1e-7), ..Weather::default() };
    let cell = CellPos::new(4, 4);
    let key = PatchKey::of(cell);
    let mut terrain = Terrain::new(ground(SoilKind::Loam));
    terrain.world.make(key);
    // Five seconds: every patch takes a turn a second, so five turns each.
    for _ in 0..1_200 {
        let _ = terrain.step(Vec::new(), &dry, DT);
    }
    assert!(terrain.weather_still.contains(&key), "the patch should have settled: {:?}", terrain.weather_still);

    // Rain is another weather, so every patch is read again.
    let wet = Weather { rain: MetersPerSecond::new(1e-5), ..dry };
    let _ = terrain.step(Vec::new(), &wet, DT);
    for _ in 0..4 {
        let _ = terrain.step(Vec::new(), &wet, DT);
    }
    assert!(!terrain.weather_still.contains(&key), "rain should have stirred it");

    // Rain keeps wetting the ground, so a patch under it is never still; dry again, it settles once more, and then a
    // cut in it stirs it on its own.
    for _ in 0..2_400 {
        let _ = terrain.step(Vec::new(), &dry, DT);
    }
    assert!(terrain.weather_still.contains(&key), "it should have settled again once the rain stopped");
    let cut = Commit { body: 1, sub: 0, edit: Edit::Cut { cell, units: 5_000 } };
    for step in 0..8 {
        let _ = terrain.step(if step == 0 { vec![cut.clone()] } else { Vec::new() }, &dry, DT);
    }
    assert!(!terrain.weather_still.contains(&key), "a cut should have stirred it");
}
