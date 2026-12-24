use super::*;

/// Still water over broken ground stays still, to the nanometre: a pit's floor, its walls and a post standing out of it.
#[test]
fn still_water_stays_still_over_any_bed() {
    let size = [24, 24];
    let bed = heights(size, |x, z| {
        0.1 * libm::sin(5.0 * x) * libm::cos(3.0 * z)
            + if (x - 1.5).abs() < 0.2 && (z - 1.5).abs() < 0.2 { 2.0 } else { 0.0 }
    });
    let mut w = Runoff::new(size, CELL, TICK, WALLS);
    for (i, z) in bed.iter().enumerate() {
        w.set_water(i, nm((0.6 - z).max(0.0)));
    }
    let before = w.clone();
    let soils = vec![None; bed.len()];
    let ground = Ground {
        heights: &bed,
        soils: &|i, _| soils[i],
        films: true,
        least: 0.0,
        kinds: &ROCK,
        roughness: 0.03,
        rain: &[],
    };
    for _ in 0..300 {
        assert!(w.tick(&ground).is_empty());
    }
    for i in 0..bed.len() {
        assert!(w.water(i).abs_diff(before.water(i)) <= 2, "cell {i}: {} from {}", w.water(i), before.water(i));
        assert!(w.velocity(i).iter().all(|v| v.abs() < 1e-6));
    }
    assert_eq!(w.volume(), before.volume());
}

/// RO-2: a dam breaks on a dry bed without friction. Ritter (1892): the water stands `h = (2 c₀ − x/t)² / 9g` between
/// `−c₀ t` and the front at `2 c₀ t`, `c₀ = √(g h₀)`. The profile is held to 1.5 % of `h₀` on average, and the speed of the
/// front, taken where the water stands a hundredth of `h₀` (Ritter's `1.7 c₀`; past it is a skin thinner than a clod),
/// to 5 %.
#[test]
fn ro_2_a_dam_breaks_on_a_dry_bed() {
    let size = [320, 3];
    let (h0, dam) = (4.0, 15.0);
    let bed = vec![0.0; size[0] * size[1]];
    let mut w = Runoff::new(size, CELL, TICK, WALLS);
    for i in 0..bed.len() {
        if (real(i % size[0]) + 0.5) * CELL < dam {
            w.set_water(i, nm(h0));
        }
    }
    let full = w.volume();
    let soils = vec![None; bed.len()];
    let ground = Ground {
        heights: &bed,
        soils: &|i, _| soils[i],
        films: true,
        least: 0.0,
        kinds: &ROCK,
        roughness: 0.0,
        rain: &[],
    };
    let t = 2.0;
    for _ in 0..ticks(t) {
        let _ = w.tick(&ground);
    }
    let c0 = libm::sqrt(G * h0);
    let row = |k: usize| f64::from(w.water(size[0] + k)) / 1e9;
    let (mut off, mut front) = (0.0, 0.0);
    for k in 0..size[0] {
        let x = (real(k) + 0.5) * CELL - dam;
        let ritter = if x < -c0 * t {
            h0
        } else if x < 2.0 * c0 * t {
            (2.0 * c0 - x / t) * (2.0 * c0 - x / t) / (9.0 * G)
        } else {
            0.0
        };
        off += (row(k) - ritter).abs() / real(size[0]);
        if row(k) >= 0.01 * h0 {
            front = x + 0.5 * CELL;
        }
    }
    let speed = front / t / c0;
    assert!((speed / 1.7 - 1.0).abs() < 0.05, "front at {speed} c0");
    assert!(off < 0.015 * h0, "off by {off} m on average");
    assert_eq!(w.volume(), full);
}

/// RO-3: a steady sheet down a 2 % plane stands at Manning's normal depth `(q n / √S)^(3/5)` to 1 %; and RO-4: down a 30 %
/// chute too, faster than its own waves (`Fr` over 1, which the local-inertial equations cannot hold), never below
/// nothing and settled. The chute is as rough as cobbles: past a Froude number of 1.5 a sheet under Manning's friction
/// breaks into roll waves (Vedernikov's criterion) and has no one depth to hold it to.
#[test]
fn ro_3_and_4_a_sheet_runs_at_mannings_normal_depth() {
    for (slope, n, q) in [(0.02, 0.03, 0.02), (0.30, 0.08, 0.02)] {
        let size = [120, 3];
        let bed = heights(size, |x, _| 10.0 - slope * x);
        let mut w = Runoff::new(size, CELL, TICK, CHUTE);
        let soils = vec![None; bed.len()];
        let ground = Ground {
            heights: &bed,
            soils: &|i, _| soils[i],
            films: true,
            least: 0.0,
            kinds: &ROCK,
            roughness: n,
            rain: &[],
        };
        let feed = nm(q / CELL / f64::from(TICK_RATE));
        for _ in 0..ticks(60.0) {
            for row in 0..size[1] {
                let i = row * size[0] + 2;
                w.set_water(i, w.water(i) + feed);
            }
            let _ = w.tick(&ground);
        }
        let normal = libm::pow(q * n / libm::sqrt(slope), 0.6);
        for k in 40..100 {
            let i = size[0] + k;
            let h = f64::from(w.water(i)) / 1e9;
            assert!((h / normal - 1.0).abs() < 0.01, "slope {slope}, cell {k}: {h} m against {normal}");
            let u = w.velocity(i)[0];
            assert!((h * u / q - 1.0).abs() < 0.01, "slope {slope}, cell {k}: {} m2/s", h * u);
        }
        let speed = q / normal / libm::sqrt(G * normal);
        assert_eq!(speed > 1.0, slope > 0.1, "Froude {speed}");
    }
}

/// RO-7: a pit under a steady inflow fills to a level pool, stands still while it fills to its lip, and spills over the
/// lowest side at the rate it is fed. The water is where the inflow and the outflow put it, to the nanometre, all the way.
#[test]
fn ro_7_a_pit_fills_level_and_spills() {
    let size = [48, 24];
    // A pit 3 m by 2 m and 0.8 m deep, its lip 0.1 m lower on the +x side, and the ground beyond falling away.
    let bed = heights(size, |x, z| {
        if (0.5..3.5).contains(&x) && (0.5..2.5).contains(&z) {
            -0.8
        } else if x >= 3.5 {
            -0.1 - 0.05 * (x - 3.5)
        } else {
            0.0
        }
    });
    let mut w = Runoff::new(size, CELL, TICK, OPEN);
    let soils = vec![None; bed.len()];
    let ground = Ground {
        heights: &bed,
        soils: &|i, _| soils[i],
        films: true,
        least: 0.0,
        kinds: &ROCK,
        roughness: 0.03,
        rain: &[],
    };
    let inlets: Vec<usize> = (10..14).flat_map(|z| (6..10).map(move |x| z * 48 + x)).collect();
    let pit: Vec<usize> = (0..bed.len()).filter(|&i| bed[i] == -0.8).collect();
    // 60 L/s: full to the lip in about 70 s.
    let feed = nm(0.06 / 16.0 / (CELL * CELL) / f64::from(TICK_RATE));
    let mut fed = 0u64;
    let level = |w: &Runoff, i: usize| bed[i] + f64::from(w.water(i)) / 1e9;
    let run = |w: &mut Runoff, seconds: f64, feed: u32, fed: &mut u64| {
        for _ in 0..ticks(seconds) {
            for &i in &inlets {
                w.set_water(i, w.water(i) + feed);
                *fed += u64::from(feed);
            }
            let _ = w.tick(&ground);
            assert_eq!(w.volume() + w.left().water, *fed);
        }
    };
    let spread = |w: &Runoff| {
        let levels = pit.iter().map(|&i| level(w, i));
        levels.clone().fold(f64::MIN, f64::max) - levels.fold(f64::MAX, f64::min)
    };
    run(&mut w, 40.0, feed, &mut fed);
    assert_eq!(w.left().water, 0, "it spilled before it was full");
    // Fed no more, its slosh dies away: the widest spread of its levels over ten seconds, then over ten two minutes on.
    let widest = |w: &mut Runoff, fed: &mut u64| {
        (0..50).fold(0.0_f64, |most, _| {
            run(w, 0.2, 0, fed);
            most.max(spread(w))
        })
    };
    let first = widest(&mut w, &mut fed);
    run(&mut w, 120.0, 0, &mut fed);
    let last = widest(&mut w, &mut fed);
    assert!(last < 6e-3 && last < 0.3 * first, "{first} m, then {last}");
    run(&mut w, 60.0, feed, &mut fed);
    let gone = w.left().water;
    let (mut low, mut high) = (f64::MAX, f64::MIN);
    for _ in 0..10 {
        run(&mut w, 1.0, feed, &mut fed);
        let at = level(&w, pit[pit.len() / 2]);
        (low, high) = (low.min(at), high.max(at));
    }
    let out = f64::from(u32::try_from((w.left().water - gone) / 1000).unwrap()) * 1e-6 * CELL * CELL / 10.0;
    assert!((out / 0.06 - 1.0).abs() < 0.05, "{out} m3/s over the lip");
    assert!(low > -0.1 && high - low < 0.01, "the pool stands between {low} and {high} m");
}

/// Kept part way and read back, it goes on as the one it was kept from.
#[test]
fn a_restored_window_goes_on_as_the_one_it_was_kept_from() {
    let size = [20, 16];
    let bed = heights(size, |x, z| 0.3 * libm::sin(2.0 * x) + 0.2 * libm::sin(3.0 * z));
    let soils = vec![Some(Top::loose(1, 1_000)); bed.len()];
    let mut kinds = ROCK;
    kinds[1] = Erodible { rill: 0.02, critical: 1.0, fall: 0.01, drops: 0.0 };
    let ground = Ground {
        heights: &bed,
        soils: &|i, _| soils[i],
        films: true,
        least: 0.0,
        kinds: &kinds,
        roughness: 0.03,
        rain: &[],
    };
    let mut a = Runoff::new(size, CELL, TICK, OPEN);
    let rain = |w: &mut Runoff| (0..bed.len()).for_each(|i| w.set_water(i, w.water(i) + 1_000_000));
    for _ in 0..20 {
        rain(&mut a);
        let _ = a.tick(&ground);
    }
    let saved = a.save();
    let mut b = Runoff::restore(&saved).unwrap();
    assert_eq!(a, b);
    let mut moved = 0;
    for _ in 0..20 {
        rain(&mut a);
        rain(&mut b);
        let went = a.tick(&ground);
        moved += went.len();
        assert_eq!(went, b.tick(&ground));
    }
    assert!(moved > 0);
    assert_eq!(a, b);
    assert!(Runoff::restore(&saved.resized([2, 2])).is_none(), "a save of a larger window");
}

/// A pit sloshing in its longest wave, without friction: it keeps its period, `2 L / √(g h)` (Merian 1828), and dies
/// slowly away. A single Euler step a stride made it grow.
#[test]
fn a_pits_slosh_keeps_its_period_and_never_grows() {
    let (size, length, depth) = ([24, 3], 3.0, 0.4);
    let bed = vec![0.0; 72];
    let mut w = Runoff::new(size, CELL, TICK, WALLS);
    for i in 0..72 {
        let x = (real(i % 24) + 0.5) * CELL;
        w.set_water(i, nm(depth + 0.02 * libm::cos(core::f64::consts::PI * x / length)));
    }
    let soils = vec![None; 72];
    let ground = Ground {
        heights: &bed,
        soils: &|i, _| soils[i],
        films: true,
        least: 0.0,
        kinds: &ROCK,
        roughness: 0.0,
        rain: &[],
    };
    let (mut last, mut crossings, mut tops) = (0.02, Vec::new(), [0.0_f64; 12]);
    for t in 0..12 * 150_usize {
        let _ = w.tick(&ground);
        let rise = f64::from(w.water(24)) / 1e9 - depth;
        if rise * last < 0.0 {
            crossings.push(real(t) / f64::from(TICK_RATE));
        }
        last = rise;
        tops[t / 150] = tops[t / 150].max(rise.abs());
    }
    assert!(tops[0] <= 0.02 && tops.windows(2).all(|p| p[1] < p[0]), "{tops:?}");
    let period = 2.0 * (crossings[8] - crossings[0]) / 8.0;
    let merian = 2.0 * length / libm::sqrt(G * depth);
    assert!((period / merian - 1.0).abs() < 0.02, "{period} s against {merian}");
}

/// Where a pond lies in the window changes nothing of how it runs: not which cells are worked out four at a time, nor where
/// one band of rows ends and the next begins.
#[test]
fn a_pond_runs_the_same_wherever_it_lies() {
    let of = |[dx, dz]: [usize; 2]| {
        let size = [61, 97];
        let place = |i: usize| (i % size[0]).checked_sub(dx).zip((i / size[0]).checked_sub(dz));
        let inside = |i: usize| place(i).filter(|(x, z)| *x < 40 && *z < 40);
        let bed: Vec<f64> = (0..size[0] * size[1])
            .map(|i| {
                inside(i).map_or(3.0, |(x, z)| {
                    let (x, z) = (real(x), real(z));
                    0.3 * libm::sin(0.31 * x) * libm::cos(0.23 * z) + 0.02 * libm::sin(3.1 * x + 1.7 * z)
                })
            })
            .collect();
        let mut w = Runoff::new(size, CELL, TICK, WALLS);
        for (i, z) in bed.iter().enumerate() {
            let heap = if inside(i).is_some_and(|(x, z)| x < 12 && z < 25) { 0.9 } else { 0.05 };
            w.set_water(i, nm((heap - z).max(0.0)));
        }
        let ground = Ground {
            heights: &bed,
            soils: &|_, _| Some(Top::loose(1, 400)),
            films: true,
            least: 0.0,
            kinds: &[Erodible { rill: 0.01, critical: 1.0, fall: 2e-3, drops: 0.0 }; KINDS],
            roughness: 0.03,
            rain: &[],
        };
        let moved: i64 = (0..20).flat_map(|_| w.tick(&ground)).map(|m| m.ticks.abs()).sum();
        let cells = (0..bed.len()).filter(|&i| inside(i).is_some());
        (cells.map(|i| (w.water(i), w.velocity(i), w.load(i))).collect::<Vec<_>>(), moved)
    };
    // Off the window's sides: a wall there is not a bank.
    let there = of([2, 2]);
    assert!(there.1 > 1_000, "{} ticks of soil cut and laid", there.1);
    for to in [[3, 5], [8, 38], [19, 55]] {
        assert_eq!(of(to), there, "{to:?}");
    }
}
