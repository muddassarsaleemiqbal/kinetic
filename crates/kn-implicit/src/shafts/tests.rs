#![allow(clippy::unwrap_used, clippy::indexing_slicing)]
use super::{Shaft, ShaftRow, Shafts};
use crate::{Given, Law};

const H: f64 = 1.0 / 240.0;

fn turning(inertia: f64, rate: f64) -> Shaft {
    Shaft { inertia, rate, ..Shaft::default() }
}

/// A row that holds shaft 0 at `ratio` times shaft 1.
fn mesh(ratio: f64) -> ShaftRow {
    let law = Law { least: f64::NEG_INFINITY, most: f64::INFINITY, ..Law::default() };
    ShaftRow { ends: [Some((0, 1.0)), Some((1, -ratio)), None], law, partner: None }
}

/// Two shafts in gear at 3 to 1 pushed by 12 N·m on the first go as one inertia of `J₁ + J₂ / 9`, and the second gets thrice what
/// the first gives.
#[test]
fn shafts_in_gear_go_as_one() {
    let mut shafts = [turning(0.2, 0.0), turning(1.8, 0.0)];
    let mut given = [Given::default()];
    let rows = [mesh(3.0)];
    for _ in 0..240 {
        shafts[0].effort = 12.0;
        Shafts::default().step(&mut shafts, (&rows, &mut given), H, 12);
    }
    let want = 12.0 / (0.2 + 1.8 / 9.0);
    assert!((shafts[0].rate / want - 1.0).abs() < 1e-6 && (shafts[1].rate * 3.0 / want - 1.0).abs() < 1e-6);
    let force = given[0].impulse / H;
    assert!((force + 1.8 / 9.0 * want).abs() < 1e-5, "the mesh gives {force}");
}

/// A clutch of 50 N·m between a shaft of 0.3 kg·m² at 200 rad/s and one of 0.9 standing: it slips, giving all it has, and holds
/// from where both turn at 50 rad/s, `t = 200 / (50 (1 / 0.3 + 1 / 0.9))` = 0.9 s after.
#[test]
fn a_clutch_slips_and_then_holds() {
    let mut shafts = [turning(0.3, 200.0), turning(0.9, 0.0)];
    let law = Law { least: -50.0 * H, most: 50.0 * H, ..Law::default() };
    let rows = [ShaftRow { ends: [Some((0, 1.0)), Some((1, -1.0)), None], law, partner: None }];
    let mut given = [Given::default()];
    let mut held = None;
    for k in 1..=480_u32 {
        Shafts::default().step(&mut shafts, (&rows, &mut given), H, 12);
        let slip = shafts[0].rate - shafts[1].rate;
        if slip > 1e-3 {
            assert!((given[0].impulse / H + 50.0).abs() < 1e-9 && given[0].bound);
        } else if held.is_none() {
            held = Some(f64::from(k) * H);
        }
    }
    let held = held.unwrap();
    assert!((held - 0.9).abs() < 2.0 * H, "it held after {held} s");
    assert!(shafts.iter().all(|s| (s.rate - 50.0).abs() < 1e-3), "{shafts:?}");
}

/// Its own damping stops a shaft as `1 / (1 + a + a² / 2)` a step, `a = h c / J`, and a row under a bound the other row sets, `μ` times its push,
/// drags it by no more.
#[test]
fn a_brake_takes_what_presses_it() {
    let mut shafts = [Shaft { damping: 2.0, ..turning(0.5, 100.0) }];
    Shafts::default().step(&mut shafts, (&[], &mut []), H, 12);
    let a = H * 2.0 / 0.5;
    assert!((shafts[0].rate - 100.0 / (1.0 + a + 0.5 * a * a)).abs() < 1e-12);
    let mut shafts = [turning(0.5, 100.0), turning(1.0, 0.0)];
    // Shaft 1 is pressed on a stop by 30 N·m and lends its push to the brake on shaft 0.
    let stop = ShaftRow {
        ends: [Some((1, -1.0)), None, None],
        law: Law { most: f64::INFINITY, ..Law::default() },
        partner: None,
    };
    let grip = Some(crate::Grip { normal: 0, mu: 0.4, hold: 0.0 });
    let brake = ShaftRow { ends: [Some((0, 1.0)), None, None], law: Law { grip, ..Law::default() }, partner: None };
    let mut given = [Given::default(); 2];
    let steps = 120;
    for _ in 0..steps {
        shafts[1].effort = 30.0;
        Shafts::default().step(&mut shafts, (&[stop, brake], &mut given), H, 12);
    }
    let want = 100.0 - 0.4 * 30.0 / 0.5 * f64::from(steps) * H;
    assert!((shafts[0].rate - want).abs() < 1e-3, "{} rad/s for {want}", shafts[0].rate);
}

/// A clutch let go changes nothing of what the rows beside it do, to the last bit, though it gave something the step before; it
/// gives nothing, and says how fast it slips. The same with a small cap, which is solved for, comes near it.
#[test]
fn an_open_clutch_is_left_out() {
    let clutch = |most: f64| ShaftRow {
        ends: [Some((1, 1.0)), Some((2, -1.0)), None],
        law: Law { least: -most, most, ..Law::default() },
        partner: None,
    };
    let was = Given { impulse: 0.3, rate: 0.0, bound: false };
    let run = |rows: &[ShaftRow]| {
        let mut shafts = [turning(0.2, 60.0), turning(1.8, 20.0), turning(0.4, 5.0)];
        shafts[0].effort = 12.0;
        let mut given = vec![was; rows.len()];
        assert!(Shafts::default().step(&mut shafts, (rows, &mut given), H, 12));
        (shafts, given)
    };
    let (alone, held) = run(&[mesh(3.0)]);
    let (open, let_go) = run(&[clutch(0.0), mesh(3.0)]);
    assert_eq!((open, let_go[1]), (alone, held[0]));
    let slip = open[1].rate - open[2].rate;
    assert_eq!(let_go[0], Given { impulse: 0.0, rate: slip, bound: true });
    let (dragged, drags) = run(&[clutch(1e-9), mesh(3.0)]);
    assert!((dragged[2].rate - open[2].rate).abs() < 1e-8 && drags[0].bound);
    assert!((drags[0].rate - slip).abs() < 1e-8);
}

/// Five hundred machines of five shafts under 25 rows drawn at random, half of them idle, alone, in pairs and under what presses: each
/// goes to the last bit as with its idle rows solved for, which a grip that never holds has them be.
#[test]
fn idle_rows_change_nothing() {
    let mut state = 7_u64;
    let mut draw = |n: u32| {
        state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        u32::try_from(state >> 33).unwrap() % n
    };
    let mut idle = 0;
    for _ in 0..500 {
        let mut unit = |n: u32| f64::from(draw(n)) / f64::from(n);
        let shafts: Vec<Shaft> = (0..5)
            .map(|_| Shaft {
                inertia: 0.05 + unit(100),
                effort: 100.0 * unit(100) - 50.0,
                fall: 0.1 * unit(10),
                damping: 0.1 * unit(10),
                rate: 200.0 * unit(1000) - 100.0,
            })
            .collect();
        let mut rows: Vec<ShaftRow> = Vec::new();
        for i in 0..25 {
            let end = |k: u32, gear: f64| Some((usize::try_from(k).unwrap(), gear));
            let ends =
                [end(draw(5), 1.0), end(draw(5), -0.3 * f64::from(1 + draw(9))), (draw(6) == 0).then_some((4, 0.7))];
            let most = f64::from(1 + draw(40)) * H;
            let law = match draw(12) {
                0 => Law { least: f64::NEG_INFINITY, most: f64::INFINITY, soft: 0.1, target: 2.0, ..Law::default() },
                1 | 2 => Law { least: -most, most, ..Law::default() },
                3 => Law { most, target: -1.0, ..Law::default() },
                4 if i > 0 => Law { grip: Some(crate::Grip { normal: 0, mu: 0.4, hold: 0.0 }), ..Law::default() },
                5 => Law { least: -most, most, soft: 0.01, ..Law::default() },
                _ => Law { least: -0.0, most: 0.0, target: f64::from(draw(3)), ..Law::default() },
            };
            rows.push(ShaftRow { ends, law, partner: None });
        }
        for (a, b) in [(3, 9), (12, 5)] {
            if [a, b].iter().all(|&r| {
                rows[r].law.grip.is_none()
                    && (rows[r].law.least < 0.0 || rows[r].law.holds_nothing())
                    && rows[r].law.most.is_finite()
            }) {
                (rows[a].partner, rows[b].partner) = (Some(b), Some(a));
            }
        }
        idle += rows.iter().filter(|r| r.law.holds_nothing()).count();
        let mut solved = rows.clone();
        for row in solved.iter_mut().filter(|r| r.law.holds_nothing()) {
            row.law.grip = Some(crate::Grip { normal: 0, mu: 0.0, hold: 0.0 });
        }
        let go = |rows: &[ShaftRow]| {
            let (mut to, mut given) = (shafts.clone(), vec![Given::default(); rows.len()]);
            let settled = [0; 3].map(|_| Shafts::default().step(&mut to, (rows, &mut given), H, 40));
            (settled.iter().all(|s| *s), to, given)
        };
        let ((settled, to, given), (_, want, gave)) = (go(&rows), go(&solved));
        if !settled {
            continue;
        }
        assert_eq!(to, want);
        for ((g, w), row) in given.iter().zip(&gave).zip(&rows) {
            assert_eq!((g.impulse, g.bound), (w.impulse, w.bound), "{row:?}");
            // One that has two ends on one shaft adds them up in another order.
            assert!((g.rate - w.rate).abs() <= 1e-14 * w.rate.abs().max(100.0), "{row:?}: {g:?}, not {w:?}");
        }
    }
    assert!(idle > 4_000, "{idle} idle rows");
}
