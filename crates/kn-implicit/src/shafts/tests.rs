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

/// Its own damping stops a shaft as `1 / (1 + h c / J)` a step, and a row under a bound the other row sets, `μ` times its push,
/// drags it by no more.
#[test]
fn a_brake_takes_what_presses_it() {
    let mut shafts = [Shaft { damping: 2.0, ..turning(0.5, 100.0) }];
    Shafts::default().step(&mut shafts, (&[], &mut []), H, 12);
    assert!((shafts[0].rate - 100.0 / (1.0 + H * 2.0 / 0.5)).abs() < 1e-12);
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
