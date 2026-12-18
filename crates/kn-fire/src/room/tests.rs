//! IMP-07's room: a 40 m³ genset room, closed, with a 0.5 m² diesel pool burning in it.

use kn_math::det;
use kn_units::{CubicMeters, CubicMetersPerSecond, Seconds, SquareMeters};

use super::{AIR_OXYGEN, HUGGETT, LIMITING_OXYGEN, Room, SMOTHERED};
use crate::pool::{Fuel, Pool};

/// The pool.
fn pool() -> Pool {
    Pool { fuel: Fuel::DIESEL, area: SquareMeters::new(0.5) }
}

/// Burns for `seconds` at 0.1 s steps with `discharge` from `from` seconds; gives the time the fire went out.
fn burn(room: &mut Room, seconds: f64, discharge: f64, from: f64) -> Option<f64> {
    let dt = Seconds::new(0.1);
    let mut i = 0_u32;
    while f64::from(i) * 0.1 < seconds - 1e-9 {
        let t = f64::from(i) * 0.1;
        i += 1;
        let q = if t >= from { discharge } else { 0.0 };
        room.step(&pool(), CubicMetersPerSecond::new(q), dt);
        if !room.burning {
            return Some(t + 0.1);
        }
    }
    None
}

/// The oxygen's decay rate by hand: the free fire uses Q̇ / 13.1 MJ/kg / 0.032 kg/mol of oxygen out of the room's
/// 40 × 41.57 mol, and burns in proportion to the oxygen above 11 %, so `X − 0.11` falls as `e^(−k t)`.
fn decay() -> f64 {
    let moles = 40.0 * 101_325.0 / (8.314_462_618 * 293.15);
    pool().heat_release().value() / HUGGETT / 0.032 / moles / (AIR_OXYGEN - SMOTHERED)
}

/// Left alone, the fire uses the room's oxygen as `X − 0.11 = 0.0995 e^(−k t)` and goes out at 0.14, by hand at
/// `ln(0.0995 / 0.03) / k`, about 133 s; after 60 s the oxygen is within 1 % of the hand value.
#[test]
fn a_closed_room_fire_starves_itself_at_the_hand_time() {
    let mut room = Room::alight(CubicMeters::new(40.0));
    assert!(burn(&mut room, 60.0, 0.0, f64::INFINITY).is_none());
    let hand = SMOTHERED + (AIR_OXYGEN - SMOTHERED) * det::exp(-decay() * 60.0);
    assert!((room.oxygen / hand - 1.0).abs() < 0.01, "X {} hand {hand}", room.oxygen);
    let out = burn(&mut room, 200.0, 0.0, f64::INFINITY).map(|t| t + 60.0);
    let hand_out = det::ln((AIR_OXYGEN - SMOTHERED) / (LIMITING_OXYGEN - SMOTHERED)) / decay();
    let out = out.unwrap_or(f64::INFINITY);
    assert!((out / hand_out - 1.0).abs() < 0.01, "out at {out}, hand {hand_out}");
}

/// IMP-07: CO₂ let in at 60 s at NFPA 12's 34 % design concentration in a minute (`q = −V ln 0.66 / 60`) takes the
/// oxygen under 0.14 and puts the fire out well before it would starve itself, and it stays out.
#[test]
fn imp_07_a_co2_discharge_puts_the_fire_out() {
    let mut room = Room::alight(CubicMeters::new(40.0));
    let q = -40.0 * det::ln(0.66) / 60.0;
    let out = burn(&mut room, 120.0, q, 60.0).unwrap_or(f64::INFINITY);
    assert!(out > 60.0 && out < 90.0, "out at {out}");
    assert!(room.oxygen < LIMITING_OXYGEN);
    let heat = room.step(&pool(), CubicMetersPerSecond::new(0.0), Seconds::new(0.1)).value();
    assert!(heat.abs() < 1e-12, "still burning at {heat} W");
}
