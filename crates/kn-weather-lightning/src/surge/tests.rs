//! WTH-15b: a 31 kA stroke on an 11 kV line of Z₀ = 400 Ω. By hand the surge is ½ × 400 × 31 000 = 6.20 MV, far
//! above the 95 kV insulation, so the bare line flashes over; a Class 2 arrester clamping at 33 kV takes
//! 33 000 × 2.2362 C = 73.79 kJ (the design's 73.8 kJ, 0.5 %), surviving a 100 kJ rating and failing a 50 kJ one.
//! Whether the breaker trips is the AC network's, checked with the coupling (plan 1.32).

use kn_units::{Amps, Henries, Joules, Meters, Ohms, Volts};

use super::{Arrester, Line, LineStrike, Shield, ground_rise, strike_line, surge};
use crate::earth::{Earth, Rod};
use crate::storm::Stroke;

#[test]
fn wth_15b_line_strike_and_arrester() {
    let stroke = Stroke { peak: Amps::new(31.0e3), positive: false };
    let line = Line { impedance: Ohms::new(400.0), insulation: Volts::new(95.0e3) };
    assert!((surge(&stroke, line.impedance).value() - 6.20e6).abs() / 6.20e6 < 0.005);
    assert!(matches!(strike_line(&stroke, &line, None), LineStrike::Flashover { .. }));
    let strong = Arrester { residual: Volts::new(33.0e3), rated: Joules::new(100.0e3) };
    let LineStrike::Clamped { absorbed, survived } = strike_line(&stroke, &line, Some(&strong)) else {
        panic!("not clamped");
    };
    assert!((absorbed.value() - 73.8e3).abs() / 73.8e3 < 0.005 && survived, "{}", absorbed.value());
    let weak = Arrester { residual: Volts::new(33.0e3), rated: Joules::new(50.0e3) };
    assert!(matches!(strike_line(&stroke, &line, Some(&weak)), LineStrike::Clamped { survived: false, .. }));
}

/// A 31.1 kA stroke down a mast with a 10 Ω earth and 1.5 µH of down conductor: the foot rises 311 kV and the top
/// 311 + 1.5 × 12 = 329 kV (dI/dt the CIGRE median 12 kA/µs), flashing back over 95 kV but not over 400 kV.
#[test]
fn ground_rise_at_a_mast() {
    let stroke = Stroke { peak: Amps::new(31.1e3), positive: false };
    let rise = ground_rise(&stroke, Ohms::new(10.0), Henries::new(1.5e-6), Volts::new(95.0e3));
    assert!((rise.foot.value() - 311.0e3).abs() < 1.0 && (rise.top.value() - 329.0e3).abs() < 1.0);
    assert!(rise.backflash);
    assert!(!ground_rise(&stroke, Ohms::new(10.0), Henries::new(1.5e-6), Volts::new(400.0e3)).backflash);
}

/// An earthed wire over an 11 kV line: a 3 m rod in moist soil has 33.49 Ω, 5,675 A to break it down at, so 31.1 kA leave
/// 33.49 / √(1 + 5.480) = 13.16 Ω. With 200 Ω of wire beside it the pole takes 0.9383 of 31.1 kA × 13.16 + 10 µH × 12 kA/µs = 529 kV,
/// and 0.7 of that, 348 kV, stands across the insulators: it flashes back over 95 kV and not over a high line's 1,050. An arrester takes
/// only the (348 − 30) / 200 = 1.6 kA that goes on into the conductors, 5 % of what a stroke on them would put through it.
#[test]
fn an_earthed_wire_flashes_back_to_a_low_line_and_not_a_high_one() {
    let stroke = Stroke { peak: Amps::new(31.1e3), positive: false };
    let shield = Shield {
        rod: Rod { length: Meters::new(3.0), diameter: Meters::new(0.016) },
        earth: Earth::Moist,
        down: Henries::new(10.0e-6),
        impedance: Ohms::new(400.0),
        coupling: 0.3,
    };
    let line = |kv: f64| Line { impedance: Ohms::new(400.0), insulation: Volts::new(kv * 1e3) };
    let across = shield.across(&stroke).value();
    assert!((across / 348.0e3 - 1.0).abs() < 0.005, "{across}");
    assert!(matches!(shield.strike(&stroke, &line(95.0), None), LineStrike::Flashover { .. }));
    assert!(matches!(shield.strike(&stroke, &line(1_050.0), None), LineStrike::Withstood { .. }));
    let arrester = Arrester { residual: Volts::new(30.0e3), rated: Joules::new(54.0e3) };
    let bare = strike_line(&stroke, &line(95.0), Some(&arrester));
    let under = shield.strike(&stroke, &line(95.0), Some(&arrester));
    let (LineStrike::Clamped { absorbed: all, survived: false }, LineStrike::Clamped { absorbed, survived: true }) =
        (bare, under)
    else {
        panic!("{bare:?} {under:?}");
    };
    assert!((absorbed.value() / all.value() - 0.0511).abs() < 0.001, "{absorbed:?} of {all:?}");
}
