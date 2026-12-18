//! WTH-15b: a 31 kA stroke on an 11 kV line of Z₀ = 400 Ω. By hand the surge is ½ × 400 × 31 000 = 6.20 MV, far
//! above the 95 kV insulation, so the bare line flashes over; a Class 2 arrester clamping at 33 kV takes
//! 33 000 × 2.2362 C = 73.79 kJ (the design's 73.8 kJ, 0.5 %), surviving a 100 kJ rating and failing a 50 kJ one.
//! Whether the breaker trips is the AC network's, checked with the coupling (plan 1.32).

use kn_units::{Amps, Henries, Joules, Ohms, Volts};

use super::{Arrester, Line, LineStrike, ground_rise, strike_line, surge};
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
