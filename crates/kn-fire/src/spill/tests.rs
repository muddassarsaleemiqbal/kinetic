//! Spills by hand.

use super::*;

const DT: Seconds = Seconds::new(1.0 / 60.0);

/// A litre of diesel runs out over 2.08 m² (1e-3 / 0.48e-3) in a few seconds; in a half-metre sump it stays 2 mm deep;
/// on ground that drinks a tenth of a millimetre a minute e^(−0.5 / 0.48), a third, is left after five minutes.
#[test]
fn a_litre_runs_out_thin_or_stands_in_a_sump() {
    let run = |hollow: Option<SquareMeters>, soaks: f64, seconds: u32| {
        let mut s = Spill::new(Fuel::DIESEL, hollow);
        s.mass = Kilograms::new(0.835);
        for _ in 0..seconds * 60 {
            s.step(KilogramsPerSecond::new(0.0), 0.0, MetersPerSecond::new(soaks), DT);
        }
        s
    };
    let free = run(None, 0.0, 10);
    assert!((free.area().value() - 2.0833).abs() < 1e-3 && (free.depth() - THIN).abs() < 1e-9, "{free:?}");
    let early = run(None, 0.0, 2);
    assert!((0.2..0.4).contains(&early.area().value()), "{early:?}");
    let held = run(Some(SquareMeters::new(0.5)), 0.0, 10);
    assert!((held.depth() - 2e-3).abs() < 1e-6, "{held:?}");
    let drunk = run(None, 1e-4 / 60.0, 300);
    assert!((drunk.mass.value() / 0.835 - 0.36).abs() < 0.02, "{drunk:?}");
}

/// A burning leak of 20 g/s of diesel stands at the area that burns 20 g/s: `ṁ″_∞ 0.89 (1 − e^(−2.1 D)) A` = 0.020 at
/// 0.60 m² by hand, whether it lit at once or after spreading. Cut off, nine tenths of what lies there are gone in under half
/// a minute, slower as the pool shrinks: 0.48 mm of diesel at 0.033 kg/(m²·s) would last twelve seconds.
#[test]
fn a_fed_fire_burns_what_the_leak_brings() {
    let leak = KilogramsPerSecond::new(0.020);
    let mut heats = Vec::new();
    for unlit in [0, 60 * 60] {
        let mut s = Spill::new(Fuel::DIESEL, None);
        for _ in 0..unlit {
            s.step(leak, 0.0, MetersPerSecond::new(0.0), DT);
        }
        let mut heat = Watts::new(0.0);
        for _ in 0..60 * 120 {
            heat = s.step(leak, 1.0, MetersPerSecond::new(0.0), DT);
        }
        let by_hand = Pool { fuel: Fuel::DIESEL, area: s.area() }.burning_rate() * 0.89;
        assert!((by_hand / 0.020 - 1.0).abs() < 0.03 && (0.5..0.7).contains(&s.area().value()), "{s:?} {by_hand}");
        heats.push(heat.value());
        let (mut seconds, lay) = (0.0, s.mass.value());
        while s.mass.value() > 0.1 * lay {
            s.step(KilogramsPerSecond::new(0.0), 1.0, MetersPerSecond::new(0.0), DT);
            seconds += DT.value();
            assert!(seconds < 45.0, "{s:?}");
        }
        assert!(seconds > 12.0, "{seconds}");
    }
    // χ ṁ ΔH = 0.8 × 0.02 × 42.6 MJ = 682 kW.
    assert!(heats.iter().all(|h| (h / 682e3 - 1.0).abs() < 0.02), "{heats:?}");
}
