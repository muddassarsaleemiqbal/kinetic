//! The cold start's bench against ENG-02 and ST-02 through the coupling.

use super::*;

/// Runs a start for `seconds`; returns its last reading and when it started, s.
fn start(settings: ColdSettings, seconds: f64) -> (ColdReading, Option<f64>) {
    let mut bench = ColdStart::new(settings).unwrap();
    let mut started = None;
    while bench.reading().time < seconds - 0.5 * ColdStart::dt() {
        bench.step();
        if started.is_none() && bench.reading().phase == Phase::Running {
            started = Some(bench.reading().time);
        }
    }
    (bench.reading(), started)
}

/// ENG-02 at −18 °C through the coupling: two full 760 CCA batteries crank the cold-soaked 4.5 L through the starter
/// after 5 s of pre-glow; the batteries sag under the crank but hold above SAE J537's 7.2 V, the engine starts within
/// 2 s of cranking and holds its 800 rpm idle. The intake breathes the day's air, 255.15 K at 1.5 m. Warm (20 °C) it
/// starts in under a second with a smaller sag.
#[test]
fn eng02_two_full_batteries_start_the_cold_diesel_and_sag_under_the_crank() {
    let (r, started) = start(ColdSettings::default(), 20.0);
    println!(
        "−18 °C, two full: {:?} at {:.0} rpm; started at {started:?} s; least {:.2} V cranking; intake {:.2} K",
        r.phase, r.rpm, r.least_volts, r.intake
    );
    assert_eq!(r.phase, Phase::Running);
    assert!(started.is_some_and(|t| t < 7.0), "started at {started:?}");
    assert!((700.0..900.0).contains(&r.rpm), "idle {} rpm", r.rpm);
    assert!(r.least_volts > 7.2 && r.least_volts < 11.0, "least {} V", r.least_volts);
    assert!((r.intake - 255.15).abs() < 0.05, "intake {} K", r.intake);
    let warm = ColdSettings { celsius: 20.0, glow: false, pre_glow: 0.0, ..ColdSettings::default() };
    let (w, started) = start(warm, 5.0);
    println!("20 °C: {:?} at {:.0} rpm; started at {started:?} s; least {:.2} V", w.phase, w.rpm, w.least_volts);
    assert!(started.is_some_and(|t| t < 1.0) && w.least_volts > r.least_volts);
}

/// ST-02 through the coupling: one battery half charged at −18 °C sags below 7.2 V under the starter, which cannot
/// carry the cold oil past a compression; the crank is let go at its 15 s limit without a start.
#[test]
fn st02_a_half_charged_battery_sags_below_its_rating_and_cannot_start_it() {
    let weak = ColdSettings { charge: 0.5, batteries: 1, ..ColdSettings::default() };
    let (r, started) = start(weak, 22.0);
    println!("−18 °C, one half charged: {:?}; least {:.2} V", r.phase, r.least_volts);
    assert_eq!(r.phase, Phase::Failed);
    assert!(started.is_none() && r.least_volts < 7.2, "least {} V", r.least_volts);
}

/// The bench is deterministic: two runs read the same to the bit.
#[test]
fn the_cold_start_is_deterministic() {
    let (a, _) = start(ColdSettings::default(), 7.0);
    let (b, _) = start(ColdSettings::default(), 7.0);
    assert_eq!(a.rpm.to_bits(), b.rpm.to_bits());
    assert_eq!(a.volts.to_bits(), b.volts.to_bits());
}
