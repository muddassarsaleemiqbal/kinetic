//! The ignition against hand sums, and an engine's plugs from idle to full power.

use core::f64::consts::PI;

use super::knock::petrol;
use super::lighting::Due;
use super::scaling::garden;
use super::{Engine, EngineSpec, Inputs, Lighting, Source};

const DT: f64 = 1.0 / 240.0;

/// `spec` held at `rpm` with its accelerator at `demand` for `minutes`: its first plug's nose, °C, and its soot, S.
fn driven(spec: EngineSpec, rpm: f64, demand: f64, minutes: f64) -> [f64; 2] {
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    e.fit_ignition(Source::Coil { volts: 14.0 });
    let (omega, mut theta) = (rpm * PI / 30.0, 0.0);
    let steps = (0_u32..).map(f64::from).take_while(|k| k * DT < 60.0 * minutes).count();
    for _ in 0..steps {
        e.step(&Inputs::warm(theta, omega, DT, demand));
        theta += omega * DT;
    }
    let plug = e.lighting.unwrap().plugs[0];
    [plug.nose - 273.15, plug.soot]
}

/// 1 bar and 300 K squeezed eightfold, 16.6 bar and 621 K, over 0.8 mm: 4.3 + 3.63 + 6.92 = 14.9 kV, spread a seventh either way.
/// Worn to 1.2 mm it needs 3.5 more. A coil of 30 kV jumps both; on a battery pulled down to 8 V, 17.1, the new one always and
/// the worn one now and then; and with 1 µS of soot a coil gives 20 and a magneto as good as at full speed 15.
#[test]
fn a_spark_jumps_when_there_is_more_than_it_needs() {
    let spec = garden();
    // Where the cylinder is an eighth of 100 cm³.
    let charge = [1e5, 300.0, 8.0 * spec.geometry.volume(-0.4), -0.4];
    let share = |source: Source, change: fn(&mut Lighting), rpm: f64| {
        let mut l = Lighting::new(source, 1, 300.0);
        change(&mut l);
        let due = Due { spec: &spec, omega: rpm * PI / 30.0, charge };
        let (mut jumped, mut needs, mut has) = (0, 0.0, 0.0);
        for _ in 0..1_000 {
            jumped += u32::from(l.fires(0, &due).0);
            needs += l.plugs[0].last[0] / 1_000.0;
            has = l.plugs[0].last[1];
        }
        (f64::from(jumped) / 1_000.0, needs, has)
    };
    let coil = |volts| Source::Coil { volts };
    let (all, needs, _) = share(coil(14.0), |_| (), 3_000.0);
    assert!(all > 0.999 && (needs - 14.85).abs() < 0.1, "{needs}");
    let (all, worn, _) = share(coil(14.0), |l| l.plugs[0].gap = 1.2e-3, 3_000.0);
    assert!(all > 0.999 && (worn - needs - 3.46).abs() < 0.1, "{worn}");
    let ((new, ..), (worn, _, has)) =
        (share(coil(8.0), |_| (), 200.0), share(coil(8.0), |l| l.plugs[0].gap = 1.2e-3, 200.0));
    assert!(new > 0.999 && (0.2..0.4).contains(&worn) && (has - 17.14).abs() < 0.01, "{new} {worn} {has}");
    let (.., has) = share(coil(14.0), |l| l.plugs[0].soot = 1e-6, 3_000.0);
    assert!((has - 20.0).abs() < 0.01, "{has}");
    let magneto = Source::Magneto { half: 80.0 };
    let (.., slow) = share(magneto, |_| (), 80.0 * 30.0 / PI);
    let (.., wet) = share(magneto, |l| l.plugs[0].wet = 1.0, 1e6);
    assert!((slow - 15.0).abs() < 1e-6 && (wet - 5.0).abs() < 0.01, "{slow} {wet}");
}

/// A touring car's plug: too cool at idle to clean itself, and past 700 °C at full power, short of glowing. On a garden engine's rich
/// mixture twenty minutes' idling leaves a megohm on it, and five at work burn that off.
#[test]
fn a_plug_fouls_at_idle_and_cleans_itself_at_work() {
    let (idle, _) = (driven(petrol(95.0, 22.0, true, 1.6e5), 800.0, 0.05, 2.0), 0);
    let full = driven(petrol(95.0, 22.0, true, 1.6e5), 5_500.0, 1.0, 1.0);
    println!("touring: idle {idle:.0?}, full {full:.0?}");
    assert!((300.0..440.0).contains(&idle[0]) && (650.0..900.0).contains(&full[0]));
    let ([cool, soot], [hot, clean]) = (driven(garden(), 1_500.0, 0.1, 20.0), driven(garden(), 3_600.0, 1.0, 5.0));
    println!("garden: idling {cool:.0} °C, {:.2} µS; at work {hot:.0} °C, {:.3} µS", soot * 1e6, clean * 1e6);
    assert!(cool < 450.0 && (0.6e-6..1.4e-6).contains(&soot) && hot > 470.0 && clean < 0.1e-6);
}
