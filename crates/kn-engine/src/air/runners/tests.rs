use core::f64::consts::PI;

use kn_units::Meters;

use super::*;
use crate::spec::Cycle;

const RPM: f64 = PI / 30.0;

/// A 2.0 L four's cylinder.
fn four() -> Geometry {
    let b = Meters::new(0.086);
    Geometry::new(b, b, Meters::new(0.145), 10.0, 4, Cycle::FourStroke).unwrap()
}

fn plain(bore: f64, length: f64) -> Tuning {
    Tuning { runner: Runner { bore, length: [length; 2] }, valves: Valves::four(0.086), phaser: None }
}

/// The speed that fills it most, rpm, and how full.
fn peak(tuning: &Tuning) -> (f64, f64) {
    let g = four();
    (10..160).map(|k| f64::from(k) * 50.0).fold((0.0, 0.0), |best, rpm| {
        let fill = filling(&g, tuning, (tuning.runner.length[0], 0.0), rpm * RPM);
        if fill > best.1 { (rpm, fill) } else { best }
    })
}

/// Engelman's tuned speed: `f = a/2π √(A / (l V))` with half the stroke's volume, `V = V_d (r_c + 1) / (2 (r_c − 1))`, meets
/// the piston at 2.1 swings a turn (Engelman 1973, as Heywood 2018, §6.2.? has it). The stroke worked out fills most within an
/// eighth of it over pipes from 0.3 to 0.6 m, by some 3 to 15 % more than a slow engine's.
#[test]
fn a_pipe_is_tuned_to_engelmans_speed() {
    let g = four();
    for (bore, length) in [(0.040, 0.3), (0.040, 0.45), (0.035, 0.6), (0.045, 0.3)] {
        let tuning = plain(bore, length);
        let half = 0.5 * g.swept() * 11.0 / 9.0;
        let swing = 353.0 / (2.0 * PI) * (0.25 * PI * bore * bore / (length * half)).sqrt();
        let want = 60.0 * swing / 2.1;
        let (rpm, fill) = peak(&tuning);
        println!("{bore} by {length}: {rpm} rpm, {fill:.3}; Engelman {want:.0}");
        assert!((rpm / want - 1.0).abs() < 0.18, "{rpm} rpm for {want}");
        assert!((1.02..1.2).contains(&fill), "{fill}");
    }
}

/// Shutting later keeps the ram at speed and gives charge back when slow, so the best cam goes back as the engine speeds up, and
/// the long way gives over to the short way.
#[test]
fn the_best_cam_goes_back_and_the_flap_opens_with_speed() {
    let tuning = Tuning {
        runner: Runner { bore: 0.040, length: [0.65, 0.3] },
        phaser: Some(Phaser::vane()),
        ..plain(0.040, 0.3)
    };
    let map = Map::new(&four(), &tuning, 700.0);
    let at =
        |rpm: f64| (map.best(rpm * RPM), map.at(rpm * RPM, map.best(rpm * RPM)), map.at(rpm * RPM, Set::default()));
    let all = [1000.0, 2000.0, 3000.0, 4000.0, 5000.0, 6000.0, 6500.0].map(|rpm| {
        let r = at(rpm);
        println!("{rpm}: {r:?}");
        r
    });
    let [slow, .., fast] = all;
    assert!(slow.0.cam > 0.3 && slow.0.short < 0.1 && slow.1 > slow.2 * 1.02, "{slow:?}");
    assert!(fast.0.cam < 0.1 && fast.0.short > 0.9 && fast.1 > fast.2 * 1.02, "{fast:?}");
    let oil = |p| tuning.moved(slow.0, slow.0, p, 1.0).cam;
    assert!(oil(3e5) > 0.3 && oil(0.0).abs() < 1e-9, "the cam's spring");
}
