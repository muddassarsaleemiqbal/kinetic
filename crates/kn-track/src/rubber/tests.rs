//! The capstan limit and the band's stretch by hand (`tracks.md` §6.2).

use core::f64::consts::PI;

use kn_units::{Meters, Newtons, Radians};

use super::*;

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

#[test]
fn a_friction_drum_passes_force_to_its_capstan_limit() {
    // Half a turn at μ 0.3: e^{0.3π} = 2.566 332; the drive is the 1.566 332 left over the slack side.
    let slack = Newtons::new(1000.0);
    let half = Radians::new(PI);
    assert!(close(capstan_limit(slack, half, 0.3).value(), 2566.332, 1e-6));
    assert!(close(friction_drive(slack, half, 0.3).value(), 1566.332, 1e-6));
    // Wet mud halves μ: e^{0.15π} − 1 = 0.601 978, so the same drum drives less than half as hard.
    assert!(close(friction_drive(slack, half, 0.15).value(), 601.978, 1e-6));
    // No wrap or no friction passes nothing.
    assert!(friction_drive(slack, Radians::new(0.0), 0.3).value().abs() < 1e-12);
    assert!(friction_drive(slack, half, 0.0).value().abs() < 1e-12);
}

#[test]
fn the_band_carries_its_cords_stretch() {
    // Two 0.3 m wheels 1.5 m apart: the path is 3 + 0.6π m. A band 10 mm shorter, EA 8 MN, carries 8 MN × 0.01 / L₀.
    let path = 3.0 + 0.6 * PI;
    let band = Band { rest: Meters::new(path - 0.01), stiffness: Newtons::new(8.0e6) };
    let t = band.tension_at(Meters::new(0.3), Meters::new(0.3), Meters::new(1.5));
    let Some(t) = t else { panic!("the belt closes") };
    assert!(close(t.value(), 8.0e6 * 0.01 / (path - 0.01), 1e-9), "{}", t.value());
    // Slack carries nothing; wheels that overlap give no path.
    assert!(band.tension(Meters::new(path - 0.02)).value().abs() < 1e-12);
    assert!(band.tension_at(Meters::new(0.3), Meters::new(0.3), Meters::new(0.5)).is_none());
}
