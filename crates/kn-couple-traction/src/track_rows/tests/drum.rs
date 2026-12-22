//! A rubber track on a friction drum (`tracks.md` §6.2): the band holds what the capstan's law passes, and slips past it.

use core::f64::consts::PI;

use kn_track::rubber::Band;
use kn_units::{Meters, Newtons, Radians};

use super::crawler::{MASS, RADIUS, RUN, SPROCKET, crawler};
use crate::{Drum, Plane};

const G: f64 = 9.806_65;

/// The crawler on rubber bands of 8 MN cords stretched 0.25 % round its wheels, 20 kN, its drums locked on a 10° slope
/// its shoes hold on. Dry drums pass `2 T₀ tanh(μ π / 2) = 26.2 kN` a side at 0.5, over the 17.0 the slope asks, and it
/// stands; with wet mud on them, 0.1, they pass 6.2 and it slides down on its turning bands at `g sin θ` less theirs.
#[test]
fn a_band_slips_on_a_muddy_drum() {
    let path = 2.0 * RUN + 2.0 * PI * RADIUS;
    let band = Band { rest: Meters::new(path / 1.0025), stiffness: Newtons::new(8.0e6) };
    let (r, l) = (Meters::new(RADIUS), Meters::new(RUN));
    let tension = band.tension_at(r, r, l).unwrap();
    assert!((tension.value() - 20e3).abs() < 1.0, "{tension:?}");
    let slope = 10.0_f64.to_radians();
    let slides = |friction: f64| {
        let drum = Drum { tension, wrap: Radians::new(PI), friction };
        let hand = 2.0 * 20e3 * libm::tanh(0.5 * friction * PI);
        assert!((drum.limit().value() - hand).abs() < 1e-3 * hand, "{:?} for {hand}", drum.limit());
        let road = Plane::slope(Radians::new(slope));
        let mut c = crawler(Radians::new(slope));
        c.brake(1.0e6);
        for t in &mut c.tracks {
            t.set_drum(Some(drum));
        }
        for _ in 0..240 {
            c.step(&road);
        }
        let speed = |c: &super::crawler::Crawler| c.world.velocity(c.frame).unwrap().0.length();
        let from = speed(&c);
        for _ in 0..240 {
            c.step(&road);
        }
        (speed(&c) - from, hand, c.tracks.iter().all(crate::Track::slips))
    };
    let (still, _, slips) = slides(0.5);
    assert!(still.abs() < 1e-3 && !slips, "{still}");
    let (gained, hand, slips) = slides(0.1);
    // The band drags on the locked drum, whose sprocket slides with the machine.
    let down = G * libm::sin(slope) - 2.0 * hand / MASS;
    eprintln!("slides at {gained:.4} m/s² against {down:.4}; sprockets {SPROCKET} kg");
    assert!(slips && (gained - down).abs() < 0.02 * down, "{gained} against {down}");
}
