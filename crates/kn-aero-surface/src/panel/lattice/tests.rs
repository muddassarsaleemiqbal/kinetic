//! The code's loads by hand, and against the tubes one by one.

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, PascalSeconds, SquareMeters};

use super::{Lattice, Steel, shielding};
use crate::{Cylinder, Flow, Shape};

const RHO: f64 = 1.225;

fn wind(air: DVec3) -> Flow {
    Flow { air, spin: DVec3::ZERO, density: KilogramsPerCubicMeter::new(RHO), viscosity: PascalSeconds::new(1.789e-5) }
}

/// 10 m of a 1.5 m square boom along x, each face showing `steel`.
fn boom(steel: Steel) -> Lattice {
    Lattice {
        centre: DVec3::new(20.0, 0.0, 0.0),
        axis: DVec3::X,
        face: DVec3::Y,
        length: Meters::new(10.0),
        width: [Meters::new(1.5); 2],
        steel: [steel; 2],
    }
}

fn square(area: f64) -> SquareMeters {
    SquareMeters::new(area)
}

/// Table 3's own entries, a middle between four of them, and its ends held.
#[test]
fn shielding_is_the_codes_table() {
    assert_eq!(shielding(1.0, 0.1), 0.92);
    assert_eq!(shielding(2.0, 0.6), 0.20);
    assert_eq!(shielding(5.0, 0.3), 0.88);
    assert!((shielding(1.5, 0.25) - (0.75 + 0.59 + 0.80 + 0.63) / 4.0).abs() < 1e-12);
    assert_eq!(shielding(0.1, 0.05), 0.75);
    assert_eq!(shielding(9.0, 0.9), 1.0);
}

/// 3 m² of angle bars in each 15 m² face, `φ = 0.2` and `η = 0.75`: face on at 20 m/s, 245 Pa, the section takes
/// `245 · 3 · 1.7 · 1.75` = 2,186.6 N; into its corner 1.2 times that, along the wind; at 60° to its axis `sin² 60°` of
/// it, across the axis; and along it nothing. Its moment is that at its centre.
#[test]
fn angle_bar_boom_takes_the_codes_load() {
    let l = boom(Steel { flat: square(3.0), ..Steel::default() });
    let hand = 0.5 * RHO * 400.0 * 3.0 * 1.7 * 1.75;
    let on = l.loads(&wind(DVec3::Y * 20.0));
    assert!((on.force - DVec3::Y * hand).length() < 1e-9 * hand, "{on:?} against {hand}");
    assert!((on.moment - DVec3::Z * (20.0 * hand)).length() < 1e-9 * hand);
    let corner = DVec3::new(0.0, 1.0, 1.0).normalize();
    let into = l.loads(&wind(corner * 20.0)).force;
    assert!((into - corner * (1.2 * hand)).length() < 1e-9 * hand, "{into:?}");
    let (sin, cos) = 60f64.to_radians().sin_cos();
    let slant = l.loads(&wind(DVec3::new(cos, sin, 0.0) * 20.0)).force;
    assert!((slant - DVec3::Y * (sin * sin * hand)).length() < 1e-9 * hand, "{slant:?}");
    assert_eq!(l.loads(&wind(DVec3::X * 20.0)).force, DVec3::ZERO);
}

/// Round tubes take 1.2 with the shielding below the crisis, 1.4 in all past it, and never jump between: a 150 mm
/// chord goes through it from 19.5 to 39 m/s.
#[test]
fn round_tubes_go_through_the_crisis_without_a_step() {
    let l = boom(Steel { round: [(square(3.0), Meters::new(0.15)), Default::default()], ..Steel::default() });
    let drag = |v: f64| l.loads(&wind(DVec3::Y * v)).force.y / (0.5 * RHO * v * v * 3.0);
    assert!((drag(15.0) - 1.2 * 1.75).abs() < 1e-9, "{}", drag(15.0));
    assert!((drag(45.0) - 1.4).abs() < 1e-9, "{}", drag(45.0));
    let mut last = drag(15.0);
    for k in 1..=3_000 {
        let now = drag(15.0 + 0.01 * f64::from(k));
        assert!((now - last).abs() < 2e-3 && now <= last + 1e-12, "{now} after {last}");
        last = now;
    }
}

/// A thin boom of tubes, `φ` 0.16, is loaded by the code within a fifth of its tubes one by one, each in the open wind,
/// and less: its leeward face is shielded (`η` 0.82), and the code leaves out the lacing of the faces along the wind.
#[test]
fn thin_boom_is_its_tubes() {
    let (chord, brace) = (0.0761, 0.0424);
    let mut shape = Shape::default();
    let mut rod = |a: DVec3, b: DVec3, d: f64| {
        shape.cylinders.push(Cylinder {
            centre: (a + b) * 0.5,
            axis: (b - a).normalize(),
            length: Meters::new((b - a).length()),
            diameter: Meters::new(d),
        });
    };
    let corner = |k: usize| [(-0.75, -0.75), (0.75, -0.75), (0.75, 0.75), (-0.75, 0.75)][k % 4];
    let at = |x: f64, k: usize| DVec3::new(x, corner(k).0, corner(k).1);
    let mut steel = [0.0, 0.0];
    for k in 0..4 {
        rod(at(15.0, k), at(25.0, k), chord);
        for bay in 0..5 {
            let x = 15.0 + 2.0 * f64::from(bay);
            rod(at(x, k), at(x, k + 1), brace);
            rod(at(x, k), at(x + 2.0, k + 1), brace);
            // Per face: a batten and a diagonal, whose length shows whole square on.
            steel[1] += (1.5 + 2.5) * brace / 4.0;
        }
        // Each chord shows in both the faces it joins.
        steel[0] += 10.0 * chord * 2.0 / 4.0;
    }
    let round = [(square(steel[0]), Meters::new(chord)), (square(steel[1]), Meters::new(brace))];
    let l = boom(Steel { round, ..Steel::default() });
    assert!((l.solidity(0) - 0.158).abs() < 1e-3, "{}", l.solidity(0));
    let air = wind(DVec3::Y * 15.0);
    let (code, tubes) = (l.loads(&air).force.y, shape.loads(&air, None).force.y);
    eprintln!("the code {code:.0} N, tubes one by one {tubes:.0} N, solidity {:.3}", l.solidity(0));
    assert!(code < tubes && code > 0.8 * tubes, "{code} against {tubes}");
}
