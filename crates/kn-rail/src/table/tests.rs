//! The contact table against `rail.md` §8: RL-03, Klingel's wavelength from a cone's own table; and a flanged wheel's
//! leap from tread to flange.

use core::f64::consts::PI;

use kn_align::{Piece, Plan, Pose};
use kn_units::{Meters, Radians, RadiansPerMeter};
use libm::{asin, atan, sqrt};

use super::{ContactTable, Pair};
use crate::section::Section;

const STEP: f64 = 5e-5;

fn m(v: f64) -> Meters {
    Meters::new(v)
}

fn k(v: f64) -> RadiansPerMeter {
    RadiansPerMeter::new(v)
}

fn section(start: (f64, f64, f64), pieces: &[Piece]) -> Section {
    let pose = Pose { x: m(start.0), z: m(start.1), heading: Radians::new(start.2) };
    Section::new(&Plan::new(pose, pieces).unwrap(), m(STEP)).unwrap()
}

/// A plan drawn from the origin, moved so that its point at `station` lands on the origin.
fn centred(heading: f64, pieces: &[Piece], station: f64) -> Section {
    let pose = Pose { x: m(0.0), z: m(0.0), heading: Radians::new(heading) };
    let at = Plan::new(pose, pieces).unwrap().sample(m(station)).pose;
    section((-at.x.value(), -at.z.value(), heading), pieces)
}

/// A 1:20 cone, `r₀` 0.46 m at its taping line, 100 mm wide.
fn cone() -> Section {
    let slope = atan(1.0 / 20.0);
    section((-0.05, 0.46 + 0.05 / 20.0, -slope), &[Piece::Line { length: m(0.1 * sqrt(1.0 + 1.0 / 400.0)) }])
}

/// A rail head with a round top of radius 10 mm, ±8 mm wide: the cone's contact stays at its top as the wheelset rolls.
fn round_head() -> Section {
    let (r, half) = (0.01, asin(0.8));
    centred(half, &[Piece::Arc { length: m(2.0 * r * half), curvature: k(-1.0 / r) }], r * half)
}

/// RL-03: the kinematic wheelset driven by a 1:20 cone's own table runs at Klingel's wavelength `2π √(r₀ s₀ / λ)` =
/// 16.51 m (Klingel 1883; Wickens §2.2) within 2 %.
///
/// The table is the rigid geometry, which Klingel linearises: the axle's roll `φ` tilts each cone, so on a narrow
/// rail head `Δr = 2λ (y + r₀ φ)` (Wickens §2.3), and with `φ ≈ Δr / (2 s₀)` the cone's effective conicity is
/// `λ / (1 − λ r₀ / s₀)`, 3 % above `λ` here. Both are checked by hand to 0.5 %, and the wavelength against Klingel's
/// with that conicity.
#[test]
fn klingel_wavelength_from_a_cone() {
    let (r0, s0, lambda) = (0.46, 0.75, 0.05);
    let pair =
        Pair { wheel: cone(), rail: round_head(), taping: m(s0), rail_at: m(s0), incline: Radians::new(atan(lambda)) };
    let table = ContactTable::new(&pair).unwrap();
    let at = table.at(m(0.003));
    let (d, rolled) = (table.rolling_difference(m(0.003)).value(), 2.0 * lambda * (0.003 + r0 * at.roll.value()));
    assert!((d - rolled).abs() < 0.005 * rolled, "Δr(3 mm) = {d}, by hand {rolled}");
    let effective = lambda / (1.0 - lambda * r0 / s0);
    let conicity = table.conicity(m(0.003)).unwrap();
    assert!((conicity - effective).abs() < 0.005 * effective, "conicity {conicity}, by hand {effective}");

    // y' = ψ, ψ' = −Δr(y) / (2 r₀ s₀) along the track, by fourth-order Runge–Kutta at 10 mm.
    let slope = |y: f64| -table.rolling_difference(m(y)).value() / (2.0 * r0 * s0);
    let (mut y, mut psi, h) = (0.003, 0.0, 0.01);
    let (mut x, mut crossings) = (0.0, Vec::new());
    while crossings.len() < 5 && x < 200.0 {
        let (k1y, k1p) = (psi, slope(y));
        let (k2y, k2p) = (psi + 0.5 * h * k1p, slope(y + 0.5 * h * k1y));
        let (k3y, k3p) = (psi + 0.5 * h * k2p, slope(y + 0.5 * h * k2y));
        let (k4y, k4p) = (psi + h * k3p, slope(y + h * k3y));
        let next = y + h / 6.0 * (k1y + 2.0 * k2y + 2.0 * k3y + k4y);
        psi += h / 6.0 * (k1p + 2.0 * k2p + 2.0 * k3p + k4p);
        if (y > 0.0) != (next > 0.0) {
            crossings.push(x + h * y / (y - next));
        }
        y = next;
        x += h;
    }
    let wavelength = (crossings[4] - crossings[0]) / 2.0;
    let klingel = 2.0 * PI * sqrt(r0 * s0 / lambda);
    assert!((klingel - 16.51).abs() < 0.01, "Klingel {klingel}");
    assert!((wavelength - klingel).abs() < 0.02 * klingel, "wavelength {wavelength}, Klingel {klingel}");
    let rigid = 2.0 * PI * sqrt(r0 * s0 / effective);
    assert!((wavelength - rigid).abs() < 0.005 * rigid, "wavelength {wavelength}, with the roll {rigid}");
}

/// A 1:40 tread from 60 mm out to 29.8 mm in, a 15 mm root and a 70° flange 20 mm long: drawn from the field side.
fn flanged() -> Section {
    let tread = atan(1.0 / 40.0);
    let flange = 70f64.to_radians();
    section(
        (0.06, 0.46 - 0.06 / 40.0, PI - tread),
        &[
            Piece::Line { length: m(0.0898 * sqrt(1.0 + 1.0 / 1600.0)) },
            Piece::Arc { length: m(0.015 * (flange - tread)), curvature: k(-1.0 / 0.015) },
            Piece::Line { length: m(0.02) },
        ],
    )
}

/// A rail head of 300 mm crown and 13 mm corners down to 1:20 faces, about 74 mm wide, its crown's top at the origin.
fn crowned() -> Section {
    let (face, top) = (atan(20.0), asin(0.025 / 0.3));
    let pieces = [
        Piece::Line { length: m(0.012) },
        Piece::Arc { length: m(0.013 * (face - top)), curvature: k(-1.0 / 0.013) },
        Piece::Arc { length: m(0.3 * 2.0 * top), curvature: k(-1.0 / 0.3) },
        Piece::Arc { length: m(0.013 * (face - top)), curvature: k(-1.0 / 0.013) },
        Piece::Line { length: m(0.012) },
    ];
    centred(face, &pieces, 0.012 + 0.013 * (face - top) + 0.3 * top)
}

/// The flanged wheel on its 1:40 rail: the contact sits on the tread at the tread's own angle when centred, mirrors
/// itself either way, and leaps to the flange, at its 70°, once the flangeway is closed.
#[test]
fn flanged_wheel_leaps_to_its_flange() {
    let pair = Pair {
        wheel: flanged(),
        rail: crowned(),
        taping: m(0.75),
        rail_at: m(0.75),
        incline: Radians::new(atan(1.0 / 40.0)),
    };
    let table = ContactTable::new(&pair).unwrap();
    let centre = table.at(m(0.0));
    assert!((centre.left.angle.value() - atan(1.0 / 40.0)).abs() < 2e-3, "{centre:?}");
    assert!(table.rolling_difference(m(0.0)).value().abs() < 1e-9);
    for e in table.entries() {
        let mirror = table.at(-e.shift);
        assert!((e.left.radius.value() - mirror.right.radius.value()).abs() < 1e-9, "{e:?}");
        assert!((e.roll.value() + mirror.roll.value()).abs() < 1e-9, "{e:?}");
    }
    let flange = table.at(table.reach()).left;
    assert!((flange.angle.value() - 70f64.to_radians()).abs() < 2f64.to_radians(), "{flange:?}");
    // Before the leap the flange is the second place, its gap closing as the wheelset shifts towards it.
    let leap = table.entries().windows(2).find(|w| w[1].left.angle.value() - w[0].left.angle.value() > 0.5).unwrap();
    let (before, at) = (leap[0].left, leap[1].left);
    assert!(before.second.is_some_and(|s| s.gap.value() < 1e-4 && s.angle.value() > 1.0), "{before:?}");
    assert!(at.radius.value() > 0.465, "{at:?}");
}

/// One wheel alone, unrolled: its axle rises with its offset at the slope of the place it stands on, the 1:40 tread and
/// then the 70° flange (`dz/dy = tan δ`, the rigid-profile contact of Wickens 2003, §2.3), with no jump where the
/// contact leaps from one to the other.
#[test]
fn a_wheel_alone_rides_up_its_flange() {
    let pair = Pair {
        wheel: flanged(),
        rail: crowned(),
        taping: m(0.75),
        rail_at: m(0.75),
        incline: Radians::new(atan(1.0 / 40.0)),
    };
    let table = ContactTable::new(&pair).unwrap();
    let seat = |u: f64| table.seat(m(u));
    let touch = (0..900).map(|i| 0.006 + 1e-5 * f64::from(i)).find(|&u| seat(u).contact.angle.value() > 1.0).unwrap();
    let slope = |u: f64| (seat(u + 2e-4).lift.value() - seat(u).lift.value()) / 2e-4;
    assert!((slope(touch - 2e-3) - 1.0 / 40.0).abs() < 1e-3, "tread {}", slope(touch - 2e-3));
    let flange = libm::tan(70f64.to_radians());
    assert!((slope(touch + 2e-3) - flange).abs() < 0.01 * flange, "flange {}", slope(touch + 2e-3));
    // Through the leap the axle's height moves no faster than the flange's slope allows: no jump.
    for i in 0..400 {
        let u = touch - 2e-3 + 1e-5 * f64::from(i);
        let rise = seat(u + 1e-5).lift.value() - seat(u).lift.value();
        assert!(rise >= -1e-9 && rise <= flange * 1e-5 * 1.01, "at {u}: {rise}");
    }
    // Just short of the touch the flange's root is the second place, its gap closing at its own slope less the
    // tread's.
    let (before, after) = (seat(touch - 6e-5).contact.second.unwrap(), seat(touch - 5e-5).contact.second.unwrap());
    let closing = (before.gap.value() - after.gap.value()) / 1e-5;
    let by_hand = libm::tan(0.5 * (before.angle.value() + after.angle.value())) - 1.0 / 40.0;
    assert!((closing - by_hand).abs() < 0.05 * by_hand, "closing {closing}, by hand {by_hand}");
}
