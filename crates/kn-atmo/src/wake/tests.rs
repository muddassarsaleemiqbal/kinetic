//! ATMO-06 (Burnham and Hallock 1982; Leishman 2006 §2.14) and the wakes' closed forms by hand.

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Seconds};

use super::{DownwashEmitter, VortexSegment, initial_circulation, swirl};
use crate::turbulence::scales;

fn close(got: f64, want: f64, rel: f64) -> bool {
    ((got - want) / want).abs() <= rel
}

/// ATMO-06, vortex: Γ₀ = 200 m²/s with a 1 m core swirls `Γ₀ / 4π r_c` = 15.915 m/s at the core's edge, and
/// `Γ₀ / 2π · 3 / 10` = 9.549 m/s at 3 m, within 0.5 %, from the endless law and from a 20 km straight segment;
/// the swirl turns right-handed about the segment, and after one decay time the circulation is `Γ₀ / e`.
/// A 1 MN wing 40 m across at 70 m/s in sea-level air sheds `L / (ρ V π b / 4)` = 371.207 m²/s.
#[test]
fn atmo_06_the_burnham_hallock_vortex() {
    assert!(close(swirl(200.0, Meters::new(1.0), Meters::new(1.0)).value(), 15.915, 5e-3));
    assert!(close(swirl(200.0, Meters::new(3.0), Meters::new(1.0)).value(), 9.549_30, 1e-5));
    let segment = VortexSegment {
        from: DVec3::new(-10_000.0, 0.0, 0.0),
        to: DVec3::new(10_000.0, 0.0, 0.0),
        circulation: 200.0,
        core: Meters::new(1.0),
        born: Seconds::ZERO,
        decay: Seconds::new(30.0),
    };
    let v = segment.velocity_at(DVec3::new(0.0, 1.0, 0.0), Seconds::ZERO);
    assert!(close(v.z, 15.915, 5e-3) && v.x.abs() < 1e-12 && v.y.abs() < 1e-12, "{v}");
    let v = segment.velocity_at(DVec3::new(0.0, 0.0, 3.0), Seconds::ZERO);
    assert!(close(-v.y, 9.549_30, 5e-3), "{v}");
    let gamma = segment.circulation_at(Seconds::new(30.0));
    assert!(close(gamma, 200.0 / core::f64::consts::E, 1e-12), "{gamma}");
    let shed = initial_circulation(
        Newtons::new(1.0e6),
        KilogramsPerCubicMeter::new(1.225),
        MetersPerSecond::new(70.0),
        Meters::new(40.0),
    );
    assert!(close(shed, 371.207, 1e-5), "{shed}");
}

fn rotor(height: f64) -> DownwashEmitter {
    DownwashEmitter {
        hub: DVec3::new(0.0, height, 0.0),
        wake: DVec3::new(0.0, -1.0, 0.0),
        radius: Meters::new(3.85),
        induced: MetersPerSecond::new(7.3),
    }
}

/// ATMO-06, rotor (v_i = 7.3 m/s, R = 3.85 m): the downwash is `v_i` at the disk and, its entrainment decay taken out,
/// approaches `2 v_i` far down the wake (1.9998 at 50 R, within 0.5 %); one radius down it is
/// `7.3 (1 + 1/√2) e^(−1/8)` = 10.9976 m/s on the axis, the wake narrowed to `R / √(1 + 1/√2)` = 2.94666 m so the
/// mass flow is the disk's, and `1/e` of that at the wake's edge.
#[test]
fn atmo_06_rotor_downwash_grows_to_twice_the_induced_velocity() {
    let high = rotor(1_000.0);
    let r = 3.85;
    assert!(close(high.axial_speed(Meters::ZERO).value(), 7.3, 1e-12));
    let far = high.axial_speed(Meters::new(50.0 * r)).value() * kn_math::det::exp(50.0 / 8.0);
    assert!(close(far, 2.0 * 7.3, 5e-3), "{far}");
    let one = high.axial_speed(Meters::new(r)).value();
    assert!(close(one, 10.997_57, 1e-6), "{one}");
    let width = high.wake_radius(Meters::new(r)).value();
    assert!(close(width, 2.946_662, 1e-6), "{width}");
    let flow = one * kn_math::det::exp(1.0 / 8.0) * width * width;
    assert!(close(flow, 7.3 * r * r, 1e-12), "{flow}");
    let below = high.velocity_at(DVec3::new(0.0, 1_000.0 - r, 0.0), Meters::ZERO);
    assert!(close(-below.y, 10.997_57, 1e-6) && below.x == 0.0, "{below}");
    let edge = high.velocity_at(DVec3::new(width, 1_000.0 - r, 0.0), Meters::ZERO);
    assert!(close(-edge.y, 10.997_57 / core::f64::consts::E, 1e-6), "{edge}");
    assert!(high.velocity_at(DVec3::new(0.0, 1_001.0, 0.0), Meters::ZERO) == DVec3::ZERO, "nothing above the disk");
}

/// A rotor hovering 2 R over the ground blows a wall jet out along it: 5 R out, at the jet's half-thickness
/// `0.08 · 5 R`, `1.45 v_i 5^(−0.85) · 1.48 (1 − erf(0.68))` = 1.341 06 m/s outward; none below the ground's surface
/// and none at all from a rotor 5 R up; the slipstream stops at the ground.
#[test]
fn a_hovering_rotor_blows_a_wall_jet_along_the_ground() {
    let r = 3.85;
    let low = rotor(2.0 * r);
    let v = low.velocity_at(DVec3::new(5.0 * r, 0.08 * 5.0 * r, 0.0), Meters::ZERO);
    assert!(close(v.x, 1.341_062, 1e-5) && v.y == 0.0 && v.z == 0.0, "{v}");
    let side = low.velocity_at(DVec3::new(0.0, 0.08 * 5.0 * r, -5.0 * r), Meters::ZERO);
    assert!(close(-side.z, 1.341_062, 1e-5), "{side}");
    assert!(low.velocity_at(DVec3::new(0.0, -1.0, 0.0), Meters::ZERO) == DVec3::ZERO);
    let high = rotor(5.0 * r);
    assert!(high.velocity_at(DVec3::new(5.0 * r, 0.08 * 5.0 * r, 0.0), Meters::ZERO) == DVec3::ZERO);
}

/// Far from its foot the jet is lost: at 20 R it blows by its law, at 30 R half of it, at 40 R and past it not at all; and 80 R down its axis, at a
/// ten-thousandth of what it was at the disc, the slipstream ends.
#[test]
fn a_wash_ends() {
    let r = 3.85;
    let low = rotor(2.0 * r);
    let by_law = |k: f64| 1.45 * 7.3 * k.powf(-0.85) * 1.48 * (1.0 - libm::erf(0.68));
    let at = |k: f64| low.velocity_at(DVec3::new(k * r, 0.08 * k * r, 0.0), Meters::ZERO).x;
    assert!(close(at(20.0), by_law(20.0), 1e-9) && close(at(30.0), 0.5 * by_law(30.0), 1e-9), "{}", at(30.0));
    assert!(at(39.0) > 0.0 && at(40.0) == 0.0 && at(200.0) == 0.0);
    let high = rotor(1_000.0);
    let down = |k: f64| -high.velocity_at(DVec3::new(0.0, 1_000.0 - k * r, 0.0), Meters::ZERO).y;
    assert!(down(79.9) > 0.0 && down(79.9) < 1e-4 * 7.3 && down(80.1) == 0.0, "{}", down(79.9));
}

/// Where [`DownwashEmitter::blows_within`] says a place is still, no point of it feels anything; and it says so of most of
/// a field with a leaning rotor over it, near the ground and far above.
#[test]
fn a_place_out_of_the_wash_feels_none_of_it() {
    let (mut still, mut all) = (0, 0);
    for (height, lean) in [(6.0, 0.0), (12.0, 0.4), (60.0, 0.2), (60.0, -0.9), (30.0, 3.0)] {
        let wake = DVec3::new(lean, -1.0, 0.3 * lean).normalize();
        let emitter = DownwashEmitter { wake, ..rotor(height) };
        for i in 0..20 * 12 * 20 {
            let (x, y, z) = (f64::from(i % 20), f64::from(i / 20 % 12), f64::from(i / 240));
            let centre = DVec3::new(8.0 * x - 76.0, 6.5 * y + 0.5, 8.0 * z - 76.0);
            all += 1;
            let [low, high] = emitter.extent();
            let boxed = (centre + 3.0).cmpge(low).all() && (centre - 3.0).cmple(high).all();
            assert!(
                boxed || !emitter.blows_within(centre, Meters::new(3.0), Meters::ZERO),
                "{centre}: {low} to {high}"
            );
            if emitter.blows_within(centre, Meters::new(3.0), Meters::ZERO) {
                continue;
            }
            still += 1;
            for k in 0..64 {
                let turn = 2.4 * f64::from(k);
                let up = (f64::from(k) + 0.5) / 32.0 - 1.0;
                let flat = kn_math::det::sqrt(1.0 - up * up);
                let out = DVec3::new(flat * kn_math::det::cos(turn), up, flat * kn_math::det::sin(turn));
                let v = emitter.velocity_at(centre + out * 3.0, Meters::ZERO);
                assert!(v == DVec3::ZERO, "{v} at {out} of {centre}, {height} m up, leaning {lean}");
            }
        }
    }
    assert!(still * 10 > all * 6 && still < all, "{still} of {all}");
}

/// 100 m up in a 12 m/s wind the turbulence is `σ_u` 1.656 m/s over 263 m, which dissipates `0.634 σ³ / L` = 0.0110 m²/s³.
#[test]
fn turbulence_dissipates() {
    let rough = scales(Meters::new(100.0), MetersPerSecond::new(12.0), MetersPerSecond::new(1.5)).dissipation();
    assert!(close(rough, 0.010_95, 5e-3), "{rough} m²/s³");
}
