use kn_units::{Kelvin, Meters, MetersPerSecond, Newtons, Pascals, Radians};

use super::{Camber, LoadLaw, RollingResistance};
use crate::reference::{bakker_c_alpha, bakker_mu_y};

fn law() -> LoadLaw {
    LoadLaw {
        nominal_load: Newtons::new(4000.0),
        nominal_pressure: Pascals::new(220e3),
        friction: [1.0, 0.93],
        friction_fall: 0.088,
        cornering: [15.0, 1.43],
        slip: [20.0, 0.1],
        pressure: [0.0, 0.0],
    }
}

#[test]
fn friction_falls_as_a_power_of_the_load_like_bakker_1987() {
    // λ_μ 0.088 fits Bakker 1987's D / F_z from 2 to 6 kN within 2 % (`tyres.md` §2.5: 0.09–0.12 passenger).
    let l = law();
    for &fz in &[2.0, 4.0, 6.0] {
        let mu = l.friction_at(Newtons::new(fz * 1000.0))[1] * bakker_mu_y(4.0) / 0.93;
        assert!((mu / bakker_mu_y(fz) - 1.0).abs() < 0.02, "{fz} kN: {mu} against {}", bakker_mu_y(fz));
    }
    // Doubling the load: 2^−0.088, 5.9 % less (the design's 6–8 %).
    let r = l.friction_at(Newtons::new(8000.0))[0] / l.friction_at(Newtons::new(4000.0))[0];
    assert!((r - libm::pow(2.0, -0.088)).abs() < 1e-15);
    // Never negative at overload; held below 0.05 F_z0.
    assert!(l.friction_at(Newtons::new(1e6))[0] > 0.0);
    assert_eq!(l.friction_at(Newtons::new(0.0)), l.friction_at(Newtons::new(200.0)));
}

#[test]
fn cornering_stiffness_follows_the_load_like_bakker_1987() {
    // c_α2 1.43: the reference's peak near 5.6 kN; its shape from 2 to 6 kN within 4 % once scaled at 4 kN.
    let l = law();
    let p = Pascals::new(220e3);
    let scale = bakker_c_alpha(4.0) / l.cornering_stiffness(Newtons::new(4000.0), p).value();
    for &fz in &[2.0, 3.0, 5.0, 6.0] {
        let c = scale * l.cornering_stiffness(Newtons::new(fz * 1000.0), p).value();
        assert!((c / bakker_c_alpha(fz) - 1.0).abs() < 0.04, "{fz} kN");
    }
    // Peaks at c_α2 F_z0, at c_α1 F_z0.
    let peak = l.cornering_stiffness(Newtons::new(1.43 * 4000.0), p).value();
    assert!((peak - 15.0 * 4000.0).abs() < 1e-9);
}

#[test]
fn slip_stiffness_and_the_brush_from_the_laws() {
    let l = law();
    let p = Pascals::new(220e3);
    assert!((l.slip_stiffness(Newtons::new(4000.0), p).value() - 80e3).abs() < 1e-9);
    // 1.5 F_z0: c_κ0 F_z (1 − 0.1 · 0.5).
    assert!((l.slip_stiffness(Newtons::new(6000.0), p).value() - 20.0 * 6000.0 * 0.95).abs() < 1e-9);
    let b = l.brush(Newtons::new(4000.0), p, Meters::new(0.07), 0.5);
    assert_eq!(b.friction, [0.5, 0.465]);
}

#[test]
fn ty_c1_camber_thrust_is_inside_the_published_range() {
    // tan α_γ = k_γ sin γ: a radial's camber stiffness over its cornering stiffness inside 0.08–0.14, a bias-ply's
    // inside 0.25–0.38 (Gillespie 1992, ch. 10), at 0–15°.
    for (c, lo, hi) in [(Camber::RADIAL, 0.08, 0.14), (Camber::BIAS, 0.25, 0.38)] {
        for deg in 1..=15 {
            let g = f64::from(deg).to_radians();
            let k = c.slip(Radians::new(g)) / libm::sin(g);
            assert!(k >= lo && k <= hi);
        }
    }
    let m = Camber::RADIAL.moment(Newtons::new(4000.0), Meters::new(0.075), Radians::new(0.1));
    assert!((m.value() - 0.045 * 4000.0 * 0.075 * libm::sin(0.1)).abs() < 1e-12);
}

#[test]
fn ty_04_rolling_resistance_follows_j2452s_pressure_and_load_laws() {
    let rr = RollingResistance {
        coefficient: 0.0105,
        pressure_exponent: -0.4,
        load_exponent: 0.92,
        speed: [super::GILLESPIE_SPEED, 0.0],
        rated: MetersPerSecond::new(240.0 / 3.6),
        nominal_load: Newtons::new(4000.0),
        nominal_pressure: Pascals::new(220e3),
    };
    let warm = Kelvin::from_celsius(50.0).unwrap();
    let at = |fz: f64, p: f64, v: f64, t: Kelvin| {
        rr.coefficient_at(Newtons::new(fz), Pascals::new(p), MetersPerSecond::new(v), t)
    };
    // (p / p₀)^−0.4 and (F_z / F_z0)^−0.08 within 1e-4 (TY-04).
    assert!((at(4000.0, 220e3, 0.0, warm) - 0.0105).abs() < 1e-4 * 0.0105);
    assert!((at(4000.0, 440e3, 0.0, warm) / at(4000.0, 220e3, 0.0, warm) - libm::pow(2.0, -0.4)).abs() < 1e-4);
    assert!((at(8000.0, 220e3, 0.0, warm) / at(4000.0, 220e3, 0.0, warm) - libm::pow(2.0, -0.08)).abs() < 1e-4);
    // Gillespie: 1 + V / 160 mph; at 160 mph (71.5 m/s) twice the coefficient, below the standing waves' 80 m/s.
    assert!((at(4000.0, 220e3, 71.5264, warm) / at(4000.0, 220e3, 0.0, warm) - 2.0).abs() < 1e-4);
    // Cold at 0 °C, 30 % more.
    let cold = Kelvin::from_celsius(0.0).unwrap();
    assert!((at(4000.0, 220e3, 0.0, cold) / at(4000.0, 220e3, 0.0, warm) - 1.3).abs() < 1e-12);
    // Past 1.2 × 240 km/h the standing waves: at 1.5 v_crit, 1 + 12 · 0.25 = 4× the speed law alone.
    let vc = 1.2 * 240.0 / 3.6;
    let speed_law = 1.0 + super::GILLESPIE_SPEED * 1.5 * vc;
    let wave = at(4000.0, 220e3, 1.5 * vc, warm) / (0.0105 * speed_law);
    assert!((wave - 4.0).abs() < 1e-9);
}

/// Standing waves run in a carcass its air holds out: as a tyre goes down their onset stops at a tenth of its placard
/// pressure, as its rolling resistance's pressure term does, so the last of the air leaving moves neither.
#[test]
fn a_flat_tyre_rolls_no_harder_as_the_last_of_its_air_goes() {
    use crate::size::{Designation, Generated};
    use kn_units::{Kelvin, MetersPerSecond, Newtons, Pascals};
    let size = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let at = |p: f64| {
        let (load, v, t) = (Newtons::new(4_413.0), MetersPerSecond::new(5.0), Kelvin::new(293.15).unwrap());
        size.rolling.force(load, Pascals::new(p), v, t).value()
    };
    let low = at(0.1 * size.placard.value());
    assert!(low < 0.05 * 4_413.0, "{low} N");
    for p in [1e3, 1.0, 1e-6, 0.0] {
        assert!((at(p) - low).abs() < 1e-9 * low, "{} N at {p} Pa against {low}", at(p));
    }
}
