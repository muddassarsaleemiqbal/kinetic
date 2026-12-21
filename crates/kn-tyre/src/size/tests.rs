//! The load-index and speed tables, the parser, and the generator against `tyres.md` §6.2's table.

use kn_units::{MetersPerSecond, Newtons, Pascals};

use super::{Class, Designation, Generated, Prefix, load_index, speed_symbol};
use crate::brush::Savkoor;
use crate::patch::Construction;
use crate::reference::bakker_c_alpha;

#[test]
fn the_load_index_table() {
    // ISO 4000-1 / ISO 4209 entries, and the table's tenfold period.
    for (li, kg) in [
        (0, 45.0),
        (1, 46.2),
        (30, 106.0),
        (50, 190.0),
        (91, 615.0),
        (100, 800.0),
        (104, 900.0),
        (115, 1215.0),
        (123, 1550.0),
        (150, 3350.0),
        (157, 4125.0),
        (160, 4500.0),
        (174, 6700.0),
        (200, 14_000.0),
        (220, 25_000.0),
    ] {
        assert!((load_index(li).unwrap().value() - kg).abs() < 1e-9, "LI {li}");
    }
    assert!(load_index(279).is_some() && load_index(280).is_none());
    // Rising every step, by 2.9 % on average (the series' ratio 10^(1/80) = 1.0292).
    for li in 1..280 {
        let (a, b) = (load_index(li - 1).unwrap().value(), load_index(li).unwrap().value());
        assert!(b > a && b / a < 1.05 && b / a > 1.01, "LI {li}: {a} → {b}");
    }
    assert!((speed_symbol("V").unwrap().value() * 3.6 - 240.0).abs() < 1e-9);
    assert!((speed_symbol("A8").unwrap().value() * 3.6 - 40.0).abs() < 1e-9);
    assert!(speed_symbol("X").is_none());
}

#[test]
fn every_designation_form_parses() {
    let d = Designation::parse("205/55R16 91V").unwrap();
    assert!((d.width.value() - 0.205).abs() < 1e-12 && d.aspect == Some(0.55) && d.rim == 16.0);
    assert_eq!((d.load, d.construction, d.prefix), ([Some(91), None], Construction::Radial, Prefix::None));
    let d = Designation::parse("LT275/65R18 123/120S").unwrap();
    assert_eq!((d.prefix, d.load), (Prefix::LightTruck, [Some(123), Some(120)]));
    assert!((d.speed.unwrap().value() * 3.6 - 180.0).abs() < 1e-9);
    assert!(Designation::parse("305/30ZR21").unwrap().high_speed);
    let d = Designation::parse("385/65R22.5 160K").unwrap();
    assert!(d.rim == 22.5 && d.load[0] == Some(160));
    let d = Designation::parse("185R14C").unwrap();
    assert!(d.commercial && d.aspect.is_none() && !d.inch);
    let d = Designation::parse("VF650/65R38 157D").unwrap();
    assert_eq!(d.prefix, Prefix::VeryHighFlexion);
    let d = Designation::parse("23.5R25 **").unwrap();
    assert!(d.inch && d.stars == 2 && (d.width.value() - 23.5 * 0.0254).abs() < 1e-12);
    let d = Designation::parse("6.00-6 6PR").unwrap();
    assert_eq!((d.construction, d.plies), (Construction::Bias, Some(6)));
    let d = Designation::parse("H44.5x16.5-21 28PR").unwrap();
    assert!((d.outer.unwrap().value() - 44.5 * 0.0254).abs() < 1e-12 && d.rim == 21.0 && d.plies == Some(28));
    for bad in ["", "abc", "205/R16", "205/55R", "/55R16"] {
        assert!(Designation::parse(bad).is_none(), "{bad}");
    }
}

/// One row of `tyres.md` §6.2: designation, class, r₀, W, F_max kN, p₀ bar, K_z kN/m, C_α range kN/rad, C_κ range kN,
/// μ, f_rr0, h_g mm.
type Row = (&'static str, Class, f64, f64, f64, f64, f64, [f64; 2], [f64; 2], f64, f64, f64);

const TABLE: [Row; 8] = [
    ("205/55R16 91V", Class::Passenger, 0.316, 0.205, 6.03, 2.2, 212.0, [56.0, 68.0], [75.0, 95.0], 1.00, 0.011, 0.0),
    (
        "305/30R21 104Y",
        Class::Passenger,
        0.358,
        0.305,
        8.83,
        2.5,
        310.0,
        [115.0, 140.0],
        [135.0, 165.0],
        1.12,
        0.013,
        0.0,
    ),
    (
        "LT275/65R18 123S",
        Class::LightTruck,
        0.407,
        0.275,
        15.2,
        3.5,
        435.0,
        [105.0, 130.0],
        [145.0, 175.0],
        0.92,
        0.014,
        10.0,
    ),
    (
        "385/65R22.5 160K",
        Class::Truck,
        0.536,
        0.385,
        44.1,
        9.0,
        1420.0,
        [260.0, 320.0],
        [380.0, 460.0],
        0.82,
        0.0065,
        0.0,
    ),
    (
        "445/95R25 174F",
        Class::EarthMover,
        0.740,
        0.445,
        65.7,
        9.0,
        1860.0,
        [310.0, 380.0],
        [480.0, 580.0],
        0.80,
        0.011,
        15.0,
    ),
    (
        "23.5R25 **",
        Class::EarthMover,
        0.810,
        0.597,
        107.0,
        4.5,
        1180.0,
        [360.0, 440.0],
        [550.0, 680.0],
        0.78,
        0.019,
        35.0,
    ),
    (
        "650/65R38 157D",
        Class::Agricultural,
        0.905,
        0.650,
        40.5,
        1.6,
        465.0,
        [135.0, 170.0],
        [408.0, 697.0],
        0.835,
        0.016,
        55.0,
    ),
    ("6.00-6 6PR", Class::Aircraft, 0.222, 0.160, 7.78, 2.9, 235.0, [48.0, 60.0], [65.0, 82.0], 0.88, 0.020, 0.0),
];

/// The highest friction of `g` braked at its nominal load from `kmh`, by trying slips from 0.1 % to 100 %, and the
/// friction with the wheel locked: the brush's cubic (Pacejka 2012, eq. 3.11) held to Savkoor's sliding friction.
fn braked(g: &Generated, kmh: f64) -> (f64, f64) {
    let (mu, fz) = (g.load.friction[0], g.load.nominal_load);
    let c = g.load.slip_stiffness(fz, g.placard).value() / fz.value();
    let at = |kappa: f64| {
        let sigma = if kappa < 1.0 { kappa / (1.0 - kappa) } else { f64::INFINITY };
        let psi = (c * sigma / (3.0 * mu)).min(1.0);
        let slide = Savkoor::DRY.ratio(MetersPerSecond::new(kmh / 3.6 * kappa));
        mu * (1.0 - (1.0 - psi).powi(3)).min(slide)
    };
    ((1..=1000).map(|i| at(f64::from(i) * 1e-3)).fold(0.0, f64::max), at(1.0))
}

/// NHTSA's tyre on dry asphalt at 40 km/h: "about 680 lbs." locked of a 910 lb peak (DOT HS 809 747, 2005, Fig. 4.2 and
/// 4.7), to 1 %.
#[test]
fn a_car_tyre_locked_at_forty_keeps_nhtsas_three_quarters_of_its_peak() {
    let g = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let (peak, locked) = braked(&g, 40.0);
    println!("peak {peak:.3}, locked {locked:.3}: {:.3}", locked / peak);
    assert!((locked / peak - 680.0 / 910.0).abs() < 0.01);
}

/// Radial tractor tyres on Nebraska's concrete course (OECD Code 2 with the front drive engaged): the drawbar pull over
/// the tractor's weight, plus the class's rolling resistance of 0.016, in eight runs of four tractors, ballasted and
/// not: tests 1782 (White 8610), 1818 (John Deere 7520), 1912 (Case IH Magnum 275) and summary 468 (Massey Ferguson
/// 6490), Nebraska Tractor Test Laboratory, University of Nebraska–Lincoln. At each slip, the least and the most of them.
#[test]
fn a_tractor_tyre_pulls_on_concrete_as_four_tractors_did() {
    let g = Generated::from(&Designation::parse("650/65R38 157D").unwrap(), None).unwrap();
    let (mu, fz) = (g.load.friction[0], g.load.nominal_load);
    let c = g.load.slip_stiffness(fz, g.placard).value() / fz.value();
    for (slip, least, most) in
        [(0.02, 0.32, 0.50), (0.03, 0.413, 0.658), (0.04, 0.499, 0.750), (0.08, 0.896, 0.945), (0.10, 0.885, 0.969)]
    {
        // Driven at 5 km/h, the slip is the theoretical slip, and the tread slides at `v s / (1 − s)`.
        let psi = (c * slip / (3.0 * mu)).min(1.0);
        let slide = Savkoor::DRY.ratio(MetersPerSecond::new(5.0 / 3.6 * slip / (1.0 - slip)));
        let pull = mu * (1.0 - (1.0 - psi).powi(3)).min(slide);
        println!("{slip}: {pull:.3} of its load, measured {least}–{most}");
        assert!((least..=most).contains(&pull));
    }
}

#[test]
fn the_generator_reproduces_the_designs_table() {
    for (name, class, r0, w, fmax, p0, kz, ca, ck, mu, frr, hg) in TABLE {
        let d = Designation::parse(name).unwrap();
        let g = Generated::from(&d, None).unwrap();
        let fz0 = g.load.nominal_load;
        let c_a = g.load.cornering_stiffness(fz0, g.placard).value() * 1e-3;
        let c_k = g.load.slip_stiffness(fz0, g.placard).value() * 1e-3;
        let k = g.spring.stiffness(g.placard) * 1e-3;
        println!(
            "{name:18} {:?}: r₀ {:.3} ({r0}), W {:.3} ({w}), F_max {:.2} kN ({fmax}{}), p₀ {:.2}, K_z {k:.0} ({kz}, {:+.1} %), C_α {c_a:.0} ({ca:?}), C_κ {c_k:.0} ({ck:?})",
            g.class,
            g.free.value(),
            g.width.value(),
            g.rated.value() * 1e-3,
            if g.rated_exact { "" } else { ", estimated" },
            g.placard.to_bar(),
            (k - kz) / kz * 100.0
        );
        assert_eq!(g.class, class, "{name}");
        assert!((g.free.value() - r0).abs() <= 0.01 * r0, "{name} r₀");
        assert!((g.width.value() - w).abs() <= 0.05 * w, "{name} W");
        if g.rated_exact {
            assert!((g.rated.value() * 1e-3 - fmax).abs() <= 0.005 * fmax, "{name} F_max");
        } else {
            assert!((g.rated.value() * 1e-3 - fmax).abs() <= 0.15 * fmax, "{name} F_max estimate");
        }
        assert!((g.placard.to_bar() - p0).abs() < 1e-9, "{name} p₀");
        // The design's K_z column was not derived from Rhyne's law: the truck is 8.5 % over it, the bias aircraft 13.5 %
        // under (§176).
        assert!((k - kz).abs() <= 0.15 * kz, "{name} K_z");
        assert!(c_a >= 0.98 * ca[0] && c_a <= 1.02 * ca[1], "{name} C_α {c_a}");
        assert!(c_k >= 0.98 * ck[0] && c_k <= 1.02 * ck[1], "{name} C_κ {c_k}");
        let (peak, _) = braked(&g, 64.0);
        assert!((peak - mu).abs() < 2e-3 * mu, "{name} peak μ {peak}");
        assert!((g.rolling.coefficient - frr).abs() < 1e-12);
        assert!((g.lugs.value() * 1e3 - hg).abs() < 1e-9, "{name} h_g");
    }
}

#[test]
fn a_generated_car_tyre_corners_like_bakker_1987() {
    // The generated 205/55R16's C_α from 2 to 6 kN against Bakker, Nyborg & Pacejka 1987's, within 8 %.
    let g = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let p = Pascals::from_bar(2.2);
    for fz in [2.0, 3.0, 4.0, 5.0, 6.0] {
        let c = g.load.cornering_stiffness(Newtons::new(fz * 1e3), p).value();
        let b = bakker_c_alpha(fz);
        println!("{fz} kN: C_α {:.1} kN/rad against Bakker {:.1} ({:+.1} %)", c * 1e-3, b * 1e-3, (c - b) / b * 100.0);
        assert!((c - b).abs() <= 0.08 * b);
    }
    // The aircraft's rated load is TRA's 1,750 lb; IF and VF carry it at 20 % and 40 % less pressure.
    let air = Generated::from(&Designation::parse("6.00-6 6PR").unwrap(), None).unwrap();
    assert!(air.rated_exact && (air.rated.value() - 1750.0 * 0.453_592_37 * 9.806_65).abs() < 1e-9);
    let vf = Generated::from(&Designation::parse("VF650/65R38 157D").unwrap(), None).unwrap();
    assert!((vf.placard.to_bar() - 0.96).abs() < 1e-12 && (vf.rated.value() - 4125.0 * 9.806_65).abs() < 1e-9);
}
