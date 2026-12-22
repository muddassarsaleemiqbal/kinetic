//! Against hand calculations of the published laws (`terrain.md` §8, case 1: Wong's Table 2.3 rows at five depths,
//! and the unloading–reloading rut), to 1e-9 relative.

use kn_units::{Meters, Pascals, PascalsPerMeter};

use crate::{Bekker, Reload, Rut, SoilKind, TABLE_2_3, compaction_resistance};

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-300)
}

fn row(name: &str, moisture: &str) -> Bekker {
    TABLE_2_3.iter().find(|r| r.name == name && r.moisture == moisture).map(|r| r.sinkage).unwrap()
}

#[test]
fn wongs_rows_give_bekkers_pressure_at_five_depths() {
    // A 0.30 m plate, above Reece's reference width, so Bekker's form holds as published. Hand values:
    // (k_c / b + k_φ) · zⁿ, evaluated separately.
    let b = Meters::new(0.30);
    let cases = [
        (
            "Heavy clay",
            "25 %",
            [
                802_638.285_005_350_2,
                878_322.019_672_076_9,
                961_142.253_805_765_2,
                1_082_729.254_619_238_4,
                1_184_823.803_500_568,
            ],
        ),
        (
            "LETE sand",
            "",
            [
                85_810.889_369_310_52,
                148_373.417_422_818_46,
                256_548.686_996_819_3,
                529_105.654_904_054_7,
                914_863.075_920_172_4,
            ],
        ),
    ];
    for (name, mc, want) in cases {
        let law = row(name, mc);
        for (z, p) in [0.005, 0.01, 0.02, 0.05, 0.1].into_iter().zip(want) {
            let got = law.pressure(b, Meters::new(z)).value();
            assert!(close(got, p, 1e-9), "{name} at {z} m: {got} against {p}");
            let back = law.sinkage(b, Pascals::new(got)).value();
            assert!(close(back, z, 1e-9), "{name}: inverse {back} against {z}");
        }
    }
}

#[test]
fn a_narrow_plate_takes_reeces_width_correction() {
    let law = row("Dry sand", "0 %");
    // k_φ (b / 0.25)^(1 − n) at b = 0.05 m, n = 1.1: 1,528,430 · 0.2^(−0.1) = 1,795,322.83 N/m^3.1.
    assert!(close(law.narrow(Meters::new(0.05)).k_phi, 1_795_322.831_184_021_2, 1e-9));
    assert!(close(law.narrow(Meters::new(0.25)).k_phi, law.k_phi, 0.0));
    assert!(close(law.narrow(Meters::new(0.60)).k_phi, law.k_phi, 0.0));
}

#[test]
fn unloading_leaves_a_plastic_rut_and_reloading_yields_only_past_it() {
    let law = row("LETE sand", "");
    let b = Meters::new(0.30);
    // k_0 and A_u inside the design's ranges for mineral soils (5–30 MN/m³, 50–300 MN/m⁴; `terrain.md` §3.1).
    let reload = Reload { k_0: PascalsPerMeter::new(1e7), a_u: 2e8 };
    let mut rut = Rut::new();
    rut.press(Meters::new(0.05));
    // Hand: p_u = 529,105.65 Pa, k_u = 1e7 + 2e8 · 0.05 = 2e7 Pa/m, z_p = 0.05 − p_u / k_u = 0.023,544,717 m.
    assert!(close(rut.plastic(&law, &reload, b).value(), 0.023_544_717_254_797_266, 1e-9));
    // On the line: zero at the plastic rut, p_u at the deepest sinkage, the virgin curve beyond it.
    assert!(rut.pressure(&law, &reload, b, Meters::new(0.023_544_717_254_797_266)).value().abs() < 1e-6);
    assert!(close(rut.pressure(&law, &reload, b, Meters::new(0.05)).value(), 529_105.654_904_054_7, 1e-9));
    let deeper = Meters::new(0.06);
    assert!(close(rut.pressure(&law, &reload, b, deeper).value(), law.pressure(b, deeper).value(), 0.0));
    // A reload short of the deepest sinkage leaves the memory as it was.
    rut.press(Meters::new(0.04));
    assert!(close(rut.deepest.value(), 0.05, 0.0));
}

/// What the kinds with a measured stiffness come back by when a 0.3 m plate lets go of them, by hand from their own curves
/// (`p = (k_c / b + k_φ) zⁿ`, `δ = p / (k_0 + A_u z)`): sand pressed 3 cm, 32.3 kPa on 15.1 MN/m³, comes back 2.1 mm; peat pressed
/// 20 cm, 87.6 kPa on 5.46, 16 mm; snow pressed 20 cm, 13.6 kPa on 13.6, 1.0 mm. So a wheel's rut is what it pressed, but in a bog.
#[test]
fn sand_and_snow_hardly_spring_back() {
    for (kind, z, back) in
        [(SoilKind::Sand, 0.03, 2.14e-3), (SoilKind::Peat, 0.2, 16.0e-3), (SoilKind::Snow, 0.2, 1.0e-3)]
    {
        let soil = kind.params();
        let mut rut = Rut::new();
        rut.press(Meters::new(z));
        let left = rut.plastic(&soil.sinkage, &soil.reload.unwrap(), Meters::new(0.3)).value();
        println!("{kind:?}: {:.2} mm of {:.0}", 1e3 * (z - left), 1e3 * z);
        assert!(((z - left) / back - 1.0).abs() < 0.05, "{kind:?} comes back {} m", z - left);
    }
}

/// Simpson's rule over `[a, c]` with `n` (even) panels.
fn simpson(f: impl Fn(f64) -> f64, a: f64, c: f64, n: u32) -> f64 {
    let h = (c - a) / f64::from(n);
    let mut s = f(a) + f(c);
    for i in 1..n {
        s += f(a + h * f64::from(i)) * if i % 2 == 1 { 4.0 } else { 2.0 };
    }
    s * h / 3.0
}

#[test]
fn compaction_resistance_integrates_the_pressure_on_virgin_and_rutted_ground() {
    let law = row("Sandy loam", "15 %");
    let b = Meters::new(0.4);
    let reload = Reload { k_0: PascalsPerMeter::new(1e7), a_u: 1e8 };
    let virgin = Rut::new();
    let r = compaction_resistance(&law, &reload, &virgin, b, Meters::new(0.08)).value();
    // Closed form, Wong eq. 2.49: b (k_c / b + k_φ) z₀^(n+1) / (n + 1).
    let closed = 0.4 * (5_270.0 / 0.4 + 1_515_040.0) * libm::pow(0.08, 1.7) / 1.7;
    assert!(close(r, closed, 1e-12), "{r} against {closed}");
    // In a rut 6 cm deep, pressed again to 8 cm: against Simpson's rule on the pressure itself.
    let mut rut = Rut::new();
    rut.press(Meters::new(0.06));
    let r = compaction_resistance(&law, &reload, &rut, b, Meters::new(0.08)).value();
    let p = |z: f64| rut.pressure(&law, &reload, b, Meters::new(z)).value();
    let zp = rut.plastic(&law, &reload, b).value();
    let quad = 0.4 * (simpson(p, zp, 0.06, 2_000) + simpson(p, 0.06, 0.08, 20_000));
    assert!(close(r, quad, 1e-9), "{r} against {quad}");
    // The second pass pays less than the first (Holm 1969: 40–70 % less, here from the reload line alone).
    assert!(r < closed);
}
