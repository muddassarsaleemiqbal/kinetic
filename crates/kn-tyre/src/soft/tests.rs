//! TY-06 (`tyres.md` §7): an elastic tyre on soft sand and loam against Wong's analytical model, airing down, and
//! multi-pass rut memory.

use kn_terrain_contact::{BekkerLocal, ContactOwner, MAX_SAMPLES, PatchQuery, ShearLocal};
use kn_terrain_soil::{Bekker, SoilKind, compaction_resistance};
use kn_units::{Meters, Newtons, Pascals};

use super::{Mode, SoftTyre, commit, compaction, memory, sunk_layout, thrust};

/// A 265/75R16 light-truck tyre: r₀ 0.402 m, tread 0.22 m, carcass 30 kN/m at 25 mm over a 0.045 m² patch.
fn truck(gauge_bar: f64) -> SoftTyre {
    SoftTyre::of(
        Meters::new(0.5 * 16.0 * 0.0254 + 0.75 * 0.265),
        Meters::new(0.22),
        Pascals::from_bar(gauge_bar),
        (30e3, Meters::new(0.025), 0.045),
    )
}

/// Wong's closed forms: the rigid wheel's sinkage (eq. 2.54), the elastic tyre's `(p_g / k)^(1/n)`, and the
/// compaction resistance (eq. 2.49) at either.
fn wong(t: &SoftTyre, law: &Bekker, load: f64) -> (Mode, f64, f64) {
    let (b, d) = (t.tread, 2.0 * t.free.value());
    let k = law.modulus(b);
    let n = law.n;
    let rigid = libm::pow(3.0 * load / ((3.0 - n) * b.value() * k * libm::sqrt(d)), 2.0 / (2.0 * n + 1.0));
    let (mode, z) = if k * libm::pow(rigid, n) <= t.ground.value() {
        (Mode::Rigid, rigid)
    } else {
        (Mode::Elastic, libm::pow(t.ground.value() / k, 1.0 / n))
    };
    (mode, z, b.value() * k * libm::pow(z, n + 1.0) / (n + 1.0))
}

#[test]
fn airing_down_on_sand_and_loam_against_wong() {
    // TY-06: sinkage and compaction drag within 3 % of Wong's analytical model, at 2.2 and 0.8 bar.
    for kind in [SoilKind::Sand, SoilKind::Loam] {
        let law = kind.params().sinkage;
        let mut last = None;
        for bar in [2.2, 0.8] {
            let t = truck(bar);
            let load = 6000.0;
            let sunk = t.sink(&law, Newtons::new(load), Meters::new(2.0));
            let rc = compaction(&law, t.tread, sunk.sinkage, Meters::new(0.0)).value();
            let (mode, z, r) = wong(&t, &law, load);
            let (ez, er) = ((sunk.sinkage.value() - z) / z, (rc - r) / r);
            println!(
                "{kind:?} {bar} bar (p_g {:.0} kPa): {:?} z₀ {:.1} mm ({:+.2} %), R_c {:.0} N ({:+.2} %), δ {:.1} mm, contact {:.3} m",
                t.ground.to_kilopascals(),
                sunk.mode,
                sunk.sinkage.value() * 1e3,
                ez * 100.0,
                rc,
                er * 100.0,
                sunk.deflection.value() * 1e3,
                sunk.entry.value() + sunk.flat.value()
            );
            assert_eq!(sunk.mode, mode);
            assert!(ez.abs() <= 0.03 && er.abs() <= 0.03);
            if let Some((z_hi, r_hi)) = last {
                println!("  airing down: sinkage {:.2}×, drag {:.2}×", sunk.sinkage.value() / z_hi, rc / r_hi);
                assert!(sunk.sinkage.value() < z_hi && rc < r_hi);
            }
            last = Some((sunk.sinkage.value(), rc));
        }
    }
}

#[test]
fn the_modes_meet_without_a_jump_and_bedrock_stops_the_sinkage() {
    let law = SoilKind::Sand.params().sinkage;
    let t = truck(1.0);
    let mut prev: Option<f64> = None;
    let mut modes = (false, false);
    for i in 0..=200 {
        let w = 200.0 + 100.0 * f64::from(i);
        let s = t.sink(&law, Newtons::new(w), Meters::new(2.0));
        assert_eq!(t.sinkage(&law, Newtons::new(w), Meters::new(2.0)), s.sinkage, "{w}");
        if s.mode == Mode::Rigid {
            modes.0 = true
        } else {
            modes.1 = true
        }
        if let Some(p) = prev {
            assert!(
                s.sinkage.value() >= p - 1e-12 && s.sinkage.value() - p < 0.004,
                "{w}: {p} → {}",
                s.sinkage.value()
            );
        }
        prev = Some(s.sinkage.value());
    }
    assert!(modes.0 && modes.1);
    let floor = t.sink(&law, Newtons::new(6000.0), Meters::new(0.01));
    assert!(floor.sinkage.value() <= 0.01 + 1e-12);
    assert_eq!(t.sinkage(&law, Newtons::new(6000.0), Meters::new(0.01)), floor.sinkage);
}

#[test]
fn thrust_is_janosi_hanamotos_closed_form() {
    let p = SoilKind::Sand.params();
    let soil = ShearLocal {
        cohesion: p.cohesion,
        friction: p.friction,
        modulus: p.shear_modulus,
        residual: 1.0,
        adhesion: p.adhesion,
    };
    let t = truck(0.8);
    let load = 6000.0;
    let sunk = t.sink(&p.sinkage, Newtons::new(load), Meters::new(2.0));
    let (b, l) = (t.tread.value(), sunk.entry.value() + sunk.flat.value());
    let tmax = p.cohesion.value() + load / (b * l) * libm::tan(p.friction.value());
    for i in [0.02, 0.1, 0.3, -0.2] {
        let f = thrust(&soil, &sunk, (t.tread, Meters::new(0.0)), Newtons::new(load), i).value();
        let k = p.shear_modulus.value();
        let exact = b * l * tmax * (1.0 - k / (i.abs() * l) * (1.0 - libm::exp(-i.abs() * l / k))) * i.signum();
        assert!((f - exact).abs() <= 1e-5 * exact.abs(), "{i}: {f} against {exact}");
    }
    // Lugs add their side shear.
    let lugged = thrust(&soil, &sunk, (t.tread, Meters::new(0.02)), Newtons::new(load), 0.2).value();
    assert!(lugged > thrust(&soil, &sunk, (t.tread, Meters::new(0.0)), Newtons::new(load), 0.2).value());
}

#[test]
fn four_passes_pay_less_after_the_first() {
    // TY-06's multi-pass half (Holm 1969): each following pass re-yields at 0.885 of the rut's pressure, so pays only
    // below Holm's re-yield depth. Holm's rig data are not in hand (#109): printed, not gated against them.
    let law = SoilKind::Loam.params().sinkage;
    let t = truck(1.2);
    let mut local = BekkerLocal { law, reload: None, deepest: Meters::new(0.0), preconsolidation: Pascals::new(0.0) };
    let mut drags = [0.0; 4];
    for drag in &mut drags {
        let sunk = t.sink(&law, Newtons::new(6000.0), Meters::new(2.0));
        let held = memory(&local, t.tread);
        *drag = compaction(&law, t.tread, sunk.sinkage, held).value();
        local.deepest = Meters::new(local.deepest.value().max(sunk.sinkage.value()));
        local.preconsolidation = Pascals::new(local.preconsolidation.value().max(sunk.peak.value()));
    }
    println!("4 passes on loam: R_c {:?} N", drags.map(|d| (d * 10.0).round() / 10.0));
    assert!(drags[1] < 0.5 * drags[0] && drags[1] > 0.0);
    // On virgin ground it is terrain's own compaction resistance.
    let sunk = t.sink(&law, Newtons::new(6000.0), Meters::new(2.0));
    let terrain = compaction_resistance(
        &law,
        &kn_terrain_soil::Reload { k_0: kn_units::PascalsPerMeter::new(0.0), a_u: 0.0 },
        &kn_terrain_soil::Rut::new(),
        t.tread,
        sunk.sinkage,
    );
    assert!((terrain.value() - drags[0]).abs() < 1e-9 * drags[0]);
}

#[test]
fn the_samples_follow_the_sunk_contour_and_the_commit_carries_the_rut() {
    let law = SoilKind::Sand.params().sinkage;
    let t = truck(2.2);
    let sunk = t.sink(&law, Newtons::new(6000.0), Meters::new(2.0));
    let (offsets, count) = sunk_layout(&sunk, Meters::new(0.08), t.tread, false);
    assert_eq!(count, 9);
    // The front column sits at the entry, which in deep sinkage is far past the flat patch's half-length.
    assert!((offsets[2].0.value() - sunk.entry.value()).abs() < 1e-15 && sunk.entry.value() > 0.08);
    let query = PatchQuery {
        owner: ContactOwner(7),
        sub_id: 1,
        centre: [Meters::new(0.0); 3],
        forward: [1.0, 0.0, 0.0],
        right: [0.0, 0.0, 1.0],
        length: Meters::new(0.16),
        width: t.tread,
        grouser_height: Meters::new(0.0),
        sample_offsets: offsets,
        sample_count: count,
    };
    let c = commit(&query, &sunk, Meters::new(0.01), [Meters::new(0.002), Meters::new(0.0)], 3.0);
    assert!((c.plastic_sinkage.value() - sunk.sinkage.value() - 0.01).abs() < 1e-15);
    assert!(c.lateral_berm_bias == 1.0 && c.peak_pressure.value() <= t.ground.value());
    let _ = MAX_SAMPLES;
}
