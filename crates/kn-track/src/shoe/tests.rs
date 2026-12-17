//! The bristle against Janosi–Hanamoto's and Wong–Preston-Thomas's laws, and TR-01 (`tracks.md` §8): the shoe belt's
//! thrust against the exact shoe-sum closed form and against Wong's continuous form, and the uniform track's sinkage
//! and compaction resistance by hand.

use kn_terrain_contact::{ShearLocal, SurfaceClass};
use kn_terrain_soil::{SoilKind, brittle, ductile};
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals, Seconds};

use super::*;

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

fn soil(kind: SoilKind, residual: Option<f64>) -> ShearLocal {
    let s = kind.params();
    ShearLocal {
        cohesion: s.cohesion,
        friction: s.friction,
        modulus: s.shear_modulus,
        residual: residual.unwrap_or(s.residual_ratio),
        adhesion: s.adhesion,
    }
}

#[test]
fn the_bristle_is_janosi_hanamoto_at_any_step_and_unloads_on_reversal() {
    let k = Meters::new(0.025);
    let tau = Pascals::new(1.0);
    for h in [1.0 / 240.0, 0.05, 0.4] {
        let mut b = Bristle::default();
        for _ in 0..40 {
            b.step([MetersPerSecond::new(-0.3), MetersPerSecond::new(0.0)], 0.7, Seconds::new(h), k);
        }
        let j = 40.0 * 0.7 * 0.3 * h;
        assert!(close(b.travel.value(), j, 1e-12));
        let want = ductile(tau, Meters::new(j), k).value();
        assert!(close(-b.share(k, 1.0)[0], want, 1e-12), "h {h}: {} against {want}", -b.share(k, 1.0)[0]);
        // A brittle soil: the bristle with the hump is Wong–Preston-Thomas's law.
        let soft = brittle(tau, Meters::new(j), k, 0.7).value();
        assert!(close(-b.share(k, 0.7)[0], soft, 1e-12), "h {h}: brittle {} against {soft}", -b.share(k, 0.7)[0]);
    }
    // Reversed, the bristle comes back through zero and loads the other way, never past K.
    let mut b = Bristle::default();
    b.step([MetersPerSecond::new(1.0), MetersPerSecond::new(0.0)], 1.0, Seconds::new(0.5), k);
    let mut crossed = false;
    for _ in 0..200 {
        b.step([MetersPerSecond::new(-0.1), MetersPerSecond::new(0.0)], 1.0, Seconds::new(1.0 / 240.0), k);
        crossed |= b.z[0].value() < 0.0;
        assert!(b.z[0].value().abs() <= k.value());
    }
    assert!(crossed);
}

#[test]
fn the_runs_contact_adds_up_to_its_length_at_any_phase() {
    let mut belt = Belt::new(Meters::new(3.6), Meters::new(0.19)).unwrap();
    assert!(close(belt.covered(Meters::new(10.0)).value(), 3.6, 1e-15));
    for _ in 0..97 {
        let total: f64 = belt.slots().iter().map(|s| belt.weight(s.centre)).sum();
        assert!(close(total, 3.6 / 0.19, 1e-12), "{total}");
        belt.advance(Meters::new(0.0137), Seconds::new(0.01), Meters::new(0.025), |_| [MetersPerSecond::new(0.0); 2]);
    }
}

/// A 20 t machine's track on `ground` at slip `slip`: the belt run to steady state, then its thrust and the exact
/// shoe-sum closed form at the slots' phase.
fn tr01(ground: &ShearLocal, slip: f64) -> (f64, f64) {
    let plate =
        Plate { width: Meters::new(0.6), pitch: Meters::new(0.19), grouser: Meters::new(0.0), rigid_friction: 0.5 };
    let (run, load) = (3.6, 20_000.0 * 9.806_65 / 2.0);
    let mut belt = Belt::new(Meters::new(run), plate.pitch).unwrap();
    let v_belt = 1.0 / (1.0 - slip);
    let h = 1.0 / 240.0;
    // Long enough for every shoe on the run to have touched down at this slip, plus a fraction of a pitch.
    for _ in 0..1000 {
        let along = MetersPerSecond::new(-slip * v_belt);
        belt.advance(Meters::new(v_belt * h), Seconds::new(h), ground.modulus, |_| [along, MetersPerSecond::new(0.0)]);
    }
    let q = load / run;
    let got = belt
        .wrench(ground.modulus, ground.residual, |_, w| {
            let n = Newtons::new(q * 0.19 * w);
            [plate.strength(ground, SurfaceClass::Deformable, w, n), Newtons::new(0.0)]
        })
        .force[0]
        .value();
    let mut sum = 0.0;
    for slot in belt.slots() {
        let w = belt.weight(slot.centre);
        if w > 0.0 {
            let most = plate.strength(ground, SurfaceClass::Deformable, w, Newtons::new(q * 0.19 * w)).value();
            let j = Meters::new(slip * belt.covered(slot.centre).value());
            sum += brittle(Pascals::new(most), j, ground.modulus, ground.residual).value();
        }
    }
    (got, sum)
}

#[test]
fn tr01_the_shoe_belt_against_its_closed_form_and_wongs() {
    for kind in [SoilKind::Loam, SoilKind::Snow] {
        // Exact against the shoe sum, brittle as the table has it.
        for slip in [0.02, 0.1, 0.2, 0.4, 0.8] {
            let (got, sum) = tr01(&soil(kind, None), slip);
            assert!(close(got, sum, 1e-6), "{kind:?} at {slip}: {got} against {sum}");
        }
        // Within 5 % of Wong's continuous form, ductile and flat (the form has neither hump nor grousers).
        let ground = soil(kind, Some(1.0));
        let load = Newtons::new(20_000.0 * 9.806_65 / 2.0);
        for slip in [0.02, 0.1, 0.2, 0.4, 0.8] {
            let (got, _) = tr01(&ground, slip);
            let wong = thrust(
                (Meters::new(0.6), Meters::new(3.6)),
                load,
                (ground.cohesion, ground.friction, ground.modulus),
                slip,
            )
            .value();
            println!("{kind:?} slip {slip}: shoes {got:.0} N, Wong {wong:.0} N, {:+.2} %", 100.0 * (got / wong - 1.0));
            assert!(close(got, wong, 0.05), "{kind:?} at {slip}: {got} against Wong's {wong}");
        }
    }
}

#[test]
fn tr01_sinkage_and_compaction_by_hand() {
    // 20 t on two 0.6 × 3.6 m tracks on sandy loam: 45.4 kPa, Bekker's z₀ and R_c by hand.
    let law = SoilKind::Loam.params().sinkage;
    let z = sinkage(&law, Meters::new(0.6), Meters::new(3.6), Newtons::new(20_000.0 * 9.806_65 / 2.0));
    assert!(close(z.value(), 0.006_610_058_351_919_448, 1e-12), "{}", z.value());
    let rc = compaction(&law, Meters::new(0.6), z).value();
    assert!(close(rc, 105.919_164_602_697_48, 1e-12), "{rc}");
}
