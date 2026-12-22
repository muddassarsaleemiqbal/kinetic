//! Rows that repeat one another, several at their caps (issue #126): a block whose active set cycles answers the
//! least of its objective, never the last answer the cycle passed through (`kn-constraint`, `block/fallback.rs`).

use kn_math::DVec3;

use crate::{BodyDesc, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};

/// A 1 m steel cube at rest, no gravity, held along z through its middle by two dry-friction rows and a drive, each
/// `(J, cap, rate)`: `J` the row's direction (a multiple of z), `cap` its force in N along `J`, `rate` its `J v`. Its
/// rows, in that order.
fn cube_on_a_line(rows: [(f64, f64, f64); 3]) -> (World, crate::BodyId, Vec<ExternalRowId>) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::at(DVec3::ZERO));
    let body = w.add_body(&desc).unwrap();
    let ids = rows
        .iter()
        .map(|&(j, cap, rate)| {
            let side = [RowSide::Body { body, force: DVec3::Z * j, point: DVec3::ZERO, moment: DVec3::ZERO }];
            w.add_external_row(&side, ExternalKind::Bounded { cap, slope: 0.0, rate }).unwrap()
        })
        .collect();
    (w, body, ids)
}

/// A drive capped at 1e8 N holds a steel cube (7850 kg) on a line at 0.1 m/s against two dry-friction rows along the
/// same line, which slip at their caps of 10 to 30 kN, each pushing towards its own rate. By hand: the drive takes the
/// cube from rest to 0.1 m/s in the first step (188 kN, far inside its cap) and holds it there; each friction row's
/// force is its cap along its `J`, signed towards its rate (`J v` above its rate pushes back); the drive's is what
/// balances them. Each step the cube moves between `h v` at the step's start and at its end, as its velocity carries
/// it.
///
/// The three rows are one row three times over (the second, in the last case, twice the first): the block's active set
/// cycled, and its last answer could be the drive at its cap (decisions §304). On main the first case's cube left its
/// first step at −53 m/s, steps moved the cubes up to 0.11 m more than their velocities carried them, and the three
/// ended at −0.3 m/s, 105 m/s and −0.15 m/s.
#[test]
fn a_drive_holds_its_rate_against_friction_rows_along_the_same_line_and_moves_only_as_its_velocity_carries() {
    // (rows, the friction rows' and the drive's forces along their J by hand), N.
    let cases = [
        ([(1.0, 2e4, 0.5), (1.0, 3e4, -0.3), (1.0, 1e8, 0.1)], [2e4, -3e4, 1e4]),
        ([(1.0, 1e4, 0.0), (1.0, 1e4, 1.0), (1.0, 1e8, 0.1)], [-1e4, 1e4, 0.0]),
        ([(1.0, 2e4, 0.5), (2.0, 3e4, -0.3), (1.0, 1e8, 0.1)], [2e4, -3e4, 4e4]),
    ];
    for (rows, forces) in cases {
        let (mut w, body, ids) = cube_on_a_line(rows);
        let h = w.settings().step.value();
        let (mut z, mut v) = (0.0_f64, 0.0_f64);
        for k in 1..=240 {
            w.step();
            let (z1, v1) = (w.pose(body).unwrap().position.z, w.velocity(body).unwrap().0.z);
            let (lo, hi) = (h * v.min(v1), h * v.max(v1));
            let moved = z1 - z;
            assert!(
                moved >= lo - 1e-12 && moved <= hi + 1e-12,
                "{rows:?}, step {k}: moved {moved} m at {v} → {v1} m/s"
            );
            assert!((v1 - 0.1).abs() < 1e-9, "{rows:?}, step {k}: {v1} m/s");
            if k > 1 {
                for (&id, &f) in ids.iter().zip(&forces) {
                    let got = w.external_row_force(id).unwrap();
                    assert!((got - f).abs() < 1e-2, "{rows:?}, step {k}: a row's force {got} N, by hand {f} N");
                }
            }
            (z, v) = (z1, v1);
        }
    }
}

/// A jack slower than the sleep speed (0.05 m/s) goes on for as long as it is driven: 2 cm/s for five seconds is 0.1 m. It
/// went to sleep after half a second.
#[test]
fn a_slow_row_keeps_what_it_drives_awake() {
    let (mut w, body, _) = cube_on_a_line([(1.0, 1e5, 0.02), (1.0, 0.0, 0.0), (1.0, 0.0, 0.0)]);
    for _ in 0..1200 {
        w.step();
    }
    let z = w.pose(body).unwrap().position.z;
    assert!((z - 0.1).abs() < 1e-3, "{z} m");
}
