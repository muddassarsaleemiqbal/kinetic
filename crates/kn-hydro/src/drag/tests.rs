//! A shell's drag against what a flat plate's coefficient and the ITTC line give by hand.

use kn_math::{DMat3, DQuat, DVec3};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, PascalSeconds};

use super::{ACROSS, Drag, PLATE, Spread, WHOLE, clip, drag, facing};
use crate::HydroMesh;
use crate::resist::{Water, friction_line};
use crate::wet::Placed;

/// Water with next to no viscosity: only the form drag is left.
const fn water(viscosity: f64) -> Water {
    Water {
        density: KilogramsPerCubicMeter::new(1_000.0),
        viscosity: PascalSeconds::new(viscosity),
        gravity: MetersPerSecondSquared::new(9.81),
    }
}

/// A 2 by 1 by 0.5 m block, 0.3 m of it under water, pushed sideways at 1.5 m/s: its two wetted sides are 0.6 m² each and
/// take `½ ρ (C/2) A u²` apiece, 789.75 N in all, square to the keel, and 0.15 m under the surface (0.1 m under the middle).
/// Its bottom and its ends rub at the ITTC line's.
#[test]
fn a_block_pushed_sideways_has_a_plates_drag_on_its_wetted_sides() {
    let shell = HydroMesh::cuboid(DVec3::new(2.0, 0.5, 1.0));
    let still = |_: DVec3| Meters::new(0.0);
    let at = (DVec3::Y * -0.05, DQuat::IDENTITY);
    let v = DVec3::Z * 1.5;
    let d = drag(&shell, at, &still, (v, DVec3::ZERO), (&water(1e-3), WHOLE));
    let (force, moment) = d.hold(v, DVec3::ZERO);
    let form = 0.5 * 1_000.0 * PLATE * 0.6 * 1.5 * 1.5;
    let length = 2.0 * (1.0_f64 + 0.0625 + 0.25).sqrt();
    let rub = 0.5 * 1_000.0 * 1.5 * 1.5 * friction_line(1_000.0 * 1.5 * length / 1e-3);
    assert!((form - 789.75).abs() < 1e-9);
    assert!((force.z / (form + rub * (2.0 + 2.0 * 0.3)) - 1.0).abs() < 1e-9, "{force}");
    assert!(force.x.abs() < 1e-9 && force.y.abs() < 1e-9);
    // The sides' and the ends' middle is 0.1 m under the block's, its bottom 0.25 m.
    let want = -0.1 * (form + rub * 0.6) - 0.25 * rub * 2.0;
    assert!((moment.x / want - 1.0).abs() < 1e-9, "{moment} against {want}");
}

/// A 4 by 6 m raft 1 mm thick turning about its long axis at 0.8 rad/s: its two faces take `½ ρ (C/2) ω² ∫ |z|³ dA`
/// each, `2 · ½ ρ (C/2) L B⁴/32 ω²` = 17,971.2 N·m in all, which the sign change across the middle would spoil.
#[test]
fn a_turning_rafts_drag_is_its_cubes_over_the_beam() {
    let shell = HydroMesh::cuboid(DVec3::new(6.0, 1e-3, 4.0));
    let deep = |_: DVec3| Meters::new(50.0);
    let spin = DVec3::X * 0.8;
    let d = drag(&shell, (DVec3::ZERO, DQuat::IDENTITY), &deep, (DVec3::ZERO, spin), (&water(1e-12), WHOLE));
    let (force, moment) = d.hold(DVec3::ZERO, spin);
    let want = 0.5 * 1_000.0 * PLATE * 0.64 * 6.0 * 256.0 / 32.0;
    assert!((want - 17_971.2).abs() < 1e-9);
    assert!((moment.x / want - 1.0).abs() < 1e-4, "{} against {want}", moment.x);
    assert!(force.length() < 1e-6, "{force}");
}

/// With the keel's way counted apart nothing acts along it, and the drag across it is the same.
#[test]
fn a_hulls_way_along_its_keel_is_left_to_its_resistance() {
    let shell = HydroMesh::cuboid(DVec3::new(5.0, 1.0, 2.0));
    let still = |_: DVec3| Meters::new(0.1);
    let at = (DVec3::ZERO, DQuat::from_rotation_y(0.7));
    let (v, w) = (DVec3::new(6.0, 0.0, 0.5), DVec3::new(0.0, 0.2, 0.0));
    let d = drag(&shell, at, &still, (v, w), (&water(1e-3), ACROSS));
    let (force, _) = d.hold(DVec3::X * 6.0, DVec3::ZERO);
    assert!(force.length() < 1e-9, "{force}");
    let (across, _) = d.hold(v, w);
    let (whole, _) = drag(&shell, at, &still, (v, w), (&water(1e-3), WHOLE)).hold(v, w);
    assert!((across.z / whole.z - 1.0).abs() < 0.05 && whole.x > 1_000.0, "{across} against {whole}");
}

/// What a face holds of a straight field's size and its moments is what 40,000 small pieces of it hold, where the field
/// changes sign on it and where it does not.
#[test]
fn a_faces_moments_are_its_pieces() {
    let v = [DVec3::new(0.3, -1.0, 2.0), DVec3::new(1.7, 0.4, -0.5), DVec3::new(-0.8, 1.1, 0.6)];
    let [a, b, c] = v;
    let area = 0.5 * (b - a).cross(c - a).length();
    for u in [[1.0, 2.0, 0.5], [-1.0, -2.0, -0.5], [1.0, -2.0, 0.5], [-1.0, 0.0, 2.0]] {
        let got = Spread::size(v, u, area);
        let mut want = Spread::default();
        let n = 200_u32;
        let part = area / f64::from(n * n);
        for i in 0..n {
            for j in 0..n {
                // The unit square folded onto the triangle, its cells' middles.
                let (x, y) = ((f64::from(i) + 0.5) / f64::from(n), (f64::from(j) + 0.5) / f64::from(n));
                let (x, y) = if x + y > 1.0 { (1.0 - x, 1.0 - y) } else { (x, y) };
                let z = 1.0 - x - y;
                want.add((u[0] * x + u[1] * y + u[2] * z).abs() * part, a * x + b * y + c * z);
            }
        }
        assert!((got.sum - want.sum).abs() < 1e-3, "{} against {}", got.sum, want.sum);
        assert!((got.first - want.first).length() < 1e-3, "{} against {}", got.first, want.first);
        for (g, w) in got.second.iter().zip(want.second) {
            assert!((*g - w).length() < 2e-3, "{u:?}: {g} against {w}");
        }
    }
}

/// A block turned every way at every depth, going and spinning every way: each face cut at the surface and its pieces' drag summed one
/// by one, against [`drag`], which works a face out once and for all and cuts only those the surface crosses.
#[test]
fn a_shells_drag_is_its_wet_pieces() {
    let shell = HydroMesh::block(DVec3::new(-2.0, -0.4, -0.7), DVec3::new(1.5, 0.6, 0.9));
    let water = water(1e-3);
    let mut roll = 7_u32;
    let mut next = || {
        roll = roll.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        f64::from(roll >> 8) / f64::from(1_u32 << 23) - 1.0
    };
    let mut cut = 0;
    for k in 0..200 {
        let turned = DQuat::from_xyzw(next(), next(), next(), next()).normalize();
        let (at, still) = (DVec3::new(3.0, 2.5 * next(), -1.0), |_: DVec3| Meters::ZERO);
        let (v, w) = (DVec3::new(next(), next(), next()) * 5.0, DVec3::new(next(), next(), next()) * f64::from(k % 3));
        let free = if k % 2 == 0 { WHOLE } else { ACROSS };
        let got = drag(&shell, (at, turned), &still, (v, w), (&water, free));
        let placed = Placed::new(&shell, (at, turned), &still);
        let reach = shell.reach();
        let speed = (v.length_squared() + (w.length() * reach).powi(2)).sqrt();
        let half = 0.5 * water.density.value();
        let rub = half * friction_line(water.density.value() * speed * 2.0 * reach / water.viscosity.value());
        let mut want = Drag::NONE;
        for (triangle, depth) in shell.triangles().zip(placed.depths(&shell)) {
            cut += usize::from(depth.iter().any(|d| *d > 0.0) && depth.iter().any(|d| *d < 0.0));
            for (piece, _) in clip(triangle, depth).into_iter().flatten() {
                let Some((n, area)) = facing(piece) else { continue };
                let across = n * free;
                // Friction, at its three points.
                let [a, b, c] = piece;
                for p in piece {
                    let p = (a + b + c) / 6.0 + p * 0.5;
                    let past = v + w.cross(p);
                    let along = (past - n * past.dot(n)).length() * area / 3.0 * rub;
                    want.add(-along, across, p);
                    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
                        want.add(along, axis * free, p);
                    }
                }
                // The push square to it, at the same three points of each of its 1,024 parts, right for a square.
                let n_parts = 32_u32;
                let corner =
                    |i: u32, j: u32| a + ((b - a) * f64::from(i) + (c - a) * f64::from(j)) / f64::from(n_parts);
                for i in 0..n_parts {
                    for j in 0..n_parts - i {
                        let up = [corner(i, j), corner(i + 1, j), corner(i, j + 1)];
                        let down = [corner(i + 1, j + 1), corner(i, j + 1), corner(i + 1, j)];
                        for part in [Some(up), (i + j + 1 < n_parts).then_some(down)].into_iter().flatten() {
                            for p in part {
                                let p = part.into_iter().sum::<DVec3>() / 6.0 + p * 0.5;
                                let u = across.dot(v + w.cross(p)).abs();
                                let c = half * 0.5 * PLATE * u * area / 3.0 / f64::from(n_parts * n_parts);
                                want.add(c, across, p);
                            }
                        }
                    }
                }
            }
        }
        let size = |m: DMat3| m.to_cols_array().iter().map(|x| x * x).sum::<f64>().sqrt();
        for (g, w) in [(got.linear, want.linear), (got.coupling, want.coupling), (got.angular, want.angular)] {
            let whole = size(want.linear) * reach.max(1.0).powi(2);
            assert!(size(g - w) <= 2e-4 * whole + 1e-9, "{k}: {g} against {w}");
        }
    }
    assert!(cut > 500, "{cut}");
}
