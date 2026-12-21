//! A vehicle's shape and hull compiled for the far tiers (`lod-systems.md` §2.2).
//!
//! The polar: the shape's own panels loaded by air from each yaw all round at each pitch, at one speed, each force
//! and moment divided by the dynamic pressure (the skin friction's slow change with speed is the one thing it fixes).
//! The hull table: the shell clipped at even drafts by `kn-hydro`'s exact integration, the waterplane's area from the
//! volume's change with draft, and its second moments from how far the centre of buoyancy moves, in the hull's own
//! axes, when it heels or trims a little about the waterplane's centre (`BM = I/∇`; Rawson & Tupper, ch. 4).

use kn_aero_surface::{Flow, Occlusion, Shape};
use kn_hydro::HydroMesh;
use kn_hydro::wet::wet;
use kn_lod_systems::{AeroPolar, HullSlice, HullTable};
use kn_math::{DQuat, DVec3};
use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, SquareMeters,
};

/// The shape's polar over `yaws` even yaws and these `pitches` (rad), swept at `speed` in air of `density` and
/// `viscosity`.
#[must_use]
pub fn aero_polar(
    shape: &Shape,
    (yaws, pitches): (usize, &[f64]),
    (speed, density, viscosity): (MetersPerSecond, KilogramsPerCubicMeter, PascalSeconds),
) -> Option<AeroPolar> {
    let occlusion = Occlusion::build(shape);
    let q = 0.5 * density.value() * speed.value() * speed.value();
    let mut coefficients = Vec::with_capacity(yaws * pitches.len());
    for &pitch in pitches {
        for k in 0..yaws {
            let yaw = core::f64::consts::TAU * f64::from(u32::try_from(k).ok()?) / f64::from(u32::try_from(yaws).ok()?);
            let (sp, cp) = kn_math::det::sin_cos(pitch);
            let (sy, cy) = kn_math::det::sin_cos(yaw);
            let from = DVec3::new(cp * cy, sp, cp * sy);
            let flow = Flow { air: -from * speed.value(), spin: DVec3::ZERO, density, viscosity };
            let w = shape.loads(&flow, Some(&occlusion));
            coefficients.push([w.force / q, w.moment / q]);
        }
    }
    AeroPolar::new(yaws, pitches, coefficients)
}

/// The shell's hydrostatic table at `slices` even drafts from its keel to its top (`+y` up, `+x` forward).
#[must_use]
pub fn hull_table(shell: &HydroMesh, slices: usize) -> Option<HullTable> {
    let ys = shell.vertices().iter().map(|v| v.y);
    let (keel, top) = ys.fold((f64::MAX, f64::MIN), |(lo, hi), y| (lo.min(y), hi.max(y)));
    let n = f64::from(u32::try_from(slices.checked_sub(1)?).ok()?);
    let step = (top - keel) / n.max(1.0);
    let mut out = Vec::with_capacity(slices);
    for k in 0..slices {
        out.push(slice(shell, keel, step * f64::from(u32::try_from(k).ok()?), step)?);
    }
    HullTable::new(Meters::new(step), out)
}

/// The volume (m³) and its centre, in the shell's own axes, at draft `t` above `keel`, heeled `heel` and trimmed
/// `trim` (rad) about the point `pivot` (shell axes).
fn under(shell: &HydroMesh, (keel, t): (f64, f64), (heel, trim): (f64, f64), pivot: DVec3) -> (f64, DVec3) {
    let turn = DQuat::from_rotation_z(trim) * DQuat::from_rotation_x(heel);
    let level = DVec3::new(0.0, -(keel + t), 0.0);
    // The pivot stays where it was: the shell turns about it.
    let position = level + pivot - turn * pivot;
    let water = (KilogramsPerCubicMeter::new(1_000.0), MetersPerSecondSquared::new(9.806_65));
    let w = wet(shell, (position, turn), water, &|_| Meters::new(0.0), DVec3::ZERO);
    (w.volume.value(), turn.inverse() * (w.centre - position))
}

/// The slice at draft `t` above `keel`, its waterplane's moments measured over a small part of a `step`.
fn slice(shell: &HydroMesh, keel: f64, t: f64, step: f64) -> Option<HullSlice> {
    let d = 1e-4 * step;
    let (v, c) = under(shell, (keel, t), (0.0, 0.0), DVec3::ZERO);
    let (up, cu) = under(shell, (keel, t + d), (0.0, 0.0), DVec3::ZERO);
    let (down, cd) = if t > d { under(shell, (keel, t - d), (0.0, 0.0), DVec3::ZERO) } else { (v, c) };
    let span = if t > d { 2.0 * d } else { d };
    let area = (up - down) / span;
    // The waterplane's centre: where its area's first moments put it.
    let centre = |a: DVec3, b: DVec3, va: f64, vb: f64| (a * va - b * vb) / (span * area.max(1e-12));
    let flotation = centre(cu, cd, up, down);
    let pivot = DVec3::new(flotation.x, keel + t, flotation.z);
    let angle = 1e-3;
    let moment = |turn: (f64, f64), axis: fn(DVec3) -> f64| {
        let (va, a) = under(shell, (keel, t), turn, pivot);
        let (vb, b) = under(shell, (keel, t), (-turn.0, -turn.1), pivot);
        (axis(a) * va - axis(b) * vb).abs() / (2.0 * angle)
    };
    let (transverse, longitudinal) =
        if v > 0.0 { (moment((angle, 0.0), |p| p.z), moment((0.0, angle), |p| p.x)) } else { (0.0, 0.0) };
    Some(HullSlice {
        volume: CubicMeters::new(v),
        waterplane: SquareMeters::new(area.max(0.0)),
        buoyancy: Meters::new(if v > 0.0 { c.y - keel } else { 0.0 }),
        transverse,
        longitudinal,
    })
}
