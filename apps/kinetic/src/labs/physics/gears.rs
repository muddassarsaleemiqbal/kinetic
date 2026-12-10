//! Spur gears to ISO standards: the module from ISO 54's first-choice series, the tooth form from ISO 53's basic
//! rack profile A (pressure angle 20°, addendum 1 m, dedendum 1.25 m), the flanks true involutes of the base circle
//! (Shigley's *Mechanical Engineering Design*, 10th ed., sections 13-3 to 13-5), and two gears meshing at the true
//! centre distance a = m (z₁ + z₂) / 2.
//!
//! The body of a gear is the solid cylinder of its pitch circle and face width, of its material: the toothed disc's
//! area differs from the pitch circle's by under 2 % for these tooth counts, since the teeth above the pitch circle
//! and the spaces below it nearly cancel. Its turning is the solver's coupling (z₁ θ₁ + z₂ θ₂ = 0), so the drawn
//! teeth mesh exactly at the solver's angle; the two gears' bodies are told not to collide, because the coupling is
//! their tooth contact.

use bevy::prelude::*;
use kn_physics::Shape;
use kn_units::Meters;

use crate::labs::draw::{f32_of, flat_mesh};

/// ISO 54's first-choice modules, in millimetres.
const ISO_54_SERIES_1: [f64; 18] =
    [1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 32.0, 40.0, 50.0];

/// The module of `mm` millimetres, in metres, if it is one of ISO 54's first choices.
pub(super) fn iso_54_module(mm: f64) -> Option<f64> {
    ISO_54_SERIES_1.contains(&mm).then_some(mm / 1000.0)
}

/// ISO 53's pressure angle, 20°.
const PRESSURE_ANGLE: f64 = 20.0 * core::f64::consts::PI / 180.0;

/// One spur gear.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct GearSpec {
    /// The module, in metres (one of [`ISO_54_SERIES_1`]).
    pub(super) module: f64,
    /// The number of teeth.
    pub(super) teeth: u32,
    /// The face width, in metres.
    pub(super) face: f64,
    /// Where tooth 0's centre line points, in radians from the body's local y toward local z.
    pub(super) phase: f64,
}

impl GearSpec {
    /// The pitch radius, m z / 2.
    pub(super) fn pitch_radius(&self) -> f64 {
        self.module * f64::from(self.teeth) / 2.0
    }

    /// The solid that weighs and collides: the pitch cylinder, its axis along local x.
    pub(super) fn shape(&self) -> Shape {
        Shape::Cylinder { half_length: Meters::new(self.face / 2.0), radius: Meters::new(self.pitch_radius()) }
    }
}

/// The centre distance of two meshing gears, a = m (z₁ + z₂) / 2.
pub(super) fn centre_distance(a: &GearSpec, b: &GearSpec) -> f64 {
    a.module * f64::from(a.teeth + b.teeth) / 2.0
}

/// The involute function, inv α = tan α − α.
fn involute(alpha: f64) -> f64 {
    alpha.tan() - alpha
}

/// Half a tooth's angular thickness at radius `r`: at the pitch circle a tooth is half the circular pitch thick,
/// and along an involute flank its half-angle is π/(2z) + inv α − inv α_r with cos α_r = r_b / r. Below the base
/// circle the flank runs radially down to the root.
fn half_thickness(spec: &GearSpec, r: f64) -> f64 {
    let rb = spec.pitch_radius() * PRESSURE_ANGLE.cos();
    let alpha_r = (rb / r.max(rb)).clamp(-1.0, 1.0).acos();
    core::f64::consts::PI / (2.0 * f64::from(spec.teeth)) + involute(PRESSURE_ANGLE) - involute(alpha_r)
}

/// The gear's outline, counter-clockwise, as (radius, angle) pairs.
fn outline(spec: &GearSpec) -> Vec<(f64, f64)> {
    const FLANK: u32 = 8;
    let (m, rp) = (spec.module, spec.pitch_radius());
    let (ra, rf) = (rp + m, rp - 1.25 * m);
    let pitch = core::f64::consts::TAU / f64::from(spec.teeth);
    let flank: Vec<f64> = (0..=FLANK).map(|i| rf + (ra - rf) * f64::from(i) / f64::from(FLANK)).collect();
    let mut points = Vec::new();
    for k in 0..spec.teeth {
        let centre = spec.phase + pitch * f64::from(k);
        // Up the trailing flank, across the tip, down the leading flank, then along the root to the next tooth.
        points.extend(flank.iter().map(|&r| (r, centre - half_thickness(spec, r))));
        points.push((ra, centre));
        points.extend(flank.iter().rev().map(|&r| (r, centre + half_thickness(spec, r))));
        points.push((rf, centre + pitch / 2.0));
    }
    points
}

/// The gear drawn: the outline extruded across the face width, along local x.
pub(super) fn mesh(spec: &GearSpec) -> Mesh {
    let ring = outline(spec);
    let n = u32::try_from(ring.len()).unwrap_or(0);
    let half = f32_of(spec.face / 2.0);
    let mut positions = vec![[half, 0.0, 0.0], [-half, 0.0, 0.0]];
    for &(r, a) in &ring {
        let (y, z) = (f32_of(r * a.cos()), f32_of(r * a.sin()));
        positions.push([half, y, z]);
        positions.push([-half, y, z]);
    }
    let mut triangles = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        let (fi, bi, fj, bj) = (2 + 2 * i, 3 + 2 * i, 2 + 2 * j, 3 + 2 * j);
        // Front face (+x) and back face, as fans from the centre; then the side.
        triangles.extend([0, fi, fj, 1, bj, bi, fi, bi, bj, fi, bj, fj]);
    }
    flat_mesh(positions, triangles)
}

/// A white stripe on the gear's front face along tooth 0's centre line, from the hub to the pitch circle, so its
/// angle can be read from a picture.
pub(super) fn mark(spec: &GearSpec) -> Mesh {
    let rp = spec.pitch_radius();
    let (from, to) = (0.25 * rp, 0.95 * rp);
    let length = f32_of(to - from);
    let mid = f32_of(0.5 * (from + to));
    let phase = f32_of(spec.phase);
    Cuboid::new(0.003, length, f32_of(0.8 * spec.module))
        .mesh()
        .build()
        .rotated_by(Quat::from_rotation_x(phase))
        .translated_by(Vec3::new(f32_of(spec.face / 2.0) + 0.0015, mid * phase.cos(), mid * phase.sin()))
}
