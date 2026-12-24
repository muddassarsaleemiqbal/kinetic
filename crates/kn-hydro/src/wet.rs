//! The hull clipped at the free surface and its hydrostatic pressure integrated exactly (§3.2).
//!
//! Each triangle of the shell, placed in the world, is cut where its linearly interpolated depth below the surface,
//! `d = y_w(x, z) − y`, is zero, into one or two wetted sub-triangles. On each, the gauge pressure `ρ g d` is linear,
//! so its force `−ρ g A (d₀ + d₁ + d₂)/3 n̂` and its centre of pressure
//! `Σ_j (s + d_j) v_j / (4 s)`, `s = d₀ + d₁ + d₂`, are exact (the first moments of a linear field over a triangle,
//! `∫ λ_i λ_j dA = A (1 + δ_ij)/12`). Summed over a closed shell on flat water this is Archimedes' buoyancy
//! `ρ g V ŷ` through the centre of buoyancy, so the righting moment of a heeled hull, its `GM` and its capsize come
//! from its own shape with no upright spring (Rawson & Tupper, *Basic Ship Theory*, 5th ed., 2001, ch. 4). On a wave
//! the same sum is the pressure under the local surface, with no flat-waterline assumption.
//!
//! The displaced volume and its centre come from the same wetted triangles as signed tetrahedra on an apex at the
//! surface above the body's origin; the waterplane cap then adds nothing on flat water (it lies in the apex's plane),
//! so no cap is built. On a wave that volume is the one under the plane through the apex, an approximation used only
//! for reporting and added-mass scaling.

use kn_math::{DQuat, DVec3};
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, SquareMeters};

use crate::HydroMesh;

/// What the water does to a shell at one instant, world axes.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wetted {
    /// The pressure's force, N.
    pub force: DVec3,
    /// Its moment about the point asked for, N·m.
    pub moment: DVec3,
    /// The volume under the surface.
    pub volume: CubicMeters,
    /// That volume's centre, the centre of buoyancy (the shell's origin when dry).
    pub centre: DVec3,
    /// The wetted area.
    pub area: SquareMeters,
}

/// A shell placed in the world, and how deep each of its vertices lies: read once, however many of its triangles meet there and
/// however many laws ask.
#[derive(Clone, Debug, Default)]
pub struct Placed {
    /// Its vertices, world axes.
    pub points: Vec<DVec3>,
    /// How far the surface is above each, m.
    pub depths: Vec<f64>,
    /// Where the shell's origin is.
    pub origin: DVec3,
}

impl Placed {
    /// `shell` at `position` turned by `rotation`, under a surface whose height at a point's `(x, z)` is `surface`.
    #[must_use]
    pub fn new(shell: &HydroMesh, pose: (DVec3, DQuat), surface: &impl Fn(DVec3) -> Meters) -> Self {
        let mut placed = Self::default();
        placed.place(shell, pose, surface);
        placed
    }

    /// Places `shell` anew, as [`Placed::new`] does.
    pub fn place(
        &mut self,
        shell: &HydroMesh,
        (position, rotation): (DVec3, DQuat),
        surface: &impl Fn(DVec3) -> Meters,
    ) {
        self.origin = position;
        self.points.clear();
        self.points.extend(shell.vertices().iter().map(|&v| position + rotation * v));
        self.depths.clear();
        self.depths.extend(self.points.iter().map(|&v| surface(v).value() - v.y));
    }

    /// Each triangle of `shell`, its corners in the world and how deep each lies.
    pub fn triangles<'a>(&'a self, shell: &'a HydroMesh) -> impl Iterator<Item = Piece> + 'a {
        let of = |i: usize| self.points.get(i).copied().unwrap_or(DVec3::ZERO);
        shell.corners().iter().zip(self.depths(shell)).map(move |(&[a, b, c], d)| ([of(a), of(b), of(c)], d))
    }

    /// How deep each triangle's corners lie.
    pub fn depths<'a>(&'a self, shell: &'a HydroMesh) -> impl Iterator<Item = [f64; 3]> + 'a {
        let of = |i: usize| self.depths.get(i).copied().unwrap_or(0.0);
        shell.corners().iter().map(move |&[a, b, c]| [of(a), of(b), of(c)])
    }
}

/// The hydrostatic pressure on `shell` placed at `position` turned by `rotation`, in water of `density` under
/// `gravity` (acting down `−y`) whose surface height at a point's `(x, z)` is `surface`; the moment about `about`.
#[must_use]
pub fn wet(
    shell: &HydroMesh,
    (position, rotation): (DVec3, DQuat),
    (density, gravity): (KilogramsPerCubicMeter, MetersPerSecondSquared),
    surface: &impl Fn(DVec3) -> Meters,
    about: DVec3,
) -> Wetted {
    wet_at(&Placed::new(shell, (position, rotation), surface), shell, position, (density, gravity), surface, about)
}

/// [`wet`] where the shell is `placed` already, its origin at `position`.
#[must_use]
pub fn wet_at(
    placed: &Placed,
    shell: &HydroMesh,
    position: DVec3,
    (density, gravity): (KilogramsPerCubicMeter, MetersPerSecondSquared),
    surface: &impl Fn(DVec3) -> Meters,
    about: DVec3,
) -> Wetted {
    let rho_g = density.value() * gravity.value();
    let apex = DVec3::new(position.x, surface(position).value(), position.z);
    let mut sum = Sum::default();
    for (world, depth) in placed.triangles(shell) {
        for (v, d) in clip(world, depth).into_iter().flatten() {
            sum.add(v, d, rho_g, apex, about);
        }
    }
    let volume = sum.volume;
    let centre = if volume > 0.0 { sum.first / volume } else { position };
    Wetted {
        force: sum.force,
        moment: sum.moment,
        volume: CubicMeters::new(volume),
        centre,
        area: SquareMeters::new(sum.area),
    }
}

/// The running sums over the wetted sub-triangles.
#[derive(Default)]
struct Sum {
    force: DVec3,
    moment: DVec3,
    volume: f64,
    first: DVec3,
    area: f64,
}

impl Sum {
    /// Adds one wetted sub-triangle `v` with depths `d` (none negative).
    fn add(&mut self, [v0, v1, v2]: [DVec3; 3], [d0, d1, d2]: [f64; 3], rho_g: f64, apex: DVec3, about: DVec3) {
        let area_normal = (v1 - v0).cross(v2 - v0) * 0.5;
        let s = d0 + d1 + d2;
        let force = area_normal * (-rho_g * s / 3.0);
        if s > 0.0 {
            let centre = (v0 * (s + d0) + v1 * (s + d1) + v2 * (s + d2)) / (4.0 * s);
            self.force += force;
            self.moment += (centre - about).cross(force);
        }
        let tetra = (v0 - apex).dot(area_normal) / 3.0;
        self.volume += tetra;
        self.first += (apex + v0 + v1 + v2) * (tetra / 4.0);
        self.area += area_normal.length();
    }
}

/// One wetted sub-triangle: its corners and their depths.
pub type Piece = ([DVec3; 3], [f64; 3]);

/// The wetted part of triangle `v` with depths `d` (positive below the surface), as up to two triangles wound as `v`
/// is. Any flat level works: a compartment's water is its shell clipped at the water's level the same way.
#[must_use]
pub fn clip(v: [DVec3; 3], d: [f64; 3]) -> [Option<Piece>; 2] {
    let [a, b, c] = d;
    let wet = [a > 0.0, b > 0.0, c > 0.0];
    match wet {
        [false, false, false] => [None, None],
        [true, true, true] => [Some((v, d)), None],
        _ => {
            // Turn the corners so the odd one out comes first: the one wet corner, or the one dry.
            let lone = wet.iter().filter(|&&w| w).count() == 1;
            let first = (0..3).find(|&i| wet.get(i).copied() == Some(lone)).unwrap_or(0);
            let ([v0, v1, v2], [d0, d1, d2]) = (turn(v, first), turn(d, first));
            let cut = |pi: DVec3, pj: DVec3, di: f64, dj: f64| pi + (pj - pi) * (di / (di - dj));
            let (p01, p20) = (cut(v0, v1, d0, d1), cut(v2, v0, d2, d0));
            if lone {
                [Some(([v0, p01, p20], [d0, 0.0, 0.0])), None]
            } else {
                [Some(([v1, v2, p20], [d1, d2, 0.0])), Some(([v1, p20, p01], [d1, 0.0, 0.0]))]
            }
        }
    }
}

/// `x` turned so its element `first` comes first, the order kept.
fn turn<T: Copy>(x: [T; 3], first: usize) -> [T; 3] {
    let [a, b, c] = x;
    match first {
        1 => [b, c, a],
        2 => [c, a, b],
        _ => [a, b, c],
    }
}

#[cfg(test)]
mod tests;
