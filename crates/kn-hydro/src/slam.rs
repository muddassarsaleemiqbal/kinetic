//! Wave slamming (`docs/design/air-water-hydro.md` §4.3, item 3): the pressure on a hull panel the moment it strikes
//! the water, from Wagner's flat-impact theory for a wedge (H. Wagner, "Über Stoß- und Gleitvorgänge an der
//! Oberfläche von Flüssigkeiten", *ZAMM* 12 (4), 1932; O. M. Faltinsen, *Hydrodynamics of High-Speed Marine
//! Vehicles*, Cambridge University Press, 2005):
//!
//! `p = ½ ρ C_s(β) v_n²`, `C_s(β) = π² / (4 tan² β)`,
//!
//! with `β` the panel's deadrise, its angle to the level, and `v_n` its speed down through the surface, the entry speed
//! Wagner's wedge is taken at. Only panels facing down slam. Below a few degrees of deadrise the trapped air cushions
//! the impact and Wagner's pressure, which grows without bound as `β → 0`, no longer holds; the deadrise is floored
//! at [`FLOOR`] so a flat bottom still slams hard but finitely.
//!
//! [`Slamming`] keeps which of a shell's triangles were wet last step, and reports each triangle that has just entered
//! the water moving down, with its pressure, area and centre, for the hull's impulse and its plates' stresses.

use kn_math::{DQuat, DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, Radians, SquareMeters};

use crate::HydroMesh;

/// The least deadrise Wagner's factor is taken at, 4°: `C_s ≈ 505`. HYDW-06's 10° keeps Wagner's own value.
pub const FLOOR: Radians = Radians::new(0.069_813_170_079_773_18);

/// Wagner's slamming factor `π² / (4 tan² β)` at `deadrise`, floored at [`FLOOR`].
#[must_use]
pub fn wagner_factor(deadrise: Radians) -> f64 {
    let tan = det::tan(det::max(deadrise.value().abs(), FLOOR.value()));
    core::f64::consts::PI * core::f64::consts::PI / (4.0 * tan * tan)
}

/// The slamming pressure on a panel of `deadrise` entering water of `density` at `speed` down through the surface;
/// zero when it moves up.
#[must_use]
pub fn slam_pressure(density: KilogramsPerCubicMeter, deadrise: Radians, speed: MetersPerSecond) -> Pascals {
    let v = det::max(speed.value(), 0.0);
    Pascals::new(0.5 * density.value() * wagner_factor(deadrise) * v * v)
}

/// One triangle's entry into the water.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Impact {
    /// The shell's triangle, by its place in [`HydroMesh::triangles`].
    pub triangle: usize,
    /// Its slamming pressure.
    pub pressure: Pascals,
    /// Its deadrise, the angle of its plane to the level.
    pub deadrise: Radians,
    /// Its area.
    pub area: SquareMeters,
    /// Its centre, world axes.
    pub centre: DVec3,
    /// Its outward unit normal, world axes; the pressure pushes along its reverse.
    pub normal: DVec3,
}

/// Which of a shell's triangles were wet at the last step.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Slamming {
    wet: Vec<bool>,
}

impl Slamming {
    /// The triangles of `shell`, at `position` turned by `rotation` and moving at `velocity` and `spin` (world axes,
    /// about `position`), that have entered water of `density` under `surface` since the last call, each moving into
    /// it, facing down, faster than `least`. Water is taken at rest.
    pub fn step(
        &mut self,
        shell: &HydroMesh,
        (position, rotation): (DVec3, DQuat),
        (velocity, spin): (DVec3, DVec3),
        (density, surface): (KilogramsPerCubicMeter, &impl Fn(DVec3) -> Meters),
        least: MetersPerSecond,
    ) -> Vec<Impact> {
        let mut impacts = Vec::new();
        let mut wet = Vec::with_capacity(self.wet.len());
        for (index, triangle) in shell.triangles().enumerate() {
            let [a, b, c] = triangle.map(|v| position + rotation * v);
            let now = [a, b, c].iter().any(|v| surface(*v).value() > v.y);
            let before = self.wet.get(index).copied().unwrap_or(now);
            wet.push(now);
            let area_normal = (b - a).cross(c - a) * 0.5;
            let (Some(normal), true, false) = (area_normal.try_normalize(), now, before) else { continue };
            let centre = (a + b + c) / 3.0;
            let speed = -(velocity + spin.cross(centre - position)).y;
            if normal.y >= 0.0 || speed <= least.value() {
                continue;
            }
            let deadrise = Radians::new(det::acos(det::clamp(normal.y.abs(), 0.0, 1.0)));
            impacts.push(Impact {
                triangle: index,
                pressure: slam_pressure(density, deadrise, MetersPerSecond::new(speed)),
                deadrise,
                area: SquareMeters::new(area_normal.length()),
                centre,
                normal,
            });
        }
        self.wet = wet;
        impacts
    }
}

#[cfg(test)]
mod tests;
