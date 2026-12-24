//! Wave slamming (`docs/design/air-water-hydro.md` §4.3, item 3): the pressure on a hull panel the moment it strikes
//! the water, from Wagner's flat-impact theory for a wedge (H. Wagner, "Über Stoß- und Gleitvorgänge an der
//! Oberfläche von Flüssigkeiten", *ZAMM* 12 (4), 1932; O. M. Faltinsen, *Hydrodynamics of High-Speed Marine
//! Vehicles*, Cambridge University Press, 2005):
//!
//! `p = ½ ρ C_s(β) v_n²`, `C_s(β) = π² / (4 tan² β)`,
//!
//! with `β` the panel's deadrise, its angle to the level, and `v_n` the speed Wagner's wedge falls at: the panel's speed
//! over the water square to itself, over its normal's fall. For one that drops that is its speed down; one that runs
//! ahead over the water at a trim strikes it by its way too. Only panels facing down slam. Below a few degrees of deadrise the trapped air cushions
//! the impact and Wagner's pressure, which grows without bound as `β → 0`, no longer holds; the deadrise is floored
//! at [`FLOOR`] so a flat bottom still slams hard but finitely.
//!
//! That pressure stands at the spray's root as it sweeps outward. What a plate between its frames feels is the mean over
//! the wetted width, the wedge's whole force over it, `½ ρ π²/(2 tan β) v_n²` ([`mean_pressure`]; Faltinsen 2005, §8.3).
//!
//! [`Slamming`] keeps which of a shell's triangles were wet last step, and reports each triangle that has just entered
//! the water moving down, with its pressure, area and centre, for the hull's impulse and its plates' stresses.

use kn_math::{DQuat, DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, Radians, SquareMeters};

use crate::{HydroMesh, Placed};

/// The least deadrise Wagner's factor is taken at, 4°: `C_s ≈ 505`. HYDW-06's 10° keeps Wagner's own value.
pub const FLOOR: Radians = Radians::new(0.069_813_170_079_773_18);

/// The least fall of a panel's normal its speed is read by: a side no longer a bottom.
const LEAST_FALL: f64 = 0.1;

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

/// The mean pressure over what the water has wetted of a panel of `deadrise` entering at `speed`, no more than at its spray's
/// root; the deadrise floored at [`FLOOR`]; zero when it moves up.
#[must_use]
pub fn mean_pressure(density: KilogramsPerCubicMeter, deadrise: Radians, speed: MetersPerSecond) -> Pascals {
    let v = det::max(speed.value(), 0.0);
    let tan = det::tan(det::max(deadrise.value().abs(), FLOOR.value()));
    let mean = 0.5 * density.value() * core::f64::consts::PI * core::f64::consts::PI / (2.0 * tan) * v * v;
    Pascals::new(det::min(mean, slam_pressure(density, deadrise, speed).value()))
}

/// One triangle's entry into the water.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Impact {
    /// The shell's triangle, by its place in [`HydroMesh::triangles`].
    pub triangle: usize,
    /// Its slamming pressure at the spray's root.
    pub pressure: Pascals,
    /// The mean over what is wetted ([`mean_pressure`]).
    pub mean: Pascals,
    /// The speed Wagner's wedge falls at.
    pub speed: MetersPerSecond,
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
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slamming {
    wet: Vec<bool>,
}

impl Slamming {
    /// The triangles of `shell`, at `position` turned by `rotation` and moving over the water at `velocity` and `spin` (world
    /// axes, about `position`), that have entered water of `density` under `surface` since the last call, each moving into
    /// it, facing down, faster than `least`.
    pub fn step(
        &mut self,
        shell: &HydroMesh,
        pose: (DVec3, DQuat),
        motion: (DVec3, DVec3),
        (density, surface): (KilogramsPerCubicMeter, &impl Fn(DVec3) -> Meters),
        least: MetersPerSecond,
    ) -> Vec<Impact> {
        self.step_at(shell, &Placed::new(shell, pose, surface), motion, density, least)
    }

    /// [`Slamming::step`] where the shell is `placed` already, by the hull whose pressure and drag were read there.
    pub fn step_at(
        &mut self,
        shell: &HydroMesh,
        placed: &Placed,
        (velocity, spin): (DVec3, DVec3),
        density: KilogramsPerCubicMeter,
        least: MetersPerSecond,
    ) -> Vec<Impact> {
        let mut impacts = Vec::new();
        let mut wet = Vec::with_capacity(self.wet.len());
        for (index, ([a, b, c], depths)) in placed.triangles(shell).enumerate() {
            let now = depths.iter().any(|&d| d > 0.0);
            let before = self.wet.get(index).copied().unwrap_or(now);
            wet.push(now);
            if before || !now {
                continue;
            }
            let area_normal = (b - a).cross(c - a) * 0.5;
            let Some(normal) = area_normal.try_normalize() else { continue };
            let centre = (a + b + c) / 3.0;
            let speed = (velocity + spin.cross(centre - placed.origin)).dot(normal) / det::max(-normal.y, LEAST_FALL);
            if normal.y >= 0.0 || speed <= least.value() {
                continue;
            }
            let deadrise = Radians::new(det::acos(det::clamp(normal.y.abs(), 0.0, 1.0)));
            let speed = MetersPerSecond::new(speed);
            impacts.push(Impact {
                triangle: index,
                pressure: slam_pressure(density, deadrise, speed),
                mean: mean_pressure(density, deadrise, speed),
                speed,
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
