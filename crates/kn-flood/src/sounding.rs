//! A compartment's water: its level, centre and free surface, from the compartment's own closed shell (§6.1).
//!
//! The shell, placed in the world, is clipped exactly where it crosses the level `y = h`, as the hull is at the sea
//! ([`kn_hydro::wet::clip`]). The water's volume and centre are the wetted pieces' signed tetrahedra on an apex in the
//! level's plane, so the free surface itself adds nothing to them. The free surface's area and its moments need no
//! polygon of its own: the wetted pieces and the free surface close the water, and for any `f(x, z)` the divergence
//! theorem gives `∮ f n_y dA = ∫ ∂f/∂y dV = 0`, so the free surface's `∫ f dA` is minus the wetted pieces'
//! `∫ f n_y dA`, a sum over their plan projections, exact for the quadratics the second moments need
//! (`∫ x² dA = A (x₀² + x₁² + x₂² + x₀x₁ + x₁x₂ + x₂x₀)/6` over a triangle).
//!
//! The level that holds a given volume is found by Newton's method on the clipped volume, whose slope by the level is the free surface's own
//! area, held between levels known to be too low and too high (the volume rises with the level). It settles in a handful of soundings; the design's
//! tables against volume, heel and trim are not needed.
//!
//! The water's centre at a heel already carries the free-surface moment `ρ g V (I_FS tan φ / V)`: a wall-sided tank's
//! water moves across by `B² tan φ / (12 d)` (Rawson & Tupper, *Basic Ship Theory*, 5th ed., 2001), which the
//! tests check.

use kn_hydro::HydroMesh;
use kn_hydro::wet::clip;
use kn_math::{DQuat, DVec3};
use kn_units::{CubicMeters, Joules, Meters, MetersToFourth, Pascals, SquareMeters};

/// The free surface's second moments about its own centroid, in world `x` and `z`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Moments {
    /// `∫ x² dA`.
    pub xx: MetersToFourth,
    /// `∫ z² dA`.
    pub zz: MetersToFourth,
    /// `∫ x z dA`.
    pub xz: MetersToFourth,
}

impl Moments {
    /// The second moment about the horizontal line through the centroid along `axis` (its `y` ignored): for the
    /// hull's fore-and-aft axis, the free-surface inertia `I_FS` that rolling sees.
    #[must_use]
    pub fn about(&self, axis: DVec3) -> MetersToFourth {
        let flat = DVec3::new(axis.x, 0.0, axis.z).normalize_or_zero();
        let (ax, az) = (flat.x, flat.z);
        MetersToFourth::new(az * az * self.xx.value() - 2.0 * ax * az * self.xz.value() + ax * ax * self.zz.value())
    }
}

/// A compartment's water at one instant, world axes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sounding {
    /// The free surface's height.
    pub level: Meters,
    /// The water's volume.
    pub volume: CubicMeters,
    /// The water's centre (the compartment's lowest point when it is dry).
    pub centre: DVec3,
    /// The free surface's area.
    pub area: SquareMeters,
    /// The free surface's centroid, at the level.
    pub surface_centre: DVec3,
    /// The free surface's second moments about its centroid.
    pub moments: Moments,
}

/// The water in `shell`, placed at `position` turned by `rotation`, below the flat `level`.
#[must_use]
pub fn sound(shell: &HydroMesh, (position, rotation): (DVec3, DQuat), level: Meters) -> Sounding {
    let points: Vec<DVec3> = shell.vertices().iter().map(|v| position + rotation * *v).collect();
    sound_at(shell, &points, position, level.value())
}

/// [`sound`] below the level `h` with the shell's vertices at `points`, its origin at `position`.
fn sound_at(shell: &HydroMesh, points: &[DVec3], position: DVec3, h: f64) -> Sounding {
    let apex = DVec3::new(position.x, h, position.z);
    let mut sum = Sum::default();
    let at = |i: usize| points.get(i).copied().unwrap_or(DVec3::ZERO);
    for &[a, b, c] in shell.corners() {
        let world = [at(a), at(b), at(c)];
        for (piece, _) in clip(world, [h - world[0].y, h - world[1].y, h - world[2].y]).into_iter().flatten() {
            sum.add(piece, apex);
        }
    }
    sum.finish(apex)
}

/// The running sums over the wetted pieces, relative to the apex in `x` and `z`.
#[derive(Default)]
struct Sum {
    volume: f64,
    first: DVec3,
    /// The free surface's `∫ dA`, `∫ x dA`, `∫ z dA`, `∫ x² dA`, `∫ z² dA` and `∫ x z dA`.
    area: f64,
    x: f64,
    z: f64,
    xx: f64,
    zz: f64,
    xz: f64,
}

impl Sum {
    fn add(&mut self, [v0, v1, v2]: [DVec3; 3], apex: DVec3) {
        let area_normal = (v1 - v0).cross(v2 - v0) * 0.5;
        let tetra = (v0 - apex).dot(area_normal) / 3.0;
        self.volume += tetra;
        self.first += (apex + v0 + v1 + v2) * (tetra / 4.0);
        // The free surface takes minus each piece's plan projection.
        let plan = -area_normal.y;
        let [p0, p1, p2] = [v0, v1, v2].map(|v| v - apex);
        let (sx, sz) = (p0.x + p1.x + p2.x, p0.z + p1.z + p2.z);
        self.area += plan;
        self.x += plan * sx / 3.0;
        self.z += plan * sz / 3.0;
        self.xx += plan * (p0.x * p0.x + p1.x * p1.x + p2.x * p2.x + sx * sx) / 12.0;
        self.zz += plan * (p0.z * p0.z + p1.z * p1.z + p2.z * p2.z + sz * sz) / 12.0;
        self.xz += plan * (p0.x * p0.z + p1.x * p1.z + p2.x * p2.z + sx * sz) / 12.0;
    }

    fn finish(self, apex: DVec3) -> Sounding {
        let level = Meters::new(apex.y);
        if self.volume <= 0.0 || self.area <= 0.0 {
            return Sounding { level, surface_centre: apex, centre: apex, ..Sounding::default() };
        }
        let (cx, cz) = (self.x / self.area, self.z / self.area);
        Sounding {
            level,
            volume: CubicMeters::new(self.volume),
            centre: self.first / self.volume,
            area: SquareMeters::new(self.area),
            surface_centre: apex + DVec3::new(cx, 0.0, cz),
            moments: Moments {
                xx: MetersToFourth::new(self.xx - self.area * cx * cx),
                zz: MetersToFourth::new(self.zz - self.area * cz * cz),
                xz: MetersToFourth::new(self.xz - self.area * cx * cz),
            },
        }
    }
}

/// A watertight compartment: its closed shell in the hull's body axes and the water in it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Compartment {
    shell: HydroMesh,
    water: CubicMeters,
    capacity: CubicMeters,
    /// The air shut in over the water: its pressure times its volume, which stays the same at one temperature. None in a
    /// room open to the air above.
    #[serde(default)]
    pub(crate) air: Option<Joules>,
    /// What that air's pressure times its volume is over that, warmed by being squeezed faster than it can give the heat up; and the room it had when that was last reckoned.
    #[serde(default)]
    pub(crate) warmth: (Joules, CubicMeters),
}

/// How many soundings the level takes at most: as many halvings would leave `2⁻⁶⁰` of the compartment's height, below `f64`'s
/// resolution of a level, and Newton's steps need a tenth of them.
const SOUNDINGS: usize = 60;
/// The level is found when it would move by no more than this share of the compartment's height.
const FOUND: f64 = 1e-14;

impl Compartment {
    /// A compartment of `shell` holding `water`, kept between empty and full.
    #[must_use]
    pub fn new(shell: HydroMesh, water: CubicMeters) -> Self {
        let capacity = shell.volume();
        Self {
            shell,
            water: CubicMeters::new(water.value().clamp(0.0, capacity.value())),
            capacity,
            air: None,
            warmth: Default::default(),
        }
    }

    /// The compartment with its hatches shut and no vent, full of air at `pressure` over its water ([`crate::air`]).
    #[must_use]
    pub fn sealed(mut self, pressure: Pascals) -> Self {
        self.air = Some(Joules::new(pressure.value() * self.space().value()));
        self.warmth = (Joules::new(0.0), self.space());
        self
    }

    /// The room its water leaves.
    #[must_use]
    pub fn space(&self) -> CubicMeters {
        CubicMeters::new(self.capacity.value() - self.water.value())
    }

    /// Its shell, body axes.
    #[must_use]
    pub fn shell(&self) -> &HydroMesh {
        &self.shell
    }

    /// The water in it.
    #[must_use]
    pub fn water(&self) -> CubicMeters {
        self.water
    }

    /// The water it holds when full.
    #[must_use]
    pub fn capacity(&self) -> CubicMeters {
        self.capacity
    }

    /// Adds `volume` (negative: takes it away), kept between empty and full.
    pub fn fill(&mut self, volume: CubicMeters) {
        let water = (self.water.value() + volume.value()).clamp(0.0, self.capacity.value());
        self.water = CubicMeters::new(water);
    }

    /// Its water at the pose `(position, rotation)`: the level that holds it and that level's
    /// sounding. A dry compartment's level is a hair above its lowest point, so its free surface is its floor.
    #[must_use]
    pub fn sound(&self, pose: (DVec3, DQuat)) -> Sounding {
        let (position, rotation) = pose;
        let points: Vec<DVec3> = self.shell.vertices().iter().map(|v| position + rotation * *v).collect();
        let (mut low, mut high) =
            points.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.y), b.max(p.y)));
        let (height, floor) = (high - low, low + (high - low) * 1e-9);
        let target = self.water.value();
        let mut level = low + height * target / self.capacity.value().max(1e-300);
        for _ in 0..if target > 0.0 { SOUNDINGS } else { 0 } {
            let here = sound_at(&self.shell, &points, position, level);
            let short = target - here.volume.value();
            if short > 0.0 {
                low = level;
            } else {
                high = level;
            }
            // As far as the free surface's area says; or half way, where that would leave what is known.
            let next = level + short / here.area.value();
            let next = if next > low && next < high { next } else { 0.5 * (low + high) };
            let moved = (next - level).abs();
            level = next;
            if moved <= FOUND * height {
                break;
            }
        }
        sound_at(&self.shell, &points, position, level.max(floor))
    }
}

#[cfg(test)]
mod tests;
