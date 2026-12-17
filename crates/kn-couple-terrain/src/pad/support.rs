//! A pad's support on soft ground: an elastic part in series with a plastic one (`terrain.md` §6.2 item 2).
//!
//! The soil under a pad of area `A` and least width `b` is Wong's unloading–reloading line, stiffness `k_e = k_u A`
//! (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.4), in series with a plastic slider that yields at
//! `A · min(p_virgin(s), q_u)`: Bekker's virgin pressure at the plastic sinkage `s` already committed, or the
//! ground's bearing capacity. For a sinkage `z` below the surface the support is
//!
//! ```text
//! F = k_e (z − s)                              up to the yield point z_y = s + p_virgin(s) / k_u,
//! F = A p_virgin(s) + k_t (z − z_y)            past it,   k_t = k_p k_e / (k_p + k_e),   k_p = A dp/dz (s)
//! ```
//!
//! the hardening past yield being the virgin curve's tangent in series with the elastic part (a series spring's
//! compliance is the sum of its parts'). The tangent alone is singular at `s → 0` for `n < 1`; in series it tends to
//! `k_e`, so a firm clay never floats a load. Two compliant external rows along the vertical through the pad's
//! centre carry it, in parallel: the elastic part capped at the yield force, and the hardening one-sided from the
//! yield point. Both are solved implicitly with the bodies (`kn-constraint`'s compliant row), so a stiff soil under a
//! light body does not diverge as an explicit spring would (`terrain.md` §6.1), and the yield's own stiffening is in
//! the solve, not a step behind it. The elastic row carries the ground's radiation damping, the energy a footing
//! sends into the ground as waves: Lysmer's analog for a footing on an elastic half-space (Lysmer & Richart,
//! "Dynamic response of footings to vertical loading", *J. Soil Mech. Found. Div.* 92(SM1), 1966; Richart, Hall &
//! Woods, *Vibrations of Soils and Foundations*, 1970, ch. 7), `c = 3.4 r² √(G ρ) / (1 − ν)` with the equivalent
//! radius `r = √(A / π)` and the shear modulus that gives Lysmer's stiffness `4 G r / (1 − ν)` the elastic part's
//! `k_e`, so `G = k_e (1 − ν) / 4 r`. After each step, where the pad went past the yield point the slider moves:
//! `s` becomes `z − F / k_e`. Under a steady load the pad comes to rest at Bekker's sinkage for its pressure plus
//! the elastic `p / k_u`.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_terrain_soil::{Bekker, Reload};
use kn_units::{KilogramsPerCubicMeter, Meters, Newtons, Pascals, SquareMeters};

/// The ground under a pad.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ground {
    /// The undisturbed surface's height.
    pub surface: Meters,
    /// The soil's pressure–sinkage law.
    pub law: Bekker,
    /// Its unloading and reloading stiffness.
    pub reload: Reload,
    /// Its bearing capacity under the pad.
    pub bearing: Pascals,
    /// Its density, for the radiation damping.
    pub density: KilogramsPerCubicMeter,
    /// Its Poisson's ratio, for the radiation damping.
    pub poisson: f64,
}

/// A pad on soft ground and its support rows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pad {
    body: BodyId,
    local: DVec3,
    soil: Soil,
    /// The elastic row and the hardening row.
    rows: [ExternalRowId; 2],
}

/// The soil under a pad and its state.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Soil {
    width: Meters,
    area: SquareMeters,
    ground: Ground,
    sunk: Meters,
}

impl Pad {
    /// A pad on `body` whose centre is `local` in the body's frame, `width` by `length`, on `ground`; its rows are
    /// added to `world`.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row: a body not in it, or a size that is not positive.
    pub fn new(
        world: &mut World,
        body: BodyId,
        local: DVec3,
        size: [Meters; 2],
        ground: Ground,
    ) -> Result<Self, JointError> {
        let [a, b] = size;
        if !(a.value() > 0.0 && b.value() > 0.0) {
            return Err(JointError::BadExternalRow);
        }
        let pose = world.pose(body).ok_or(JointError::BadExternalRow)?;
        let point = pose.transform_point(local);
        let side = RowSide::Body { body, force: DVec3::Y, point, moment: DVec3::ZERO };
        let soil = Soil {
            width: Meters::new(a.value().min(b.value())),
            area: SquareMeters::new(a.value() * b.value()),
            ground,
            sunk: Meters::new(0.0),
        };
        let [elastic, hardening] = soil.kinds(point.y);
        let rows = [world.add_external_row(&[side], elastic)?, world.add_external_row(&[side], hardening)?];
        Ok(Self { body, local, soil, rows })
    }

    /// The plastic sinkage committed so far.
    #[must_use]
    pub const fn sunk(&self) -> Meters {
        self.soil.sunk
    }

    /// The support's force over the last step.
    #[must_use]
    pub fn force(&self, world: &World) -> Option<Newtons> {
        let [a, b] = self.rows;
        Some(Newtons::new(world.external_row_force(a)? + world.external_row_force(b)?))
    }

    /// The pad's sinkage below the undisturbed surface now.
    #[must_use]
    pub fn sinkage(&self, world: &World) -> Option<Meters> {
        let pose = world.pose(self.body)?;
        Some(Meters::new(self.soil.ground.surface.value() - pose.transform_point(self.local).y))
    }

    /// Sets the rows for the coming step from where the pad stands. Returns `false` where the world refused one.
    pub fn prepare(&self, world: &mut World) -> bool {
        let Some(pose) = world.pose(self.body) else { return false };
        let kinds = self.soil.kinds(pose.transform_point(self.local).y);
        self.rows.iter().zip(kinds).fold(true, |ok, (&row, kind)| world.set_external_row(row, kind) && ok)
    }

    /// Commits plastic sinkage where the last step took the pad past the yield point.
    pub fn settle(&mut self, world: &World) {
        let (Some(force), Some(z)) = (self.force(world), self.sinkage(world)) else { return };
        let elastic = self.soil.elastic();
        if force.value() < self.soil.yield_force() * (1.0 - 1e-12) || elastic <= 0.0 {
            return;
        }
        let plastic = z.value() - force.value() / elastic;
        if plastic > self.soil.sunk.value() {
            self.soil.sunk = Meters::new(plastic);
        }
    }
}

impl Soil {
    /// The elastic part's stiffness, `k_e = k_u A`.
    fn elastic(&self) -> f64 {
        self.ground.reload.slope(self.sunk).value() * self.area.value()
    }

    /// Lysmer's radiation dashpot (module documentation), zero where the soil gives no stiffness or a Poisson's
    /// ratio outside `[0, 0.5)`.
    fn radiation(&self) -> f64 {
        let nu = self.ground.poisson;
        let (k_e, rho) = (self.elastic(), self.ground.density.value());
        if !(0.0..0.5).contains(&nu) || k_e <= 0.0 || rho <= 0.0 {
            return 0.0;
        }
        let r = libm::sqrt(self.area.value() / core::f64::consts::PI);
        let shear = k_e * (1.0 - nu) / (4.0 * r);
        3.4 * r * r * libm::sqrt(shear * rho) / (1.0 - nu)
    }

    /// The force at the yield point, `A · min(p_virgin(s), q_u)`.
    fn yield_force(&self) -> f64 {
        let virgin = self.ground.law.pressure(self.width, self.sunk).value();
        self.area.value() * virgin.min(self.ground.bearing.value()).max(0.0)
    }

    /// The hardening past yield: the virgin tangent `A n p / s` in series with the elastic part; the elastic part
    /// alone where the tangent is unbounded (`s` 0 with `n < 1`), nothing where it is zero, or once the bearing
    /// capacity caps the virgin pressure.
    fn hardening(&self) -> f64 {
        let law = &self.ground.law;
        let (s, n, e) = (self.sunk.value(), law.n, self.elastic());
        if law.pressure(self.width, self.sunk).value() >= self.ground.bearing.value() {
            return 0.0;
        }
        let tangent = if s > 0.0 {
            self.area.value() * n * law.modulus(self.width) * libm::pow(s, n - 1.0)
        } else if n < 1.0 {
            f64::INFINITY
        } else if n > 1.0 {
            0.0
        } else {
            self.area.value() * law.modulus(self.width)
        };
        if tangent.is_infinite() { e } else { tangent * e / (tangent + e) }
    }

    /// The two rows for a pad whose centre stands at height `y`, each positioned at its own zero: the elastic row at
    /// the rut's floor, capped at the yield force; the hardening row at the yield point, capped by the bearing
    /// capacity's remainder.
    fn kinds(&self, y: f64) -> [ExternalKind; 2] {
        let floor = self.ground.surface.value() - self.sunk.value();
        let (elastic, yielding) = (self.elastic(), self.yield_force());
        let yield_depth = if elastic > 0.0 { yielding / elastic } else { 0.0 };
        let hardening = self.hardening();
        let rest = (self.area.value() * self.ground.bearing.value() - yielding).max(0.0);
        let (stiffness, most) = if hardening > 0.0 { (hardening, rest) } else { (elastic.max(1.0), 0.0) };
        [
            ExternalKind::Compliant {
                stiffness: elastic.max(1.0),
                damping: self.radiation(),
                position: y - floor,
                least: 0.0,
                most: if elastic > 0.0 { yielding } else { 0.0 },
            },
            ExternalKind::Compliant { stiffness, damping: 0.0, position: y - floor + yield_depth, least: 0.0, most },
        ]
    }
}
