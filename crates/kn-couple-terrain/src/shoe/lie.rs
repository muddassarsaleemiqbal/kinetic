//! How the ground lies under a contact: the hill it stands on (`docs/decisions.md` §496).

use kn_math::DVec3;
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::Meters;

/// The hill under a contact: how the ground rises along its heading and across it, metres a metre.
///
/// Read from the ground as it lay before any tool or wheel cut or pressed it, a cell either side, as a tyre on the
/// ground reads its field (`docs/decisions.md` §426): neither the contact's own rut nor a furrow beside it tilts it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Lie {
    forward: DVec3,
    right: DVec3,
    along: f64,
    across: f64,
}

impl Lie {
    /// Level ground under a contact heading along `x`.
    pub(super) const LEVEL: Self = Self { forward: DVec3::X, right: DVec3::Z, along: 0.0, across: 0.0 };

    /// The hill at `at` under a contact heading level `forward`, `right` level across it. A rigid `wheel` stands upright
    /// across a hill, its rim cutting level over its width, so its ground is taken level across.
    pub(super) fn of(ground: &Ground, at: DVec3, (forward, right): (DVec3, DVec3), wheel: bool) -> Self {
        let height = |p: DVec3| units_m(ground.original_units(CellPos::under(Meters::new(p.x), Meters::new(p.z))));
        let slope = |toward: DVec3| {
            let step = toward * CELL.value();
            (height(at + step) - height(at - step)) / (2.0 * CELL.value())
        };
        Self { forward, right, along: slope(forward), across: if wheel { 0.0 } else { slope(right) } }
    }

    /// How far the hill rises over the level offset `d` (its `x` and `z`).
    pub(super) fn rise(&self, d: DVec3) -> f64 {
        self.along * d.dot(self.forward) + self.across * d.dot(self.right)
    }

    /// The hill's normal, a unit vector, up.
    pub(super) fn normal(&self) -> DVec3 {
        (DVec3::Y - self.forward * self.along - self.right * self.across).normalize_or(DVec3::Y)
    }

    /// The contact's heading along the hill.
    pub(super) fn heading(&self) -> DVec3 {
        (self.forward + DVec3::Y * self.along).normalize_or(self.forward)
    }

    /// The direction across the contact's heading along the hill.
    pub(super) fn aside(&self) -> DVec3 {
        self.heading().cross(self.normal())
    }
}

/// A cell's centre, level at height 0.
pub(super) fn middle(cell: CellPos) -> DVec3 {
    let at = |n: i64| (i32::try_from(n).map_or(0.0, f64::from) + 0.5) * CELL.value();
    DVec3::new(at(cell.x), 0.0, at(cell.z))
}

/// `n` units as metres.
pub(super) fn units_m(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from) * UNIT.value()
}
