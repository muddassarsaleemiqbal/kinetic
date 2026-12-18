//! The ground a tyre rolls on as its rows see it: under a point, a surface point, its normal and its grip.

use kn_math::DVec3;
use kn_tyre::brush::Savkoor;
use kn_units::Radians;

/// The road under a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoadPoint {
    /// A point on its surface, world.
    pub point: DVec3,
    /// Its outward normal, a unit vector, world.
    pub normal: DVec3,
    /// Its friction over the reference road's (`kn_tyre::load::LoadLaw::brush`'s `grip`).
    pub grip: f64,
    /// The sliding friction's fall with slip speed on it.
    pub sliding: Savkoor,
}

/// What a tyre stands on.
pub trait Road {
    /// The road under `at`, world; `None` where there is none.
    fn under(&self, at: DVec3) -> Option<RoadPoint>;
}

/// A flat road, endless.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    /// The road at every point.
    pub road: RoadPoint,
}

impl Plane {
    /// Dry asphalt through the origin, rising toward `+x` at `angle`: the reference road's grip, Savkoor's dry fall.
    #[must_use]
    pub fn slope(angle: Radians) -> Self {
        let (sin, cos) = (libm::sin(angle.value()), libm::cos(angle.value()));
        let normal = DVec3::new(-sin, cos, 0.0);
        Self { road: RoadPoint { point: DVec3::ZERO, normal, grip: 1.0, sliding: Savkoor::DRY } }
    }
}

impl Road for Plane {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        let n = self.road.normal;
        let point = at - n * (at - self.road.point).dot(n);
        Some(RoadPoint { point, ..self.road })
    }
}
