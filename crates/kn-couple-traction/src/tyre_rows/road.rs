//! The ground a tyre or a track stands on as its rows see it: under a point, a surface point, its normal, its grip and
//! its elasticity.

use kn_math::DVec3;
use kn_physics::BodyId;
use kn_terrain_contact::{ShearLocal, SurfaceClass};
use kn_tyre::brush::Savkoor;
use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

/// Asphalt concrete's elastic modulus at 20 °C: 450 000 psi, the modulus of AASHTO's structural layer coefficient
/// `a₁ = 0.44` (AASHTO, *Guide for Design of Pavement Structures*, 1993, Part II, Fig. 2.5).
pub const ASPHALT_MODULUS: f64 = 3.103e9;

/// Asphalt concrete's Poisson's ratio, the value usually taken for it (Huang, *Pavement Analysis and Design*, 2nd ed.,
/// 2004, §2.1, 0.30–0.40 by temperature).
pub const ASPHALT_POISSON: f64 = 0.35;

/// The road under a point.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RoadPoint {
    /// A point on its surface, world.
    pub point: DVec3,
    /// Its outward normal, a unit vector, world.
    pub normal: DVec3,
    /// Its friction over the reference road's (`kn_tyre::load::LoadLaw::brush`'s `grip`).
    pub grip: f64,
    /// The sliding friction's fall with slip speed on it.
    pub sliding: Savkoor,
    /// The surface layer's Young's modulus: what a rigid footing such as a track's shoe presses into elastically.
    pub young: Pascals,
    /// The surface layer's Poisson's ratio.
    pub poisson: f64,
    /// The soil a shoe shears, where the surface is soil; `None` for a rigid surface, which holds by friction alone.
    pub soil: Option<Soil>,
    /// The body whose surface it is, which gets back every force it gives; `None` for the ground.
    #[serde(default)]
    pub on: Option<BodyId>,
}

/// A soil surface as a shoe's shear sees it: its strength and shear law, its class and its weight
/// (`kn_terrain_contact::PatchSample`'s `shear`, `surface_class` and `bearing.unit_weight`).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Soil {
    /// Its Mohr–Coulomb strength and its Janosi–Hanamoto (or, brittle, Wong–Preston-Thomas) shear law.
    pub shear: ShearLocal,
    /// What kind of surface it is.
    pub class: SurfaceClass,
    /// Its unit weight `γ`, which the passive wedge ahead of a shoe's edge lifts.
    pub unit_weight: PascalsPerMeter,
    /// How high the ground a tyre comes onto stands over the bottom of its rut, which its tread wraps ahead of its flat
    /// (`tyre_rows::soil`).
    #[serde(default)]
    pub climb: Meters,
}

/// What a tyre stands on.
pub trait Road {
    /// The road under `at`, world; `None` where there is none.
    fn under(&self, at: DVec3) -> Option<RoadPoint>;
}

impl<R: Road> Road for &R {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        (**self).under(at)
    }
}

/// A flat road, endless.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plane {
    /// The road at every point.
    pub road: RoadPoint,
}

impl Plane {
    /// Dry asphalt through the origin, rising toward `+x` at `angle`: the reference road's grip, Savkoor's dry fall,
    /// asphalt concrete's elasticity.
    #[must_use]
    pub fn slope(angle: Radians) -> Self {
        let (sin, cos) = (libm::sin(angle.value()), libm::cos(angle.value()));
        let normal = DVec3::new(-sin, cos, 0.0);
        Self {
            road: RoadPoint {
                point: DVec3::ZERO,
                normal,
                grip: 1.0,
                sliding: Savkoor::DRY,
                young: Pascals::new(ASPHALT_MODULUS),
                poisson: ASPHALT_POISSON,
                soil: None,
                on: None,
            },
        }
    }
}

impl Road for Plane {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        let n = self.road.normal;
        let point = at - n * (at - self.road.point).dot(n);
        Some(RoadPoint { point, ..self.road })
    }
}
