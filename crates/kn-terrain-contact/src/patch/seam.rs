//! What a contact patch asks, what the ground answers and what the patch leaves behind. Terrain knows nothing of
//! tyres or tracks, and they nothing of patches and tiles: they meet only here, with no heap allocation.

use kn_terrain_soil::{Bekker, Elastic, Reload};
use kn_units::{Kelvin, Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians};

/// The most sample points a patch may ask for.
pub const MAX_SAMPLES: usize = 16;

/// Who owns a contact: an opaque number the coupling maps to a body.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct ContactOwner(pub u64);

/// A wheel's, track shoe's, pad's or foot's question to the ground.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PatchQuery {
    /// Its owner.
    pub owner: ContactOwner,
    /// Its number within the owner (a wheel or shoe), for the commit order.
    pub sub_id: u16,
    /// Its centre: east, up, south.
    pub centre: [Meters; 3],
    /// Its heading, a unit vector along the ground.
    pub forward: [f64; 3],
    /// Its lateral axis, a unit vector.
    pub right: [f64; 3],
    /// Its length `l`.
    pub length: Meters,
    /// Its width `b`.
    pub width: Meters,
    /// The grouser or lug height: zero on a road tyre.
    pub grouser_height: Meters,
    /// The sample points, forward and right of the centre.
    pub sample_offsets: [(Meters, Meters); MAX_SAMPLES],
    /// How many of them are used.
    pub sample_count: u8,
}

/// What the surface under a patch is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SurfaceClass {
    /// Rock, paving or a deck.
    Rigid,
    /// Soil.
    #[default]
    Deformable,
    /// Snow over soil.
    SnowOverSoil,
    /// Under standing water.
    Submerged,
}

/// A rigid surface's texture, for the tyre's own friction model (the tyre owns μ, `terrain.md` §5.1).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SurfaceTexture {
    /// The macrotexture depth.
    pub macro_depth: Meters,
    /// The microtexture class, `0` for none.
    pub micro_class: u8,
}

/// The local pressure–sinkage law, with the ground's memory of earlier passes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BekkerLocal {
    /// The virgin law at the local moisture and state.
    pub law: Bekker,
    /// The unloading and reloading stiffness, where the soil has cited values (`None` until it does).
    pub reload: Option<Reload>,
    /// The deepest sinkage so far `z_u`.
    pub deepest: Meters,
    /// The pre-consolidation pressure `p_u`.
    pub preconsolidation: Pascals,
}

/// The local shear law (Janosi–Hanamoto, or Wong's hump for a brittle soil).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ShearLocal {
    /// Cohesion `c`.
    pub cohesion: Pascals,
    /// Friction angle `φ`.
    pub friction: Radians,
    /// The shear deformation modulus `K` (or the peak's displacement `K_w` for a brittle soil).
    pub modulus: Meters,
    /// The residual to peak ratio `K_r`: 1 for a ductile soil.
    pub residual: f64,
    /// Soil–rubber or soil–steel adhesion.
    pub adhesion: Pascals,
}

/// The local bearing capacity.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BearingLocal {
    /// The ultimate bearing pressure `q_u` for this patch's footprint on the surface.
    pub ultimate: Pascals,
    /// The ultimate bearing pressure `q_u` for this patch's footprint at the depth it stands under the ground beside
    /// it, the walls of its rut: the soil beside a footing is a surcharge its failure wedges must lift (Terzaghi
    /// 1943; Vesić 1973; Das 2010, ch. 3).
    pub embedded: Pascals,
    /// The cohesion and the friction angle the soil fails with under a footing: its shear strength's, but less in soil so loose
    /// that it squashes before it slides (`kn_terrain_soil::local_shear`).
    pub cohesion: Pascals,
    /// That friction angle.
    pub friction: Radians,
    /// The soil's unit weight `γ`.
    pub unit_weight: PascalsPerMeter,
    /// The soil's elastic constants under a footing, where cited (`kn_terrain_soil::SoilParams::elastic`).
    pub elastic: Option<Elastic>,
}

/// The ground's answer to a [`PatchQuery`].
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PatchSample {
    /// The mean surface height under the patch.
    pub surface_height: Meters,
    /// The mean geometric normal, a unit vector.
    pub surface_normal: [f64; 3],
    /// The surface height at each sample point.
    pub point_heights: [Meters; MAX_SAMPLES],
    /// The loose soil's thickness at each sample point.
    pub point_loose: [Meters; MAX_SAMPLES],
    /// The ground ahead of the leading edge above the patch floor, for bulldozing.
    pub ahead_step: Meters,
    /// The left rut wall's rise above the patch floor.
    pub side_rut_left: Meters,
    /// The right rut wall's rise above the patch floor.
    pub side_rut_right: Meters,
    /// The deformable depth left above bedrock.
    pub bedrock_clearance: Meters,
    /// Standing water's depth.
    pub water_depth: Meters,
    /// The snowpack's depth.
    pub snow_depth: Meters,
    /// The share of the snow's top that sliding tyres have polished to ice.
    pub snow_glaze: f64,
    /// The surface's temperature.
    pub surface_temp: Kelvin,
    /// The velocity of a moving deck under the patch: zero on the ground.
    pub deck_velocity: [MetersPerSecond; 3],
    /// What the surface is.
    pub surface_class: SurfaceClass,
    /// A rigid surface's texture.
    pub texture: SurfaceTexture,
    /// Ice or glaze over the surface.
    pub ice_film: Meters,
    /// The pressure–sinkage law.
    pub bekker: BekkerLocal,
    /// The shear law.
    pub shear: ShearLocal,
    /// The bearing capacity.
    pub bearing: BearingLocal,
    /// Lyasko's slip-sinkage coefficient `k_s`.
    pub slip_sinkage_k: f64,
}

/// What a contact leaves in the ground after its step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PatchCommit {
    /// Its owner.
    pub owner: ContactOwner,
    /// Its number within the owner.
    pub sub_id: u16,
    /// Its centre: east, up, south.
    pub centre: [Meters; 3],
    /// Its heading.
    pub forward: [f64; 3],
    /// Its lateral axis.
    pub right: [f64; 3],
    /// Its length.
    pub length: Meters,
    /// Its width.
    pub width: Meters,
    /// The highest normal pressure it put on the ground this step.
    pub peak_pressure: Pascals,
    /// The rut floor's depression it leaves: static sinkage and slip-sinkage.
    pub plastic_sinkage: Meters,
    /// The shear slip over the step: along and across.
    pub slip_displacement: [Meters; 2],
    /// How the displaced soil splits between the berms: −1 all left, +1 all right.
    pub lateral_berm_bias: f64,
}
