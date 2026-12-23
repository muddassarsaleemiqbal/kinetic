//! Dust, smoke and spray that hang in the air: soft puffs a lab gives each beat ([`Haze`]), drawn as one mesh of squares that
//! face the eye, the farthest first, so that each dims what is behind it.
//!
//! A puff is a Gaussian cloud, as wide sideways and as high as its lab says; what it hides through its middle follows from the way it is
//! looked through. Between two beats it is drawn on its way ([`Moment`]), as every body is. It stands a little nearer the eye than it is,
//! as big as it looks from there, so that the ground it hangs over does not cut it with a line.

use bevy::asset::RenderAssetUsages;
use bevy::camera::visibility::NoFrustumCulling;
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use kn_dust::{Cloud, Grain};
use kn_math::DVec3;
use kn_units::Meters;

use crate::beat::{BEAT, Moment};
use crate::camera::Flyer;
use crate::draw::f32_of;
use crate::stage::Stage;

/// How far a square reaches from its puff's middle, in the puff's widths.
const REACH: f64 = 2.5;
/// How much nearer the eye it stands, in its widths, and the most of the way to the eye.
const NEARER: (f64, f64) = (1.0, 0.5);
/// The puff's picture, texels a side.
const TEXELS: u32 = 64;
/// The least a puff hides that is drawn: half a step of an 8-bit screen.
const FAINT: f64 = 0.002;
/// Dry dust in daylight, sRGB.
pub const DUST: Color = Color::srgb(0.76, 0.67, 0.53);
/// Blown snow and spray.
pub const WHITE: Color = Color::srgb(0.93, 0.95, 0.97);
/// Smoke off grass and wood, sRGB.
pub const SMOKE: Color = Color::srgb(0.66, 0.65, 0.64);

/// A puff to draw.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wisp {
    /// Its middle, in the lab's coordinates, m.
    pub at: DVec3,
    /// How fast it goes, m/s.
    pub goes: DVec3,
    /// How wide it is sideways and up and down: its Gaussian's deviations, m.
    pub wide: [f64; 2],
    /// The share of the light a metre of its middle hides.
    pub hides: f64,
    /// Its colour in daylight.
    pub paint: Color,
}

/// The puffs in the lab's air, as its last beat left them.
#[derive(Resource, Default)]
pub struct Haze(pub Vec<Wisp>);

impl Haze {
    /// The puffs of `clouds`, in place of what was there.
    pub fn show<'a>(&mut self, clouds: impl IntoIterator<Item = &'a Cloud>) {
        self.0.clear();
        let puffs = clouds.into_iter().flat_map(|c| c.puffs().iter().map(move |p| (p, c.grain())));
        self.0.extend(puffs.map(|(p, grain)| Wisp {
            at: p.at,
            goes: p.goes,
            wide: p.wide.map(Meters::value),
            hides: p.veil(grain).value(),
            paint: if *grain == Grain::DUST { DUST } else { WHITE },
        }));
    }
}

/// The mesh the haze is drawn in, made anew for each picture where the stage has its puffs: it stands at the stage's own nought, and no lab places it.
#[derive(Component)]
pub struct Veil;

/// A puff as the eye sees it: how far off, its square's middle and half sides, and how much it hides through its middle.
struct Seen {
    off: f64,
    middle: DVec3,
    sides: [f64; 2],
    hides: f64,
    paint: LinearRgba,
}

impl Wisp {
    /// It from `eye` at the picture's `moment`; none where it cannot be seen.
    fn from(&self, eye: DVec3, moment: Moment) -> Option<Seen> {
        let at = moment.between(self.at - self.goes * BEAT.as_secs_f64(), self.at);
        let [side, high] = self.wide.map(|w| w.max(1e-3));
        let (off, way) = ((at - eye).length(), (at - eye).try_normalize()?);
        // Its light's way through it is as long as its Gaussian is deep along it.
        let deep = 1.0 / (way * DVec3::new(1.0 / side, 1.0 / high, 1.0 / side)).length();
        let hides = 1.0 - libm::exp(-self.hides * deep * libm::sqrt(core::f64::consts::TAU));
        let level = libm::hypot(way.x, way.z);
        // From inside, what is behind the eye hides nothing.
        let ahead = (off / deep).min(1.0);
        let nearer = (NEARER.0 * deep).min(NEARER.1 * off) / off;
        (hides * ahead > FAINT).then(|| Seen {
            off,
            middle: at - way * (off * nearer),
            sides: [side, libm::hypot(high * level, side * way.y)].map(|w| REACH * w * (1.0 - nearer)),
            hides: hides * ahead,
            paint: self.paint.to_linear(),
        })
    }
}

/// Whether anything is drawn at all: a lab stepped with no pictures has no meshes, pictures or materials to keep.
pub(crate) fn drawn(
    meshes: Option<Res<Assets<Mesh>>>,
    images: Option<Res<Assets<Image>>>,
    materials: Option<Res<Assets<StandardMaterial>>>,
) -> bool {
    meshes.is_some() && images.is_some() && materials.is_some()
}

/// Spawns what the haze is drawn on, with no mesh before there is a puff to draw: an empty one is a fault to the flicker test.
pub(crate) fn spawn(
    mut commands: Commands,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let paint = StandardMaterial {
        base_color_texture: Some(images.add(picture())),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        cull_mode: None,
        ..default()
    };
    commands.spawn((
        Veil,
        MeshMaterial3d(materials.add(paint)),
        Visibility::Hidden,
        NoFrustumCulling,
        NotShadowCaster,
        NotShadowReceiver,
    ));
}

/// Draws the haze as the eye sees it at the picture's moment.
pub(crate) fn draw(
    (haze, stage, moment): (Res<Haze>, Res<Stage>, Res<Moment>),
    camera: Query<&Flyer>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut veil: Query<(Entity, Option<&Mesh3d>, &mut Visibility), With<Veil>>,
) {
    let (Ok(flyer), Ok((veil, drawn, mut shown))) = (camera.single(), veil.single_mut()) else { return };
    let (eye, turn) = flyer.view(*moment);
    let mut seen: Vec<Seen> = haze.0.iter().filter_map(|w| w.from(eye, *moment)).collect();
    if seen.is_empty() {
        shown.set_if_neq(Visibility::Hidden);
        return;
    }
    seen.sort_by(|a, b| b.off.total_cmp(&a.off));
    let made = mesh(&seen, (turn * Vec3::X, turn * Vec3::Y), &stage);
    if let Some(mut m) = drawn.and_then(|d| meshes.get_mut(&d.0)) {
        *m = made;
    } else {
        commands.entity(veil).insert(Mesh3d(meshes.add(made)));
    }
    shown.set_if_neq(Visibility::Inherited);
}

/// The puffs' squares across the view's `right` and `up`, in the order given.
fn mesh(seen: &[Seen], (right, up): (Vec3, Vec3), stage: &Stage) -> Mesh {
    let (mut positions, mut colours, mut uvs) = (Vec::new(), Vec::new(), Vec::new());
    let mut indices = Vec::new();
    for (first, s) in (0..).step_by(4).zip(seen) {
        let [wide, high] = s.sides.map(f32_of);
        let middle = stage.point(s.middle);
        for [u, v] in [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0_f32]] {
            positions.push((middle + right * (u * wide) + up * (v * high)).to_array());
            uvs.push([0.5 + 0.5 * u, 0.5 - 0.5 * v]);
            colours.push([s.paint.red, s.paint.green, s.paint.blue, f32_of(s.hides)]);
        }
        indices.extend([0_u32, 1, 2, 0, 2, 3].map(|k| k.saturating_add(first)));
    }
    let normals = vec![[0.0, 1.0, 0.0]; positions.len()];
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
        .with_inserted_indices(Indices::U32(indices))
}

/// A Gaussian's picture out to [`REACH`] of its widths: white, and as opaque as it is thick, down to nothing at the edge.
fn picture() -> Image {
    let middle = 0.5 * f64::from(TEXELS);
    let edge = libm::exp(-0.5 * REACH * REACH);
    let place = |k: u32| (f64::from(k) + 0.5 - middle) / middle * REACH;
    let texel = |(i, j): (u32, u32)| {
        let (x, y) = (place(i), place(j));
        let thick = ((libm::exp(-0.5 * (x * x + y * y)) - edge) / (1.0 - edge)).max(0.0);
        let [.., alpha] = Srgba::new(1.0, 1.0, 1.0, f32_of(thick)).to_u8_array();
        [255, 255, 255, alpha]
    };
    let texels = (0..TEXELS).flat_map(|j| (0..TEXELS).map(move |i| (i, j)));
    Image::new(
        Extent3d { width: TEXELS, height: TEXELS, depth_or_array_layers: 1 },
        TextureDimension::D2,
        texels.flat_map(texel).collect(),
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::default(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A puff 2 m wide and 1 m high whose middle hides a tenth a metre: from the side its light goes `2 √τ` m through it and 39 % is
    /// gone, from above `√τ` m and 22 %. A puff all round the eye hides only what is ahead of it.
    #[test]
    fn a_puff_hides_by_the_way_it_is_looked_through() {
        let puff = Wisp { at: DVec3::ZERO, goes: DVec3::ZERO, wide: [2.0, 1.0], hides: 0.1, paint: DUST };
        let from = |eye: DVec3| puff.from(eye, Moment::default()).map_or((0.0, [0.0; 2]), |s| (s.hides, s.sides));
        let (side, [wide, high]) = from(DVec3::X * 50.0);
        assert!((side - 0.394).abs() < 1e-3 && (wide / high - 2.0).abs() < 1e-9, "{side} {wide} {high}");
        let (above, [wide, high]) = from(DVec3::Y * 50.0);
        assert!((above - 0.222).abs() < 1e-3 && (wide - high).abs() < 1e-9, "{above} {wide} {high}");
        // 0.2 m into its 2: a tenth of that lies ahead.
        assert!((from(DVec3::X * 0.2).0 - 0.1 * side).abs() < 1e-3);
    }
}
