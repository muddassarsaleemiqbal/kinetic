//! The ground as a height field read from the terrain's own surface (solid and loose, `World::surface`) over the
//! square round the bench's bodies and the ground it has made (`extent`), as the machines press and cut it
//! ([`kn_shell::land`]); coloured by the soil at its top, its wetness, its height or the pressure it remembers
//! (`V`).

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::draw::f32_of;
use kn_shell::land::{Land, Look, Point};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, World as Ground};
use kn_units::Meters;

use crate::extent;
use crate::palette;
use crate::sim::Lab;
use crate::water;

/// How far round a body or a parcel in flight the ground it works moves, m.
const BESIDE: f64 = 0.75;

/// What the ground is coloured by.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Shade {
    /// The soil at its top: the loose soil lying on it, or the bank's layer at the depth it has been cut to.
    #[default]
    Soil,
    /// Its wetness, dry tan through slate to saturated deep blue.
    Wetness,
    /// Its height over the square, low dark to high light.
    Height,
    /// The greatest pressure it remembers, pale where nothing has pressed it.
    Pressed,
}

impl Shade {
    const fn next(self) -> Self {
        match self {
            Self::Soil => Self::Wetness,
            Self::Wetness => Self::Height,
            Self::Height => Self::Pressed,
            Self::Pressed => Self::Soil,
        }
    }

    /// Its name, for the panel.
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Soil => "soil",
            Self::Wetness => "wetness",
            Self::Height => "height",
            Self::Pressed => "the pressure it remembers",
        }
    }
}

/// The ground's look: its shading, and the point it is drawn round.
#[derive(Resource, Default)]
pub(crate) struct GroundLook {
    pub(crate) shade: Shade,
    /// The point the ground is drawn round where the bench spans more than is drawn: the machine the camera follows,
    /// or the ground the camera looks at (`follow::carry`).
    pub(crate) focus: [f64; 2],
    /// `V` was pressed since.
    turned: bool,
    /// The least and the greatest height drawn, that [`Shade::Height`] colours it between, since `V` was pressed.
    range: Option<(f64, f64)>,
}

/// The soil at the top of `cell`: the loose kind with the most ticks lying on it, or the bank's layer at the depth
/// it has been cut to; `None` on bedrock.
pub(crate) fn top_soil(ground: &Ground, cell: CellPos) -> Option<SoilKind> {
    let loose = ground.loose_ticks(cell);
    let most = SoilKind::ALL.iter().zip(loose).filter(|(_, t)| *t > 0).max_by_key(|(_, t)| *t);
    if let Some((kind, _)) = most {
        return Some(*kind);
    }
    ground.kind_at(cell, ground.solid_units(cell))
}

/// Brings the ground up to date after a beat.
pub(crate) fn follow(lab: Res<Lab>, look: ResMut<GroundLook>, land: Land) {
    show(&lab, look, land, Look::Beat);
}

/// Draws what of the ground is not drawn yet, or all of it when `V` changed its shading.
pub(crate) fn draw(lab: Res<Lab>, mut look: ResMut<GroundLook>, land: Land) {
    let all = core::mem::take(&mut look.turned);
    show(&lab, look, land, if all { Look::All } else { Look::Missing });
}

fn show(lab: &Lab, mut look: ResMut<GroundLook>, mut land: Land, what: Look) {
    if !lab.drawn {
        return;
    }
    let world = &lab.site.world;
    let ground = lab.site.terrain().world();
    let (window, quads) = extent::window(&lab.site, extent::round(lab.bench), look.focus);
    let [west, north] = window.middle.map(|m| m - 0.5 * window.side);
    let bodies = world.bodies().filter_map(|b| {
        let shape = world.shape(b).filter(|s| s.volume().value() < 1e6)?;
        let p = world.pose(b)?.position;
        Some(([p.x, p.z], shape.local_half_extents().length() + BESIDE))
    });
    let flying = ground.parcels().iter().map(|p| {
        let [x, _, z] = p.position.map(Meters::value);
        ([x, z], BESIDE)
    });
    let run = lab.site.drainage();
    let running = run.into_iter().flat_map(|_| water::running(ground));
    let near: Vec<([f64; 2], f64)> = bodies.chain(flying).chain(running).collect();
    let cell = |x: f64, z: f64| CellPos::under(Meters::new(x), Meters::new(z));
    if look.shade != Shade::Height || what == Look::All {
        look.range = None;
    }
    if look.shade == Shade::Height && look.range.is_none() {
        let lattice = (0..=quads).flat_map(|i| (0..=quads).map(move |j| [i, j].map(|k| window.quad * f64::from(k))));
        let heights = lattice.map(|[x, z]| ground.surface(cell(west + x, north + z)));
        look.range = Some(heights.fold((f64::MAX, f64::MIN), |(l, h), y| (l.min(y), h.max(y))));
    }
    let (low, high) = look.range.unwrap_or_default();
    let shade = look.shade;
    let place = (window, DVec3::ZERO);
    let soil = |x: f64, z: f64| {
        let cell = cell(x, z);
        let y = ground.surface(cell);
        let colour = palette::vertex(match shade {
            Shade::Soil => top_soil(ground, cell).map_or(palette::ROCK, palette::soil),
            Shade::Wetness => palette::wetness(ground.moisture(cell)),
            Shade::Height => palette::height(f32_of(((y - low) / (high - low).max(1e-3)).clamp(0.0, 1.0))),
            Shade::Pressed => palette::pressed(ground.preconsolidation(cell).value()),
        });
        Point { high: y, colour }
    };
    match run {
        Some(run) => {
            land.show_wet(0, place, &near, what, (soil, |x, z| water::at(ground, run, window.quad, [x, z])));
        }
        None => land.show(0, place, &near, what, soil),
    }
}

/// `V` changes the shading.
pub(crate) fn shade(keys: Res<ButtonInput<KeyCode>>, mut look: ResMut<GroundLook>) {
    if keys.just_pressed(KeyCode::KeyV) {
        look.shade = look.shade.next();
        look.turned = true;
    }
}
