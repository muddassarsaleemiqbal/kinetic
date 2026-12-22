//! Bench 1's chart: the chosen soil's pressure against its plate's sinkage and its shear against its plate's travel, as
//! measured so far, each beside the curve its law draws by hand (Bekker's; Janosi and Hanamoto's). `Tab` picks the
//! next soil.

use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use bevy::text::FontSize;
use kn_shell::draw::f32_of;
use kn_stress::terrain::Trace;

use crate::sim::Lab;

mod raster;
#[cfg(test)]
mod tests;

use raster::{Curve, SIZE, picture, reach, share, ticks};

/// Charts shown at once: one soil's.
const SHOWN: usize = 2;
/// Tick labels an axis has room for.
const TICKS: usize = 6;
/// Beside and under a picture, for its labels, pixels.
const LEFT: f32 = 46.0;
const UNDER: f32 = 20.0;
/// What is measured, blue, and the law by hand, orange: slots 1 and 2 of a palette told apart by the colour-blind on
/// this surface.
const MEASURED: [u8; 3] = [0x33, 0x8c, 0xed];
const BY_HAND: [u8; 3] = [0xe7, 0x66, 0x24];
const INK: Color = Color::srgb(0.937, 0.937, 0.937);
const QUIET: Color = Color::srgb(0.612, 0.612, 0.612);

/// Which soil's curves are shown, and what they were last drawn from.
#[derive(Resource, Default)]
pub(crate) struct Chart {
    pick: usize,
    drawn: Option<(usize, usize)>,
}

/// The chart's panel.
#[derive(Component)]
pub(crate) struct Panel;

/// One of its parts.
#[derive(Component, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Part {
    /// The chart's own title.
    Title,
    /// What a plot shows.
    Caption(usize),
    /// A plot's picture.
    Picture(usize),
    /// A tick's label under a plot, and beside it.
    Across(usize, usize),
    Up(usize, usize),
}

/// The curves shown at `pick` of `traces`: a plate pressed and a plate sheared on each soil in turn.
fn shown(traces: &[Trace], pick: usize) -> &[Trace] {
    traces.chunks(SHOWN).nth(pick).unwrap_or_default()
}

/// A tick's label, no longer than it needs.
fn label(t: f64) -> String {
    if t >= 10.0 || t.fract().abs() < 1e-9 { format!("{t:.0}") } else { format!("{t:.1}") }
}

fn words(size: f32, ink: Color) -> (Text, TextFont, TextColor) {
    (Text::new(""), TextFont { font_size: FontSize::Px(size), ..default() }, TextColor(ink))
}

pub(crate) fn spawn(mut commands: Commands) {
    let [wide, high] = SIZE.map(f32::from);
    let free = || Node { position_type: PositionType::Absolute, ..default() };
    let key = |p: &mut ChildSpawnerCommands<'_>, [r, g, b]: [u8; 3], name: &str| {
        let line = Node { width: px(16.0), height: px(3.0), margin: UiRect::horizontal(px(6.0)), ..default() };
        p.spawn((line, BackgroundColor(Color::srgb_u8(r, g, b))));
        let (_, font, ink) = words(12.0, QUIET);
        p.spawn((Text::new(name), font, ink));
    };
    let root = Node {
        position_type: PositionType::Absolute,
        flex_direction: FlexDirection::Column,
        bottom: px(8.0),
        left: px(8.0),
        padding: UiRect::all(px(8.0)),
        row_gap: px(4.0),
        ..default()
    };
    commands.spawn((Panel, root, BackgroundColor(Color::srgb_u8(0x19, 0x19, 0x19)), Visibility::Hidden)).with_children(
        |p| {
            p.spawn(Node { align_items: AlignItems::Center, ..default() }).with_children(|p| {
                p.spawn((Part::Title, words(14.0, INK)));
                key(p, MEASURED, "measured");
                key(p, BY_HAND, "by hand");
            });
            for n in 0..SHOWN {
                p.spawn((Part::Caption(n), words(12.0, QUIET)));
                let plot = Node { width: px(LEFT + wide + 14.0), height: px(high + UNDER), ..default() };
                p.spawn(plot).with_children(|p| {
                    let place = Node { left: px(LEFT), width: px(wide), height: px(high), ..free() };
                    p.spawn((Part::Picture(n), ImageNode::default(), place));
                    for k in 0..TICKS {
                        p.spawn((Part::Across(n, k), words(11.0, QUIET), Node { top: px(high + 3.0), ..free() }));
                        p.spawn((Part::Up(n, k), words(11.0, QUIET), free()));
                    }
                });
            }
        },
    );
}

/// `Tab` picks the next soil; the chart is drawn again when its curves have grown, and is hidden on a bench that has
/// none.
pub(crate) fn refresh(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    mut chart: ResMut<Chart>,
    mut images: ResMut<Assets<Image>>,
    mut panel: Query<&mut Visibility, With<Panel>>,
    mut texts: Query<(&Part, &mut Text, &mut Node)>,
    mut pictures: Query<(&Part, &mut ImageNode)>,
) {
    let traces = lab.site.traces();
    for mut v in &mut panel {
        v.set_if_neq(if traces.is_empty() { Visibility::Hidden } else { Visibility::Inherited });
    }
    if traces.is_empty() {
        return;
    }
    if keys.just_pressed(KeyCode::Tab) {
        chart.pick += 1;
    }
    chart.pick %= traces.len().div_ceil(SHOWN);
    let now = shown(&traces, chart.pick);
    let state = (chart.pick, now.iter().map(|t| t.measured.len()).sum());
    if chart.drawn == Some(state) {
        return;
    }
    chart.drawn = Some(state);
    let reaches: Vec<[f64; 2]> = now.iter().map(|t| reach(&[&t.measured, &t.by_hand])).collect();
    for (part, mut text, mut node) in &mut texts {
        text.0 = write(*part, now, &reaches, &mut node);
    }
    for (part, mut node) in &mut pictures {
        let Part::Picture(n) = *part else { continue };
        let Some((trace, reach)) = now.get(n).zip(reaches.get(n)) else { continue };
        let curves = [
            Curve { points: &trace.by_hand, rgb: BY_HAND, half: 1.0 },
            Curve { points: &trace.measured, rgb: MEASURED, half: 1.0 },
        ];
        images.remove(&node.image);
        node.image = images.add(image(picture(&curves, *reach)));
    }
}

/// What a `part` says of the traces `now`, a tick's label put where its value lies.
fn write(part: Part, now: &[Trace], reaches: &[[f64; 2]], node: &mut Node) -> String {
    let [wide, high] = SIZE.map(f32::from);
    let tick = |n: usize, k: usize, axis: usize| {
        let reach = reaches.get(n)?.get(axis).copied()?;
        let t = ticks(reach).get(k).copied()?;
        Some((label(t), f32_of(share(t, reach))))
    };
    match part {
        Part::Title => {
            let soil = now.first().and_then(|t| t.name.split(' ').next()).unwrap_or_default();
            format!("{soil} (Tab: next soil)  ")
        }
        Part::Caption(n) => {
            now.get(n).map(|t| format!("{}: {} against {}", t.name, t.axes[1], t.axes[0])).unwrap_or_default()
        }
        Part::Across(n, k) => tick(n, k, 0).map_or_else(String::new, |(text, s)| {
            node.left = px(LEFT + s * wide - 4.0);
            text
        }),
        Part::Up(n, k) => tick(n, k, 1).map_or_else(String::new, |(text, s)| {
            node.top = px((1.0 - s) * high - 7.0);
            text
        }),
        Part::Picture(_) => String::new(),
    }
}

/// A picture's pixels as the renderer takes them.
fn image(pixels: Vec<u8>) -> Image {
    let [width, height] = SIZE.map(u32::from);
    let size = Extent3d { width, height, depth_or_array_layers: 1 };
    Image::new(size, TextureDimension::D2, pixels, TextureFormat::Rgba8UnormSrgb, RenderAssetUsages::RENDER_WORLD)
}
