//! Each gauge's printed legend (its quantity and full scale), drawn as text at the dial's place on the screen,
//! and the plain spelling of units the interface's font cannot draw.

use bevy::prelude::*;
use bevy::text::FontSize;

use super::bench::Lab;
use super::look::Drawn;
use crate::labs::camera::Flyer;

/// A gauge's legend.
#[derive(Component)]
pub(super) struct Legend {
    pub(super) bench: usize,
    pub(super) gauge: usize,
    /// Its width on screen, roughly, in pixels: 6.6 a character at 11 px.
    width: f32,
}

/// A legend's text.
pub(super) fn spawn(commands: &mut Commands, bench: usize, gauge: usize, text: &str) {
    commands.spawn((
        Drawn,
        Legend {
            bench,
            gauge,
            width: 6.6 * f32::from(u16::try_from(text.lines().map(str::len).max().unwrap_or(0)).unwrap_or(0)) + 6.0,
        },
        Text::new(text),
        TextFont { font_size: FontSize::Px(11.0), ..default() },
        TextColor(Color::srgb(0.95, 0.95, 0.92)),
        BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.6)),
        Node { position_type: PositionType::Absolute, padding: UiRect::axes(px(3.0), px(1.0)), ..default() },
        Visibility::Hidden,
    ));
}

/// Puts each legend under its dial, or a row lower, while the dial is near and in view and its legend clear of the
/// ones before it (dials close together seen from afar would print their legends over each other).
pub(super) fn place(
    lab: Res<Lab>,
    camera: Query<(&Camera, &GlobalTransform), With<Flyer>>,
    mut legends: Query<(Entity, &Legend, &mut Node, &mut Visibility)>,
) {
    let Ok((cam, at)) = camera.single() else { return };
    let mut wanted: Vec<(usize, u16, Entity, f32, f32, f32)> = Vec::new();
    for (e, l, _, mut vis) in &mut legends {
        *vis = Visibility::Hidden;
        let Some(g) = lab.benches.get(l.bench).and_then(|b| b.gauges.get(l.gauge)) else { continue };
        let below = (g.at - kn_math::DVec3::Y * (g.radius * 1.25)).as_vec3();
        if at.translation().distance(below) >= 8.0 {
            continue;
        }
        if let Ok(p) = cam.world_to_viewport(at, below) {
            wanted.push((l.bench, g.index, e, p.x - l.width / 2.0, p.y, l.width));
        }
    }
    wanted.sort_by_key(|w| (w.0, w.1));
    let mut shown: Vec<(f32, f32, f32)> = Vec::new();
    for (_, _, e, left, below, width) in wanted {
        // Under its gauge, or one row lower when a neighbour's legend is already there.
        let clear =
            |top: f32| shown.iter().all(|&(l, t, w)| left + width < l || l + w < left || (top - t).abs() > HEIGHT);
        let Some(top) = [below, below + HEIGHT + 2.0].into_iter().find(|&top| clear(top)) else { continue };
        shown.push((left, top, width));
        if let Ok((_, _, mut node, mut vis)) = legends.get_mut(e) {
            node.left = px(left);
            node.top = px(top);
            *vis = Visibility::Inherited;
        }
    }
}

/// A legend's height on screen, two lines at 11 px, in pixels.
const HEIGHT: f32 = 30.0;

/// A reading spelt in the characters the interface's font has: ohms, degrees, dots and superscripts written out.
pub(super) fn ascii(s: &str) -> String {
    let s = s.replace('Ω', " ohm").replace('·', " ").replace("°C", "C").replace('°', " deg").replace('²', "2");
    unsigned_zeros(&s.replace('³', "3"))
}

/// Drops the sign of a number that rounds to zero ("-0.00" reads "0.00"), so a value at rest does not flicker a sign.
fn unsigned_zeros(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(at) = rest.find('-') {
        let (head, tail) = rest.split_at(at);
        out.push_str(head);
        let after = tail.get(1..).unwrap_or("");
        let number: String = after.chars().take_while(|c| c.is_ascii_digit() || *c == '.').collect();
        let zero = !number.is_empty() && number.starts_with('0') && number.chars().all(|c| c == '0' || c == '.');
        if !zero {
            out.push('-');
        }
        rest = after;
    }
    out.push_str(rest);
    out
}
