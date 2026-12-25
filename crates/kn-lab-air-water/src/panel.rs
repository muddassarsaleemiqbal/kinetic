//! The panel (F3): on benches 1 to 5 the bench's own readouts ([`crate::readouts`]); on bench 6 the scene, the air and
//! water's own time over the last frames against its budget (`air-water.md` §5.2) in green or red, the physics' and the
//! re-split's time, the sea, and what the craft did; and the keys.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_stress::air_water::{AirWaterScene, Scene};

use crate::gpu;
use crate::readouts;
use crate::rig::Rig;
use crate::sim::Lab;

/// Lines the panel holds.
const LINES: usize = 14;
pub(crate) const GREEN: Color = Color::srgb(0.45, 0.95, 0.45);
pub(crate) const RED: Color = Color::srgb(1.0, 0.4, 0.35);
pub(crate) const PLAIN: Color = Color::srgb(0.95, 0.95, 0.9);

/// The panel.
#[derive(Component)]
pub(crate) struct Panel;

/// One of its lines.
#[derive(Component)]
pub(crate) struct PanelLine(usize);

pub(crate) fn spawn(mut commands: Commands) {
    commands
        .spawn((
            Panel,
            Text::new(""),
            TextFont { font_size: FontSize::Px(14.0), ..default() },
            TextColor(PLAIN),
            BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.88)),
            Node {
                position_type: PositionType::Absolute,
                top: px(8.0),
                right: px(8.0),
                max_width: percent(82.0),
                padding: UiRect::all(px(6.0)),
                ..default()
            },
        ))
        .with_children(|p| {
            for i in 0..LINES {
                p.spawn((
                    PanelLine(i),
                    TextSpan::new(""),
                    TextFont { font_size: FontSize::Px(14.0), ..default() },
                    TextColor(PLAIN),
                ));
            }
        });
}

/// Average and worst of `xs`.
fn avg_worst(xs: impl Iterator<Item = f64> + Clone) -> [f64; 2] {
    let n = xs.clone().count().max(1);
    let sum: f64 = xs.clone().sum();
    [sum / f64::from(u32::try_from(n).unwrap_or(u32::MAX)), xs.fold(0.0, kn_math::det::max)]
}

/// A line in green within `allowed` and red past it.
fn against(what: &str, (value, allowed): (f64, Option<f64>)) -> (String, Color) {
    match allowed {
        Some(limit) => {
            let colour = if value <= limit { GREEN } else { RED };
            (format!("{what} {value:.2} ms (budget {limit:.2})\n"), colour)
        }
        None => (format!("{what} {value:.2} ms\n"), PLAIN),
    }
}

/// Bench 6's lines.
fn scene_lines(lab: &Lab, scene: &Scene) -> Vec<(String, Color)> {
    let frames = &lab.frames;
    let budget = lab.kind.budget();
    let [water, worst] = avg_worst(frames.iter().map(|f| f.water));
    let [physics, _] = avg_worst(frames.iter().map(|f| f.physics));
    let [_, edit] = avg_worst(frames.iter().map(|f| f.edit));
    let allowed = match lab.scale {
        1 => Some(budget.average),
        2 => budget.scaled.first().copied(),
        4 => budget.scaled.get(1).copied(),
        8 => budget.scaled.get(2).copied(),
        _ => None,
    };
    let bodies = scene.world().bodies().count();
    let mut out: Vec<(String, Color)> =
        vec![(format!("{} x{}: {bodies} bodies ({} frames)\n", lab.kind.name(), lab.scale, frames.len()), PLAIN)];
    if frames.is_empty() {
        out.push(("air and water: no frames timed yet\n".to_owned(), PLAIN));
    } else {
        out.push(against("air and water, average", (water, allowed)));
        out.push(against("air and water, worst frame", (worst, (lab.scale == 1).then_some(budget.worst))));
        out.push((format!("physics {physics:.2} ms, re-split {edit:.2} ms at worst\n"), PLAIN));
    }
    let height = scene.significant_height().value();
    if scene.sea().is_some() {
        out.push((format!("sea: significant wave height {height:.2} m (G checks it on the graphics card)\n"), PLAIN));
    }
    if let Some((at, found)) = &lab.parity {
        out.push(match found {
            Ok(gap) => {
                let (height, shift) = (1e6 * gap.height, 1e6 * gap.shift);
                let text = format!("at {at:.1} s the card's sea is within {height:.1} um up, {shift:.1} um across\n");
                (text, if gap.height.max(gap.shift) <= gpu::ALLOWED { GREEN } else { RED })
            }
            Err(e) => (format!("the card's sea: {e}\n"), RED),
        });
    }
    let tally = scene.tally();
    out.push((
        format!(
            "craft: mean speed ahead {:.2} m/s, water aboard {:.1} m3, awash, down or stopped {}\n",
            tally.speed, tally.flooded, tally.awash
        ),
        PLAIN,
    ));
    out.push(("the budget is for the Mac at High; this machine's time is shown as it is\n".to_owned(), PLAIN));
    out
}

/// Rewrites the panel from the bench and the last frames; F3 shows and hides it.
pub(crate) fn refresh(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    mut panel: Query<&mut Visibility, With<Panel>>,
    mut lines: Query<(&PanelLine, &mut TextSpan, &mut TextColor)>,
) {
    if keys.just_pressed(KeyCode::F3) {
        for mut v in &mut panel {
            *v = if *v == Visibility::Hidden { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
    let mut out = match &lab.rig {
        Rig::Scene(scene) => scene_lines(&lab, scene),
        rig => readouts::lines(rig, lab.wind),
    };
    let own = match lab.bench {
        1 => "[ ] wind  ",
        6 => "[ ] scale  ",
        _ => "",
    };
    out.push((format!("1-6 bench  Tab station  {own}R again  Space hold  F3 panel"), PLAIN));
    for (line, mut span, mut colour) in &mut lines {
        let (text, c) = out.get(line.0).cloned().unwrap_or_default();
        span.0 = kn_shell::text::ascii(&text);
        colour.0 = c;
    }
}

#[cfg(test)]
mod tests {
    use kn_stress::air_water::AirWaterKind;

    use super::{LINES, RED};
    use crate::readouts;
    use crate::rig::{Rig, STATIONS};

    /// Every bench's lines fit the panel with the keys under them, the helicopter's too, which has the most, and one more
    /// once its blades have struck something: in ice, over snow and over water its last ones and the keys were cut off.
    #[test]
    fn every_benchs_lines_fit_the_panel() {
        for (bench, stations) in (1..=5).zip(STATIONS) {
            for station in 0..stations {
                let mut rig = Rig::build((bench, station), 25.0, (AirWaterKind::Aircraft, 1));
                rig.frame();
                let lines = readouts::lines(&rig, 25.0);
                let struck = usize::from(matches!(rig, Rig::Helipad(_)));
                assert!(lines.len() + struck + 1 <= LINES, "bench {bench}, station {station}: {} lines", lines.len());
                assert_ne!(lines[0].1, RED);
            }
        }
    }
}
