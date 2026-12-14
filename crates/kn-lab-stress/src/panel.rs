//! The budget panel (F3): the scene, each of its budget lines (plan, section 17.3) over the last frames in green or
//! red, the frame's time by solver, and what has happened in the scene.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_stress::bench::{Measure, verdict};

use crate::sim::Lab;

/// Lines the panel holds.
const LINES: usize = 10;
const GREEN: Color = Color::srgb(0.45, 0.95, 0.45);
const RED: Color = Color::srgb(1.0, 0.4, 0.35);
const PLAIN: Color = Color::srgb(0.95, 0.95, 0.9);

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
            // Nearly opaque: at 60 % the red lines could not be read over the bright mast of scene G.
            BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.88)),
            Node {
                position_type: PositionType::Absolute,
                top: px(8.0),
                right: px(8.0),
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

/// Rewrites the panel from the last frames; F3 shows and hides it.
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
    let frames = &lab.frames;
    let info = lab.scene.info();
    let stages = lab.scene.stages();
    let (nodes, elements) = stages.iter().fold((0_usize, 0_usize), |(n, e), s| {
        let (sn, se) = s.network_size();
        (n + sn, e + se)
    });
    let hitches: Vec<f64> = frames.iter().filter(|f| f.event).map(|f| f.total).collect();
    let m = Measure {
        frame_ms: avg_worst(frames.iter().map(|f| f.total)),
        network_step_ms: avg_worst(frames.iter().map(|f| f.network_step)),
        world_step_ms: avg_worst(frames.iter().map(|f| f.world_step)),
        hitch_ms: (!hitches.is_empty()).then(|| hitches.iter().copied().fold(0.0, kn_math::det::max)),
        ..Measure::default()
    };
    let split = [0, 1, 2, 3].map(|k| avg_worst(frames.iter().map(|f| f.split.get(k).copied().unwrap_or(0.0)))[0]);
    let mut out: Vec<(String, Color)> = vec![(
        format!(
            "{} x{}: {} bodies, {} joints, {nodes} nodes, {elements} elements ({} frames)\n",
            lab.kind.name(),
            lab.scale,
            info.bodies,
            info.joints,
            frames.len()
        ),
        PLAIN,
    )];
    for line in verdict(lab.kind, &m) {
        let colour = if line.pass { GREEN } else { RED };
        out.push((format!("{:<20} {}\n", line.what, line.describe()), colour));
    }
    out.push((
        format!(
            "by solver: physics {:.3}, networks {:.3}, coupling {:.3}, controls {:.3} ms\n",
            split[0], split[1], split[2], split[3]
        ),
        PLAIN,
    ));
    let (faults, fails, unconverged) = stages.iter().fold((0_u64, 0_u32, 0_u32), |(wf, f, u), s| {
        let (sf, su) = s.solve_faults();
        (wf + s.world.faults(), f + sf, u + su)
    });
    out.push((format!("faults {faults}, solves failed {fails}, unconverged {unconverged}\n"), PLAIN));
    out.push((format!("{}\n", lab.scene.status()), PLAIN));
    out.push(("1-9 scene  [ ] scale  R rebuild  F3 panel".to_owned(), PLAIN));
    for (line, mut span, mut colour) in &mut lines {
        let (text, c) = out.get(line.0).cloned().unwrap_or_default();
        span.0 = text;
        colour.0 = c;
    }
}
