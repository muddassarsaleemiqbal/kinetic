//! The budget panel (F3): the scene, the damage and wear crates' average and worst frame against its budget
//! (`damage-wear.md` §5.2) in green or red, the physics' and networks' share, what has happened in the scene, the last
//! calendar skip and the last determinism check.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_stress::damage::Count;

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

/// What happened, the counts that are not nought.
fn happened(c: &Count) -> String {
    let counts = [
        ("burning", c.burning),
        ("broken", c.broken),
        ("leaking", c.leaking),
        ("runaway", c.runaway),
        ("faded", c.faded),
        ("failing", c.failing),
        ("cracked", c.cracked),
        ("fractured", c.fractured),
        ("crushed", c.crushed),
        ("fuses", c.fuses),
        ("dented", c.dented),
        ("buckled", c.buckled),
        ("fallen", c.fallen),
    ];
    let parts: Vec<String> = counts.iter().filter(|(_, n)| *n > 0).map(|(w, n)| format!("{w} {n}")).collect();
    if parts.is_empty() { "nothing has happened yet".to_owned() } else { parts.join(", ") }
}

/// The scale's budget for the average, ms.
fn allowed(lab: &Lab) -> f64 {
    let b = lab.kind.budget();
    match lab.scale {
        1 => b.average,
        2 => b.scaled[0],
        4 => b.scaled[1],
        _ => b.scaled[2],
    }
}

/// The panel's lines.
fn lines(lab: &Lab) -> Vec<(String, Color)> {
    let frames = &lab.frames;
    let [damage, worst] = avg_worst(frames.iter().map(|f| f.damage));
    let [physics, _] = avg_worst(frames.iter().map(|f| f.physics));
    let [networks, _] = avg_worst(frames.iter().map(|f| f.networks));
    let budget = lab.kind.budget();
    let (average, most) = (allowed(lab), budget.worst);
    let tone = |pass: bool| if pass { GREEN } else { RED };
    let world = lab.scene.world();
    let mut out = vec![
        (
            format!(
                "{} x{}: {} bodies, {:.0} s ({} frames)\n",
                lab.kind.name(),
                lab.scale,
                world.bodies().count(),
                lab.scene.now().value(),
                frames.len()
            ),
            PLAIN,
        ),
        (format!("damage average {damage:.3} ms (allowed {average})\n"), tone(damage <= average)),
    ];
    // The worst frame's budget is set at x1 only.
    if lab.scale == 1 {
        out.push((format!("damage worst   {worst:.3} ms (allowed {most})\n"), tone(worst <= most)));
    } else {
        out.push((format!("damage worst   {worst:.3} ms\n"), PLAIN));
    }
    out.push((format!("physics {physics:.3} ms, networks {networks:.3} ms\n"), PLAIN));
    out.push((format!("{}\n", happened(&lab.scene.count())), PLAIN));
    if let Some((took, days)) = lab.skipped {
        out.push((format!("skipped {days:.0} days in {took:.1} ms\n"), PLAIN));
    }
    if let Some((kind, scale, [one, ten])) = lab.checked {
        let same = one.is_some() && one == ten;
        let text = format!("{} x{scale}: hash on 1 thread {one:x?}, on 10 {ten:x?}\n", kind.name());
        out.push((text, tone(same)));
    }
    out.push(("Tab scene  [ ] scale  R rebuild  T 30 days  Y year  H check  F3 panel".to_owned(), PLAIN));
    out
}

/// Rewrites the panel from the last frames; F3 shows and hides it.
pub(crate) fn refresh(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    mut panel: Query<&mut Visibility, With<Panel>>,
    mut spans: Query<(&PanelLine, &mut TextSpan, &mut TextColor)>,
) {
    if keys.just_pressed(KeyCode::F3) {
        for mut v in &mut panel {
            *v = if *v == Visibility::Hidden { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
    let out = lines(&lab);
    for (line, mut span, mut colour) in &mut spans {
        let (text, c) = out.get(line.0).cloned().unwrap_or_default();
        span.0 = kn_shell::text::ascii(&text);
        colour.0 = c;
    }
}
