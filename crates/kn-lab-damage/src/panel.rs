//! The budget panel (F3): the scene, the damage and wear crates' average and worst frame against its budget
//! (`damage-wear.md` §5.2) in green or red, the physics' and networks' share, what has happened in the scene, the last
//! calendar skip and the last determinism check.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_impact::Pane;
use kn_stress::damage::{Count, CrashRig, Fighting, FireBay, Scene};

use crate::sim::{Lab, Rig};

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

/// Bench 6's lines.
fn scene_lines(lab: &Lab, scene: &Scene) -> Vec<(String, Color)> {
    let frames = &lab.frames;
    let [damage, worst] = avg_worst(frames.iter().map(|f| f.damage));
    let [physics, _] = avg_worst(frames.iter().map(|f| f.physics));
    let [networks, _] = avg_worst(frames.iter().map(|f| f.networks));
    let budget = lab.kind.budget();
    let (average, most) = (allowed(lab), budget.worst);
    let tone = |pass: bool| if pass { GREEN } else { RED };
    let world = scene.world();
    let mut out = vec![
        (
            format!(
                "{} x{}: {} bodies, {:.0} s ({} frames)\n",
                lab.kind.name(),
                lab.scale,
                world.bodies().count(),
                scene.now().value(),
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
    out.push((format!("{}\n", happened(&scene.count())), PLAIN));
    if let Some((took, days)) = lab.skipped {
        out.push((format!("skipped {days:.0} days in {took:.1} ms\n"), PLAIN));
    }
    if let Some((kind, scale, [one, ten])) = lab.checked {
        let same = one.is_some() && one == ten;
        let text = format!("{} x{scale}: hash on 1 thread {one:x?}, on 10 {ten:x?}\n", kind.name());
        out.push((text, tone(same)));
    }
    out.push(("2 crash  5 fire  Tab scene  [ ] scale  R rebuild  T 30 days  Y year  H check  F3".to_owned(), PLAIN));
    out
}

/// Bench 2's lines.
fn crash_lines(lab: &Lab, rig: &CrashRig) -> Vec<(String, Color)> {
    let mut out =
        vec![(format!("Bench 2, crash rig: a 1500 kg car into a rigid wall at {:.0} km/h\n", rig.speed), PLAIN)];
    if let Some(i) = rig.impact() {
        let stop = if i.bottomed { ", to its stop" } else { "" };
        out.push((format!("speed now {:.1} km/h\n", i.speed), PLAIN));
        out.push((format!("front folded {:.0} mm{stop}, its tubes took {:.1} kJ\n", i.crushed * 1e3, i.work), PLAIN));
        let screen = match i.windscreen {
            Pane::Intact => "whole".to_owned(),
            Pane::Diced => "diced".to_owned(),
            Pane::Cracked { density } => format!("cracked over {:.0} %", density * 100.0),
            Pane::Torn { hole } => format!("torn, a {:.0} cm2 breach", hole * 1e4),
        };
        let yes = |b: bool| if b { "yes" } else { "no" };
        out.push((format!("radiator holed {}, fuse blown {}\n", yes(i.radiator), yes(i.fuse)), PLAIN));
        out.push((format!("windscreen {screen}; side windows diced {}\n", i.sides), PLAIN));
        out.push((format!("bonnet's deepest dent {:.0} mm\n", i.dent), PLAIN));
    }
    let [frame, _] = avg_worst(lab.frames.iter().map(|f| f.physics));
    out.push((format!("frame {frame:.3} ms\n"), PLAIN));
    out.push(("5 fire bay  6 monsters  [ ] speed  R again  F3 panel".to_owned(), PLAIN));
    out
}

/// Bench 5's lines.
fn fire_lines(lab: &Lab, bay: &FireBay) -> Vec<(String, Color)> {
    let r = bay.reading();
    let [frame, worst] = avg_worst(lab.frames.iter().map(|f| f.physics));
    let fighting = match bay.fighting {
        Fighting::None => "not fought",
        Fighting::Powder => "powder on it",
        Fighting::Carbon => "room flooded with CO2",
        Fighting::Foam => "foam over the pool",
    };
    let fire = if r.burning { format!("burning, {:.2} MW", r.heat) } else { "out".to_owned() };
    vec![
        ("Bench 5, fire bay: 1 m2 diesel pool under a loaded portal, 120 m3 room\n".to_owned(), PLAIN),
        (format!("fire {fire}, {fighting}; oxygen {:.1} %\n", r.oxygen * 100.0), PLAIN),
        (format!("hottest steel holding {:.0} C, keeps {:.0} % of its yield\n", r.steel, r.strength * 100.0), PLAIN),
        (format!("welds broken {}, block dropped {:.0} mm, hose split {}\n", r.broken, r.sag, r.leaking), PLAIN),
        (format!("frame {frame:.3} ms, worst {worst:.3} ms\n"), PLAIN),
        ("2 crash  6 monsters  L light  P powder (hold)  C CO2  F foam  R rebuild  F3 panel".to_owned(), PLAIN),
    ]
}

/// The panel's lines.
fn lines(lab: &Lab) -> Vec<(String, Color)> {
    match &lab.rig {
        Rig::Crash(rig) => crash_lines(lab, rig),
        Rig::Fire(bay) => fire_lines(lab, bay),
        Rig::Scene(scene) => scene_lines(lab, scene),
    }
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
