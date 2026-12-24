//! The panel (F3): the bench, the frame's time by side over the last frames, a monster scene's terrain budget in
//! green or red, whether the soil's ledger balances, and each machine's own account of its work.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_stress::terrain::benches::{Bench, Cabs, Wetness, told};
use kn_stress::terrain::{Site, TerrainKind};

use crate::arrows::Arrows;
use crate::follow::Follow;
use crate::ground::GroundLook;
use crate::sim::Lab;
use crate::{dials, levers};

/// Lines the panel holds.
const LINES: usize = 22;
/// Machines listed at most.
const MACHINES: usize = 10;
const GREEN: Color = Color::srgb(0.45, 0.95, 0.45);
const RED: Color = Color::srgb(1.0, 0.4, 0.35);
const PLAIN: Color = Color::srgb(0.95, 0.95, 0.9);

#[cfg(test)]
mod tests;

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

/// A monster scene's terrain budget at scale `k`, ms: the average, and the worst frame where §7.2 sets one (×1).
fn budget(kind: TerrainKind, k: u32) -> (f64, Option<f64>) {
    let b = kind.budget();
    match k {
        1 => (b.average, Some(b.worst)),
        2 => (b.scaled[0], None),
        4 => (b.scaled[1], None),
        _ => (b.scaled[2], None),
    }
}

/// The budget lines of bench 6 against the terrain's time, each green within it and red past it.
fn budget_lines(lab: &Lab, terrain: [f64; 2]) -> Vec<(String, Color)> {
    let Bench::Monster(kind, k) = lab.bench else { return Vec::new() };
    let (average, worst) = budget(kind, k);
    let pass = |ok: bool| if ok { GREEN } else { RED };
    let mut out =
        vec![(format!("terrain average {:.2} ms of {average:.2}\n", terrain[0]), pass(terrain[0] <= average))];
    if let Some(worst) = worst {
        out.push((format!("terrain worst   {:.2} ms of {worst:.2}\n", terrain[1]), pass(terrain[1] <= worst)));
    }
    out
}

/// The panel's word on the ground's wetness: the wetness `M` set, on a bench that builds its ground that wet, and
/// otherwise that `M` does not apply, since the bench's ground is wetted as its scene sets it (`docs/decisions.md`
/// §268).
fn wetness(bench: Bench, wet: Wetness) -> String {
    if bench.wets() { format!("{} ground", wet.name()) } else { "its own wetness (M does not apply)".to_owned() }
}

/// What has been worked: bank cut, what of it lies loose and what is packed, and what the site's design still asks.
fn worked(site: &Site) -> String {
    let ground = site.terrain().world();
    let did = ground.worked();
    let mut out = format!(
        "{:.1} m3 of bank cut, {:.1} t, {:.1} m3 lies loose, {:.1} m3 packed as fill",
        did.bank.value(),
        did.mass.value() / 1e3,
        did.loose.value(),
        did.fill.value()
    );
    if let Some(design) = site.design() {
        let [cut, fill] = design.left(ground).map(kn_units::CubicMeters::value);
        out.push_str(&format!("; to its design {cut:.0} m3 to cut, {fill:.1} to fill"));
    }
    out
}

/// Rewrites the panel from the last frames; F3 shows and hides it.
pub(crate) fn refresh(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    look: Res<GroundLook>,
    follow: Res<Follow>,
    arrows: Res<Arrows>,
    mut panel: Query<&mut Visibility, With<Panel>>,
    mut lines: Query<(&PanelLine, &mut TextSpan, &mut TextColor)>,
) {
    if keys.just_pressed(KeyCode::F3) {
        for mut v in &mut panel {
            *v = if *v == Visibility::Hidden { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
    let frames = &lab.frames;
    let total = avg_worst(frames.iter().map(|f| f.total));
    let terrain = avg_worst(frames.iter().map(|f| f.terrain));
    let [physics, ground] =
        [avg_worst(frames.iter().map(|f| f.physics))[0], avg_worst(frames.iter().map(|f| f.ground))[0]];
    let mut out: Vec<(String, Color)> = vec![
        (
            format!(
                "{}, {}, shaded by {} ({} frames)\n",
                lab.bench.title(),
                wetness(lab.bench, lab.wet),
                look.shade.name(),
                frames.len()
            ),
            PLAIN,
        ),
        (format!("frame {:.2} ms, worst {:.2}\n", total[0], total[1]), PLAIN),
        (
            format!(
                "by side: physics {physics:.2}, terrain {:.2} (the ground's own step {ground:.2}) ms\n",
                terrain[0]
            ),
            PLAIN,
        ),
    ];
    out.extend(budget_lines(&lab, terrain));
    out.push((format!("{}\n", follow.describe()), PLAIN));
    let balanced = lab.site.balanced();
    out.push((
        format!("soil ledger {}: {}\n", if balanced { "balances" } else { "does not balance" }, worked(&lab.site)),
        if balanced { PLAIN } else { RED },
    ));
    let spare = lab.site.spare();
    if spare > 0.05 {
        out.push((format!("{spare:.0} kg of soil dug or carted off and not laid back\n"), PLAIN));
    }
    if let Some((water, soil)) = lab.site.water() {
        out.push((format!("{water:.2} m3 of water on the ground, {soil:.1} kg of soil in it\n"), PLAIN));
    }
    if let Some(roots) = lab.site.rooted() {
        out.push((format!("{}\n", told(roots)), PLAIN));
    }
    if let Some(wells) = lab.site.wells() {
        let flow: f64 = wells.pumps().iter().map(|p| p.flow().value()).sum();
        let pumps = if wells.pumps().iter().any(|p| p.on) { "on" } else { "off" };
        out.push((
            format!(
                "{:.2} m3 came up out of the ground, pumps {pumps} (P), {:.1} L/s\n",
                wells.ground().came().value(),
                flow * 1e3
            ),
            PLAIN,
        ));
    }
    if let Some(cabs) = lab.cabs() {
        out.extend(levers::lines(cabs, lab.cab).into_iter().map(|line| (line, PLAIN)));
        // The dozer's bench has a plough and a ripper beside it.
        let others = if matches!(cabs, Cabs::Dozers(_)) { MACHINES } else { 0 };
        out.extend(lab.site.describe().into_iter().skip(1).take(others).map(|line| (format!("{line}\n"), PLAIN)));
    } else {
        out.extend(lab.dials().map(|d| (dials::line(d), PLAIN)));
        out.extend(lab.site.describe().into_iter().take(MACHINES).map(|line| (format!("{line}\n"), PLAIN)));
    }
    out.push((
        format!(
            "1 to 0 - = <- \\ ; ' bench  Tab T1-T6  [ ] scale  M wetness  V shading  F follow  {}  X dig  C lay  R rebuild  F3 panel",
            arrows.describe()
        ),
        PLAIN,
    ));
    for (line, mut span, mut colour) in &mut lines {
        let (text, c) = out.get(line.0).cloned().unwrap_or_default();
        span.0 = kn_shell::text::ascii(&text);
        colour.0 = c;
    }
}
