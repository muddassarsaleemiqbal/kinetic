//! The panel (F3): the bench and its weather, the frame's time by side over the last frames, a monster scene's
//! weather budget in green or red, the weather at the map's centre, the bench's own readings and the keys.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_stress::weather::{WeatherBench, WeatherKind};

use crate::map::MapLook;
use crate::readings;
use crate::sim::Lab;

/// Lines the panel holds.
const LINES: usize = 32;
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

/// The bench's title: its number, its name and its weather.
fn title(lab: &Lab) -> String {
    let n = lab.bench.number();
    match lab.monster() {
        Some((kind, k)) => format!("bench {n}, {} ×{k}", kind.name()),
        None => format!("bench {n}, {}, under {}", lab.bench.name(), lab.scenario.name()),
    }
}

/// The keys only `bench` has.
const fn own_keys(bench: WeatherBench) -> &'static str {
    match bench {
        WeatherBench::Map => "C weather  ",
        WeatherBench::Sky => "C weather  B hail  U window  J bonnet  ",
        WeatherBench::Ground => "C weather  B brake  N treads  P plough  F frost  Y avalanche  U snowed up  ",
        WeatherBench::Wind => "C weather  K crank  B downburst  F trees  N tarpaulin  ",
        WeatherBench::Lightning => "C weather  L strike  G arresters  O earthed wire  M masts  ",
        WeatherBench::Monster(..) => "Tab W1-W5  [ ] scale  L strike  H hashes  ",
    }
}

/// Bench 6's weather budget lines, each green within it and red past it, and its hash check.
fn budget_lines(lab: &Lab, weather: [f64; 2]) -> Vec<(String, Color)> {
    let Some((kind, k)) = lab.monster() else { return Vec::new() };
    let b = kind.budget();
    let scaled = |i: usize| b.scaled.get(i).copied().unwrap_or(b.average);
    let average = match k {
        1 => b.average,
        2 => scaled(0),
        4 => scaled(1),
        _ => scaled(2),
    };
    let pass = |ok: bool| if ok { GREEN } else { RED };
    let mut out = Vec::new();
    if kind == WeatherKind::Skip {
        out.push(match lab.skipped {
            Some((_, s)) => {
                let took = s * 1e3;
                (format!("a day's skip {took:.0} ms of {average:.0} (Shift+T skips a day)\n"), pass(took <= average))
            }
            None => (format!("a day's skip: not run yet, Shift+T skips a day (budget {average:.0} ms)\n"), PLAIN),
        });
    } else if lab.frames.is_empty() {
        out.push(("weather: no frames timed yet\n".to_owned(), PLAIN));
    } else {
        out.push((format!("weather average {:.2} ms of {average:.2}\n", weather[0]), pass(weather[0] <= average)));
        if k == 1 {
            out.push((
                format!("weather worst   {:.2} ms of {:.2}\n", weather[1], b.worst),
                pass(weather[1] <= b.worst),
            ));
        }
    }
    let check = match lab.hashes {
        Some([Some(one), Some(ten)]) if one == ten => (format!("1 and 10 threads agree: {one:016x}\n"), GREEN),
        Some(h) => (format!("1 and 10 threads differ: {h:016x?}\n"), RED),
        None => ("H checks 1 thread against 10\n".to_owned(), PLAIN),
    };
    out.push(check);
    out
}

/// How large the letters of `out` are: smaller where it is long, so that it does not cover what it is about.
fn letters(out: &[(String, Color)]) -> FontSize {
    let rows: usize = out.iter().map(|(line, _)| 1 + line.len() / 105).sum();
    FontSize::Px(match rows {
        0..=16 => 14.0,
        17..=22 => 12.0,
        _ => 10.5,
    })
}

/// The panel's lines, its map `coloured` by that.
fn lines(lab: &Lab, coloured: &str) -> Vec<(String, Color)> {
    let frames = &lab.frames;
    let total = avg_worst(frames.iter().map(|f| f.total));
    let weather = avg_worst(frames.iter().map(|f| f.split.weather));
    let side = |pick: fn(&crate::sim::Frame) -> f64| avg_worst(frames.iter().map(pick))[0];
    let (physics, terrain, grid) = (side(|f| f.split.physics), side(|f| f.split.terrain), side(|f| f.split.grid));
    let offshore = side(|f| f.split.offshore);
    let mut out: Vec<(String, Color)> = vec![
        (format!("{}\n", title(lab)), PLAIN),
        (format!("{}, coloured by {}\n", readings::clock(&lab.storm), coloured), PLAIN),
    ];
    if frames.is_empty() {
        let why = if lab.monster().is_some_and(|(kind, _)| kind == WeatherKind::Skip) {
            "W4 stands still between skips: each Shift+T is one day's skip"
        } else {
            "no frames timed yet"
        };
        out.push((format!("{why}\n"), PLAIN));
    } else {
        out.push((format!("frame {:.2} ms, worst {:.2} ({} frames)\n", total[0], total[1], frames.len()), PLAIN));
        out.push((
            format!(
                "by side: weather {:.3}, site physics {physics:.2}, terrain {terrain:.2}, networks {grid:.2}, offshore {offshore:.2} ms\n",
                weather[0]
            ),
            PLAIN,
        ));
        out.push((format!("{}\n", readings::pace(side(|f| f.real))), PLAIN));
    }
    out.extend(budget_lines(lab, weather));
    if let Some((by, took)) = lab.skipped {
        out.push((format!("skipped {:.0} h in {took:.1} s\n", by / 3_600.0), PLAIN));
    }
    out.push((format!("{}\n", readings::centre(&lab.storm)), PLAIN));
    for line in readings::bench(lab) {
        out.push((format!("{line}\n"), PLAIN));
    }
    out.push((format!("1-6 bench  {}T skip  Space hold  V colours  R rebuild  F3", own_keys(lab.bench)), PLAIN));
    out
}

/// Rewrites the panel from the last frames; F3 shows and hides it.
pub(crate) fn refresh(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    look: Res<MapLook>,
    mut panel: Query<&mut Visibility, With<Panel>>,
    mut spans: Query<(&PanelLine, &mut TextSpan, &mut TextColor, &mut TextFont)>,
) {
    if keys.just_pressed(KeyCode::F3) {
        for mut v in &mut panel {
            *v = if *v == Visibility::Hidden { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
    let out = lines(&lab, look.overlay.name());
    let size = letters(&out);
    for (line, mut span, mut colour, mut font) in &mut spans {
        if font.font_size != size {
            font.font_size = size;
        }
        let (text, c) = out.get(line.0).cloned().unwrap_or_default();
        span.0 = kn_shell::text::ascii(&text);
        colour.0 = c;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim;

    /// Every bench's lines fit the panel, its keys the last.
    #[test]
    fn every_benchs_lines_fit() {
        let mut world = World::new();
        world.insert_resource(Lab::new());
        let build = world.register_system(sim::rebuild);
        for n in 1..=6 {
            world.resource_mut::<Lab>().ask(WeatherBench::numbered(n).unwrap());
            world.run_system(build).unwrap();
            let out = lines(world.resource(), "pressure");
            // Two more once frames are timed, and one after a skip.
            assert!(out.len() + 3 <= LINES, "bench {n}: {} lines", out.len());
            assert!(out.last().unwrap().0.contains("F3"));
        }
    }
}
