//! The panel (F3): what the bench shows, the frame's time, a scene's budget in green or red, and the keys. Its lines
//! are [`lines`], a plain function of the lab the tests read.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_stress::traction::bench::flat::FlatTrack;

use crate::palette::{self, Tone};
use crate::sim::{
    Farm, Lab, Limits, Monster, Rig, Work, car_lines, corner_lines, crawl_lines, haul_lines, tipper_lines,
};

#[cfg(test)]
mod tests;

/// Lines the panel holds.
const LINES: usize = 14;

/// The panel.
#[derive(Component)]
pub(crate) struct Panel;

/// One of its lines.
#[derive(Component)]
pub(crate) struct PanelLine(usize);

pub(crate) fn spawn(mut commands: Commands) {
    let plain = palette::text(Tone::Plain);
    commands
        .spawn((
            Panel,
            Text::new(""),
            TextFont { font_size: FontSize::Px(14.0), ..default() },
            TextColor(plain),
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
                    TextColor(plain),
                ));
            }
        });
}

/// Average and worst of `xs`.
fn avg_worst(xs: impl Iterator<Item = f64> + Clone) -> (f64, f64) {
    let n = xs.clone().count().max(1);
    let sum: f64 = xs.clone().sum();
    (sum / f64::from(u32::try_from(n).unwrap_or(u32::MAX)), xs.fold(0.0, f64::max))
}

/// Bench 1's lines.
fn tyre_lines(rig: &FlatTrack) -> Vec<(String, Tone)> {
    let (specimen, ground, sweep) = rig.setting();
    let r = rig.reading();
    let [fx, fy] = r.force.map(|f| f / 1e3);
    let trail = r.trail.map_or_else(|| "no trail".to_owned(), |t| format!("trail {:.0} mm", t * 1e3));
    let bar = r.pressure / 1e5;
    let air = if r.unseated {
        (format!("bead off its rim, {bar:.2} bar"), Tone::Bad)
    } else if r.bottomed {
        (format!("rim on its sidewalls, {bar:.2} bar, pressed {:.0} mm", r.deflection * 1e3), Tone::Bad)
    } else {
        (format!("{bar:.2} bar, pressed {:.0} mm", r.deflection * 1e3), Tone::Plain)
    };
    let [surface, carcass, gas] = r.celsius;
    let mut out = vec![
        (format!("bench 1, {} at {:.0} km/h on {}", specimen.designation(), r.speed * 3.6, ground.name()), Tone::Plain),
        (
            format!(
                "{}: slip ratio {:+.2}, slip angle {:+.1}°, load {:.1} kN",
                sweep.name(),
                r.slip.0,
                r.slip.1.to_degrees(),
                r.load / 1e3
            ),
            Tone::Plain,
        ),
        (format!("force along {fx:+.2} kN, across {fy:+.2} kN, aligning {:+.0} N·m, {trail}", r.aligning), Tone::Plain),
        (
            format!("{:.0} % of its grip used, {:.0} % of the patch sliding", 100.0 * r.used, 100.0 * r.sliding),
            if r.used > 0.95 { Tone::Busy } else { Tone::Plain },
        ),
        (format!("peak so far: {:.2} of its load along, {:.2} across", r.peak[0], r.peak[1]), Tone::Plain),
        air,
        (
            format!(
                "tread {surface:.0} °C, carcass {carcass:.0} °C, gas {gas:.0} °C; tread left {:.2} mm",
                r.tread * 1e3
            ),
            Tone::Plain,
        ),
        (format!("grip ×{:.2} for its heat, wear and water", r.grip), Tone::Plain),
    ];
    if let Some(v) = r.planing {
        let over = r.speed > v;
        out.push((format!("planes past {:.0} km/h", v * 3.6), if over { Tone::Bad } else { Tone::Good }));
    }
    if rig.kerb_at().is_some() {
        out.push((format!("road lifts it {:.0} mm at a slope of {:+.2}", r.road.0 * 1e3, r.road.1), Tone::Plain));
    }
    if let Some((sinkage, round, drag)) = r.mud {
        let shape = if round { "round" } else { "flattened" };
        out.push((
            format!("sunk {:.0} mm, {shape}, {:.2} kN of compaction drag", sinkage * 1e3, drag / 1e3),
            Tone::Plain,
        ));
    }
    out
}

/// Bench 6's lines: the scene, its machines, and its time against its budget.
fn scene_lines(lab: &Lab, scene: &Monster) -> Vec<(String, Tone)> {
    let (kind, step) = lab.scene;
    let mut out = vec![(format!("bench 6, {}", kind.title(step)), Tone::Plain)];
    out.extend(scene.lines());
    let traction = avg_worst(lab.frames.iter().map(|f| f.traction));
    let total = avg_worst(lab.frames.iter().map(|f| f.total));
    let pass = |ok: bool| if ok { Tone::Good } else { Tone::Bad };
    let Some(Limits { average, whole }) = kind.budget(step) else {
        out.push((
            format!("traction {:.2} ms, worst {:.2} (its budget is for 40 wagons)", traction.0, traction.1),
            Tone::Plain,
        ));
        out.push((format!("whole {:.2} ms, worst {:.2}", total.0, total.1), Tone::Plain));
        return out;
    };
    out.push((format!("traction average {:.2} ms of {average:.2}", traction.0), pass(traction.0 <= average)));
    if let Some((worst, whole, whole_worst)) = whole {
        out.push((format!("traction worst   {:.2} ms of {worst:.2}", traction.1), pass(traction.1 <= worst)));
        out.push((
            format!("whole {:.2} ms of {whole:.2}, worst {:.2} of {whole_worst:.2}", total.0, total.1),
            pass(total.0 <= whole && total.1 <= whole_worst),
        ));
    } else {
        out.push((format!("whole {:.2} ms, worst {:.2}", total.0, total.1), Tone::Plain));
    }
    out
}

/// The last determinism check's line.
fn check_line(lab: &Lab) -> Option<(String, Tone)> {
    let (kind, size, hashes) = lab.checked.as_ref()?;
    let same = hashes.iter().all(|(wide, one)| wide.is_some() && wide == one);
    let word = if same { "the same hash" } else { "different hashes" };
    let line = format!("{} at {size}: {word} on one thread and on the pool", kind.name());
    Some((line, if same { Tone::Good } else { Tone::Bad }))
}

/// The panel's lines.
pub(crate) fn lines(lab: &Lab) -> Vec<(String, Tone)> {
    let mut out = match &lab.rig {
        Rig::Tyre(rig) => tyre_lines(rig),
        Rig::Cars(_)
        | Rig::Crawl(_)
        | Rig::Farm(_)
        | Rig::Railway(_)
        | Rig::Corner(_)
        | Rig::Tipper(_)
        | Rig::Haul(_) => {
            let mut out = match &lab.rig {
                Rig::Cars(cars) => car_lines(cars),
                Rig::Crawl(rig) => crawl_lines(rig),
                Rig::Farm(farm) => farm.lines(&lab.yard),
                Rig::Railway(rig) => rig.lines(),
                Rig::Corner(rig) => corner_lines(rig),
                Rig::Tipper(rig) => tipper_lines(rig),
                Rig::Haul(rig) => haul_lines(rig),
                _ => Vec::new(),
            };
            let (average, worst) = avg_worst(lab.frames.iter().map(|f| f.total));
            out.push((format!("frame {average:.2} ms, worst {worst:.2}"), Tone::Plain));
            out
        }
        Rig::Monster(scene) => {
            let mut out = scene_lines(lab, scene);
            out.extend(check_line(lab));
            out
        }
        Rig::Broken => vec![("the bench could not be built".to_owned(), Tone::Bad)],
    };
    let keys = match &lab.rig {
        Rig::Tyre(_) => "Tab tyre  G ground  T sweep  [ ] speed  - = air  P nail  L tread".to_owned(),
        Rig::Cars(_) => format!("Tab vehicle  T test  {}  F follow", lab.garage.keys()),
        Rig::Crawl(_) => "Tab machine  G ground  T move  P grease out  H 25 km on dry pins and a stuck roller  L track back  F follow".to_owned(),
        Rig::Farm(Farm::Sprayer(_)) => {
            "Tab work  G ground  P a post at its right tip  L pin the boom  H nozzles  T stop  F follow".to_owned()
        }
        Rig::Farm(Farm::Baler(_)) => {
            "Tab work  G a hill  P a lump in the swath  H floor and PTO  L net or none  T stop ] turn the tractor on the spot  [ 500 hours with its shaft's boots torn  F follow".to_owned()
        }
        Rig::Farm(_) if lab.yard.work == Work::Stony => {
            "Tab work  G what holds the legs  P let gas out  L wear the shares  - = tyres  F follow".to_owned()
        }
        Rig::Farm(_) if lab.yard.work == Work::Harrow => {
            "Tab work  P seize the front left gang's bearing  - = tyres 0.8 or 1.6 bar  F follow".to_owned()
        }
        Rig::Farm(_) => "Tab work  - = tyres 0.8 or 1.6 bar  G plough lift by place or pull  F follow".to_owned(),
        Rig::Haul(_) => "Tab cold or warm  L load  G retarder  [ ] speed  P parking brake  H engine  = - body up, down  T shear the pump  F follow".to_owned(),
        Rig::Tipper(_) => "Tab load  [ ] slope  F follow".to_owned(),
        Rig::Corner(_) => {
            "Tab bushes  T push  [ ] rod's end  G tilt the upper arm  L a torn ball joint boot".to_owned()
        }
        Rig::Railway(_) => format!("Tab station  {}  F follow", lab.railway.station.keys()),
        Rig::Monster(_) | Rig::Broken => "Tab scene  [ ] size  H check  F follow".to_owned(),
    };
    out.push((format!("1-9 bench  {keys}  R again  F3 panel"), Tone::Plain));
    out
}

/// Rewrites the panel; F3 shows and hides it.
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
        let (text, tone) = out.get(line.0).cloned().unwrap_or((String::new(), Tone::Plain));
        span.0 = if text.is_empty() { text } else { format!("{}\n", kn_shell::text::ascii(&text)) };
        colour.0 = palette::text(tone);
    }
}
