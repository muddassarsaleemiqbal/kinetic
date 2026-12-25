//! The lab's bench: picked and set by keys, built again when asked, and stepped one 60 fps frame every frame, each
//! frame's times kept for the panel.

use std::time::Instant;

use bevy::prelude::*;
use bevy::render::renderer::{RenderDevice, RenderQueue};
use kn_math::DVec3;
use kn_shell::Cast;
use kn_stress::air_water::{AirWaterKind, AirWaterScene, FleetSplit};

use crate::gpu::{self, Gap};
use crate::look::Thing;
use crate::rig::{Rig, STATIONS};
use crate::scenery::Scenery;

/// Frames the panel's averages and worsts run over.
pub(crate) const WINDOW: usize = 120;

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    /// The bench's number, 1 to 6, and its station.
    pub(crate) bench: u8,
    pub(crate) station: u8,
    pub(crate) rig: Rig,
    /// Bench 1's wind, m/s.
    pub(crate) wind: f64,
    /// Bench 6's scene and scale.
    pub(crate) kind: AirWaterKind,
    pub(crate) scale: u32,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<FleetSplit>,
    /// The last check of the sea on the graphics card: the time it was made at, s, and what it found.
    pub(crate) parity: Option<(f64, Result<Gap, String>)>,
    /// Asked to build the bench again.
    rebuild: bool,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
    /// Its scenery is laid.
    pub(crate) laid: bool,
    /// The box its bodies spanned when built (the ground and anything over 100 m left out), lowest and highest.
    pub(crate) span: (DVec3, DVec3),
    /// Where the craft the camera goes along with was at the last frame.
    pub(crate) followed: Option<DVec3>,
}

/// Bench 1's wind to start with, its least and most, and a key's step, m/s.
const WIND: (f64, f64, f64, f64) = (25.0, 5.0, 60.0, 5.0);

impl Lab {
    /// The lab on bench 6 with AW5, the aircraft, at scale 1: light enough to open on.
    pub(crate) fn new() -> Self {
        let kind = AirWaterKind::Aircraft;
        Self {
            bench: 6,
            station: 4,
            rig: Rig::build((6, 4), WIND.0, (kind, 1)),
            wind: WIND.0,
            kind,
            scale: 1,
            frames: Vec::new(),
            parity: None,
            rebuild: false,
            drawn: false,
            laid: false,
            span: (DVec3::ZERO, DVec3::ZERO),
            followed: None,
        }
    }
}

/// The day, under a stormy sky.
pub(crate) fn storm(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.5, 0.58, 0.66)));
}

/// The largest scale a scene is built at here: the 100,000-part ship, the trucks (about 0.4 s a frame at ×2 on the
/// test machine) and the coast, which holds the ship, stop at ×2 to stay watchable.
const fn largest(kind: AirWaterKind) -> u32 {
    match kind {
        AirWaterKind::Ship | AirWaterKind::Vehicles | AirWaterKind::Coast => 2,
        _ => 8,
    }
}

/// The bench's one act. It is drawn afresh where the act stood another model up, or put the craft back to its start: drawn on
/// from where it was, a picture shows it on the way between the two.
pub(crate) fn act(lab: &mut Lab) {
    let was = lab.rig.followed();
    lab.rig.act();
    lab.drawn &= !lab.rig.restands() && lab.rig.followed() == was;
}

/// The keys: a bench by its number, its next station, its act, the wind or the scale, the bench built again.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    let digits = [KeyCode::Digit1, KeyCode::Digit2, KeyCode::Digit3, KeyCode::Digit4, KeyCode::Digit5, KeyCode::Digit6];
    for (key, bench) in digits.iter().zip(1_u8..) {
        if keys.just_pressed(*key) && lab.bench != bench {
            (lab.bench, lab.station) = (bench, 0);
            lab.rebuild = true;
        }
    }
    if keys.just_pressed(KeyCode::Tab) {
        let stations = STATIONS.get(usize::from(lab.bench.saturating_sub(1))).copied().unwrap_or(1);
        lab.station = (lab.station + 1) % stations.max(1);
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::Enter) {
        act(&mut lab);
    }
    let steps = [(KeyCode::BracketLeft, false), (KeyCode::BracketRight, true)];
    for (_, up) in steps.into_iter().filter(|(key, _)| keys.just_pressed(*key)) {
        match lab.bench {
            1 => {
                let (_, least, most, step) = WIND;
                lab.wind = (lab.wind + if up { step } else { -step }).clamp(least, most);
                let wind = lab.wind;
                if let Rig::Tunnel(tunnel) = &mut lab.rig {
                    tunnel.wind = wind;
                }
            }
            6 => {
                let scale = if up { lab.scale * 2 } else { lab.scale / 2 };
                if (1..=largest(lab.kind)).contains(&scale) {
                    lab.scale = scale;
                    lab.rebuild = true;
                }
            }
            _ => {}
        }
    }
    if keys.just_pressed(KeyCode::KeyR) {
        lab.rebuild = true;
    }
}

/// Builds the bench again when asked, clearing what was drawn and laid.
pub(crate) fn rebuild(
    mut commands: Commands,
    mut lab: ResMut<Lab>,
    mut cast: Cast<Thing>,
    laid: Query<Entity, With<Scenery>>,
) {
    if !lab.rebuild {
        return;
    }
    cast.clear();
    for entity in &laid {
        commands.entity(entity).despawn();
    }
    if lab.bench == 6 {
        lab.kind = AirWaterKind::ALL.get(usize::from(lab.station)).copied().unwrap_or(lab.kind);
        lab.scale = lab.scale.min(largest(lab.kind));
    }
    lab.rig = Rig::build((lab.bench, lab.station), lab.wind, (lab.kind, lab.scale));
    lab.frames.clear();
    lab.parity = None;
    lab.rebuild = false;
    lab.drawn = false;
    lab.laid = false;
}

/// Whether a bench was just built, or stood up again, and is not drawn yet.
pub(crate) fn fresh(lab: Res<Lab>) -> bool {
    !lab.drawn
}

/// One beat of the bench, in full, and its times.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if !lab.drawn {
        return;
    }
    let split = if let Rig::Scene(scene) = &mut lab.rig {
        scene.frame()
    } else {
        let started = Instant::now();
        lab.rig.frame();
        FleetSplit { water: started.elapsed().as_secs_f64() * 1e3, ..FleetSplit::default() }
    };
    lab.frames.push(split);
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}

/// `G`: the scene's sea at this moment worked out on the graphics card and set against the simulation's.
pub(crate) fn check_sea(
    keys: Res<ButtonInput<KeyCode>>,
    mut lab: ResMut<Lab>,
    device: Res<RenderDevice>,
    queue: Res<RenderQueue>,
) {
    if !keys.just_pressed(KeyCode::KeyG) {
        return;
    }
    let found = match &lab.rig {
        Rig::Scene(scene) => scene.sea().map(|sea| {
            let now = scene.now();
            (now.value(), gpu::compare((&device, &queue), sea.ocean(), now))
        }),
        _ => None,
    };
    if found.is_some() {
        lab.parity = found;
    }
}

#[cfg(test)]
mod tests {
    use kn_shell::camera::Flyer;

    use super::{Lab, act};
    use crate::look::stay_by;
    use crate::rig::Rig;

    /// After its last act a boat under way starts again from where it began. The camera is by her in the very next picture, held
    /// or not, and she is drawn afresh there: the boat on her stern drive and the one cooled by the sea were drawn on
    /// their way back, and every craft was out of the picture until the next beat.
    #[test]
    fn a_craft_that_starts_again_is_drawn_there_with_the_camera_by_it() {
        for (bench, station, acts) in [(3, 8, 5), (4, 4, 7), (2, 12, 1)] {
            let mut lab = Lab::new();
            lab.rig = Rig::build((bench, station), 25.0, (lab.kind, 1));
            // A second in each thing it does: the last may be to lie still, as the boat's before it is thrown into gear.
            for already in 0..acts {
                if already > 0 {
                    act(&mut lab);
                }
                (0..60).for_each(|_| lab.rig.frame());
            }
            (lab.drawn, lab.followed) = (true, lab.rig.followed());
            let mut flyer = Flyer::default();
            let was = lab.followed.unwrap();
            flyer.aim(was + kn_math::DVec3::new(0.0, 5.0, 12.0), was);
            act(&mut lab);
            let now = lab.rig.followed().unwrap();
            assert!((now - was).length() > 1.0, "bench {bench}, station {station}: it did not start again");
            assert!(!lab.drawn, "bench {bench}, station {station}: it is drawn on from where it was");
            stay_by(&mut lab, &mut flyer);
            let by = flyer.eye - now;
            assert!((by - kn_math::DVec3::new(0.0, 5.0, 12.0)).length() < 1e-9, "the camera is {by} from it");
        }
    }
}
