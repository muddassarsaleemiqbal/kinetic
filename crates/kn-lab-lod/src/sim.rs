//! The lab's bench: picked and scaled by keys, built, and stepped for a beat's four steps, each beat's time
//! kept for the panel.

use std::time::Instant;

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::Cast;
use kn_shell::camera::Flyer;
use kn_stress::lod::bench::Scene;
use kn_stress::lod::monster::RoadTrain;
use kn_stress::lod::{FarAndBack, GridTown, Player, Yard};
use kn_stress::save::Whole;

use crate::benches::{LodBench, Shown};
use crate::look::Mark;

/// Frames the panel's averages and worsts run over.
const WINDOW: usize = 120;
/// Frames `H` runs each side of its hash check.
const CHECKED: u32 = 60;
/// Frames of the train's to a beat while `N` is held.
const HURRY: u32 = 10;
/// A metre of a town in lab units: a unit is ten metres, so it fits the eye and the camera crosses it in seconds.
pub(crate) const SCALE: f64 = 0.1;

/// A frame's times, ms: reducing and waking, and the whole.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Frame {
    pub(crate) lod: f64,
    pub(crate) total: f64,
}

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    pub(crate) bench: LodBench,
    pub(crate) shown: Option<Shown>,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<Frame>,
    /// Counts the builds.
    pub(crate) build: u32,
    /// The bench built last is drawn, the camera over it.
    pub(crate) drawn: bool,
    /// Whether the player goes their own way: from the car, away and back, and in a town, on a drive, while the
    /// camera is elsewhere; at a train, on their visit, or on a site, with the camera along.
    pub(crate) rides: bool,
    /// The last hash check: one thread's and ten's.
    pub(crate) hashes: Option<[Option<u64>; 2]>,
    /// The camera is to be brought to the foreman's eyes.
    pub(crate) joins: bool,
    /// `N` is held: the train's visitor, or the cars', flies ten times as fast.
    hurries: bool,
    rebuild: bool,
}

impl Lab {
    /// The lab on bench 2.
    pub(crate) fn new() -> Self {
        let bench = LodBench::Kron;
        Self {
            shown: bench.build(),
            bench,
            frames: Vec::new(),
            build: 0,
            drawn: false,
            rides: false,
            hashes: None,
            joins: false,
            hurries: false,
            rebuild: false,
        }
    }

    /// Shows `bench` from the next frame.
    const fn show(&mut self, bench: LodBench) {
        self.bench = bench;
        self.rebuild = true;
    }

    /// The bench run afresh on one thread and on ten, hashed.
    fn check(&mut self) {
        self.hashes = Some(self.bench.hashes(CHECKED));
    }

    /// Its town, if it shows one.
    pub(crate) fn town(&self) -> Option<&GridTown> {
        match &self.shown {
            Some(Shown::Town(town)) => Some(town),
            _ => None,
        }
    }

    /// Whether what it shows is a town, drawn a lab unit to ten metres.
    pub(crate) const fn at_town(&self) -> bool {
        matches!(self.shown, Some(Shown::Town(_) | Shown::Living(_) | Shown::Everything(_)))
    }

    /// Its two cars, if it shows them.
    pub(crate) fn cars(&self) -> Option<&FarAndBack> {
        match &self.shown {
            Some(Shown::Cars(two)) => Some(two),
            _ => None,
        }
    }

    /// Its train, if it shows one.
    pub(crate) fn train(&self) -> Option<&RoadTrain> {
        match &self.shown {
            Some(Shown::Train(train)) => Some(train),
            _ => None,
        }
    }

    /// Its site, if it shows one.
    pub(crate) fn site(&self) -> Option<&Yard> {
        match &self.shown {
            Some(Shown::Site(yard)) => Some(yard),
            _ => None,
        }
    }

    /// Where whoever the camera can go with is: a train's visitor or a site's foreman.
    pub(crate) fn walker(&self) -> Option<DVec3> {
        self.train().map(RoadTrain::watcher).or_else(|| self.site().map(Yard::foreman))
    }
}

/// A place in the town, east and north, m, `up` metres over it, in the lab's coordinates.
pub(crate) fn placed((east, north): (f64, f64), up: f64) -> DVec3 {
    DVec3::new(east, up, -north) * SCALE
}

/// The place in the town under the lab's point `p`, east and north, m.
fn under(p: DVec3) -> (f64, f64) {
    (p.x / SCALE, -p.z / SCALE)
}

/// The living town's winds, m/s.
const GALES: [f64; 2] = [10.0, 20.0];
/// The benches' keys.
const KEYS: [(KeyCode, LodBench); 7] = [
    (KeyCode::Digit1, LodBench::Twin),
    (KeyCode::Digit2, LodBench::Kron),
    (KeyCode::Digit3, LodBench::Train(1)),
    (KeyCode::Digit4, LodBench::Site(1)),
    (KeyCode::Digit5, LodBench::Town(1)),
    (KeyCode::Digit6, LodBench::Living(1)),
    (KeyCode::Digit7, LodBench::Everything(1)),
];

/// The keys: a bench by its number, its scale, who the player is, a line brought down, a hash check, the bench
/// built again.
pub(crate) fn keys(
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time<Real>>,
    mut last: Local<Option<(f64, f64)>>,
    mut lab: ResMut<Lab>,
    camera: Query<&Flyer>,
) {
    for (key, bench) in KEYS {
        if keys.just_pressed(key) {
            lab.show(bench);
            lab.rides = matches!(bench, LodBench::Train(_) | LodBench::Town(_));
        }
    }
    if let Some(k) = lab.bench.scale() {
        let bench = lab.bench;
        if keys.just_pressed(KeyCode::BracketLeft) && k > 1 {
            lab.show(bench.at(k / 2));
        }
        if keys.just_pressed(KeyCode::BracketRight) && k < LodBench::LARGEST {
            lab.show(bench.at(2 * k));
        }
    }
    if keys.just_pressed(KeyCode::KeyR) {
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::KeyH) {
        lab.check();
    }
    if keys.just_pressed(KeyCode::KeyP) {
        lab.rides = !lab.rides;
        lab.joins = lab.rides;
    }
    lab.hurries = keys.pressed(KeyCode::KeyN);
    let Ok((eye, way)) = camera.single().map(|f| (f.eye, f.forward().as_dvec3())) else { return };
    let at = under(eye);
    let bolted = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
    let brings_down = keys.just_pressed(KeyCode::KeyF);
    let blows = keys.just_pressed(KeyCode::KeyG);
    let stands = (!lab.rides).then_some(at);
    let off = (!lab.rides).then(|| eye.length());
    match &mut lab.shown {
        Some(Shown::Town(town)) => {
            town.stand(stands);
            if brings_down {
                town.flash_over(at, bolted);
            }
        }
        Some(Shown::Site(yard)) => {
            // Where the camera's axis meets the ground, or 60 m out.
            let far = if way.y < -0.05 { (eye.y / -way.y).min(200.0) } else { 60.0 };
            if keys.just_pressed(KeyCode::KeyC) {
                yard.film(if yard.filmed() { None } else { Some([eye, eye + way * far]) });
            }
            if keys.just_pressed(KeyCode::KeyG) {
                yard.show_flow(if yard.flows() { None } else { Some((eye + way * far, 5.0)) });
            }
        }
        Some(Shown::Cars(two)) => two.fly(off),
        Some(Shown::Living(town)) => {
            if blows {
                // From the west: calm, a fresh wind, a gale, and calm again.
                let next = GALES.iter().copied().find(|g| *g > town.wind().0).unwrap_or(0.0);
                town.blow((next, 0.0));
            }
            let velocity = speed(*last, at, time.delta_secs_f64());
            // They see all round: the camera's own way is not asked for.
            town.stand(stands.map(|place| Player { place, way: (0.0, 1.0), velocity, eye: eye.y / SCALE }));
        }
        _ => {}
    }
    *last = Some(at);
}

/// The camera's velocity over the ground where it was at `last` a picture of `dt` seconds ago and is `at` now, m/s.
fn speed(last: Option<(f64, f64)>, at: (f64, f64), dt: f64) -> (f64, f64) {
    last.filter(|_| dt > 0.0).map_or((0.0, 0.0), |was| ((at.0 - was.0) / dt, (at.1 - was.1) / dt))
}

/// Whether the bench is to be built again.
pub(crate) fn asked(lab: Res<Lab>) -> bool {
    lab.rebuild
}

/// Builds the bench again when asked, clearing what was drawn.
pub(crate) fn rebuild(mut lab: ResMut<Lab>, mut cast: Cast<Mark>) {
    if !lab.rebuild {
        return;
    }
    cast.clear();
    lab.shown = lab.bench.build();
    lab.frames.clear();
    lab.build = lab.build.wrapping_add(1);
    lab.drawn = false;
    lab.hashes = None;
    lab.rebuild = false;
}

/// Whether a bench was just built and is not drawn yet.
pub(crate) fn fresh(lab: Res<Lab>) -> bool {
    !lab.drawn
}

/// Four steps of `scene`, and what of their time went to its level of detail, ms.
fn scene(scene: &mut impl Scene) -> f64 {
    let mut lod = 0.0;
    for _ in 0..4 {
        scene.step();
        lod += scene.times().0 * 1e3;
    }
    lod
}

/// One beat's four steps, in full, and their times.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if !lab.drawn {
        return;
    }
    let hurries = lab.hurries;
    let start = Instant::now();
    let mut lod = 0.0;
    match &mut lab.shown {
        Some(Shown::Town(town)) => {
            for _ in 0..4 {
                town.step();
                lod += town.reading().lod * 1e3;
            }
        }
        Some(Shown::Train(train)) => {
            // Nothing is skipped in a hurry: ten frames are run for one, and the beat takes as long as they do.
            for _ in 0..if hurries { HURRY } else { 1 } {
                train.frame();
                lod += train.times().lod * 1e3;
            }
        }
        Some(Shown::Site(yard)) => lod += yard.frame().0,
        Some(Shown::Living(town)) => lod += scene(town.as_mut()),
        Some(Shown::Everything(all)) => {
            for _ in 0..if hurries { HURRY } else { 1 } {
                lod += scene(all.as_mut());
            }
        }
        Some(Shown::Cars(two)) => {
            for _ in 0..if hurries { HURRY } else { 1 } {
                two.frame();
                lod += two.lod() * 1e3;
            }
        }
        None => return,
    }
    let frame = Frame { lod, total: start.elapsed().as_secs_f64() * 1e3 };
    lab.frames.push(frame);
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}

#[cfg(test)]
mod tests {
    use super::speed;

    /// The camera goes as fast at any picture rate, and stands where it is first seen: it was taken to have come from the
    /// town's own player in one sixtieth of a second.
    #[test]
    fn the_camera_goes_as_fast_whatever_the_picture_rate() {
        for rate in [30.0, 60.0, 120.0] {
            let (east, north) = speed(Some((10.0, 5.0)), (10.0 + 30.0 / rate, 5.0 - 15.0 / rate), 1.0 / rate);
            assert!((east - 30.0).abs() < 1e-9 && (north + 15.0).abs() < 1e-9, "{east} {north}");
        }
        assert_eq!(speed(None, (4000.0, 0.0), 1.0 / 60.0), (0.0, 0.0));
    }
}
