//! The lab's bench: picked, scaled and wetted by keys, built, and stepped for one frame's four steps every frame,
//! each frame's time kept for the panel.

use std::time::Instant;

use bevy::prelude::*;
use kn_shell::Cast;
use kn_stress::terrain::benches::{Bench, Cabs, Dials, Hold, Wetness};
use kn_stress::terrain::{Site, TerrainKind};
use kn_terrain_world::CellPos;

use crate::look::Thing;

/// Frames the panel's averages and worsts run over.
const WINDOW: usize = 120;

/// A frame's times, ms: its whole, and by side.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Frame {
    pub(crate) total: f64,
    pub(crate) physics: f64,
    pub(crate) terrain: f64,
    pub(crate) ground: f64,
}

/// What a person does with the spade.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Spade {
    Dig,
    Lay,
}

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    pub(crate) site: Site,
    /// What the keys take of it: the levers of its diggers or dozers (`levers`) or the dials of its wheel testers
    /// (`dials`).
    pub(crate) hold: Option<Hold>,
    /// Which of its diggers the levers are.
    pub(crate) cab: usize,
    pub(crate) bench: Bench,
    pub(crate) wet: Wetness,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<Frame>,
    /// Asked to build the bench again.
    rebuild: bool,
    /// The cell under the pointer (`hover`), and what the spade does there.
    pub(crate) at: Option<CellPos>,
    spade: Option<Spade>,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
}

impl Lab {
    /// The lab on bench 1, the plates, moist: light enough to open on.
    pub(crate) fn new() -> Self {
        let (bench, wet) = (Bench::Plates, Wetness::Moist);
        let (site, hold) = bench.open(wet);
        Self { site, hold, cab: 0, bench, wet, frames: Vec::new(), rebuild: false, at: None, spade: None, drawn: false }
    }

    /// How far a thing that goes round at `rate`, rad/s, has turned on this bench, rad: by the bench's own time, so that it is drawn alike however
    /// long the lab was open before.
    pub(crate) fn turned(&self, rate: f64) -> f64 {
        let time = kn_stress::time_of(self.site.world.steps(), kn_stress::DT_COUPLED);
        (rate * time).rem_euclid(core::f64::consts::TAU)
    }

    /// The cabs of the diggers or the dozers on it.
    pub(crate) const fn cabs(&self) -> Option<&Cabs> {
        if let Some(Hold::Cabs(cabs)) = &self.hold { Some(cabs) } else { None }
    }

    /// The dials of the wheel testers on it.
    pub(crate) const fn dials(&self) -> Option<&Dials> {
        if let Some(Hold::Dials(dials)) = &self.hold { Some(dials) } else { None }
    }

    /// The monster scene and scale bench 6 is on, if it is on it.
    const fn monster(&self) -> Option<(TerrainKind, u32)> {
        match self.bench {
            Bench::Monster(kind, k) => Some((kind, k)),
            _ => None,
        }
    }
}

/// The largest scale a monster scene is built at here. T5, ten vehicles crossing a 128 km world, keeps the ground
/// near each, and at ×8 eighty of them: ×2 keeps it watchable.
const fn largest(kind: TerrainKind) -> u32 {
    if matches!(kind, TerrainKind::Streaming) { 2 } else { 8 }
}

/// The monster scene after `kind`, round from T6 to T1.
fn after(kind: TerrainKind) -> TerrainKind {
    let all = TerrainKind::ALL;
    let at = all.iter().position(|k| *k == kind).unwrap_or(0);
    all.get(at + 1).copied().unwrap_or(TerrainKind::Trench)
}

/// The bench that key `n` opens from `now`: the loader's key, the breaker's and the shovel's go between their benches.
fn pressed(now: Bench, n: u32) -> Option<Bench> {
    let bench = Bench::numbered(n)?;
    Some(match bench {
        Bench::Loading if now == bench => Bench::Quarry,
        Bench::Loading if now == Bench::Quarry => Bench::Crossed,
        Bench::Stony if now == bench => Bench::Paved,
        Bench::Shovel if now == bench => Bench::Navvy,
        bench => bench,
    })
}

/// The keys: a bench by its number, the monster scene and its scale, the ground's wetness, the bench built again.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    let digits = [
        KeyCode::Digit1,
        KeyCode::Digit2,
        KeyCode::Digit3,
        KeyCode::Digit4,
        KeyCode::Digit5,
        KeyCode::Digit6,
        KeyCode::Digit7,
        KeyCode::Digit8,
        KeyCode::Digit9,
        KeyCode::Digit0,
        KeyCode::Minus,
        KeyCode::Equal,
        KeyCode::Backspace,
        KeyCode::Backslash,
        KeyCode::Semicolon,
        KeyCode::Quote,
    ];
    for (n, key) in (1..).zip(digits) {
        if keys.just_pressed(key)
            && let Some(bench) = pressed(lab.bench, n)
        {
            (lab.bench, lab.rebuild) = (bench, true);
        }
    }
    if let Some((kind, k)) = lab.monster() {
        let mut next = (kind, k);
        if keys.just_pressed(KeyCode::Tab) {
            let kind = after(kind);
            next = (kind, k.min(largest(kind)));
        }
        if keys.just_pressed(KeyCode::BracketLeft) && k > 1 {
            next.1 = k / 2;
        }
        if keys.just_pressed(KeyCode::BracketRight) && k < largest(kind) {
            next.1 = k * 2;
        }
        if next != (kind, k) {
            lab.bench = Bench::Monster(next.0, next.1);
            lab.rebuild = true;
        }
    }
    if keys.just_pressed(KeyCode::KeyM) && lab.bench.wets() {
        lab.wet = lab.wet.next();
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::KeyP) {
        lab.site.pump();
    }
    lab.spade = match (keys.pressed(KeyCode::KeyX), keys.pressed(KeyCode::KeyC)) {
        (true, false) => Some(Spade::Dig),
        (false, true) => Some(Spade::Lay),
        _ => None,
    };
    if keys.just_pressed(KeyCode::KeyR) {
        lab.rebuild = true;
    }
}

/// Builds the bench again when asked, clearing what was drawn.
pub(crate) fn rebuild(mut lab: ResMut<Lab>, mut cast: Cast<Thing>) {
    if !lab.rebuild {
        return;
    }
    cast.clear();
    let (bench, wet) = (lab.bench, lab.wet);
    (lab.site, lab.hold) = bench.open(wet);
    lab.frames.clear();
    lab.rebuild = false;
    lab.drawn = false;
}

/// Whether a bench was just built and is not drawn yet.
pub(crate) fn fresh(lab: Res<Lab>) -> bool {
    !lab.drawn
}

/// One beat's four steps, in full, and their times.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if !lab.drawn {
        return;
    }
    let start = Instant::now();
    match lab.at.zip(lab.spade) {
        Some((cell, Spade::Dig)) => lab.site.dig(cell),
        Some((cell, Spade::Lay)) => lab.site.lay(cell),
        None => {}
    }
    let s = lab.site.frame();
    let total = start.elapsed().as_secs_f64() * 1e3;
    lab.frames.push(Frame { total, physics: s.physics, terrain: s.terrain, ground: s.ground });
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What goes round is drawn by its bench's own time: at its start when the bench opens, a sixtieth of a second on after a frame.
    #[test]
    fn what_turns_goes_by_its_benchs_time() {
        let mut lab = Lab::new();
        assert!(lab.turned(3.0).abs() < 1e-12);
        lab.site.frame();
        assert!((lab.turned(3.0) - 3.0 / 60.0).abs() < 1e-12, "{}", lab.turned(3.0));
    }

    /// No bench is without its key, nor missing from the list that the flicker test films.
    #[test]
    fn every_bench_has_its_key_and_is_filmed() {
        let filmed: Vec<String> = crate::benches::benches().into_iter().map(|b| b.name).collect();
        for (number, bench) in (1..100).filter_map(|n| Some((n, Bench::numbered(n)?))) {
            // Pressed once, twice or three times.
            let start = Bench::Monster(TerrainKind::Trench, 1);
            let opens = (1..=16)
                .any(|n| core::iter::successors(pressed(start, n), |b| pressed(*b, n)).take(3).any(|b| b == bench));
            assert!(opens, "bench {number} has no key");
            assert!(filmed.iter().any(|name| name.starts_with(&format!("{number}-"))), "bench {number} is not filmed");
        }
    }
}
