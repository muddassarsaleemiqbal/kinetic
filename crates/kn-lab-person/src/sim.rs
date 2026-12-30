//! The lab's state, Bevy-free: the bench, what the keys ask of it, its building, and its frames, each frame's time
//! kept for the panel. The Bevy systems at the end only read keys into [`Act`]s and call these.

use bevy::prelude::*;
use kn_camera::FirstPerson;
use kn_math::DVec3;
use kn_stress::person::bench::determinism;
use kn_stress::person::{PersonBench, PersonKind, Site, SiteSplit};

use kn_shell::Cast;

use crate::look::Thing;

#[cfg(test)]
mod tests;

/// Frames the panel's averages and worsts run over.
pub(crate) const WINDOW: usize = 120;
/// The largest scale a scene is built at.
const LARGEST: u32 = 8;
/// Frames the determinism check runs: two seconds.
const CHECKED: u32 = 120;
/// The push on bench 1's standing worker, N·s (PER-02's 60 N·s at the pelvis).
const PUSH: f64 = 60.0;
/// A turn of the wheel asked by `←` or `→`, rad.
const STEER: f64 = 0.1 * core::f64::consts::TAU;

/// What the overlay shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Overlay {
    /// Each full body's centre of mass and capture point on the ground.
    Balance,
    /// The hands' reach: shoulder to hand.
    Reach,
    /// Physiology and comfort in the panel.
    Comfort,
}

impl Overlay {
    fn next(self) -> Self {
        match self {
            Self::Balance => Self::Reach,
            Self::Reach => Self::Comfort,
            Self::Comfort => Self::Balance,
        }
    }
}

/// What a key asks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Act {
    /// Bench 1 to 10.
    Bench(u8),
    /// Bench 6's next scene.
    Next,
    /// Bench 6's scale halved.
    Smaller,
    /// Bench 6's scale doubled.
    Larger,
    /// The bench built again.
    Reset,
    /// Bench 1's push.
    Push,
    /// Bench 1's block on the standing worker's head.
    Drop,
    /// Bench 1's worker knocked down with a load on their chest, or freed of it.
    Pin,
    /// Bench 1's lightning beside them.
    Strike,
    /// The wind blower to its next speed.
    Blow,
    /// Bench 3's wheel turned by this many rad.
    Steer(f64),
    /// Bench 3's operator's belt taken off or put on.
    Belt,
    /// Bench 4's rungs wet or dry, and the climb again.
    Wet,
    /// Bench 4's rung broken under the climber's hand.
    Break,
    /// Bench 6's determinism check.
    Check,
    /// Bench 7's supply switched off; bench 3's door locked or unlocked.
    Off,
    /// The first person's eyes, or the flying camera.
    View,
    /// The next overlay.
    Overlay,
    /// The panel shown or hidden.
    Panel,
}

/// The lab's state.
pub(crate) struct Lab {
    /// The bench's number, 1 to 10.
    pub(crate) bench: u8,
    /// Bench 6's scene and scale.
    pub(crate) kind: PersonKind,
    pub(crate) scale: u32,
    /// Bench 4's rungs wet.
    pub(crate) wet: bool,
    pub(crate) site: Site,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<SiteSplit>,
    /// The last determinism check: its scene and scale, and its hashes on one thread and ten.
    pub(crate) checked: Option<(PersonKind, u32, [Option<u64>; 2])>,
    pub(crate) first_person: bool,
    pub(crate) camera: FirstPerson,
    pub(crate) overlay: Overlay,
    pub(crate) panel: bool,
    /// A line for the panel when something could not be done.
    pub(crate) note: String,
    /// Asked to build the bench again.
    pub(crate) rebuild: bool,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
}

/// The lab, a Bevy resource.
#[derive(Resource)]
pub(crate) struct LabRes(pub(crate) Lab);

/// The scene after `kind`, round from the last to the first.
pub(crate) fn after(kind: PersonKind) -> PersonKind {
    let all = PersonKind::EVERY;
    let at = all.iter().position(|&k| k == kind).map_or(0, |i| i + 1);
    all.get(at).or_else(|| all.first()).copied().unwrap_or(kind)
}

impl Lab {
    /// The scene bench 6 opens on.
    pub(crate) const FIRST_SCENE: PersonKind = PersonKind::Platforms;

    /// The lab on bench 1, built.
    pub(crate) fn new() -> Self {
        let mut lab = Self {
            bench: 1,
            kind: Self::FIRST_SCENE,
            scale: 1,
            wet: false,
            site: Site::new(),
            frames: Vec::new(),
            checked: None,
            first_person: false,
            camera: FirstPerson::new(),
            overlay: Overlay::Balance,
            panel: true,
            note: String::new(),
            rebuild: false,
            drawn: false,
        };
        lab.build();
        lab
    }

    /// Does what `act` asks; whether the bench must be built again.
    pub(crate) fn act(&mut self, act: Act) -> bool {
        let rebuild = match act {
            Act::Bench(n) if (n == 6 || PersonBench::numbered(n).is_some()) && n != self.bench => {
                self.bench = n;
                true
            }
            Act::Next if self.bench == 6 => {
                self.kind = after(self.kind);
                true
            }
            Act::Smaller if self.bench == 6 && self.scale > 1 => {
                self.scale /= 2;
                true
            }
            Act::Larger if self.bench == 6 && self.scale < LARGEST => {
                self.scale *= 2;
                true
            }
            Act::Reset => true,
            Act::Push if self.bench == 1 => {
                self.site.push(0, DVec3::X * PUSH);
                false
            }
            Act::Drop if self.bench == 1 => {
                self.site.drop_on(0);
                false
            }
            // The swimmer, third of the bench's walkers.
            Act::Drop if self.bench == 2 => {
                self.site.drop_on(2);
                false
            }
            Act::Pin if self.bench == 1 => {
                self.site.pin(0);
                false
            }
            Act::Strike if self.bench == 1 => {
                self.site.strike(0);
                false
            }
            Act::Blow => {
                self.site.blow();
                false
            }
            Act::Steer(by) if self.bench == 3 => {
                self.site.steer(by);
                false
            }
            Act::Belt if self.bench == 3 => {
                self.site.unbuckle();
                false
            }
            Act::Wet if self.bench == 4 => {
                self.wet = !self.wet;
                true
            }
            Act::Break if self.bench == 4 => {
                let _ = self.site.break_rung();
                false
            }
            Act::Check if self.bench == 6 => {
                self.checked = Some((self.kind, self.scale, determinism(self.kind, self.scale, CHECKED)));
                false
            }
            Act::Off if self.bench == 7 => {
                self.site.switch_off();
                false
            }
            Act::Off if self.bench == 3 => {
                self.site.lock();
                false
            }
            Act::Off if self.bench == 8 => {
                if let Some(tools) = self.site.tools_mut() {
                    tools.jack.jack.open = !tools.jack.jack.open;
                    tools.douser.light();
                }
                false
            }
            Act::View => {
                self.first_person = !self.first_person;
                self.camera = FirstPerson::new();
                false
            }
            Act::Overlay => {
                self.overlay = self.overlay.next();
                false
            }
            Act::Panel => {
                self.panel = !self.panel;
                false
            }
            _ => false,
        };
        self.rebuild |= rebuild;
        rebuild
    }

    /// Builds the bench on the stand.
    pub(crate) fn build(&mut self) {
        let built = match PersonBench::numbered(self.bench) {
            Some(bench) => bench.build(self.wet),
            None => self.kind.build(self.scale),
        };
        self.note.clear();
        self.site = built.unwrap_or_else(|_| {
            self.note = "the bench could not be built".to_owned();
            Site::new()
        });
        self.frames.clear();
        self.camera = FirstPerson::new();
        self.rebuild = false;
        self.drawn = false;
    }

    /// One frame's four steps, in full, and their times.
    pub(crate) fn frame(&mut self) {
        let split = self.site.frame();
        self.frames.push(split);
        if self.frames.len() > WINDOW {
            self.frames.remove(0);
        }
    }

    /// The asked turn of the wheel, rad.
    pub(crate) const STEER: f64 = STEER;
}

/// The keys, as acts.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<LabRes>) {
    let lab = &mut lab.0;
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
    ];
    for (n, key) in (1_u8..).zip(digits) {
        if keys.just_pressed(key) {
            lab.act(Act::Bench(n));
        }
    }
    for (key, act) in [
        (KeyCode::Tab, Act::Next),
        (KeyCode::BracketLeft, Act::Smaller),
        (KeyCode::BracketRight, Act::Larger),
        (KeyCode::KeyR, Act::Reset),
        (KeyCode::KeyP, Act::Push),
        (KeyCode::KeyB, Act::Drop),
        (KeyCode::KeyC, Act::Pin),
        (KeyCode::KeyL, Act::Strike),
        (KeyCode::KeyN, Act::Blow),
        (KeyCode::ArrowLeft, Act::Steer(Lab::STEER)),
        (KeyCode::ArrowRight, Act::Steer(-Lab::STEER)),
        (KeyCode::KeyU, Act::Belt),
        (KeyCode::KeyI, Act::Wet),
        (KeyCode::KeyX, Act::Break),
        (KeyCode::KeyH, Act::Check),
        (KeyCode::KeyK, Act::Off),
        (KeyCode::KeyV, Act::View),
        (KeyCode::KeyO, Act::Overlay),
        (KeyCode::F3, Act::Panel),
    ] {
        if keys.just_pressed(key) {
            lab.act(act);
        }
    }
}

/// Builds the bench again when asked, clearing what was drawn.
pub(crate) fn rebuild(mut lab: ResMut<LabRes>, mut cast: Cast<Thing>) {
    if !lab.0.rebuild {
        return;
    }
    cast.clear();
    lab.0.build();
}

/// Whether a scene was just built and is not drawn yet.
pub(crate) fn fresh(lab: Res<LabRes>) -> bool {
    !lab.0.drawn
}

/// One beat of the bench, once drawn.
pub(crate) fn step(mut lab: ResMut<LabRes>) {
    if lab.0.drawn {
        lab.0.frame();
    }
}
