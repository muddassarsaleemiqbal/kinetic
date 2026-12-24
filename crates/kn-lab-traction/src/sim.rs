//! The lab's bench: picked and set by keys, built, and stepped for one 60 fps frame every frame, each frame's time
//! kept for the panel. What a key does is [`Lab::act`], a plain function the tests drive.

use std::time::Instant;

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_rail_network::Network;
use kn_shell::Cast;
use kn_stress::seen::Moving;
use kn_stress::traction::bench::car::{Cars, Parked, Tipper};
use kn_stress::traction::bench::corner::Corner;
use kn_stress::traction::bench::crawl::Crawl;
use kn_stress::traction::bench::flat::{FlatTrack, Ground, Specimen, Sweep};
use kn_stress::traction::bench::haul::{Haul, Setting as Hauling};
use kn_terrain_world::World as Soil;

use crate::look::{Laid, Thing};

mod cars;
mod corner;
mod crawl;
mod farm;
mod haul;
mod monster;
mod railway;
#[cfg(test)]
mod tests;
mod tipper;

pub(crate) use cars::{Garage, lines as car_lines};
pub(crate) use corner::lines as corner_lines;
pub(crate) use crawl::{Site, lines as crawl_lines};
pub(crate) use farm::{Farm, Work, Yard};
pub(crate) use haul::lines as haul_lines;
pub(crate) use monster::{Kind, Limits, Monster};
pub(crate) use railway::{Railway, Setting, Station};
pub(crate) use tipper::lines as tipper_lines;

/// Frames the panel's averages and worsts run over.
const WINDOW: usize = 120;
/// Frames the determinism check runs: half a second.
const CHECKED: u32 = 30;

/// What a key asks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Act {
    /// A bench by its number.
    Bench(u8),
    /// The next tyre (bench 1), vehicle (bench 2), machine (bench 3), work (bench 4), station (bench 5) or scene (bench 6).
    Next,
    /// The belt slower or faster (bench 1); the lane change's speed (bench 2); less or more speed, push or tractive effort (bench 5); the scene smaller
    /// or larger (bench 6).
    Less,
    More,
    /// The next ground, the next sweep (bench 1); a wet road, the next test (bench 2); the next ground, the next move (bench 3); the sand or the grease, the turnout's blades (bench 5).
    Ground,
    Sweep,
    /// Air out of the tyre, or in (benches 1 and 4).
    Deflate,
    Inflate,
    /// A nail, a worn tread (bench 1, and bench 5's treads); ABS and worn treads (bench 2); a track's grease let out, a
    /// track put back (bench 3).
    Puncture,
    Wear,
    /// The determinism check (bench 6).
    Check,
    /// The bench started again.
    Rebuild,
}

/// What a round body is drawn as.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Round {
    /// A rail wheelset on its axle.
    Wheelset,
    /// A tyre on its rim: its free radius and its width, m.
    Tyre([f64; 2]),
}

/// The bench on the stand.
pub(crate) enum Rig {
    /// Bench 1.
    Tyre(Box<FlatTrack>),
    /// Bench 2.
    Cars(Box<Cars>),
    /// Bench 3.
    Crawl(Box<Crawl>),
    /// Bench 4.
    Farm(Farm),
    /// Bench 5.
    Railway(Box<Railway>),
    /// Bench 6.
    Monster(Box<Monster>),
    /// Bench 7.
    Corner(Box<Corner>),
    /// Bench 8.
    Tipper(Box<Tipper>),
    /// Bench 9.
    Haul(Box<Haul>),
    /// Nothing could be built: the panel says so.
    Broken,
}

/// One of a rig's worlds to draw: its bodies, how far aside it is laid, and its ground.
pub(crate) struct View<'a> {
    pub(crate) world: &'a World,
    pub(crate) aside: DVec3,
    pub(crate) soil: Option<&'a Soil>,
}

impl Rig {
    /// Its worlds, to draw.
    pub(crate) fn views(&self) -> Vec<View<'_>> {
        match self {
            Self::Cars(c) => vec![View { world: c.world(), aside: DVec3::ZERO, soil: None }],
            Self::Crawl(c) => vec![View { world: c.world(), aside: DVec3::ZERO, soil: Some(c.ground()) }],
            Self::Farm(f) => vec![f.view()],
            Self::Railway(r) => vec![r.view()],
            Self::Monster(m) => m.views(),
            Self::Tipper(t) => vec![View { world: t.world(), aside: DVec3::ZERO, soil: None }],
            Self::Haul(h) => vec![View { world: h.world(), aside: DVec3::ZERO, soil: Some(h.ground()) }],
            Self::Corner(c) => vec![View { world: c.world(), aside: DVec3::ZERO, soil: None }],
            Self::Tyre(_) | Self::Broken => Vec::new(),
        }
    }

    /// The tracks its crawlers go on and what else of them is no body, each with the place among [`Self::views`] of the world it is in. Bench 3 draws
    /// its tracks itself.
    pub(crate) fn moving(&self) -> Vec<(usize, Moving)> {
        match self {
            // A few tractors are drawn finer, by the yard.
            Self::Monster(m) if crate::yard::own(self).is_empty() => m.moving(),
            Self::Crawl(c) => vec![(0, c.moving())],
            _ => Vec::new(),
        }
    }

    /// Where its first machine is, for the camera.
    pub(crate) fn subject(&self) -> Option<DVec3> {
        match self {
            Self::Cars(c) => Some(c.at()),
            Self::Crawl(c) => Some(c.at()),
            Self::Farm(f) => f.subject(),
            Self::Railway(r) => Some(r.subject()),
            Self::Monster(m) => m.subject(),
            Self::Corner(c) => Some(c.links().wheel),
            Self::Tipper(t) => Some(t.at()),
            Self::Haul(h) => Some(h.at()),
            Self::Tyre(_) | Self::Broken => None,
        }
    }

    /// The rails its vehicles run on, to draw.
    pub(crate) fn rails(&self) -> Option<&Network> {
        match self {
            Self::Railway(r) => Some(r.rails()),
            Self::Monster(m) => m.rails(),
            Self::Tyre(_)
            | Self::Cars(_)
            | Self::Crawl(_)
            | Self::Farm(_)
            | Self::Corner(_)
            | Self::Tipper(_)
            | Self::Haul(_)
            | Self::Broken => None,
        }
    }

    /// The bodies of bench 7's corner each in a colour of its own, so that its links are told apart.
    pub(crate) fn painted(&self) -> Vec<(BodyId, [u8; 3])> {
        let Self::Corner(c) = self else { return Vec::new() };
        c.parts().into_iter().zip(crate::palette::LINKS).collect()
    }

    /// The bodies that are wheels, each drawn as what it is.
    pub(crate) fn round(&self) -> Vec<(BodyId, Round)> {
        let tyres =
            |wheels: Vec<(BodyId, [f64; 2])>| wheels.into_iter().map(|(b, size)| (b, Round::Tyre(size))).collect();
        let sets = |axles: Vec<BodyId>| axles.into_iter().map(|b| (b, Round::Wheelset)).collect();
        match self {
            Self::Cars(c) => tyres(c.wheels()),
            Self::Crawl(c) => tyres(c.sprockets()),
            Self::Farm(f) => tyres(f.wheels()),
            Self::Railway(r) => [sets(r.axles()), tyres(r.wheels())].concat(),
            Self::Monster(m) => [sets(m.axles()), tyres(m.wheels())].concat(),
            Self::Corner(c) => tyres(vec![c.wheel()]),
            Self::Tipper(t) => tyres(t.wheels()),
            Self::Tyre(_) | Self::Haul(_) | Self::Broken => Vec::new(),
        }
    }
}

/// A frame's times, ms.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Frame {
    /// The traction's share.
    pub(crate) traction: f64,
    /// The whole.
    pub(crate) total: f64,
}

/// A determinism check's result: the scene, its size and its hashes, on the pool's threads and on one, a pair for each
/// of its sites.
pub(crate) type Checked = (Kind, u32, Vec<(Option<u64>, Option<u64>)>);

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    /// The bench's number.
    pub(crate) bench: u8,
    /// Bench 1's setting.
    pub(crate) tyre: (Specimen, Ground, Sweep),
    /// Bench 2's setting.
    pub(crate) garage: Garage,
    /// Bench 3's setting.
    pub(crate) site: Site,
    /// Bench 4's setting.
    pub(crate) yard: Yard,
    /// Bench 5's setting.
    pub(crate) railway: Setting,
    /// Bench 6's scene, and its size as a step of its sizes.
    pub(crate) scene: (Kind, usize),
    pub(crate) parked: Parked,
    /// Bench 9's setting.
    pub(crate) hauling: Hauling,
    pub(crate) corner: kn_stress::traction::bench::corner::Setting,
    pub(crate) rig: Rig,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<Frame>,
    pub(crate) checked: Option<Checked>,
    pub(crate) rebuild: bool,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
}

impl Lab {
    /// The lab on bench 1, a sedan's tyre on dry asphalt swept through slip angle.
    pub(crate) fn new() -> Self {
        let mut lab = Self {
            bench: 1,
            tyre: Default::default(),
            garage: Garage::default(),
            site: Site::default(),
            yard: Yard::default(),
            railway: Setting::default(),
            scene: (Kind::Crawlers, 0),
            corner: Default::default(),
            parked: tipper::FIRST,
            hauling: haul::FIRST,
            rig: Rig::Broken,
            frames: Vec::new(),
            checked: None,
            rebuild: false,
            drawn: false,
        };
        lab.build();
        lab
    }

    /// Builds the bench afresh from its settings.
    pub(crate) fn build(&mut self) {
        let (specimen, ground, sweep) = self.tyre;
        self.rig = match self.bench {
            1 => FlatTrack::new(specimen, ground, sweep).map(|r| Rig::Tyre(Box::new(r))),
            2 => self.garage.build().map(|c| Rig::Cars(Box::new(c))),
            3 => self.site.build().map(|c| Rig::Crawl(Box::new(c))),
            4 => self.yard.build().map(Rig::Farm),
            5 => Railway::new(&self.railway).map(|r| Rig::Railway(Box::new(r))),
            7 => Corner::new(self.corner).map(|c| Rig::Corner(Box::new(c))),
            8 => Tipper::new(self.parked).map(|t| Rig::Tipper(Box::new(t))),
            9 => Haul::new(self.hauling).map(|h| Rig::Haul(Box::new(h))),
            _ => Monster::new(self.scene.0, self.scene.1).map(|m| Rig::Monster(Box::new(m))),
        }
        .unwrap_or(Rig::Broken);
        self.frames.clear();
        self.drawn = false;
    }

    /// Does what a key asks; returns whether the bench must be built again.
    pub(crate) fn act(&mut self, act: Act) -> bool {
        match (act, &mut self.rig) {
            (Act::Bench(n @ (1..=9)), _) => {
                let new = self.bench != n;
                self.bench = n;
                new
            }
            (Act::Rebuild, _) => true,
            (_, Rig::Tyre(rig)) => {
                match act {
                    Act::Next => {
                        self.tyre.0 = self.tyre.0.next();
                        return true;
                    }
                    Act::Ground => {
                        self.tyre.1 = self.tyre.1.next();
                        rig.set_ground(self.tyre.1);
                    }
                    Act::Sweep => {
                        self.tyre.2 = self.tyre.2.next();
                        rig.set_sweep(self.tyre.2);
                    }
                    Act::Less | Act::More => rig.faster(act == Act::More),
                    Act::Deflate | Act::Inflate => rig.inflate(act == Act::Inflate),
                    Act::Puncture => rig.puncture(),
                    Act::Wear => rig.wear(),
                    _ => {}
                }
                false
            }
            (_, Rig::Cars(_)) => self.garage.act(act),
            (_, Rig::Crawl(rig)) => self.site.act(act, rig),
            (_, Rig::Farm(farm)) => farm.act(act, &mut self.yard),
            (_, Rig::Railway(rig)) => rig.act(act, &mut self.railway),
            (_, Rig::Corner(_)) => corner::act(act, &mut self.corner),
            (_, Rig::Tipper(_)) => tipper::act(act, &mut self.parked),
            (_, Rig::Haul(rig)) => haul::act(act, rig, &mut self.hauling),
            (Act::Next, Rig::Monster(_)) => {
                self.scene = (self.scene.0.next(), 0);
                true
            }
            (Act::Less, Rig::Monster(_)) if self.scene.1 > 0 => {
                self.scene.1 -= 1;
                true
            }
            (Act::More, Rig::Monster(_)) if self.scene.1 + 1 < Kind::STEPS => {
                self.scene.1 += 1;
                true
            }
            (Act::Check, Rig::Monster(_)) => {
                let (kind, step) = self.scene;
                self.checked = Some((kind, kind.size(step), kind.determinism(step, CHECKED)));
                false
            }
            _ => false,
        }
    }

    /// One frame, timed. A run on bench 2, 4, 5 or 7 to 9 that is over is asked to be built again.
    pub(crate) fn frame(&mut self) {
        let start = Instant::now();
        let frame = match &mut self.rig {
            Rig::Tyre(rig) => {
                rig.frame();
                let ms = start.elapsed().as_secs_f64() * 1e3;
                Frame { traction: ms, total: ms }
            }
            Rig::Cars(cars) => {
                self.rebuild |= cars::frame(cars);
                let ms = start.elapsed().as_secs_f64() * 1e3;
                Frame { traction: ms, total: ms }
            }
            Rig::Crawl(rig) => {
                crawl::frame(rig);
                let ms = start.elapsed().as_secs_f64() * 1e3;
                Frame { traction: ms, total: ms }
            }
            Rig::Farm(farm) => {
                self.rebuild |= farm.frame(&mut self.yard);
                let ms = start.elapsed().as_secs_f64() * 1e3;
                Frame { traction: ms, total: ms }
            }
            Rig::Railway(rig) => {
                self.rebuild |= rig.frame();
                let ms = start.elapsed().as_secs_f64() * 1e3;
                Frame { traction: ms, total: ms }
            }
            Rig::Corner(rig) => {
                self.rebuild |= corner::frame(rig);
                let ms = start.elapsed().as_secs_f64() * 1e3;
                Frame { traction: ms, total: ms }
            }
            Rig::Tipper(rig) => {
                self.rebuild |= tipper::frame(rig);
                let ms = start.elapsed().as_secs_f64() * 1e3;
                Frame { traction: ms, total: ms }
            }
            Rig::Haul(rig) => {
                self.rebuild |= haul::frame(rig);
                let ms = start.elapsed().as_secs_f64() * 1e3;
                Frame { traction: ms, total: ms }
            }
            Rig::Monster(m) => m.frame(),
            Rig::Broken => Frame::default(),
        };
        self.frames.push(frame);
        if self.frames.len() > WINDOW {
            self.frames.remove(0);
        }
    }
}

/// The keys, each as an [`Act`].
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    for (key, act) in [
        (KeyCode::Digit1, Act::Bench(1)),
        (KeyCode::Digit2, Act::Bench(2)),
        (KeyCode::Digit3, Act::Bench(3)),
        (KeyCode::Digit4, Act::Bench(4)),
        (KeyCode::Digit5, Act::Bench(5)),
        (KeyCode::Digit6, Act::Bench(6)),
        (KeyCode::Digit7, Act::Bench(7)),
        (KeyCode::Digit8, Act::Bench(8)),
        (KeyCode::Digit9, Act::Bench(9)),
        (KeyCode::Tab, Act::Next),
        (KeyCode::BracketLeft, Act::Less),
        (KeyCode::BracketRight, Act::More),
        (KeyCode::KeyG, Act::Ground),
        (KeyCode::KeyT, Act::Sweep),
        (KeyCode::Minus, Act::Deflate),
        (KeyCode::Equal, Act::Inflate),
        (KeyCode::KeyP, Act::Puncture),
        (KeyCode::KeyL, Act::Wear),
        (KeyCode::KeyH, Act::Check),
        (KeyCode::KeyR, Act::Rebuild),
    ] {
        if keys.just_pressed(key) && lab.act(act) {
            lab.rebuild = true;
        }
    }
}

/// The arrow keys held, as the hands that drive bench 2's vehicle.
pub(crate) fn drive(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    if let Rig::Cars(cars) = &mut lab.rig {
        let held = [KeyCode::ArrowLeft, KeyCode::ArrowRight, KeyCode::ArrowUp, KeyCode::ArrowDown, KeyCode::KeyB];
        cars.hands = cars::hands(held.map(|k| keys.pressed(k)));
    }
}

/// Builds the bench again when asked, clearing what was drawn.
pub(crate) fn rebuild(
    mut commands: Commands,
    mut lab: ResMut<Lab>,
    mut cast: Cast<Thing>,
    laid: Query<Entity, With<Laid>>,
) {
    if !lab.rebuild {
        return;
    }
    cast.clear();
    for entity in &laid {
        commands.entity(entity).despawn();
    }
    lab.build();
    lab.rebuild = false;
}

/// Whether a bench was just built and is not drawn yet.
pub(crate) fn fresh(lab: Res<Lab>) -> bool {
    !lab.drawn
}

/// One beat, once the bench is drawn.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if lab.drawn {
        lab.frame();
    }
}
