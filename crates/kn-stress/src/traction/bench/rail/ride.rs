//! A wagon or a coach on its springs over track as rough as its class lets it be (`rail.md` §6.1, §7).

use kn_align::Piece;
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail_network::{EdgeEnd, End, Network, Roughness};
use kn_units::Meters;

use super::stock::{Stock, level};
use crate::traction::train::profile::table;
use crate::traction::train::vehicle::{COACH, COACH_DAMPED, Design, Laid, Vehicle, Y25, Y25_EMPTY, add};

/// The track's length, the true track before it and where on that the wagon starts, m.
const TRACK: f64 = 8_000.0;
const BEFORE: f64 = 50.0;
const START: f64 = 25.0;
/// What shoves it aside as it starts, a share of its weight, and for how many steps: a gust, to set it swaying.
const SHOVE: (f64, usize) = (0.1, 60);
/// Its speeds, m/s: least, most and a key's step of 10 km/h.
const SPEEDS: (f64, f64, f64) = (10.0 / 3.6, 320.0 / 3.6, 10.0 / 3.6);
/// How hard it is hauled to hold its speed, N per m/s.
const HAUL: f64 = 1.0e5;
/// The track classes a key steps through: 1 the roughest that carries traffic, 6 the best; and one that lies true.
const CLASSES: (u8, u8) = (1, 6);
/// The time its readings are taken over, s.
const OVER: f64 = 2.0;
/// Which of the many tracks of its class it is.
const SEED: u64 = 7;

/// What rides.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Load {
    /// A wagon on Y25 bogies, empty, of 22 t.
    #[default]
    Empty,
    /// The same, of 90 t.
    Full,
    /// A coach of 45 t on two sets of springs.
    Coach,
    /// The coach with yaw dampers between its body and its bogies.
    Damped,
}

impl Load {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Empty => Self::Full,
            Self::Full => Self::Coach,
            Self::Coach => Self::Damped,
            Self::Damped => Self::Empty,
        }
    }
}

/// What it is built with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Setting {
    /// Its speed, m/s.
    pub speed: f64,
    /// What it is.
    pub load: Load,
    /// The track's class (FRA's); none for track that lies true.
    pub class: Option<u8>,
}

impl Default for Setting {
    fn default() -> Self {
        Self { speed: 80.0 / 3.6, load: Load::Empty, class: Some(4) }
    }
}

impl Setting {
    const fn design(&self) -> Design {
        match self.load {
            Load::Empty => Y25_EMPTY,
            Load::Full => Y25,
            Load::Coach => COACH,
            Load::Damped => COACH_DAMPED,
        }
    }

    /// A key's step faster or slower.
    #[must_use]
    pub fn faster(self, faster: bool) -> Self {
        let (least, most, step) = SPEEDS;
        Self { speed: (self.speed + if faster { step } else { -step }).clamp(least, most), ..self }
    }

    /// The next track: a class better, then one that lies true, then the worst.
    #[must_use]
    pub fn next_track(self) -> Self {
        let (worst, best) = CLASSES;
        let class = match self.class {
            Some(c) if c < best => Some(c + 1),
            Some(_) => None,
            None => Some(worst),
        };
        Self { class, ..self }
    }
}

/// What it shows, over the last two seconds where it is over a time.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// Its speed, m/s.
    pub speed: f64,
    /// Its body's root mean square acceleration up and across, m/s².
    pub shakes: [f64; 2],
    /// The lightest any wheel stood on its rail, as a share of its load at rest.
    pub lightest: f64,
    /// The least and the most any of its springs were pressed, m.
    pub pressed: [f64; 2],
    /// The furthest its leading wheelset went off the track's middle, m.
    pub sway: f64,
    /// How many wheelsets have derailed.
    pub derailed: usize,
}

/// One step's share of a reading.
#[derive(Clone, Copy, Default)]
struct Moment {
    shook: [f64; 2],
    lightest: f64,
    pressed: [f64; 2],
    sway: f64,
}

/// The wagon and its track.
pub struct Ride {
    stock: Stock,
    setting: Setting,
    /// The last two seconds, latest last, and its body's velocity a step ago.
    past: Vec<Moment>,
    was: DVec3,
}

impl Ride {
    /// The wagon rolling at its speed as `setting` has it. `None` if it cannot be built.
    #[must_use]
    pub fn new(setting: Setting) -> Option<Self> {
        let table = table()?;
        let mut network = Network::new();
        let line = |length: f64| Piece::Line { length: Meters::new(length) };
        let before = level(&mut network, (0.0, 0.0, 0.0), &[line(BEFORE)])?;
        let edge = level(&mut network, (BEFORE, 0.0, 0.0), &[line(TRACK)])?;
        network.join(EdgeEnd { edge: before, end: End::Finish }, EdgeEnd { edge, end: End::Start });
        network.buffer(EdgeEnd { edge, end: End::Finish });
        if let Some(class) = setting.class
            && !network.roughen(edge, Roughness::class(class, SEED))
        {
            return None;
        }
        let mut world = World::new(Settings::default());
        let design = setting.design();
        let lift = table.at(Meters::new(0.0)).lift.value();
        let laid = Laid { network: &network, edge: before, mid: START, speed: setting.speed, lift };
        let wagon = add(&mut world, &design, &laid)?;
        let was = DVec3::X * setting.speed;
        let stock = Stock::new(world, network, table, vec![wagon]);
        Some(Self { stock, setting, past: Vec::new(), was })
    }

    /// What it was built with.
    #[must_use]
    pub const fn setting(&self) -> Setting {
        self.setting
    }

    /// One step. True at the track's end.
    pub fn step(&mut self) -> bool {
        let Some(body) = self.stock.vehicles.first().map(|v| v.body) else { return true };
        if self.stock.derailed() == 0 {
            let (Some(pose), Some((v, _))) = (self.stock.world.pose(body), self.stock.world.velocity(body)) else {
                return true;
            };
            let (shove, steps) = SHOVE;
            let gust = if self.past.len() < steps { shove * self.setting.design().mass() * 9.806_65 } else { 0.0 };
            let hauled = DVec3::X * (HAUL * (self.setting.speed - v.x));
            self.stock.world.apply_force(body, hauled + DVec3::Z * gust, pose.position);
        }
        let _ = self.stock.step(|_| Railhead::Dry.adhesion());
        let dt = self.stock.world.settings().step.value();
        let Some((v, _)) = self.stock.world.velocity(body) else { return true };
        let shook = (v - self.was) / dt;
        self.was = v;
        let rest = 9.806_65 * self.setting.design().mass() / 8.0;
        let mut now =
            Moment { shook: [shook.y, shook.z], lightest: f64::INFINITY, pressed: [f64::INFINITY, 0.0], sway: 0.0 };
        for set in self.stock.sets() {
            for wheel in self.stock.wheels(set).into_iter().flatten() {
                now.lightest = now.lightest.min((wheel.load / rest).max(0.0));
            }
        }
        for pressed in self.stock.vehicles.iter().flat_map(Vehicle::pressed) {
            let [least, most] = now.pressed;
            now.pressed = [least.min(pressed), most.max(pressed)];
        }
        now.sway = self.stock.sets().next().and_then(|s| self.stock.shift(s)).map_or(0.0, f64::abs);
        self.past.push(now);
        if count(self.past.len()) > OVER / dt {
            self.past.remove(0);
        }
        self.stock.front().0.x > BEFORE + TRACK - START
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let mean = |k: usize| {
            let squares: f64 = self.past.iter().filter_map(|m| m.shook.get(k)).map(|a| a * a).sum();
            libm::sqrt(squares / count(self.past.len()).max(1.0))
        };
        let least = |f: fn(&Moment) -> f64| self.past.iter().map(f).fold(f64::INFINITY, f64::min);
        let most = |f: fn(&Moment) -> f64| self.past.iter().map(f).fold(0.0, f64::max);
        Reading {
            speed: self.stock.front().1.value(),
            shakes: [mean(0), mean(1)],
            lightest: least(|m| m.lightest),
            pressed: [least(|m| m.pressed[0]), most(|m| m.pressed[1])],
            sway: most(|m| m.sway),
            derailed: self.stock.derailed(),
        }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.stock.world
    }

    /// Its wheelsets' bodies, to draw their wheels.
    #[must_use]
    pub fn axles(&self) -> Vec<BodyId> {
        self.stock.axles()
    }

    /// The track, to draw.
    #[must_use]
    pub const fn network(&self) -> &Network {
        &self.stock.network
    }

    /// Where it is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.stock.front().0
    }
}

/// A count as a number.
fn count(n: usize) -> f64 {
    u32::try_from(n).map_or(f64::INFINITY, f64::from)
}
