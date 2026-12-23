//! A loaded wagon run to and fro over welded track whose rails the weather warms or cools (`rail.md` §4.3).
//!
//! The track lies 25 mm out of line at its middle, on ballast that trains have settled or that was tamped lately. On the loose ballast a summer's
//! noon is enough: each pass drags the bend a little wider, until a wheel does not follow it. Hotter, it jumps aside at once. In a hard frost a weld with
//! a flaw in it lets go instead, and every wheel strikes the gap.
//!
//! Older track is of 18 m rails bolted end to end with a gap for the summer in every joint, and the same noon leaves it where it lies: its rails grow into their gaps. Where the
//! gaps were left shut, as on track laid on a hot day by eye, it is no better than welded. In the frost the gaps stand as wide as the bolts let them, and the wagon clatters over them.

use kn_align::Piece;
use kn_couple_traction::Welded;
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::buckle::{Ballast, Fish, Track, push};
use kn_rail::creep::Railhead;
use kn_rail_network::{EdgeEnd, EdgeId, End, Joints, Network, Side};
use kn_units::{DeltaKelvin, Kelvin, Meters, Newtons, NewtonsPerMeter, Seconds};

use self::day::Day;
use super::stock::{Stock, level};
use crate::traction::train::profile::table;
use crate::traction::train::vehicle::{Laid, Y25, add};

mod day;

/// The plain track either side of the welded length, and that, m.
const APPROACH: f64 = 60.0;
const WELDED: f64 = 150.0;
/// How far out of line it lies at its middle, and over how far either way, m.
const OUT: [f64; 2] = [0.025, 5.0];
/// What its ballast holds a metre of it by once trains have settled it and lately tamped, N/m: FRA's middle of 100 lb/in, less than half of it.
const HOLDS: [f64; 2] = [17.5e3, 8.0e3];
/// The wagon's speed, m/s, and how hard it is hauled to hold it, N per m/s.
const SPEED: f64 = 40.0 / 3.6;
const HAUL: f64 = 5.0e4;
/// How near the track's ends its middle turns back, m.
const TURNS: f64 = 28.0;
/// How fast the weather changes its rails, K/s: an hour of a summer morning's sun each second or so.
const CHANGES: f64 = 2.0;
/// How fast a day's own clock runs: six minutes a second, the day in four minutes.
const HURRIES: f64 = 360.0;
/// How warm the rails were when they were laid under it, K: 10 °C, an autumn's work.
const LAID: f64 = 283.15;
/// Where the weld with a flaw is, m along the welded length, and how much of what a sound one does it bears: a crack through
/// most of its foot.
const FLAW: (f64, f64) = (60.0, 0.15);
/// A bolted rail's length and where the first joint lies, m; how far a joint has sagged, and over what run, m (ordinary old track's).
const RAIL: [f64; 2] = [18.0, 9.3];
const SAGS: [f64; 2] = [0.002, 0.9];
/// How long it goes on once a wheel is off, s.
const AFTER: f64 = 4.0;

/// The weather its rails stand in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Season {
    /// As cool as they were laid.
    Mild,
    /// A summer's noon on rails laid at 27 °C.
    #[default]
    Summer,
    /// The same on rails laid in winter.
    Heat,
    /// A hard frost.
    Frost,
    /// A clear day in July from four in the morning, its own sun and night sky on the rails.
    Day,
}

impl Season {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Mild => Self::Summer,
            Self::Summer => Self::Heat,
            Self::Heat => Self::Frost,
            Self::Frost => Self::Day,
            Self::Day => Self::Mild,
        }
    }

    /// How much warmer its rails get than they were laid, K. Rails in a clear summer's noon reach 55 to 60 °C.
    /// [`Self::Day`]'s follow their own sky.
    #[must_use]
    pub const fn warmer(self) -> f64 {
        match self {
            Self::Mild | Self::Day => 0.0,
            Self::Summer => 32.0,
            Self::Heat => 52.0,
            Self::Frost => -45.0,
        }
    }
}

/// How its rails meet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Ends {
    /// Welded from end to end.
    #[default]
    Welded,
    /// Bolted, with a 6 mm gap in every joint as cool as they were laid.
    Bolted,
    /// Bolted, with no gap left.
    Shut,
}

impl Ends {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Welded => Self::Bolted,
            Self::Bolted => Self::Shut,
            Self::Shut => Self::Welded,
        }
    }
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// The wagon's speed along the track, m/s.
    pub speed: f64,
    /// How many times it has been through.
    pub passes: u32,
    /// How much warmer the rails are than they were laid, K.
    pub warmer: f64,
    /// What both rails push along themselves with at the middle, N, and would if the track lay straight.
    pub push: [f64; 2],
    /// How far the track has gone aside where it has gone furthest, m.
    pub aside: f64,
    /// How wide the broken rail gapes, m.
    pub gap: f64,
    /// How wide its widest joint stands, m, where its rails are bolted.
    pub joint: Option<f64>,
    /// The hardest blow a wheel has struck a joint or a break with, m/s, since it was built.
    pub blow: f64,
    /// How many of its wheelsets have derailed.
    pub derailed: usize,
    /// The hour, the air's temperature and the rails', K, on a day of its own.
    pub day: Option<(f64, [f64; 2])>,
}

/// The wagon and its track.
pub struct Sunny {
    stock: Stock,
    welded: Welded,
    middle: EdgeId,
    day: Option<Box<Day>>,
    season: Season,
    tamped: bool,
    ends: Ends,
    warmer: f64,
    blow: f64,
    /// Which way it is hauled, and how far along the whole track it is.
    way: f64,
    gone: f64,
    passes: u32,
    down: f64,
}

impl Sunny {
    /// The wagon before the welded length, rolling, its rails as cool as they were laid, on ballast `tamped` lately or settled, and
    /// joined as `ends` has it. `None` if it cannot be built.
    #[must_use]
    pub fn new(season: Season, tamped: bool, ends: Ends) -> Option<Self> {
        let table = table()?;
        let mut network = Network::new();
        let (mut x, mut edges) = (0.0, Vec::new());
        for length in [APPROACH, WELDED, APPROACH] {
            let edge = level(&mut network, (x, 0.0, 0.0), &[Piece::Line { length: Meters::new(length) }])?;
            if let Some(&last) = edges.last() {
                network.join(EdgeEnd { edge: last, end: End::Finish }, EdgeEnd { edge, end: End::Start });
            }
            edges.push(edge);
            x += length;
        }
        let (first, middle, last) = (*edges.first()?, *edges.get(1)?, *edges.last()?);
        network.buffer(EdgeEnd { edge: first, end: End::Start });
        network.buffer(EdgeEnd { edge: last, end: End::Finish });
        let [settled, loose] = HOLDS;
        let holds = if tamped { loose } else { settled };
        let track = Track::concrete(Ballast::granite(NewtonsPerMeter::new(holds)));
        let line = |s: Meters| {
            let [out, over] = OUT;
            let x = (s.value() - 0.5 * WELDED) / over;
            Meters::new(if x.abs() < 1.0 { out * (1.0 - x * x) * (1.0 - x * x) } else { 0.0 })
        };
        let mut welded = Welded::new(&mut network, middle, track, line)?;
        if ends == Ends::Welded {
            welded.flaw(Meters::new(FLAW.0), Side::Inner, track.weld * FLAW.1);
        } else {
            let ([every, first], [dip, run]) = (RAIL.map(Meters::new), SAGS.map(Meters::new));
            let joints = Joints { first, every, stagger: Meters::ZERO, dip, run };
            let laid = if ends == Ends::Shut { Meters::ZERO } else { Fish::FOUR.laid };
            if !welded.fish(&mut network, joints, Fish { laid, ..Fish::FOUR }) {
                return None;
            }
        }
        let day = if season == Season::Day { Some(Box::new(Day::new(&mut network, middle)?)) } else { None };
        let mut world = World::new(Settings::default());
        let lift = table.at(Meters::new(0.0)).lift.value();
        let laid = Laid { network: &network, edge: first, mid: TURNS, speed: SPEED, lift };
        let wagon = add(&mut world, &Y25, &laid)?;
        let stock = Stock::new(world, network, table, vec![wagon]);
        Some(Self {
            stock,
            welded,
            middle,
            day,
            season,
            tamped,
            ends,
            warmer: 0.0,
            blow: 0.0,
            way: 1.0,
            gone: TURNS,
            passes: 0,
            down: 0.0,
        })
    }

    /// The weather.
    #[must_use]
    pub const fn season(&self) -> Season {
        self.season
    }

    /// Whether its ballast was tamped lately.
    #[must_use]
    pub const fn tamped(&self) -> bool {
        self.tamped
    }

    /// How its rails meet.
    #[must_use]
    pub const fn ends(&self) -> Ends {
        self.ends
    }

    /// Changes the weather; the rails follow.
    pub fn turn(&mut self, season: Season) {
        self.season = season;
        let network = &mut self.stock.network;
        self.day = if season == Season::Day { Day::new(network, self.middle).map(Box::new) } else { None };
    }

    /// One step. True a while after a wheel is off.
    pub fn step(&mut self) -> bool {
        let dt = self.stock.world.settings().step.value();
        let speed = self.speed();
        self.gone += speed * dt;
        let whole = 2.0 * APPROACH + WELDED;
        if (self.way > 0.0 && self.gone > whole - TURNS) || (self.way < 0.0 && self.gone < TURNS) {
            self.way = -self.way;
            self.passes += 1;
        }
        if self.stock.derailed() > 0 {
            self.down += dt;
        } else if let Some(body) = self.stock.vehicles.first().map(|v| v.body)
            && let Some(pose) = self.stock.world.pose(body)
        {
            let pull = HAUL * (self.way * SPEED - speed);
            self.stock.world.apply_force(body, pose.rotation * DVec3::X * pull, pose.position);
        }
        let asked = match &mut self.day {
            Some(day) => {
                day.step(&mut self.stock.network, HURRIES * dt);
                day.warmer(Kelvin::new(LAID).unwrap_or(Kelvin::STANDARD_AMBIENT)).value()
            }
            None => self.season.warmer(),
        };
        self.warmer += (asked - self.warmer).clamp(-CHANGES * dt, CHANGES * dt);
        self.welded.warm(DeltaKelvin::new(self.warmer));
        let _ = self.stock.step(|_| Railhead::Dry.adhesion());
        let sets = self.stock.vehicles.iter().flat_map(|v| &v.sets);
        self.blow = sets.clone().flat_map(|s| s.blows()).map(|b| b.value()).fold(self.blow, f64::max);
        self.welded.step(&mut self.stock.network, sets, Seconds::new(dt));
        self.down > AFTER
    }

    /// Its speed along itself, m/s.
    fn speed(&self) -> f64 {
        let Some(body) = self.stock.vehicles.first().map(|v| v.body) else { return 0.0 };
        let ahead = self.stock.world.pose(body).map_or(DVec3::X, |p| p.rotation * DVec3::X);
        self.stock.world.velocity(body).map_or(0.0, |v| v.0.dot(ahead))
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let panel = self.welded.panel();
        let pulls = panel.pull(Meters::new(0.5 * WELDED)).map(Newtons::value);
        let gaps = panel.gaps().map(|(_, _, gap)| gap.value());
        Reading {
            speed: self.speed(),
            passes: self.passes,
            warmer: self.warmer,
            push: [-pulls.iter().sum::<f64>(), push(&panel.track, DeltaKelvin::new(self.warmer)).value()],
            aside: panel.furthest().0.value(),
            gap: gaps.fold(0.0, f64::max),
            joint: panel.joints().map(|(_, _, gap)| gap.value()).reduce(f64::max),
            blow: self.blow,
            derailed: self.stock.derailed(),
            day: self.day.as_ref().and_then(|d| Some((d.hour(), d.warm()?.map(Kelvin::value)))),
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

    /// Where the wagon is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.stock.front().0
    }
}
