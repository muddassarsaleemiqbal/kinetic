//! Bench 5's eleven stations: what a key does to each, its frame, and what it shows.

use kn_math::DVec3;
use kn_physics::{BodyId, Pose, World};
use kn_rail_network::Network;
use kn_stress::traction::bench::rail::{
    Angle, Burning, Climb, Diamond, Driver, Ends, Leaves, Ride, Riding, Road, Season, Shunt, Siding, Sleepers, Sunny,
    Sway, Tread, Turnout,
};

use super::{Act, View};
use crate::palette::Tone;
use lines::{
    climb_lines, diamond_lines, hot_lines, leaves_lines, ride_lines, road_lines, shunt_lines, siding_lines, sway_lines,
    turnout_lines, weather_lines,
};

mod lines;

/// Steps a 60 fps frame.
const STEPS: u32 = 4;
/// Frames a lone wheelset is watched on the sleepers before its run starts again: five seconds.
const DERAILED: u32 = 300;

/// Which station.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Station {
    /// The lone wheelset swaying.
    Sway,
    /// The train through the leaves.
    Leaves,
    /// The wheelset pushed up its flange.
    Climb,
    /// The wagon through the turnout.
    Turnout,
    /// The shunter through its points and into its stop.
    Shunt,
    /// The wagon over a track that crosses its own.
    Diamond,
    /// The wagon on its springs over rough track.
    Ride,
    /// The wagon round the old siding.
    Siding,
    /// The wagon over welded track in the heat and the frost.
    Weather,
    /// The wagon with a broken axle bearing.
    HotBox,
    /// The road over the railway.
    Road,
}

impl Station {
    /// The next one round.
    pub(crate) const fn next(self) -> Self {
        match self {
            Self::Sway => Self::Leaves,
            Self::Leaves => Self::Climb,
            Self::Climb => Self::Turnout,
            Self::Turnout => Self::Shunt,
            Self::Shunt => Self::Diamond,
            Self::Diamond => Self::Ride,
            Self::Ride => Self::Siding,
            Self::Siding => Self::Weather,
            Self::Weather => Self::HotBox,
            Self::HotBox => Self::Road,
            Self::Road => Self::Sway,
        }
    }

    /// Its keys.
    pub(crate) const fn keys(self) -> &'static str {
        match self {
            Self::Sway => "[ ] speed  L tread  T lathe",
            Self::Leaves => "[ ] notch  G sand",
            Self::Climb => "[ ] push  G grease",
            Self::Turnout => "T throw the blades  G take up the check rails",
            Self::Shunt => "[ ] speed, and back  G creep control  T throw the points  L a stone in them  P brakes",
            Self::Diamond => "L the angle they cross at  G take up the check rails",
            Self::Ride => "[ ] speed  L load  G track  P brakes  T on air: 80 get on, then a spring bursts",
            Self::Siding => "L what its sleepers are",
            Self::Weather => "L the weather  G its ballast  T welded or bolted",
            Self::HotBox => "L its bearing broken or sound",
            Self::Road => "L the car waits, breaks down on the track or drives through  G its batteries full or flat",
        }
    }
}

/// What the stations are built with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Setting {
    pub(crate) station: Station,
    /// The lone wheelset's speed, m/s, and its treads.
    pub(crate) sway: (f64, Tread),
    /// Whether the turnout starts set for its diverging route.
    pub(crate) diverging: bool,
    /// The angle the crossing's tracks meet at.
    pub(crate) angle: Angle,
    /// The wagon's speed, its load and its track.
    pub(crate) ride: Riding,
    /// What the old siding's bad stretch lies on.
    pub(crate) sleepers: Sleepers,
    /// The weather the track stands in, whether its ballast was tamped lately, and how its rails meet.
    pub(crate) season: (Season, bool, Ends),
    /// Whether the wagon's axle bearing has broken.
    pub(crate) broken: bool,
    /// What the car at the level crossing does, and whether the barriers' batteries are flat.
    pub(crate) road: (Driver, bool),
}

impl Default for Setting {
    fn default() -> Self {
        Self {
            station: Station::Sway,
            sway: (20.0, Tread::New),
            diverging: true,
            angle: Angle::Eighth,
            ride: Riding::default(),
            sleepers: Sleepers::Rotten,
            season: (Season::Summer, true, Ends::Welded),
            broken: true,
            road: (Driver::Waits, false),
        }
    }
}

enum Run {
    Sway(Sway),
    Leaves(Leaves),
    Climb(Climb),
    Turnout(Turnout),
    Shunt(Box<Shunt>),
    Diamond(Diamond),
    Ride(Ride),
    Siding(Siding),
    Weather(Sunny),
    HotBox(Burning),
    Road(Box<Road>),
}

/// A station on bench 5.
pub(crate) struct Railway {
    run: Run,
    /// Frames since the lone wheelset derailed.
    lying: u32,
}

/// Does what a key asks at the track in the weather, `season` its weather, whether it is tamped, and how its rails are joined; returns
/// whether it must be laid again.
fn weather(sunny: &mut Sunny, act: Act, season: &mut (Season, bool, Ends)) -> bool {
    match act {
        Act::Wear => {
            season.0 = season.0.next();
            sunny.turn(season.0);
            false
        }
        Act::Ground => {
            season.1 = !season.1;
            true
        }
        Act::Sweep => {
            season.2 = season.2.next();
            true
        }
        _ => false,
    }
}

impl Railway {
    /// The station `setting` names. `None` if it cannot be built.
    pub(crate) fn new(setting: &Setting) -> Option<Self> {
        let run = match setting.station {
            Station::Sway => Run::Sway(Sway::new(setting.sway.0, setting.sway.1)?),
            Station::Leaves => Run::Leaves(Leaves::new()?),
            Station::Climb => Run::Climb(Climb::new()?),
            Station::Turnout => Run::Turnout(Turnout::new(setting.diverging)?),
            Station::Shunt => Run::Shunt(Box::new(Shunt::new()?)),
            Station::Diamond => Run::Diamond(Diamond::new(setting.angle)?),
            Station::Ride => Run::Ride(Ride::new(setting.ride)?),
            Station::Siding => Run::Siding(Siding::new(setting.sleepers)?),
            Station::Road => Run::Road(Box::new(Road::new(setting.road.0, if setting.road.1 { 0.0 } else { 0.9 })?)),
            Station::HotBox => Run::HotBox(Burning::new(setting.broken)?),
            Station::Weather => {
                let (season, tamped, ends) = setting.season;
                Run::Weather(Sunny::new(season, tamped, ends)?)
            }
        };
        Some(Self { run, lying: 0 })
    }

    /// Does what a key asks, `setting` changed with it; returns whether the station must be built again.
    pub(super) fn act(&mut self, act: Act, setting: &mut Setting) -> bool {
        match (act, &mut self.run) {
            (Act::Next, _) => {
                setting.station = setting.station.next();
                true
            }
            (Act::Less | Act::More, Run::Sway(_)) => {
                let new = Sway::step_speed(setting.sway.0, act == Act::More);
                let changed = (new - setting.sway.0).abs() > 0.0;
                setting.sway.0 = new;
                changed
            }
            (Act::Wear, Run::Sway(_)) => {
                setting.sway.1 = setting.sway.1.next();
                true
            }
            (_, Run::Leaves(s)) => {
                match act {
                    Act::Less | Act::More => s.set_notch(act == Act::More),
                    Act::Ground => s.sanding = !s.sanding,
                    _ => {}
                }
                false
            }
            (_, Run::Climb(s)) => {
                match act {
                    Act::Less | Act::More => s.set_push(act == Act::More),
                    Act::Ground => s.grease(),
                    _ => {}
                }
                false
            }
            (Act::Sweep, Run::Sway(s)) => {
                let _ = s.turn();
                false
            }
            (_, Run::Shunt(s)) => {
                drive(s, act);
                false
            }
            (Act::Sweep, Run::Ride(s)) => {
                s.next_event();
                false
            }
            (Act::Puncture, Run::Ride(s)) => {
                s.brake();
                false
            }
            (_, Run::Ride(_)) => {
                let asked = setting.ride;
                setting.ride = match act {
                    Act::Less | Act::More => asked.faster(act == Act::More),
                    Act::Wear => Riding { load: asked.load.next(), ..asked },
                    Act::Ground => asked.next_track(),
                    _ => asked,
                };
                setting.ride != asked
            }
            (Act::Wear, Run::Siding(_)) => {
                setting.sleepers = setting.sleepers.next();
                true
            }
            (_, Run::Weather(s)) => weather(s, act, &mut setting.season),
            (Act::Wear, Run::Road(_)) => {
                setting.road.0 = setting.road.0.next();
                true
            }
            (Act::Ground, Run::Road(_)) => {
                setting.road.1 = !setting.road.1;
                true
            }
            (Act::Wear, Run::HotBox(_)) => {
                setting.broken = !setting.broken;
                true
            }
            (Act::Wear, Run::Diamond(_)) => {
                setting.angle = setting.angle.next();
                true
            }
            (Act::Ground, Run::Diamond(s)) => {
                s.lift_checks();
                false
            }
            (_, Run::Turnout(s)) => {
                match act {
                    Act::Sweep => s.throw(),
                    Act::Ground => s.lift_checks(),
                    _ => {}
                }
                false
            }
            _ => false,
        }
    }

    /// One 60 fps frame. True once the run is over and must start again.
    pub(super) fn frame(&mut self) -> bool {
        let mut over = false;
        for _ in 0..STEPS {
            over |= match &mut self.run {
                Run::Sway(s) => s.step(),
                Run::Leaves(s) => s.step(),
                Run::Climb(s) => {
                    s.step();
                    false
                }
                Run::Turnout(s) => s.step(),
                Run::Shunt(s) => s.step(),
                Run::Diamond(s) => s.step(),
                Run::Ride(s) => s.step(),
                Run::Siding(s) => s.step(),
                Run::Weather(s) => s.step(),
                Run::HotBox(s) => s.step(),
                Run::Road(s) => s.step(),
            };
        }
        let lying = match &self.run {
            Run::Sway(s) => s.reading().derailed,
            Run::Climb(s) => s.reading().derailed,
            Run::Ride(s) => s.reading().derailed > 0,
            Run::Leaves(_)
            | Run::Turnout(_)
            | Run::Shunt(_)
            | Run::Diamond(_)
            | Run::Siding(_)
            | Run::Weather(_)
            | Run::HotBox(_)
            | Run::Road(_) => false,
        };
        self.lying += u32::from(lying);
        over || self.lying > DERAILED
    }

    fn world(&self) -> &World {
        match &self.run {
            Run::Sway(s) => s.world(),
            Run::Leaves(s) => s.world(),
            Run::Climb(s) => s.world(),
            Run::Turnout(s) => s.world(),
            Run::Shunt(s) => s.world(),
            Run::Diamond(s) => s.world(),
            Run::Ride(s) => s.world(),
            Run::Siding(s) => s.world(),
            Run::Weather(s) => s.world(),
            Run::HotBox(s) => s.world(),
            Run::Road(s) => s.world(),
        }
    }

    /// Its world, to draw.
    pub(super) fn view(&self) -> View<'_> {
        View { world: self.world(), aside: DVec3::ZERO, soil: None }
    }

    /// The rails it runs on, to draw.
    pub(crate) fn rails(&self) -> &Network {
        match &self.run {
            Run::Sway(s) => s.network(),
            Run::Leaves(s) => s.network(),
            Run::Climb(s) => s.network(),
            Run::Turnout(s) => s.network(),
            Run::Shunt(s) => s.network(),
            Run::Diamond(s) => s.network(),
            Run::Ride(s) => s.network(),
            Run::Siding(s) => s.network(),
            Run::Weather(s) => s.network(),
            Run::HotBox(s) => s.network(),
            Run::Road(s) => s.network(),
        }
    }

    /// Its wheelsets' bodies.
    pub(super) fn axles(&self) -> Vec<BodyId> {
        match &self.run {
            Run::Sway(s) => s.axles(),
            Run::Leaves(s) => s.axles(),
            Run::Climb(s) => s.axles(),
            Run::Turnout(s) => s.axles(),
            Run::Shunt(s) => s.axles(),
            Run::Diamond(s) => s.axles(),
            Run::Ride(s) => s.axles(),
            Run::Siding(s) => s.axles(),
            Run::Weather(s) => s.axles(),
            Run::HotBox(s) => s.axles(),
            Run::Road(s) => s.axles(),
        }
    }

    /// Where the leaves lie along its straight track, m.
    pub(crate) const fn leaves(&self) -> Option<[f64; 2]> {
        match &self.run {
            Run::Leaves(_) => Some(Leaves::lying()),
            Run::Shunt(_) => Some(Shunt::lying()),
            Run::Sway(_)
            | Run::Climb(_)
            | Run::Turnout(_)
            | Run::Diamond(_)
            | Run::Ride(_)
            | Run::Siding(_)
            | Run::Weather(_)
            | Run::HotBox(_)
            | Run::Road(_) => None,
        }
    }

    /// The train on wet leaves, whose locomotive's motors are drawn.
    pub(crate) fn hauls(&self) -> Option<&Leaves> {
        if let Run::Leaves(s) = &self.run { Some(s) } else { None }
    }

    /// The shunter, whose motors, points and stops are drawn.
    pub(crate) fn shunt(&self) -> Option<&Shunt> {
        if let Run::Shunt(s) = &self.run { Some(s) } else { None }
    }

    /// How far its track has gone off its line, m, and its rails apart, where it can.
    pub(crate) fn slewed(&self) -> Option<f64> {
        let Run::Weather(s) = &self.run else { return None };
        let r = s.reading();
        Some(r.aside + r.gap)
    }

    /// The tyred wheels in it, with each tyre's radius and width.
    pub(super) fn wheels(&self) -> Vec<(BodyId, [f64; 2])> {
        if let Run::Road(s) = &self.run { s.wheels() } else { Vec::new() }
    }

    /// Where its level crossing's lights stand on their posts, and which of each post's amber and two reds are lit.
    pub(crate) fn lamps(&self) -> Option<[(DVec3, [bool; 3]); 2]> {
        if let Run::Road(s) = &self.run { Some(s.lamps()) } else { None }
    }

    /// Where its hot axle box is, how it is turned and how hot its journal is, K; whether its axle has broken off in it.
    pub(crate) fn hot(&self) -> Option<(Pose, f64, bool)> {
        let Run::HotBox(s) = &self.run else { return None };
        s.journal()
    }

    /// Where its first vehicle is.
    pub(super) fn subject(&self) -> DVec3 {
        match &self.run {
            Run::Sway(s) => s.front(),
            Run::Leaves(s) => s.front(),
            Run::Climb(s) => s.front(),
            Run::Turnout(s) => s.front(),
            Run::Shunt(s) => s.front(),
            Run::Diamond(s) => s.front(),
            Run::Ride(s) => s.front(),
            Run::Siding(s) => s.front(),
            Run::Weather(s) => s.front(),
            Run::HotBox(s) => s.front(),
            Run::Road(s) => s.front(),
        }
    }

    /// What it is doing.
    pub(crate) fn lines(&self) -> Vec<(String, Tone)> {
        match &self.run {
            Run::Sway(s) => sway_lines(s),
            Run::Leaves(s) => leaves_lines(s),
            Run::Climb(s) => climb_lines(s),
            Run::Turnout(s) => turnout_lines(s),
            Run::Shunt(s) => shunt_lines(s),
            Run::Diamond(s) => diamond_lines(s),
            Run::Ride(s) => ride_lines(s),
            Run::Siding(s) => siding_lines(s),
            Run::Weather(s) => weather_lines(s),
            Run::HotBox(s) => hot_lines(s),
            Run::Road(s) => road_lines(s),
        }
    }
}

/// What a key does to the shunter: its driver's controller, creep control and brakes, and the points before it.
fn drive(s: &mut Shunt, act: Act) {
    match act {
        Act::Less | Act::More => s.ask(act == Act::More),
        Act::Ground => s.heed(),
        Act::Sweep => s.throw(),
        Act::Wear => s.stone(),
        Act::Puncture => s.brake(!s.braked()),
        _ => {}
    }
}
