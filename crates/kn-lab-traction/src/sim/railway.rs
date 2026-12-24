//! Bench 5's ten stations: what a key does to each, its frame, and what it shows.

use kn_math::DVec3;
use kn_physics::{BodyId, Pose, World};
use kn_rail::creep::Railhead;
use kn_rail::hotbox::State;
use kn_rail::level::Lights;
use kn_rail_network::Network;
use kn_stress::traction::bench::rail::{
    Angle, Burning, Climb, Diamond, Driver, Ends, Leaves, Load, Ride, Riding, Road, Season, Shunt, Siding, Sleepers,
    Sunny, Sway, Tread, Turnout,
};

use super::{Act, View};
use crate::palette::Tone;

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

fn sway_lines(s: &Sway) -> Vec<(String, Tone)> {
    let r = s.reading();
    let (asked, tread) = s.setting();
    let tread = match tread {
        Tread::New => "new 1:40",
        Tread::Hollow => "worn 1:10",
        Tread::Wearing => "S1002",
    };
    let m = |x: Option<f64>| x.map_or_else(|| "no".to_owned(), |x| format!("{x:.1} m"));
    let state = if r.derailed {
        ("derailed, running on the sleepers", Tone::Bad)
    } else if r.flanging {
        ("a flange strikes its rail", Tone::Busy)
    } else {
        ("on its treads", Tone::Good)
    };
    let mut out = vec![
        (format!("bench 5, a lone wheelset, 5 t on it, at {:.0} km/h on {tread} treads", asked * 3.6), Tone::Plain),
        (format!("{:+.1} mm off the centre, swinging {:.1} mm", r.shift * 1e3, r.swing * 1e3), Tone::Plain),
        (format!("{} wavelength, Klingel's {}", m(r.wave), m(r.klingel)), Tone::Plain),
        (state.0.to_owned(), state.1),
    ];
    if let Some(w) = r.wear {
        let cut = if w.turned > 0.0 { format!(", {:.2} mm turned off", w.turned * 1e3) } else { String::new() };
        out.push((
            format!("worn {:.2} mm hollow in {:.0} km{cut}; conicity {:.3}", w.hollow * 1e3, w.run / 1e3, r.conicity),
            Tone::Plain,
        ));
    }
    out
}

fn leaves_lines(s: &Leaves) -> Vec<(String, Tone)> {
    let r = s.reading();
    let head = match r.head {
        Railhead::Leaves => "crushed leaves",
        Railhead::Sanded => "sand",
        Railhead::Wet => "wet steel",
        _ => "dry steel",
    };
    let sand = if r.sanding { "sanding" } else { "no sand" };
    let spin = if r.slip > 1.0 { Tone::Bad } else { Tone::Good };
    vec![
        (format!("bench 5, a locomotive and four wagons at {:.0} km/h", r.speed * 3.6), Tone::Plain),
        (format!("{:.0} m along, on {head}, {sand}", r.along), Tone::Plain),
        (
            format!(
                "under it {:.0} % wet, {:.0} % leaves, {:.0} % sand",
                r.film.water * 100.0,
                r.film.leaves * 100.0,
                r.film.sand * 100.0
            ),
            Tone::Plain,
        ),
        (
            format!("notch {}: {:.0} kN at the motors, {:.0} kN on the rail", s.notch(), r.asked / 1e3, r.got / 1e3),
            Tone::Plain,
        ),
        (format!("adhesion used {:.3} of the locomotive's weight", r.adhesion), Tone::Plain),
        (format!("fastest wheel's rim {:.1} m/s over the train", r.slip), spin),
    ]
}

fn climb_lines(s: &Climb) -> Vec<(String, Tone)> {
    let r = s.reading();
    let face = if r.greased { "greased" } else { "dry" };
    let mut out = vec![
        (
            format!("bench 5, a wagon's leading wheelset, 21 t on it, round 150 m at {:.0} km/h", r.speed * 3.6),
            Tone::Plain,
        ),
        (format!("pushed outward {:.0} kN, {:.1} mrad across the rails", r.push / 1e3, r.attack * 1e3), Tone::Plain),
    ];
    if r.derailed {
        out.push(("climbed its flange: derailed, on the sleepers".to_owned(), Tone::Bad));
        return out;
    }
    let (y, q) = r.wheel;
    let tone = if r.mean > r.nadal { Tone::Bad } else { Tone::Good };
    out.push((format!("outer wheel: {:.0} kN across, {:.0} kN down", y / 1e3, q / 1e3), Tone::Plain));
    out.push((format!("Y/Q {:.2} over 2 m, Nadal's limit {:.2} on a {face} flange", r.mean, r.nadal), tone));
    out
}

fn turnout_lines(s: &Turnout) -> Vec<(String, Tone)> {
    let r = s.reading();
    let [straight, aside] = r.routes;
    let blades = if r.diverging { "diverging" } else { "straight" };
    let checks = if r.checked { "its frog's check rails laid" } else { "no check rails at its frog" };
    let state = if r.picked > 0 {
        (format!("a wheel took the wrong side of the nose: {} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else if r.derailed > 0 {
        (format!("{} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else if r.split() {
        ("split: its bogies are on two routes".to_owned(), Tone::Bad)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    vec![
        (format!("bench 5, a wagon through a 1:9 turnout at {:.0} km/h", r.speed * 3.6), Tone::Plain),
        (
            format!("blades set {blades}, {checks}; past them {straight} wheelsets straight, {aside} diverging"),
            Tone::Plain,
        ),
        state,
    ]
}

fn diamond_lines(s: &Diamond) -> Vec<(String, Tone)> {
    let r = s.reading();
    let angle = match s.angle() {
        Angle::Square => "at a right angle",
        Angle::Eighth => "at 1 in 8",
        Angle::Twentieth => "at 1 in 20",
    };
    let checks = if r.checked { "its check rails laid" } else { "no check rails" };
    let state = if r.derailed > 0 {
        (
            format!("{} wheels took the wrong side of a nose: {} of its 4 wheelsets derailed", r.picked, r.derailed),
            Tone::Bad,
        )
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    vec![
        (format!("bench 5, a wagon over a track that crosses its own {angle}, {:.0} km/h", r.speed * 3.6), Tone::Plain),
        (format!("{checks}: nothing holds a wheelset for {:.0} mm of a gap", r.alone * 1e3), Tone::Plain),
        (format!("the hardest knock {:.2} m/s", r.knock), Tone::Plain),
        state,
    ]
}

fn siding_lines(s: &Siding) -> Vec<(String, Tone)> {
    let r = s.reading();
    let lies = match s.sleepers() {
        Sleepers::Sound => "concrete sleepers",
        Sleepers::Aged => "old timber",
        Sleepers::Loose => "old timber, its spikes loose",
        Sleepers::Rotten => "rotten timber",
    };
    let state = if r.derailed > 0 {
        (format!("a wheel has dropped between the rails: {} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    let tone = if r.wide > 1e-3 { Tone::Busy } else { Tone::Plain };
    vec![
        (format!("bench 5, a full wagon of 90 t round a 150 m curve, 12 m of it on {lies}"), Tone::Plain),
        (format!("{:.0} km/h, been through {} times", r.speed.abs() * 3.6, r.passes), Tone::Plain),
        (format!("its wheels push the rails apart with {:.0} kN at most", r.push / 1e3), Tone::Plain),
        (format!("the rails stand {:.1} mm wide of their gauge at the worst", r.wide * 1e3), tone),
        state,
    ]
}

fn weather_lines(s: &Sunny) -> Vec<(String, Tone)> {
    let r = s.reading();
    let season = match s.season() {
        Season::Mild => "a mild day",
        Season::Summer => "a summer's noon",
        Season::Heat => "a summer's noon on rails laid in winter",
        Season::Frost => "a hard frost",
        Season::Day => "a clear day in July on rails laid at 10 °C",
    };
    let than = if r.warmer < 0.0 { "colder" } else { "warmer" };
    let [now, straight] = r.push;
    let along = if straight < 0.0 { "pull" } else { "push" };
    let lies = if r.aside > 0.05 {
        (format!("the track has buckled {:.2} m aside", r.aside), Tone::Bad)
    } else {
        (format!("the track has gone {:.1} mm aside", r.aside * 1e3), Tone::Plain)
    };
    let ballast = if s.tamped() { "loose, tamped lately" } else { "settled by trains" };
    let mut out = vec![
        (format!("bench 5, a full wagon of 90 t at {:.0} km/h, {season}", r.speed.abs() * 3.6), Tone::Plain),
        (
            format!("its rails are {:.0} K {than} than they were laid, the ballast {ballast}", r.warmer.abs()),
            Tone::Plain,
        ),
        (
            format!("they {along} along with {:.0} kN of {:.0} laid straight", now.abs() / 1e3, straight.abs() / 1e3),
            Tone::Plain,
        ),
        lies,
    ];
    if let Some((hour, [air, rail])) = r.day {
        let (h, m) = (hour.floor(), (hour.fract() * 60.0).floor());
        out.push((
            format!("{h:02.0}:{m:02.0}, the air {:.0} °C and the rails {:.0} °C", air - 273.15, rail - 273.15),
            Tone::Plain,
        ));
    }
    if let Some(joint) = r.joint {
        let state =
            if joint <= 0.0 { "all shut".to_owned() } else { format!("{:.1} mm wide at the most", joint * 1e3) };
        out.push((
            format!("its 18 m rails are bolted, the joints {state}; a wheel strikes one at {:.2} m/s", r.blow),
            Tone::Plain,
        ));
    }
    if r.gap > 0.0 {
        out.push((format!("a weld has broken: the rail gapes {:.0} mm", r.gap * 1e3), Tone::Bad));
    }
    out.push(if r.derailed > 0 {
        (format!("{} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else {
        (format!("every wheelset on its rails, been over {} times", r.passes), Tone::Good)
    });
    out
}

fn hot_lines(s: &Burning) -> Vec<(String, Tone)> {
    let r = s.reading();
    let state = match r.state {
        State::Sound => ("its leading left bearing is sound", Tone::Good),
        State::Failing => ("its leading left bearing has broken up, and runs on", Tone::Busy),
        State::Seized => ("the bearing has seized: the axle turns in it, steel on steel", Tone::Bad),
        State::Burnt => ("the axle's end has burnt off", Tone::Bad),
    };
    let [cup, journal] = r.warmer;
    let clock = if matches!(r.state, State::Seized | State::Burnt) { "four" } else { "sixty" };
    let mut out = vec![
        (format!("bench 5, a full wagon of 90 t at {:.0} km/h in frosty air", r.speed * 3.6), Tone::Plain),
        (state.0.to_owned(), state.1),
        (
            format!(
                "a detector by the track would read {cup:.0} K over the air; the axle's end is {journal:.0} K over it"
            ),
            Tone::Plain,
        ),
        (
            format!("the bearing takes {:.1} kW; its heat runs {clock} times as fast as the wagon", r.takes / 1e3),
            Tone::Plain,
        ),
    ];
    if r.state != State::Burnt {
        let tone = if r.near > 0.5 { Tone::Bad } else { Tone::Plain };
        out.push((
            format!("it carries {:.0} kN, {:.0} % of what the axle's end bears so hot", r.load / 1e3, r.near * 100.0),
            tone,
        ));
    } else if r.down > 0.0 {
        out.push((format!("the bogie's corner ploughs the sleepers with {:.0} kN on it", r.down / 1e3), Tone::Bad));
    }
    out.push(if r.derailed > 0 {
        (format!("{} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    });
    out
}

fn road_lines(s: &Road) -> Vec<(String, Tone)> {
    let r = s.reading();
    let lights = match r.lights {
        Lights::Dark => ("the road is open", Tone::Good),
        Lights::Amber => ("amber: stop if you can", Tone::Busy),
        Lights::Red => ("red: stop", Tone::Bad),
    };
    let boom = |(up, off): (f64, bool)| if off { "broken off".to_owned() } else { format!("{:.0}°", up.to_degrees()) };
    let [near, far] = r.booms.map(boom);
    let (volts, charge) = r.battery;
    let (speed, off) = r.train;
    let brakes = if r.braking { ", its brakes on" } else { "" };
    let mut out = vec![
        ("bench 5, a level crossing with two half barriers".to_owned(), Tone::Plain),
        (lights.0.to_owned(), lights.1),
        (
            format!("the barriers stand at {near} and {far}, on {volts:.1} V, {:.0} % charged", charge * 100.0),
            Tone::Plain,
        ),
        (format!("a train of 405 t at {:.0} km/h, {off:.0} m off{brakes}", speed * 3.6), Tone::Plain),
        (
            format!(
                "the car at {:.0} km/h, {:.0} m {} the track",
                r.car.0 * 3.6,
                r.car.1.abs(),
                if r.car.1 < 0.0 { "before" } else { "past" }
            ),
            Tone::Plain,
        ),
    ];
    if let Some(at) = r.struck {
        out.push((format!("the train struck the car at {:.0} km/h", at * 3.6), Tone::Bad));
    }
    if r.derailed > 0 {
        out.push((format!("{} of its wheelsets derailed", r.derailed), Tone::Bad));
    }
    out
}

/// An air spring under this pressure carries nothing, Pa.
const BURST: f64 = 0.5e5;

fn shunt_lines(s: &Shunt) -> Vec<(String, Tone)> {
    let r = s.reading();
    let control = if r.controlled { "creep control on" } else { "no creep control" };
    let brakes = if r.braked { ", brakes on" } else { "" };
    let points = match r.proved {
        Some(true) => ("points locked for the siding".to_owned(), Tone::Good),
        Some(false) => ("points locked straight on".to_owned(), Tone::Good),
        None => (format!("points {:.0} % over, their machine draws {:.1} A", r.bar * 100.0, r.draws), Tone::Busy),
    };
    let state = if r.derailed > 0 {
        (format!("{} of its and its wagon's 8 wheelsets derailed", r.derailed), Tone::Bad)
    } else if r.pushed > 0.0 {
        (format!("a stop holds it with {:.0} kN", r.pushed / 1e3), Tone::Busy)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    vec![
        (format!("bench 5, a battery shunter and a loaded wagon at {:.1} km/h", r.speed * 3.6), Tone::Plain),
        (format!("asked for {:.1} km/h: {:.0} A in each motor{brakes}", r.asked * 3.6, r.amps), Tone::Plain),
        (
            format!("fastest wheel's rim {:.1} m/s over the train, {control}", r.slip),
            if r.slip > 1.0 { Tone::Bad } else { Tone::Good },
        ),
        points,
        (format!("the sliding stop pushed {:.2} m along", r.slid), Tone::Plain),
        state,
    ]
}

fn ride_lines(s: &Ride) -> Vec<(String, Tone)> {
    let (r, asked) = (s.reading(), s.setting());
    let what = match asked.load {
        Load::Empty => "a wagon on Y25 bogies, empty, 22 t,",
        Load::Full => "a wagon on Y25 bogies, full, 90 t,",
        Load::Coach => "a coach of 45 t without yaw dampers",
        Load::Damped => "a coach of 45 t with yaw dampers",
        Load::Air => "a coach of 45 t on air springs",
    };
    let track = asked.class.map_or_else(|| "true track".to_owned(), |c| format!("class {c} track"));
    let state = if r.derailed > 0 {
        (format!("{} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else if r.sway > 4e-3 && asked.class.is_none() {
        ("hunting from flange to flange".to_owned(), Tone::Busy)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    let [up, across] = r.shakes;
    let [least, most] = r.pressed.map(|p| p * 1e3);
    let mut out = vec![
        (format!("bench 5, {what} at {:.0} km/h over {track}", r.speed * 3.6), Tone::Plain),
        (format!("its body shakes {up:.2} m/s² up and down, {across:.2} from side to side"), Tone::Plain),
        (
            format!(
                "springs pressed {least:.0} to {most:.0} mm; lightest wheel {:.0} % of its load",
                r.lightest * 100.0
            ),
            Tone::Plain,
        ),
        state,
    ];
    let pull: f64 = s.rods().iter().sum();
    if pull.abs() > 1e3 {
        let words = if pull > 0.0 { "haul" } else { "hold" };
        out.push((
            format!("its traction rods {words} its bogies by its body with {:.0} kN", pull.abs() / 1e3),
            Tone::Plain,
        ));
    }
    if let Some((springs, main)) = r.air {
        let [front, back] = [[0, 1], [2, 3]].map(|k| k.map(|k| springs.get(k).copied().unwrap_or_default()));
        for (name, [left, right]) in [("front", front), ("rear", back)] {
            let tone = if left[0].min(right[0]) < BURST { Tone::Bad } else { Tone::Plain };
            let each =
                [left, right].map(|[bar, height]| format!("{:.1} bar at {:.0} mm", bar / 1e5, height * 1e3)).join(", ");
            out.push((format!("{name} air springs: {each}"), tone));
        }
        out.push((format!("main reservoir {:.1} bar", main / 1e5), Tone::Plain));
    }
    out
}
