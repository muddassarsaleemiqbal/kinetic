//! Bench 4's tractor: its drawbar test on concrete or loam and its plough lane, on tyres at 1.6 bar or let down to 0.8,
//! and a sprayer with a 24 m boom behind it; what a key does to each, its frame, and what it shows.

use kn_math::DVec3;
use kn_physics::BodyId;
use kn_stress::machines::baler::{Baler, Stage};
use kn_stress::machines::pto::PtoState;
use kn_stress::machines::sprayer::{Lies, Sprayer};
use kn_stress::traction::bench::drawbar::{Drawbar, Field, Mark};
use kn_stress::traction::plough::{Asks, CLAY, Fitted, GangReading, Guard, Holds, Implement, Reading, Scene};
use kn_units::Meters;

use super::{Act, View};
use crate::palette::Tone;

/// Steps a 60 fps frame.
const STEPS: u32 = 4;
/// The tyres' pressures, bar: a road's and a field's.
const BARS: [f64; 2] = [1.6, 0.8];
/// The slip the runs are compared at.
const COMPARED: f64 = 0.15;
/// Where the sprayer turns back, m.
const FIELD: f64 = 1_900.0;
/// C4's strip the plough lane works.
const LANE: [u32; 1] = [2];
/// What the sprayer starts with, L.
const FULL: f64 = 3_000.0;

/// What the tractor does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Work {
    /// Its drawbar test on concrete.
    #[default]
    Concrete,
    /// Its drawbar test on loam.
    Loam,
    /// Ploughing six furrows.
    Plough,
    /// Spraying with a 24 m boom.
    Spray,
    /// Ploughing six furrows of a field with stones in it.
    Stony,
    /// Pulling a tandem disc harrow.
    Harrow,
    /// Baling hay.
    Bale,
}

impl Work {
    /// The next one round.
    pub(crate) const fn next(self) -> Self {
        match self {
            Self::Concrete => Self::Loam,
            Self::Loam => Self::Plough,
            Self::Plough => Self::Stony,
            Self::Stony => Self::Harrow,
            Self::Harrow => Self::Bale,
            Self::Bale => Self::Spray,
            Self::Spray => Self::Concrete,
        }
    }
}

/// What holds the legs of the plough in the stony field.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Legs {
    #[default]
    Ram,
    Spring,
    Bolt,
}

impl Legs {
    const fn next(self) -> Self {
        match self {
            Self::Ram => Self::Spring,
            Self::Spring => Self::Bolt,
            Self::Bolt => Self::Ram,
        }
    }

    const fn guard(self) -> Guard {
        match self {
            Self::Ram => Guard::RAM,
            Self::Spring => Guard::SPRING,
            Self::Bolt => Guard::BOLT,
        }
    }

    const fn name(self) -> &'static str {
        match self {
            Self::Ram => "oil rams on accumulators",
            Self::Spring => "leaf springs",
            Self::Bolt => "shear bolts",
        }
    }
}

/// The slope of the hill that hay is baled on, rad.
const HILL: f64 = 0.25;
/// What a key wears off the shares, m, and lets out of the accumulators.
const WORN: f64 = 0.005;
const LEAKED: f64 = 0.3;

/// What the bench is built with, and what its drawbar runs came to.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Yard {
    pub(crate) work: Work,
    /// Whether its tyres are let down.
    pub(crate) down: bool,
    /// Whether the plough's lift follows the pull on its links.
    draft: bool,
    /// What holds the legs in the stony field, and what has been asked of the tractor since the last frame.
    legs: Legs,
    asks: Option<Asks>,
    /// Whether the baler works on a hill.
    steep: bool,
    /// The last whole run's pull at [`COMPARED`], over its weight: on concrete and on loam, at each pressure.
    runs: [[Option<f64>; 2]; 2],
}

impl Yard {
    fn bar(&self) -> f64 {
        if self.down { BARS[1] } else { BARS[0] }
    }

    /// The tractor at its work. `None` if it cannot be built.
    pub(super) fn build(&self) -> Option<Farm> {
        Some(match self.work {
            Work::Concrete => Farm::Drawbar(Box::new(Drawbar::new(Field::Concrete, self.bar())?)),
            Work::Loam => Farm::Drawbar(Box::new(Drawbar::new(Field::Loam, self.bar())?)),
            Work::Plough => Farm::Plough(Box::new(Scene::banded(1, &LANE, Some(self.bar()))?)),
            Work::Spray => {
                let mut s = Sprayer::new(FULL)?;
                s.lay(Lies::Ruts);
                s.spray();
                s.stop();
                Farm::Sprayer(Box::new(s))
            }
            Work::Stony => Farm::Plough(Box::new(Scene::stony(&LANE, Some(self.bar()), self.legs.guard())?)),
            Work::Harrow => {
                let harrow = Fitted { bar: Some(self.bar()), implement: Implement::Harrow, ..Fitted::default() };
                Farm::Plough(Box::new(Scene::fitted(&LANE, &harrow)?))
            }
            Work::Bale => Farm::Baler(Box::new(Baler::new(if self.steep { HILL } else { 0.0 })?)),
        })
    }

    /// Does what a key asks; returns whether the bench must be built again.
    pub(super) fn act(&mut self, act: Act) -> bool {
        let before = *self;
        match act {
            Act::Next => {
                self.work = self.work.next();
            }
            Act::Ground if self.work == Work::Plough => {
                self.draft = !self.draft;
                return false;
            }
            Act::Ground if self.work == Work::Stony => self.legs = self.legs.next(),
            Act::Puncture if self.work == Work::Harrow => {
                self.asks = Some(Asks::Seize);
                return false;
            }
            Act::Puncture | Act::Wear if matches!(self.work, Work::Plough | Work::Stony) => {
                self.asks = Some(if act == Act::Wear { Asks::Wear(Meters::new(WORN)) } else { Asks::Leak(LEAKED) });
                return false;
            }
            Act::Deflate => self.down = true,
            Act::Inflate => self.down = false,
            _ => {}
        }
        *self != before
    }

    /// Keeps what a finished run came to.
    fn keep(&mut self, run: &Drawbar) {
        let field = usize::from(run.setting().0 == Field::Loam);
        if let Some(kept) = self.runs.get_mut(field).and_then(|r| r.get_mut(usize::from(self.down))) {
            *kept = run.pull_at(COMPARED);
        }
    }

    /// The kept runs on `field`, for the panel.
    fn kept(&self, field: Field) -> Option<(String, Tone)> {
        let [high, low] = *self.runs.get(usize::from(field == Field::Loam))?;
        let one = |bar: f64, pull: Option<f64>| pull.map(|p| format!("{p:.2} at {bar:.1} bar"));
        let runs: Vec<String> = [one(BARS[0], high), one(BARS[1], low)].into_iter().flatten().collect();
        if runs.is_empty() {
            return None;
        }
        let gain =
            high.zip(low).map_or_else(String::new, |(h, l)| format!(": {:+.0} % let down", 100.0 * (l / h - 1.0)));
        Some((format!("at 15 % slip it pulled {} of its weight{gain}", runs.join(" and ")), Tone::Good))
    }
}

/// The bench on the stand.
pub(crate) enum Farm {
    /// The drawbar test.
    Drawbar(Box<Drawbar>),
    /// The plough lane.
    Plough(Box<Scene>),
    /// The baler.
    Baler(Box<Baler>),
    /// The sprayer.
    Sprayer(Box<Sprayer>),
}

impl Farm {
    /// Does what a key asks of the bench, or of the sprayer on it; returns whether the bench must be built again.
    pub(super) fn act(&mut self, act: Act, yard: &mut Yard) -> bool {
        if let Self::Baler(b) = self {
            match act {
                Act::Next => return yard.act(act),
                Act::Ground => {
                    yard.steep = !yard.steep;
                    return true;
                }
                Act::Puncture => b.lump(),
                Act::Wear => b.wrap(if b.set().0 == 3 { 0 } else { 3 }),
                Act::Check => b.clear(),
                Act::Sweep => b.stop(),
                Act::More => {
                    let _ = b.turn();
                }
                Act::Less => b.toil(500.0),
                _ => {}
            }
            return false;
        }
        let Self::Sprayer(s) = self else { return yard.act(act) };
        match act {
            Act::Next => return yard.act(act),
            Act::Ground => s.lay(s.lies().next()),
            Act::Puncture => {
                let _ = s.post();
            }
            Act::Wear => s.pin(),
            Act::Check => s.spray(),
            Act::Sweep => s.stop(),
            _ => {}
        }
        false
    }

    /// One 60 fps frame. True once a run is over and must start again.
    pub(super) fn frame(&mut self, yard: &mut Yard) -> bool {
        match self {
            Self::Drawbar(d) => {
                let over = (0..STEPS).fold(false, |over, _| d.step() || over);
                if over {
                    yard.keep(d);
                }
                over
            }
            Self::Plough(p) => {
                let on = p.readings().first().is_some_and(|r| r.pull.1.is_some());
                if on != yard.draft {
                    p.follow(if yard.draft { Holds::Pull } else { Holds::Place });
                }
                if let Some(asks) = yard.asks.take() {
                    p.ask(asks);
                }
                let _ = p.frame();
                false
            }
            Self::Baler(b) => {
                (0..STEPS).for_each(|_| b.step());
                b.at().x > FIELD
            }
            Self::Sprayer(s) => {
                (0..STEPS).for_each(|_| s.step());
                // The field is 2 km long.
                s.at().x > FIELD
            }
        }
    }

    /// Its world and its ground, to draw.
    pub(super) fn view(&self) -> View<'_> {
        let (world, soil) = match self {
            Self::Drawbar(d) => (d.world(), Some(d.ground())),
            Self::Plough(p) => (&p.site.world, Some(p.site.terrain().world())),
            Self::Baler(b) => (&b.world, None),
            Self::Sprayer(s) => (&s.world, None),
        };
        View { world, aside: DVec3::ZERO, soil }
    }

    /// Where the tractor is.
    pub(super) fn subject(&self) -> Option<DVec3> {
        match self {
            Self::Drawbar(d) => Some(d.at()),
            Self::Plough(p) => p.readings().first().map(|r| r.at),
            Self::Baler(b) => Some(b.at()),
            Self::Sprayer(s) => Some(s.at()),
        }
    }

    /// Its wheels, each with its tyre's radius and width.
    pub(super) fn wheels(&self) -> Vec<(BodyId, [f64; 2])> {
        match self {
            Self::Drawbar(d) => d.wheels(),
            Self::Plough(p) => p.wheels(),
            Self::Baler(b) => b.wheels(),
            Self::Sprayer(s) => s.wheels(),
        }
    }

    /// What the tractor is doing.
    pub(crate) fn lines(&self, yard: &Yard) -> Vec<(String, Tone)> {
        let bar = yard.bar();
        match self {
            Self::Drawbar(d) => {
                let field = d.setting().0;
                let r = d.reading();
                let on = if field == Field::Concrete { "concrete" } else { "firm loam" };
                let Mark { slip, pull } = r.now;
                let mut out = vec![
                    (format!("bench 4, a tractor's drawbar test on {on}, tyres at {bar:.1} bar"), Tone::Plain),
                    (
                        format!(
                            "pulls {pull:.2} of its weight at {:.1} % slip, {:.1} km/h",
                            100.0 * slip,
                            3.6 * r.speed
                        ),
                        if slip > 0.2 { Tone::Bad } else { Tone::Plain },
                    ),
                    (each(r.loads, r.sinkage), Tone::Plain),
                ];
                out.extend(yard.kept(field));
                out
            }
            Self::Plough(p) if yard.work == Work::Harrow => harrowing(p, bar),
            Self::Plough(p) => {
                let stony = yard.work == Work::Stony;
                let field = if stony { " of a stony field" } else { "" };
                let mut out =
                    vec![(format!("bench 4, ploughing six furrows{field}, tyres at {bar:.1} bar"), Tone::Plain)];
                let readings = p.readings();
                let Some(r) = readings.first() else { return out };
                let four = |xs: &[f64]| <[f64; 4]>::try_from(xs).unwrap_or_default();
                let slip = four(&r.slip).map(|s| format!("{:.0}", 100.0 * s)).join(" ");
                let state = if r.working { "ploughing" } else { "turning" };
                out.push((
                    format!("{state} at {:.1} km/h, {:.1} kN of draft", 3.6 * r.speed, r.draft / 1e3),
                    if r.working { Tone::Good } else { Tone::Plain },
                ));
                if stony {
                    out.push(legs(yard.legs, r));
                }
                out.push(shares(r));
                let clay = !stony && (CLAY[0]..CLAY[1]).contains(&r.plough.x);
                let on = if clay { "in the clay" } else { "in loam" };
                let lift = match r.pull.1 {
                    Some(set) => format!("draft control, set to {:.0} kN", set / 1e3),
                    None => "position control".to_owned(),
                };
                out.push((
                    format!("{on}, {:.0} cm deep, its links pull {:.0} kN: {lift}", 100.0 * r.depth, r.pull.0 / 1e3),
                    if clay && r.pull.1.is_none() { Tone::Bad } else { Tone::Plain },
                ));
                out.push((format!("wheels slipping {slip} %"), Tone::Plain));
                out.push((each(four(&r.loads), four(&r.sinkage)), Tone::Plain));
                out
            }
            Self::Baler(b) => baling(b),
            Self::Sprayer(s) => spraying(s),
        }
    }
}

/// What the baler shows.
fn baling(b: &Baler) -> Vec<(String, Tone)> {
    let (r, p) = (b.reading(), b.pto());
    let ground = if b.slope() > 0.0 { "up a hill of one in four" } else { "on level ground" };
    let blocked = p.rotor_rpm < 100.0 && p.cut_out == Some(true);
    let state = match r.stage {
        Stage::Baling if blocked => "BLOCKED, its cam clutch out".to_owned(),
        Stage::Baling => format!("baling at {:.1} km/h", 3.6 * r.along.1),
        Stage::Wrapping(turns) => format!("netting the bale, {turns:.1} times round of {}", b.set().0),
        Stage::Opening => "its gate going up".to_owned(),
        Stage::Out(_) | Stage::Clearing(_) => "letting the bale out".to_owned(),
        Stage::Shutting => "its gate going down".to_owned(),
    };
    let (mass, dense, pressure) = r.bale;
    let mut out = vec![
        (format!("bench 4, a round baler {ground}: {state}"), if blocked { Tone::Bad } else { Tone::Plain }),
        (
            format!("{mass:.0} kg of hay in its chamber at {dense:.0} kg/m³, {:.1} kPa on its gate", 1e-3 * pressure),
            Tone::Plain,
        ),
        (
            format!("its PTO turns at {:.0} rpm and gives {:.1} kW to the crop", p.rotor_rpm, 1e-3 * r.power),
            if r.power > 45.0e3 { Tone::Bad } else { Tone::Plain },
        ),
    ];
    if let Some(s) = b.shaft() {
        let [a, z] = s.bent.map(f64::to_degrees);
        let (text, tone) = match s.state {
            PtoState::Whole => {
                let hard = s.bent.iter().any(|b| *b > 0.6);
                (
                    format!(
                        "bent {a:.0} and {z:.0} degrees, {:.0} N m, its joints {:.0} % worn with {:.0} % of their grease",
                        s.torque.0,
                        100.0 * s.worn[0],
                        100.0 * s.worn[1]
                    ),
                    if hard || s.worn[0] > 0.8 { Tone::Bad } else { Tone::Plain },
                )
            }
            PtoState::Apart => ("PULLED APART".to_owned(), Tone::Bad),
            PtoState::Broken => (format!("BROKEN at {:.0} N m", s.torque.1), Tone::Bad),
        };
        let turned = b.heading().to_degrees();
        out.push((format!("its PTO shaft: {text}; the tractor turned {turned:.0} degrees against it"), tone));
    }
    let (lie, apart) = r.out;
    if let Some((mass, radius, behind)) = r.last {
        out.push((
            format!("{lie} bales out, the last of {mass:.0} kg, {:.2} m across, {behind:.0} m behind", 2.0 * radius),
            Tone::Good,
        ));
    }
    if apart > 0 {
        out.push((format!("{apart} fell apart with no net"), Tone::Bad));
    }
    out
}

/// What the tractor shows with a disc harrow behind it.
fn harrowing(p: &Scene, bar: f64) -> Vec<(String, Tone)> {
    let mut out = vec![(format!("bench 4, a tandem disc harrow of 24 discs, tyres at {bar:.1} bar"), Tone::Plain)];
    let readings = p.readings();
    let Some(r) = readings.first() else { return out };
    let (state, tone) = if r.working { ("harrowing", Tone::Good) } else { ("turning", Tone::Plain) };
    out.push((format!("{state} at {:.1} km/h, {:.1} kN of draft", 3.6 * r.speed, r.draft / 1e3), tone));
    let each = |of: fn(&GangReading) -> f64, places: usize| {
        r.gangs.iter().map(|g| format!("{:.places$}", of(g))).collect::<Vec<_>>().join(" ")
    };
    out.push((
        format!("gangs {} cm deep, turning at {} rad/s", each(|g| 100.0 * g.depth, 0), each(|g| g.turns, 1)),
        if r.speed > 1.0 && r.gangs.iter().any(|g| g.depth > 0.0 && g.turns.abs() < 0.1) {
            Tone::Bad
        } else {
            Tone::Plain
        },
    ));
    out
}

/// What the sprayer shows.
fn spraying(s: &Sprayer) -> Vec<(String, Tone)> {
    let r = s.reading();
    let [pinned, sprays, stopped] = s.set();
    let warn = |bad: bool| if bad { Tone::Bad } else { Tone::Plain };
    let hung = if pinned { "PINNED to it" } else { "hanging" };
    let state = match (sprays, stopped) {
        (_, true) => "standing",
        (true, _) => "spraying",
        _ => "driving",
    };
    let cm = |x: [f64; 2]| x.map(|x| format!("{:+.0}", 100.0 * x)).join(" and ");
    let ends = r.ends.map(|y| format!("{:.0}", 100.0 * y)).join(" and ");
    let (least, most, spread) = r.dose;
    let mut out = vec![
        (
            format!(
                "bench 4, a sprayer with a 24 m boom over {}: {state} at {:.1} km/h",
                s.lies().name(),
                3.6 * r.along.1
            ),
            Tone::Plain,
        ),
        (
            format!("it leans {:.1}°, its boom, {hung}, {:.1}°", r.leans.0.to_degrees(), r.leans.1.to_degrees()),
            warn(pinned),
        ),
        (
            format!("the boom's ends {ends} cm high, {} cm ahead of its middle", cm(r.ahead)),
            warn(r.ends.iter().any(|y| *y < 0.3)),
        ),
        (
            format!(
                "the crop has {:.0} to {:.0} % of its dose, spread {:.0} %",
                100.0 * least,
                100.0 * most,
                100.0 * spread
            ),
            warn(least < 0.5 || most > 1.5),
        ),
        (
            format!(
                "{:.0} L in its tank, {:.1} and {:.1} kN·m at the boom's roots",
                r.tank.0,
                1e-3 * r.root[0],
                1e-3 * r.root[1]
            ),
            Tone::Plain,
        ),
    ];
    if r.swung.iter().any(|a| a.abs() > 0.1) {
        out.push(("a tip has folded back".to_owned(), Tone::Bad));
    }
    out
}

/// How the plough's legs stand.
fn legs(held: Legs, r: &Reading) -> (String, Tone) {
    let trips: u32 = r.legs.iter().map(|l| l.trips).sum();
    let each: Vec<String> = r
        .legs
        .iter()
        .map(|l| if l.snapped { "snapped".to_owned() } else { format!("{:.0}", l.swung.to_degrees().abs()) })
        .collect();
    let off = r.legs.iter().any(|l| l.snapped || l.swung > 0.1);
    (
        format!("legs held by {}: {} degrees up, {trips} times off", held.name(), each.join(" ")),
        if off { Tone::Bad } else { Tone::Good },
    )
}

/// How far the plough's shares are worn: they wear on any field, and a key wears them.
fn shares(r: &Reading) -> (String, Tone) {
    (format!("shares worn {:.1} mm", 1e3 * r.worn), if r.worn > 0.006 { Tone::Bad } else { Tone::Plain })
}

/// Each tyre's load and depth: rear left, rear right, front left, front right.
fn each(loads: [f64; 4], depths: [f64; 4]) -> String {
    let loads = loads.map(|x| format!("{:.1}", x / 1e3)).join(" ");
    let depths = depths.map(|x| format!("{:.0}", x * 1e3)).join(" ");
    format!("loads {loads} kN, {depths} mm deep")
}
