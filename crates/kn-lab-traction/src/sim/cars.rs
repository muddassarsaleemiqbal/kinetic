//! Bench 2's vehicles and tests: what a key does to each, its frame, and what it shows.

use kn_stress::traction::bench::car::{
    Adrift, Aid, Axle, Bent, Cars, Flat, Frost, Hands, Hoses, Kind, Latch, Nuts, Pulled, Season, Springs, Start,
    Struck, Test, Towed,
};

use super::Act;
use crate::palette::Tone;

/// Steps a 60 fps frame.
const STEPS: u32 = 4;
/// A key's step of the lane change's speed and the tow's, and its least and most, km/h.
const SPEEDS: (f64, f64, f64) = (5.0, 30.0, 110.0);
/// The speed a car first tows at, km/h.
const TOWING: f64 = 80.0;
/// The speed it first strikes the kerb at, km/h.
const STRIKES: f64 = 60.0;

/// The test on the bench, by its place in the round of them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Which {
    /// The first shown.
    #[default]
    Lane,
    Pad,
    Brake,
    Park,
    Ferry,
    Loose,
    Tow,
    Rusty,
    Launch,
    Kerb,
    Frost,
    Flat,
    Fold,
    Lines,
    Turn,
    Free,
}

impl Which {
    const fn next(self) -> Self {
        match self {
            Self::Lane => Self::Pad,
            Self::Pad => Self::Brake,
            Self::Brake => Self::Park,
            Self::Park => Self::Ferry,
            Self::Ferry => Self::Loose,
            Self::Loose => Self::Rusty,
            Self::Rusty => Self::Launch,
            Self::Launch => Self::Kerb,
            Self::Kerb => Self::Frost,
            Self::Frost => Self::Flat,
            Self::Flat => Self::Tow,
            Self::Tow => Self::Fold,
            Self::Fold => Self::Lines,
            Self::Lines => Self::Turn,
            Self::Turn => Self::Free,
            Self::Free => Self::Lane,
        }
    }

    /// Whether a vehicle can take it: the trucks have no ball, an articulated one is too heavy for the pontoon and has the truck's own
    /// wheels and springs, and only that folds.
    const fn fits(self, kind: Kind) -> bool {
        let folds = kind.folds();
        match self {
            Self::Tow => !kind.truck(),
            Self::Ferry | Self::Loose | Self::Rusty | Self::Launch | Self::Kerb | Self::Flat => !folds,
            Self::Fold | Self::Lines | Self::Turn => folds,
            Self::Lane | Self::Pad | Self::Brake | Self::Park | Self::Frost | Self::Free => true,
        }
    }
}

/// What the bench is built with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Garage {
    pub(crate) kind: Kind,
    which: Which,
    /// The lane change's speed, the tow's or the kerb's, km/h, where a key has set it.
    speed: Option<f64>,
    wet: bool,
    worn: bool,
    abs: bool,
    frost: Frost,
    run_flat: bool,
    struck: Struck,
    towed: Towed,
    aid: Aid,
    latch: Latch,
    /// The articulated truck's axle that locks.
    locks: Option<Axle>,
    /// Which of its trailer's air lines is torn.
    torn: Hoses,
}

impl Default for Garage {
    fn default() -> Self {
        Self {
            kind: Kind::Sedan,
            which: Which::Lane,
            speed: None,
            wet: false,
            worn: false,
            abs: true,
            frost: Frost { snow: true, season: Season::Summer },
            run_flat: true,
            struck: Struck::Island,
            towed: Towed::Trailer,
            aid: Aid::None,
            latch: Latch::Shut,
            locks: Some(Axle::Drive),
            torn: Hoses::Supply,
        }
    }
}

impl Garage {
    fn speed(&self) -> f64 {
        let first = match self.which {
            Which::Tow | Which::Flat => TOWING,
            Which::Kerb => STRIKES,
            _ => self.kind.lane_speed() * 3.6,
        };
        self.speed.unwrap_or(first)
    }

    fn test(&self) -> Test {
        match self.which {
            Which::Lane => Test::LaneChange(self.speed() / 3.6),
            Which::Pad => Test::Skidpad,
            Which::Brake => Test::Brake { wet: self.wet, worn: self.worn, abs: self.abs },
            Which::Frost => Test::Frost(self.frost),
            Which::Flat => Test::Flat { speed: self.speed() / 3.6, run_flat: self.run_flat },
            Which::Park => Test::Park,
            Which::Ferry => Test::Ferry,
            Which::Loose => Test::Loose,
            Which::Tow => Test::Tow { speed: self.speed() / 3.6, towed: self.towed, aid: self.aid, latch: self.latch },
            Which::Rusty => Test::Rusty,
            Which::Kerb => Test::Kerb { speed: self.speed() / 3.6, struck: self.struck },
            Which::Launch => Test::Launch { wet: self.wet },
            Which::Fold => Test::Fold(self.locks),
            Which::Lines => Test::Lines(self.torn),
            Which::Turn => Test::Turn,
            Which::Free => Test::Free,
        }
    }

    /// The vehicle at its test. `None` if it cannot be built.
    pub(super) fn build(&self) -> Option<Cars> {
        Cars::new(self.kind, self.test())
    }

    /// Does what a key asks; returns whether the bench must be built again.
    pub(super) fn act(&mut self, act: Act) -> bool {
        let before = *self;
        match act {
            Act::Next => {
                self.kind = self.kind.next();
                if !self.which.fits(self.kind) {
                    self.which = Which::Lane;
                }
                self.speed = None;
            }
            Act::Sweep => {
                self.speed = None;
                self.which = self.which.next();
                while !self.which.fits(self.kind) {
                    self.which = self.which.next();
                }
            }
            Act::Less | Act::More if matches!(self.which, Which::Lane | Which::Tow | Which::Kerb | Which::Flat) => {
                let (step, least, most) = SPEEDS;
                let by = if act == Act::More { step } else { -step };
                self.speed = Some((libm::round(self.speed() + by)).clamp(least, most));
            }
            Act::Ground if matches!(self.which, Which::Brake | Which::Launch) => self.wet = !self.wet,
            Act::Ground if self.which == Which::Tow => self.aid = self.aid.next(),
            Act::Ground if self.which == Which::Frost => self.frost.snow = !self.frost.snow,
            Act::Wear if self.which == Which::Frost => self.frost.season = self.frost.season.next(),
            Act::Wear if self.which == Which::Flat => self.run_flat = !self.run_flat,
            Act::Wear if self.which == Which::Kerb => {
                self.struck = if self.struck == Struck::Island { Struck::Stone } else { Struck::Island };
            }
            Act::Wear if self.which == Which::Brake => self.worn = !self.worn,
            Act::Wear if self.which == Which::Tow => self.towed = self.towed.next(),
            Act::Puncture if self.which == Which::Fold => {
                self.locks = match self.locks {
                    None => Some(Axle::Steer),
                    Some(Axle::Steer) => Some(Axle::Drive),
                    Some(Axle::Drive) => Some(Axle::Trailer),
                    Some(Axle::Trailer) => None,
                };
            }
            Act::Puncture if self.which == Which::Tow => self.latch = self.latch.next(),
            Act::Puncture if self.which == Which::Lines => {
                self.torn = match self.torn {
                    Hoses::Whole => Hoses::Supply,
                    Hoses::Supply => Hoses::Control,
                    Hoses::Control => Hoses::Whole,
                };
            }
            Act::Puncture if self.which == Which::Brake => self.abs = !self.abs,
            _ => {}
        }
        *self != before
    }

    /// The test's keys.
    pub(crate) const fn keys(&self) -> &'static str {
        match self.which {
            Which::Lane => "[ ] speed",
            Which::Kerb => "[ ] speed  L an island's nose at a slant or a stone square on",
            Which::Pad | Which::Park | Which::Ferry | Which::Loose | Which::Rusty | Which::Turn => "",
            Which::Flat => "[ ] speed  L tyres that run flat or plain ones",
            Which::Fold => "P the axle that locks",
            Which::Lines => "P the line that is torn",
            Which::Tow => "[ ] speed  L what it tows  G what steadies it  P its latch",
            Which::Brake => "G wet  L worn  P ABS",
            Which::Launch => "G wet",
            Which::Frost => "G snow or a bare road  L summer, all-season or winter tyres",
            Which::Free => "arrows drive  B back",
        }
    }
}

/// One 60 fps frame. True once the test is over and must start again.
pub(super) fn frame(cars: &mut Cars) -> bool {
    (0..STEPS).fold(false, |over, _| cars.step() || over)
}

/// The hands on the keys: the wheel, the pedals and whether it backs.
pub(super) fn hands([left, right, up, down, back]: [bool; 5]) -> Hands {
    let on = |b: bool| f64::from(u8::from(b));
    // The cockpit moves the wheel and the pedals as hands and feet can (`kn_stress::traction::bench`).
    Hands { wheel: on(left) - on(right), throttle: 0.5 * on(up), brake: on(down), back }
}

/// What the vehicle is doing.
pub(crate) fn lines(cars: &Cars) -> Vec<(String, Tone)> {
    let (kind, test) = cars.setting();
    let r = cars.reading();
    let km = r.speed * 3.6;
    let mut out = vec![(format!("bench 2, {}: {}", kind.name(), title(test)), Tone::Plain)];
    out.push((
        format!(
            "{km:.0} km/h, {:.2} g to the side ({:.2} at most), leaning {:.1}°, sliding {:.1}°",
            r.lateral.abs(),
            r.most,
            r.roll.abs().to_degrees(),
            r.slide.abs().to_degrees()
        ),
        Tone::Plain,
    ));
    out.push(match test {
        Test::LaneChange(_) if r.cones == 0 => ("no cone touched".to_owned(), Tone::Good),
        Test::LaneChange(_) => (format!("{} cones struck", r.cones), Tone::Bad),
        Test::Skidpad => {
            let k = r.gradient.map_or_else(
                || "its understeer is read from 0.1 to 0.4 g".to_owned(),
                |k| format!("understeers {k:.1}° a g"),
            );
            let tone = if r.over { Tone::Bad } else { Tone::Plain };
            (format!("{:.1} m off its circle; {k}", r.off), tone)
        }
        Test::Brake { .. } | Test::Stop(_) | Test::Frost(_) => {
            let tone = if r.over { Tone::Good } else { Tone::Plain };
            (format!("{:.1} m in {:.1} s, {:.2} m off its line", r.distance, r.time, r.off.abs()), tone)
        }
        Test::Park => {
            let mm = r.distance * 1e3;
            (format!("crept {mm:.3} mm (0.5 allowed)"), if mm < 0.5 { Tone::Good } else { Tone::Bad })
        }
        Test::Ferry => {
            let [down, pitch, off] = r.afloat.unwrap_or_default();
            let words = format!(
                "the pontoon {:.0} mm down, pitched {:.2}°, {:.0} mm off its moorings",
                down * 1e3,
                pitch.to_degrees(),
                off * 1e3
            );
            (words, if r.over { Tone::Good } else { Tone::Plain })
        }
        Test::Loose => nuts(&r.nuts.unwrap_or_default()),
        Test::Tow { .. } => pulled(&r.pulled.unwrap_or_default()),
        Test::Rusty => springs(&r.springs.unwrap_or_default()),
        Test::Kerb { struck, .. } => bent(&r.bent.unwrap_or_default(), struck),
        Test::Flat { .. } => flat(&r.flat.unwrap_or_default()),
        Test::Launch { .. } => start(&r.start.unwrap_or_default()),
        Test::Fold(_) => folding(&r.pulled.unwrap_or_default(), r.speed),
        Test::Lines(_) => {
            let tone = if r.over { Tone::Good } else { Tone::Plain };
            (format!("{:.1} m in {:.1} s", r.distance, r.time), tone)
        }
        Test::Turn => r.swept.map_or_else(
            || (format!("{:.0} m along its circle", r.distance), Tone::Plain),
            |[out, inside]| {
                let words = format!("its corner {out:.1} m out, its side {inside:.1} m in: 12.5 and 5.3 allowed");
                (words, if out < 12.6 && inside > 5.3 { Tone::Good } else { Tone::Bad })
            },
        ),
        Test::Free => (format!("wheels turned {:.0}°", r.steer.to_degrees()), Tone::Plain),
    });
    let each = |xs: [f64; 4], by: f64| xs.map(|x| format!("{:.0}", x * by)).join(" ");
    out.push((format!("loads {} kN, slips {} %", each_tenth(r.loads), each(r.slips, 100.0)), Tone::Plain));
    if let Some((p, s)) = r.pulled.and_then(|p| Some((p, p.surge?))) {
        let [left, right] = p.loads.map(|x| x / 1e3);
        let ([along, aside], [push, across]) = (s.gone, s.push);
        let words = format!(
            "its milk has gone {:.1} m {} and {:.1} to the {}, pushing {:.0} kN; its wheels carry {left:.0} kN left, {right:.0} right",
            along.abs(),
            if along < -0.05 { "back" } else { "ahead" },
            aside.abs(),
            if aside < -0.05 { "left" } else { "right" },
            libm::hypot(push, across) / 1e3
        );
        out.push((words, if left.min(right) < 0.1 * left.max(right) { Tone::Bad } else { Tone::Plain }));
    }
    if let Some(a) = r.pulled.and_then(|p| p.air) {
        let [red, yellow] = a.lines;
        let alone = if a.alone { ", braking by itself" } else { "" };
        let words = format!(
            "trailer's tank {:.1} bar, red line {red:.1}, yellow {yellow:.1}, its brakes {:.1}{alone}",
            a.tank, a.brakes
        );
        out.push((words, if a.alone { Tone::Busy } else { Tone::Plain }));
    }
    if let Some((springs, main)) = r.air {
        let [left, right] = springs.map(|[bar, height]| format!("{:.1} bar at {:.0} mm", bar / 1e5, height * 1e3));
        out.push((format!("rear air springs {left}, {right}; reservoir {:.1} bar", main / 1e5), Tone::Plain));
    }
    out
}

/// What the thing on its ball is doing.
fn pulled(p: &Pulled) -> (String, Tone) {
    if let Some(Adrift { gap, speed, braked }) = p.adrift {
        let brakes = if braked { "its cable has pulled its brake on" } else { "NOTHING brakes it" };
        let words = format!("OFF ITS BALL, {gap:.1} m from it, rolling at {:.0} km/h: {brakes}", 3.6 * speed);
        return (words, Tone::Bad);
    }
    let (angle, [left, right]) = (p.angle.to_degrees(), p.loads.map(|x| x / 1e3));
    let stands = format!("bent {angle:.1}° at the ball, its tyres on {left:.1} and {right:.1} kN");
    if let Some([duty, amps]) = p.magnets
        && p.brakes > 10.0
    {
        let line = format!(
            "{stands}, its magnets on {:.0} % of the battery taking {amps:.1} A, {:.0} N·m each",
            100.0 * duty,
            p.brakes
        );
        return (line, Tone::Plain);
    }
    if p.brakes > 10.0 {
        return (format!("{stands}, its push working its brakes, {:.0} N·m each", p.brakes), Tone::Plain);
    }
    if p.calmed {
        return (format!("{stands}: brakes put on against its swing"), Tone::Busy);
    }
    match p.damping {
        None => (format!("{stands}, just set swinging"), Tone::Plain),
        Some(d) if d < 0.0 => (format!("{stands}: it snakes, each swing wider than the last"), Tone::Bad),
        Some(d) => (format!("{stands}, its swings damped at {:.0} % of critical", d * 100.0), Tone::Good),
    }
}

/// How an articulated truck stands to its trailer as it brakes, at `speed`, m/s.
fn folding(p: &Pulled, speed: f64) -> (String, Tone) {
    let angle = p.angle.to_degrees();
    let words = format!("bent {:.0}° at the fifth wheel", angle.abs());
    if angle < -40.0 {
        (format!("{words}: it has jackknifed"), Tone::Bad)
    } else if angle > 10.0 {
        (format!("{words}: its trailer swings out"), Tone::Bad)
    } else {
        (words, if speed < 0.1 { Tone::Good } else { Tone::Plain })
    }
}

/// What the front right wheel's nuts are doing.
fn nuts(n: &Nuts) -> (String, Tone) {
    let (gap, lean) = (n.gap * 1e3, n.lean.to_degrees());
    if n.off {
        ("the front right wheel is off".to_owned(), Tone::Bad)
    } else if n.clamp > 0.0 {
        (format!("the front right wheel's nuts clamp it with {:.1} kN each, due 54", n.clamp / 1e3), Tone::Plain)
    } else {
        (format!("no clamp left: its nuts {gap:.1} mm back, the wheel wobbling {lean:.1}°"), Tone::Bad)
    }
}

/// What the front springs are doing.
fn springs(s: &Springs) -> (String, Tone) {
    let [left, right] = s.stands.map(|x| x * 1e3);
    let stand = format!("its ends {left:.0} mm apart, the right one's {right:.0}");
    if s.broken > 0 {
        (format!("the front left spring has broken: {stand}"), Tone::Bad)
    } else {
        (format!("{:.0} % of the front left spring's life gone, {stand}", 100.0 * s.spent), Tone::Plain)
    }
}

/// What the tyre that was cut is doing.
fn flat(f: &Flat) -> (String, Tone) {
    let stands = format!("front left at {:.2} bar, its carcass {:.0} °C", f.gauge / 1e5, f.carcass);
    if f.burst {
        return (format!("{stands}: it has come apart"), Tone::Bad);
    }
    if f.down {
        return (format!("{stands}: down on its rim"), Tone::Bad);
    }
    match f.lasts {
        Some(left) => (format!("{stands}: {:.0} minutes left in its inserts", left / 60.0), Tone::Busy),
        None => (stands, Tone::Plain),
    }
}

/// What the kerb has done to the steering.
fn bent(b: &Bent, struck: Struck) -> (String, Tone) {
    if b.blow <= 0.0 {
        let ahead = match struck {
            Struck::Island => "a traffic island ahead, its nose between the wheels",
            Struck::Stone => "a kerb stone ahead, across the left wheels' way",
        };
        return (ahead.to_owned(), Tone::Plain);
    }
    let blow = format!("the kerb struck with {:.0} kN", b.blow / 1e3);
    let [near, back] = b.leans.map(|a| a.abs().to_degrees());
    let folded = near.max(back) > 0.1;
    if b.shorter <= 0.0 && !folded {
        return (format!("{blow}, and the tie rod and the lower arm have held"), Tone::Good);
    }
    let rod = if b.shorter > 0.0 { format!(", left tie rod bent {:.0} mm out", 1e3 * b.bow) } else { String::new() };
    let arm = if folded {
        format!(", lower arm folded: the wheel leans {near:.1}° in and stands {back:.1}° back")
    } else {
        String::new()
    };
    let words = format!(
        "{blow}{rod}{arm}, front wheels {:.1}° apart, their tyres fighting with {:.0} N, steering wheel {:.0}° askew",
        b.toe.to_degrees(),
        b.fight,
        b.wheel.abs().to_degrees()
    );
    (words, Tone::Bad)
}

/// How a hard start goes.
fn start(s: &Start) -> (String, Tone) {
    let took = s.took.map_or_else(|| "on its way to 30 km/h".to_owned(), |t| format!("30 km/h after {t:.1} s"));
    let [now, most] = s.wound.map(f64::to_degrees);
    if most < 0.05 {
        return (format!("{took}; its body takes the wheels' torque"), Tone::Plain);
    }
    (format!("{took}; the axle's nose {now:.1}° up in its springs, {most:.1}° at most"), Tone::Plain)
}

/// The loads in kN, a decimal each.
fn each_tenth(loads: [f64; 4]) -> String {
    loads.map(|x| format!("{:.1}", x / 1e3)).join(" ")
}

/// A test's name.
fn title(test: Test) -> String {
    match test {
        Test::LaneChange(v) => format!("lane change (ISO 3888), in at {:.0} km/h, foot off", v * 3.6),
        Test::Skidpad => "round 50 m, ever faster (ISO 4138)".to_owned(),
        Test::Brake { wet, worn, abs } => format!(
            "stop from {} on {} asphalt, {} treads, {}",
            if wet { "80 km/h" } else { "100 km/h" },
            if wet { "wet" } else { "dry" },
            if worn { "1.6 mm" } else { "new" },
            if abs { "ABS" } else { "wheels locked" }
        ),
        Test::Flat { speed, run_flat } => {
            let on = if run_flat { "tyres that run flat" } else { "plain tyres" };
            format!("a front tyre cut at {:.0} km/h, on {on}", speed * 3.6)
        }
        Test::Frost(Frost { snow, season }) => format!(
            "stop from 50 km/h at −10 °C on {}, {} tyres",
            if snow { "packed snow" } else { "a bare road" },
            match season {
                Season::Summer => "summer",
                Season::AllSeason => "all-season",
                Season::Winter => "winter",
            }
        ),
        Test::Stop(stop) => format!("stop from {:.0} km/h", stop.from.value() * 3.6),
        Test::Park => "braked on a 20° slope".to_owned(),
        Test::Ferry => "over a ramp onto a pontoon afloat".to_owned(),
        Test::Loose => "a front wheel's nuts only hand-tight, 300 times life's pace".to_owned(),
        Test::Tow { speed, towed, aid, latch } => {
            let (what, with) = (towed.name(), aid.name());
            let then = if latch == Latch::Shut { "struck by a gust" } else { "over speed bumps" };
            format!("{what} {} at {:.0} km/h, with {with}, {then}, then stopped", latch.name(), speed * 3.6)
        }
        Test::Rusty => "a front spring rusted through its coat, each bump 20 000 of life's".to_owned(),
        Test::Kerb { speed, struck } => {
            let what = match struck {
                Struck::Island => "a traffic island's nose",
                Struck::Stone => "a kerb stone in its lane",
            };
            format!("over {what} at {:.0} km/h", speed * 3.6)
        }
        Test::Launch { wet } => format!("clutch dropped at full throttle, {}", if wet { "wet" } else { "dry" }),
        Test::Fold(axle) => {
            let locks = match axle {
                None => "every axle's anti-lock working",
                Some(Axle::Steer) => "its front axle locked",
                Some(Axle::Drive) => "its drive axle locked",
                Some(Axle::Trailer) => "its trailer's axles locked",
            };
            format!("stop from 80 km/h on a wet bend, {locks}")
        }
        Test::Lines(hoses) => match hoses {
            Hoses::Whole => "stop from 80 km/h, its trailer's lines whole",
            Hoses::Supply => "80 km/h, its trailer's red line torn, no foot on the pedal",
            Hoses::Control => "stop from 80 km/h, its trailer's yellow line torn",
        }
        .to_owned(),
        Test::Turn => "round the 12.5 m circle it must fit in (96/53/EC)".to_owned(),
        Test::Free => "yours to drive".to_owned(),
    }
}
