//! The box's controller (an automated box's, `gearboxes.md`): it picks the gear, and works the engine, the clutch, the clutch
//! brake and the box through the change, in the order a good driver would.
//!
//! 1. The engine's torque is cut and the clutch opens ([`OPENS`]).
//! 2. The main dogs come out, and in neutral the splitter and the range move, on their air.
//! 3. The input must turn at the new gear's speed before its dogs go in. Going up, it is too fast and the clutch brake slows
//!    it; with none it has only its own drag. Going down it is too slow, so the clutch closes lightly on an engine sped up.
//! 4. The dogs go in, and the clutch closes on an engine already near the speed ([`CLOSES`]).
//!
//! It goes up only to a gear in which the engine can still pull what the road is asking, which it works out from what the engine
//! gave and what the truck did with it. With no air it knows that its splitter and range will not move, and picks
//! among the main gears alone.

use core::f64::consts::PI;

use kn_drivetrain::gearbox::CompoundSpec;

const RPM: f64 = PI / 30.0;
/// The engine's idle and its rated speed, rad/s.
pub(super) const IDLE: f64 = 600.0 * RPM;
pub(super) const RATED: f64 = 1_900.0 * RPM;
/// The clutch's opening and closing times, s, and the least time in a gear.
const OPENS: f64 = 0.15;
const CLOSES: f64 = 0.35;
const DWELL: f64 = 1.0;
/// The engine's speed it pulls away at, and the clutch's torque then, N·m, and the time it comes on over, s.
const PULLS: f64 = 1_050.0 * RPM;
const BITES: f64 = 1.5;
const BITE: f64 = 1_000.0;
/// The most the clutch carries, N·m, and what it is closed to in neutral to spin the input up.
pub(super) const CLUTCH: f64 = 2_400.0;
const LIGHT: f64 = 150.0;
/// What it takes the engine for at full load, N·m, and by how much that must beat the road in a higher gear.
const PULL: f64 = 1_250.0;
const SPARE: f64 = 1.07;
/// The gear it pulls away in: the third.
pub(super) const AWAY: usize = 2;

/// Where a gear lies: splitter, main gear and range.
#[must_use]
pub const fn place(gear: usize) -> (usize, usize, usize) {
    (gear % 2, (gear % 6) / 2, if gear < 6 { 1 } else { 0 })
}

/// What the controller is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Standing, the clutch open.
    Waiting,
    /// Pulling away on the clutch.
    Away,
    /// In gear.
    Driving,
    /// The clutch opening.
    Opening,
    /// In neutral, matching the input's speed.
    Matching,
    /// The clutch closing.
    Closing,
}

/// What it reads each step.
#[derive(Clone, Copy, Debug)]
pub(super) struct Sensed {
    /// The engine's, the input's and the output's speeds, rad/s.
    pub(super) engine: f64,
    pub(super) input: f64,
    pub(super) output: f64,
    /// The engine's torque, N·m, smoothed, and what the road takes at the output, N·m.
    pub(super) road: f64,
    /// The main gear that is in, if one is, and where the splitter and the range stand.
    pub(super) main: Option<usize>,
    pub(super) sections: [usize; 2],
    /// Whether the splitter and the range have air to move.
    pub(super) air: bool,
}

/// What it asks of the box's lever.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Lever {
    /// As it is.
    Stay,
    /// Neutral, with the splitter and the range where the next gear wants them.
    Neutral,
    /// Into the gear.
    In,
}

/// What it asks for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Orders {
    /// The engine's governed speed, rad/s, the clutch's torque and the clutch brake's share.
    pub(super) speed: f64,
    pub(super) clutch: f64,
    pub(super) brake: f64,
    /// The box's lever.
    pub(super) lever: Lever,
}

/// The controller.
#[derive(Clone, Copy, Debug)]
pub(super) struct Control {
    pub(super) phase: Phase,
    /// The gear it is in or going to.
    pub(super) gear: usize,
    since: f64,
    /// How long the drive has been broken for in this change, and was in the last one, s.
    pub(super) broken: f64,
    pub(super) last: f64,
}

impl Control {
    pub(super) const fn new() -> Self {
        Self { phase: Phase::Waiting, gear: AWAY, since: 0.0, broken: 0.0, last: 0.0 }
    }

    const fn go(&mut self, phase: Phase) {
        self.phase = phase;
        self.since = 0.0;
    }

    /// Whether it can have `gear` with the box as it stands.
    fn reachable(gear: usize, s: &Sensed) -> bool {
        let (split, _, range) = place(gear);
        s.air || [split, range] == s.sections
    }

    /// The gear for the accelerator at `foot` now, if another.
    fn pick(&self, foot: f64, spec: &CompoundSpec, s: &Sensed) -> Option<usize> {
        let ratio = |g: usize| {
            let (split, main, range) = place(g);
            spec.ratio(split, main, range).unwrap_or(1.0)
        };
        let after = |g: usize| s.output * ratio(g) / RPM;
        let now = s.engine / RPM;
        if now > 1_250.0 + 500.0 * foot {
            // As far up as leaves the engine in its band with something to spare.
            let fits = |g: &usize| {
                Self::reachable(*g, s) && after(*g) > 1_050.0 + 200.0 * foot && PULL * ratio(*g) > SPARE * s.road
            };
            return (self.gear + 1..(self.gear + 4).min(spec.speeds())).rev().find(fits);
        }
        if now < 800.0 + 150.0 * foot {
            let fits = |g: &usize| Self::reachable(*g, s) && after(*g) < 1_700.0;
            return (self.gear.saturating_sub(3)..self.gear).find(fits).or_else(|| (0..self.gear).rev().find(fits));
        }
        None
    }

    /// One step of `dt` at the accelerator `foot`, 0 to 1.
    pub(super) fn step(&mut self, foot: f64, spec: &CompoundSpec, s: &Sensed, dt: f64) -> Orders {
        self.since += dt;
        let (split, main, range) = place(self.gear);
        let wanted = spec.ratio(split, main, range).unwrap_or(1.0) * s.output;
        let asked = IDLE + (RATED - IDLE) * foot;
        let mut o = Orders { speed: asked, clutch: CLUTCH, brake: 0.0, lever: Lever::In };
        // Whether the splitter and range stand right, whether the gear is in, and whether the dogs can be offered it.
        let placed = [split, range] == s.sections;
        let home = placed && s.main == Some(main);
        let over = s.input - wanted;
        let ready = home || (placed && s.main.is_none() && over.abs() < 0.8 * spec.dog.value());
        let ramp = |over: f64| (self.since / over).clamp(0.0, 1.0);
        match self.phase {
            Phase::Waiting => {
                let brake = if over > 0.0 && !home { 1.0 } else { 0.0 };
                o = Orders { speed: IDLE, clutch: 0.0, brake, lever: if ready { Lever::In } else { Lever::Neutral } };
                if foot > 0.02 && home {
                    self.go(Phase::Away);
                }
            }
            Phase::Away => {
                o.speed = PULLS.min(asked.max(IDLE));
                o.clutch = foot.max(0.3) * BITE * ramp(BITES);
                if (s.engine - s.input).abs() < 2.0 {
                    self.go(Phase::Driving);
                }
            }
            Phase::Driving => {
                if s.engine < 1.05 * IDLE && foot <= 0.0 {
                    self.gear = if s.air { AWAY } else { self.gear };
                    self.go(Phase::Waiting);
                    (o.clutch, o.lever) = (0.0, Lever::Stay);
                } else if self.since > DWELL
                    && let Some(gear) = self.pick(foot, spec, s)
                {
                    self.gear = gear;
                    self.broken = 0.0;
                    o.lever = Lever::Stay;
                    self.go(Phase::Opening);
                }
            }
            Phase::Opening => {
                self.broken += dt;
                // The old gear stays in until the clutch has let go: the box hears of the new one in neutral.
                (o.speed, o.clutch, o.lever) = (IDLE, CLUTCH * (1.0 - ramp(OPENS)), Lever::Stay);
                if self.since >= OPENS {
                    self.go(Phase::Matching);
                }
            }
            Phase::Matching => {
                self.broken += dt;
                o.speed = wanted.clamp(IDLE, RATED);
                o.clutch = if over < 0.0 { LIGHT } else { 0.0 };
                o.brake = if over > 0.0 { 1.0 } else { 0.0 };
                o.lever = if ready { Lever::In } else { Lever::Neutral };
                if ready {
                    (o.clutch, o.brake) = (0.0, 0.0);
                }
                if home {
                    self.go(Phase::Closing);
                }
            }
            Phase::Closing => {
                self.broken += dt;
                o.speed = if self.since < CLOSES { wanted.clamp(IDLE, RATED) } else { asked };
                o.clutch = CLUTCH * ramp(CLOSES);
                if self.since > 0.5 * CLOSES && (s.engine - s.input).abs() < 2.0 {
                    self.last = self.broken;
                    self.go(Phase::Driving);
                }
            }
        }
        o
    }
}
