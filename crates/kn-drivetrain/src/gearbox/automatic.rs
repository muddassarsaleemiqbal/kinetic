//! A road automatic (`gearbox_planetary_auto`, `machines-drivetrain.md` §4.2): Lepelletier's six-speed train, whose five
//! wet packs give six forward gears and reverse, two shut for each (Naunheimer et al., *Automotive Transmissions*, 2nd ed.
//! 2011, ch. 6; Lepelletier's patent, US 5,106,352).
//!
//! A simple planetary set with its sun held turns its carrier at the input's speed over `i₁`. A Ravigneaux set follows: a
//! small sun, a large sun, one carrier and the ring that is the output,
//!
//! ```text
//! ω_S − k_S ω_R + (k_S − 1) ω_C = 0,       ω_L + k_L ω_R − (1 + k_L) ω_C = 0
//! ```
//!
//! | gear | A: first carrier to small sun | B: to large sun | E: input to carrier | C: holds large sun | D: holds carrier |
//! | --- | --- | --- | --- | --- | --- |
//! | 1 | × | | | | × |
//! | 2 | × | | | × | |
//! | 3 | × | × | | | |
//! | 4 | × | | × | | |
//! | 5 | | × | × | | |
//! | 6 | | | × | × | |
//! | reverse | | × | | | × |
//!
//! The first set needs no shaft: A and B are packs geared to the input by `i₁`.
//!
//! **A shift** to a neighbour, or across one gear, lets one pack go and shuts another. The controller works out from the
//! train's statics what share of the input torque each pack must hold in each gear ([`AutomaticSpec::shares`]). Going up, the
//! oncoming pack takes its share over the torque phase as the offgoing one gives it up, then pulls the engine down over the
//! inertia phase. Going down, the offgoing pack slips first and lets the engine rise, and the oncoming one shuts when its own two
//! sides turn together. Let go too soon the engine flares, too late the two packs fight, and both can be had by `release`.

mod faults;

use kn_units::{NewtonMeters, PascalSeconds, Pascals, Seconds};

use self::faults::Faults;
use super::mesh::MeshLoss;
use crate::clutch::{WetClutch, WetSpec};
use crate::line::{Driveline, Motion, Part, Plan, Shaft, Solved};

/// Its packs, by the names the table gives them.
const PACKS: usize = 5;
/// The least torque a shift is worked for, N·m, and the slip at which a pack counts as shut, rad/s.
const LEAST: f64 = 25.0;
const SHUT: f64 = 2.0;
/// The share of what it must hold that the offgoing pack keeps while the engine rises on the way down.
const SLIPS: f64 = 0.6;
/// The longest a shift may take before both packs are simply set, s.
const LONGEST: f64 = 1.5;

/// The lever and gear.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Ratio {
    /// Every pack open.
    Neutral,
    /// Reverse.
    Reverse,
    /// A forward gear, 0 to 5.
    Forward(usize),
}

impl Ratio {
    /// The two packs shut in it: A, B, C, D, E as 0 to 4.
    const fn packs(self) -> Option<[usize; 2]> {
        match self {
            Self::Neutral => None,
            Self::Reverse => Some([1, 3]),
            Self::Forward(0) => Some([0, 3]),
            Self::Forward(1) => Some([0, 2]),
            Self::Forward(2) => Some([0, 1]),
            Self::Forward(3) => Some([0, 4]),
            Self::Forward(4) => Some([1, 4]),
            Self::Forward(_) => Some([2, 4]),
        }
    }
}

/// An automatic's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AutomaticSpec {
    /// The first set's reduction, `1 + z_s / z_r`.
    pub first: f64,
    /// The Ravigneaux set's ring teeth over its small sun's.
    pub small: f64,
    /// Over its large sun's.
    pub large: f64,
    /// Its packs' makes, A to E.
    pub packs: [WetSpec; PACKS],
    /// The most pressure its pump gives.
    pub line: Pascals,
    /// The torque phase's time.
    pub torque_phase: Seconds,
    /// The inertia phase's.
    pub inertia_phase: Seconds,
    /// What a pack is given over what it must hold.
    pub margin: f64,
    /// The share of its torque the oncoming pack has when the offgoing one lets go: 1 for a right overlap.
    pub release: f64,
    /// The efficiency of its meshes.
    pub efficiency: f64,
}

impl AutomaticSpec {
    /// The input's turns for each of the output's in `gear`, reverse negative; none in neutral.
    #[must_use]
    pub fn ratio(&self, gear: Ratio) -> Option<f64> {
        let (i, s, l) = (self.first, self.small, self.large);
        // The output's turns for one of the input's, from the two rows of the Ravigneaux set.
        let out = match gear {
            Ratio::Neutral => return None,
            Ratio::Reverse => -1.0 / (i * l),
            Ratio::Forward(0) => 1.0 / (i * s),
            Ratio::Forward(1) => (1.0 + l) / (i * (s + l)),
            Ratio::Forward(2) => 1.0 / i,
            Ratio::Forward(3) => (1.0 / i - 1.0 + s) / s,
            Ratio::Forward(4) => (1.0 + l - 1.0 / i) / l,
            Ratio::Forward(_) => (1.0 + l) / l,
        };
        Some(1.0 / out)
    }

    /// What each pack holds in `gear` for each N·m of input torque, on the pack's own input side, from the train's statics.
    #[must_use]
    pub fn shares(&self, gear: Ratio) -> [f64; PACKS] {
        let (i, s, l) = (self.first, self.small, self.large);
        let mut out = [0.0; PACKS];
        // The carrier's balance ties the suns' couplings: `(s − 1) λ_S = (1 + l) λ_L`, less what holds or drives it.
        match gear {
            Ratio::Neutral => {}
            Ratio::Reverse => (out[1], out[3]) = (1.0, i * (1.0 + l)),
            Ratio::Forward(0) => (out[0], out[3]) = (1.0, i * (s - 1.0)),
            Ratio::Forward(1) => (out[0], out[2]) = (1.0, i * (s - 1.0) / (1.0 + l)),
            Ratio::Forward(2) => (out[0], out[1]) = ((1.0 + l) / (s + l), (s - 1.0) / (s + l)),
            Ratio::Forward(3) => {
                let a = 1.0 / (1.0 + i * (s - 1.0));
                (out[0], out[4]) = (a, 1.0 - a);
            }
            Ratio::Forward(4) => {
                let b = 1.0 / (i * (1.0 + l) - 1.0);
                (out[1], out[4]) = (b, 1.0 + b);
            }
            Ratio::Forward(_) => (out[2], out[4]) = (1.0 / (1.0 + l), 1.0),
        }
        out
    }
}

/// The shafts it stands between and those within it.
#[derive(Clone, Copy, Debug)]
pub struct AutomaticShafts {
    /// The converter's turbine.
    pub input: Shaft,
    /// The Ravigneaux set's small sun.
    pub small: Shaft,
    /// Its large sun.
    pub large: Shaft,
    /// Its carrier.
    pub carrier: Shaft,
    /// Its ring, the output.
    pub output: Shaft,
}

/// A shift under way.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Shift {
    from: Ratio,
    off: usize,
    on: usize,
    up: bool,
    since: f64,
    /// Whether the oncoming pack's two sides have turned together, or passed.
    met: bool,
    /// Which way it slipped at the start.
    way: f64,
}

/// An automatic.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Automatic {
    spec: AutomaticSpec,
    input: Shaft,
    packs: Vec<WetClutch>,
    /// Each pack's slip as its sides' rates: the shafts and their factors.
    sides: [(Shaft, Option<(Shaft, f64)>); PACKS],
    loss: MeshLoss,
    gear: Ratio,
    shift: Option<Shift>,
    torque: f64,
    supply: f64,
    carried: f64,
    faults: Faults,
}

impl Automatic {
    /// One of `spec` between `shafts`, in neutral.
    pub fn new(line: &mut Driveline, shafts: AutomaticShafts, spec: AutomaticSpec) -> Self {
        let AutomaticShafts { input, small, large, carrier, output } = shafts;
        let sides = [
            (input, Some((small, spec.first))),
            (input, Some((large, spec.first))),
            (large, None),
            (carrier, None),
            (input, Some((carrier, 1.0))),
        ];
        let packs = sides.iter().zip(spec.packs).map(|(&(a, b), make)| WetClutch::geared(line, a, b, make)).collect();
        line.couple(&[(small, 1.0), (output, -spec.small), (carrier, spec.small - 1.0)]);
        line.couple(&[(large, 1.0), (output, spec.large), (carrier, -(1.0 + spec.large))]);
        let loss = MeshLoss::new(line, input, spec.efficiency);
        Self {
            spec,
            input,
            packs,
            sides,
            loss,
            gear: Ratio::Neutral,
            shift: None,
            torque: 0.0,
            supply: f64::MAX,
            carried: 0.0,
            faults: Faults::default(),
        }
    }

    /// Its make.
    #[must_use]
    pub const fn spec(&self) -> &AutomaticSpec {
        &self.spec
    }

    /// The input's torque as its controller knows it.
    pub const fn set_input_torque(&mut self, torque: NewtonMeters) {
        self.torque = torque.value().abs();
    }

    /// The oil its packs live on: the most pressure it can give them, and its viscosity now.
    pub fn set_oil(&mut self, supply: Pascals, viscosity: PascalSeconds) {
        self.supply = supply.value().max(0.0);
        for p in &mut self.packs {
            p.set_oil(viscosity);
        }
    }

    /// Asks for `gear`: one that shares a pack with the gear it is in is shifted to under load, any other at once. While a shift
    /// is under way it asks in vain.
    /// With a pack it knows to have failed it takes the nearest gear it still has.
    pub fn select(&mut self, gear: Ratio) {
        let gear = self.faults.nearest(gear);
        if gear == self.gear || self.shift.is_some() {
            return;
        }
        let from = core::mem::replace(&mut self.gear, gear);
        let (Some(old), Some(new)) = (from.packs(), gear.packs()) else {
            return;
        };
        let off = old.into_iter().find(|p| !new.contains(p));
        let on = new.into_iter().find(|p| !old.contains(p));
        let both = old.iter().any(|p| new.contains(p));
        let ratio = |g| self.spec.ratio(g).unwrap_or(0.0);
        if let (true, Some(off), Some(on)) = (both, off, on) {
            let up = ratio(gear) < ratio(from);
            self.shift = Some(Shift { from, off, on, up, since: 0.0, met: false, way: 0.0 });
        }
    }

    /// The gear it is in, or going to.
    #[must_use]
    pub const fn gear(&self) -> Ratio {
        self.gear
    }

    /// Whether a shift is under way.
    #[must_use]
    pub const fn shifting(&self) -> bool {
        self.shift.is_some()
    }

    /// Its packs A, B, C, D and E, for their state.
    #[must_use]
    pub fn packs(&self) -> &[WetClutch] {
        &self.packs
    }

    /// What it took from its input over the last step, N·m.
    #[must_use]
    pub const fn carried(&self) -> NewtonMeters {
        NewtonMeters::new(self.carried)
    }

    fn slip(&self, motion: &Motion<'_>, pack: usize) -> f64 {
        self.sides.get(pack).map_or(0.0, |&(a, b)| motion.rate(a) - b.map_or(0.0, |(b, i)| i * motion.rate(b)))
    }

    /// Each pack's capacity for the coming step, N·m; `None` for all the pump has.
    fn wanted(&mut self, motion: &Motion<'_>) -> [Option<f64>; PACKS] {
        let mut out = [Some(0.0); PACKS];
        for p in self.gear.packs().into_iter().flatten() {
            if let Some(o) = out.get_mut(p) {
                *o = None;
            }
        }
        let Some(mut s) = self.shift else { return out };
        s.since += motion.step();
        let slip = self.slip(motion, s.on);
        if s.way == 0.0 {
            s.way = if slip < 0.0 { -1.0 } else { 1.0 };
        }
        s.met |= slip * s.way < SHUT;
        let share = |gear: Ratio, pack: usize| self.spec.shares(gear).get(pack).copied().unwrap_or(0.0);
        let torque = self.torque.max(LEAST);
        let (takes, holds) = (share(self.gear, s.on) * torque, share(s.from, s.off) * torque);
        let (phase, inertia) = (self.spec.torque_phase.value().max(1e-3), self.spec.inertia_phase.value().max(1e-3));
        let margin = self.spec.margin;
        let (on, off) = if s.up {
            let through = (s.since / phase).min(1.0);
            let pulls = 1.0 + (margin - 1.0) * ((s.since - phase) / inertia).clamp(0.0, 1.0);
            let left = if through < self.spec.release { margin * (1.0 - through).max(0.1) } else { 0.0 };
            (Some(takes * through * pulls), holds * left)
        } else if s.met {
            // Its two sides turn together, so it can have all there is.
            (None, 0.0)
        } else {
            // The engine climbs as the offgoing pack slips.
            (Some(0.0), holds * SLIPS)
        };
        for (pack, capacity) in [(s.on, on), (s.off, Some(off))] {
            if let Some(o) = out.get_mut(pack) {
                *o = capacity;
            }
        }
        let shut = self.packs.get(s.on).is_some_and(|p| p.plates().sticking());
        let done = (s.met && shut && on != Some(0.0)) || s.since > LONGEST;
        self.shift = (!done).then_some(s);
        out
    }
}

impl Part for Automatic {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let wanted = self.wanted(motion);
        let most = self.spec.line.value().min(self.supply);
        for (k, (p, capacity)) in self.packs.iter_mut().zip(wanted).enumerate() {
            let pressure = match capacity {
                None => most,
                Some(t) if t > 0.0 => p.pressure_for(NewtonMeters::new(t)).value().min(most),
                Some(_) => 0.0,
            };
            p.set_pressure(Pascals::new(self.faults.gives(k, pressure, most, motion.step())));
            p.prepare(motion, plan);
        }
        // A pack that turns out to have failed: out of the gear it was in, into one it still has.
        if self.limps() && self.faults.nearest(self.gear) != self.gear {
            (self.shift, self.gear) = (None, self.faults.nearest(self.gear));
        }
        self.loss.prepare(plan, -self.carried, motion.rate(self.input));
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        let mut carried = 0.0;
        for (k, p) in self.packs.iter_mut().enumerate() {
            p.settle(motion, solved);
            if matches!(k, 0 | 1 | 4) {
                carried -= p.torque().value();
            }
        }
        self.carried = carried;
        self.loss.settle(motion, solved);
    }

    fn heat(&self) -> f64 {
        self.packs.iter().map(Part::heat).sum::<f64>() + self.loss.heat()
    }
}
