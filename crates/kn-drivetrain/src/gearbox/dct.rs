//! A dual-clutch transmission (`machines-drivetrain.md` §4.1): two concentric input shafts, the odd gears on one and
//! the even on the other, each with its own clutch from the engine. The next gear is preselected on the shaft whose
//! clutch is open; a shift ramps the off-going clutch's clamp down while the on-going's ramps up over `ramp`, so the
//! engine's torque passes from one shaft to the other with no interruption (Naunheimer et al., *Automotive
//! Transmissions*, 2nd ed. 2011, §12.6: a clutch-to-clutch overlap shift; 100–250 ms in the design).
//!
//! Each side is a [`Clutch`] and a [`SynchroBox`] the DCT owns and runs; the shift's clamps are linear in time across
//! the ramp, with the engaged clutch held at `clamp` between shifts.

use kn_units::{Joules, Newtons, Seconds};

use super::synchro::{Synchro, SynchroBox, SynchroSpec};
use crate::clutch::{Clutch, ClutchSpec};
use crate::line::{Driveline, Motion, Part, Plan, Shaft, Solved};

/// A DCT's make.
#[derive(Clone, Debug, PartialEq)]
pub struct DctSpec {
    /// Its two clutches (often wet packs: [`crate::clutch::Stribeck::flat`] friction).
    pub clutch: ClutchSpec,
    /// The clamp each clutch is held with when engaged.
    pub clamp: Newtons,
    /// The gears, first gear first; the odd ones (1st, 3rd, …) on the first input shaft, the even on the second.
    pub gears: Vec<f64>,
    /// The synchronisers' make; its `gears` are ignored, each side taking its own from `gears`.
    pub synchro: SynchroSpec,
    /// The fork force preselection uses.
    pub fork: Newtons,
    /// How long a shift's overlap takes.
    pub ramp: Seconds,
}

/// A dual-clutch transmission.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Dct {
    clutches: [Clutch; 2],
    boxes: [SynchroBox; 2],
    clamp: f64,
    fork: Newtons,
    ramp: f64,
    /// The side driving (0 odd, 1 even), and how far through a shift to the other it is (`None` between shifts).
    side: usize,
    shifting: Option<f64>,
    gear: usize,
}

impl Dct {
    /// A DCT from `engine` through two input shafts `[odd, even]` to `output`, in first gear with its clutch open.
    pub fn new(line: &mut Driveline, engine: Shaft, [odd, even]: [Shaft; 2], output: Shaft, spec: DctSpec) -> Self {
        let side_gears = |side: usize| spec.gears.iter().skip(side).step_by(2).copied().collect::<Vec<_>>();
        let make = |line: &mut Driveline, shaft: Shaft, side: usize| {
            let synchro = SynchroSpec { gears: side_gears(side), ..spec.synchro.clone() };
            (Clutch::new(line, engine, Some(shaft), spec.clutch), SynchroBox::new(line, shaft, output, synchro))
        };
        let (c0, b0) = make(line, odd, 0);
        let (c1, b1) = make(line, even, 1);
        let mut dct = Self {
            clutches: [c0, c1],
            boxes: [b0, b1],
            clamp: spec.clamp.value().max(0.0),
            fork: spec.fork,
            ramp: spec.ramp.value().max(0.0),
            side: 0,
            shifting: None,
            gear: 0,
        };
        dct.preselect(0);
        dct
    }

    /// Preselects gear `gear` (0 for first) on its shaft, if that shaft is not the one driving and no shift is under
    /// way.
    pub fn preselect(&mut self, gear: usize) {
        let side = gear % 2;
        // The driving side's gear may change only while its clutch is open and no shift is under way.
        let open = self.clutches.get(side).is_some_and(|c| c.clamp().value() == 0.0);
        if self.shifting.is_none()
            && (side != self.side || open)
            && let Some(b) = self.boxes.get_mut(side)
        {
            b.select(Some(gear / 2), self.fork);
        }
    }

    /// Engages the driving clutch (a launch), or opens it.
    pub fn drive(&mut self, on: bool) {
        let clamp = if on { self.clamp } else { 0.0 };
        if let Some(c) = self.clutches.get_mut(self.side) {
            c.set_clamp(Newtons::new(clamp));
        }
    }

    /// Holds the driving clutch with `share` of its clamp, 0 to 1: a launch, or a crawl.
    pub fn launch(&mut self, share: f64) {
        let clamp = self.clamp * share.clamp(0.0, 1.0);
        if self.shifting.is_none()
            && let Some(c) = self.clutches.get_mut(self.side)
        {
            c.set_clamp(Newtons::new(clamp));
        }
    }

    /// Shifts to the gear preselected on the other shaft, if its dog is home.
    pub fn shift(&mut self) {
        let other = 1 - self.side;
        if self.shifting.is_none()
            && let Some(Synchro::Engaged(g)) = self.boxes.get(other).map(SynchroBox::state)
        {
            self.shifting = Some(0.0);
            self.gear = 2 * g + other;
        }
    }

    /// The gear driving, or being shifted to (0 for first).
    #[must_use]
    pub const fn gear(&self) -> usize {
        self.gear
    }

    /// Whether a shift is under way.
    #[must_use]
    pub const fn shifting(&self) -> bool {
        self.shifting.is_some()
    }

    /// Its two clutches, odd side first.
    #[must_use]
    pub const fn clutches(&self) -> &[Clutch; 2] {
        &self.clutches
    }

    /// Its two synchromesh sides, odd side first.
    #[must_use]
    pub const fn boxes(&self) -> &[SynchroBox; 2] {
        &self.boxes
    }

    /// The heat its clutches and synchronisers have made.
    #[must_use]
    pub fn heat_made(&self) -> Joules {
        Joules::new(self.heat())
    }
}

impl Part for Dct {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        if let Some(t) = self.shifting {
            let t = t + motion.step();
            let s = if self.ramp > 0.0 { (t / self.ramp).min(1.0) } else { 1.0 };
            let (off, on) = (self.side, 1 - self.side);
            if let Some(c) = self.clutches.get_mut(off) {
                c.set_clamp(Newtons::new(self.clamp * (1.0 - s)));
            }
            if let Some(c) = self.clutches.get_mut(on) {
                c.set_clamp(Newtons::new(self.clamp * s));
            }
            self.shifting = if s >= 1.0 { None } else { Some(t) };
            if s >= 1.0 {
                self.side = on;
            }
        }
        for c in &mut self.clutches {
            c.prepare(motion, plan);
        }
        for b in &mut self.boxes {
            b.prepare(motion, plan);
        }
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        for c in &mut self.clutches {
            c.settle(motion, solved);
        }
        for b in &mut self.boxes {
            b.settle(motion, solved);
        }
    }

    fn heat(&self) -> f64 {
        self.clutches.iter().map(Part::heat).chain(self.boxes.iter().map(Part::heat)).sum()
    }
}
