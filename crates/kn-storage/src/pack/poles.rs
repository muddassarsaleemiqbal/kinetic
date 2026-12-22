//! A pack's two main contactors, one in each pole, and its insulation from the chassis (`machines-storage.md` §3.2; UN ECE
//! Regulation No. 100).
//!
//! The negative contactor closes first, then the pre-charge relay round the positive one, and the positive one once
//! the load's capacitors are up. A contactor that makes onto empty capacitors carries their inrush, the voltage across it
//! over the pack's own resistance, while its tips still bounce; past its making limit they weld. The first time that is the
//! positive one alone, and the pack still opens by the other. Closed again with its positive welded, the pre-charge
//! resistor is bridged and the negative one makes the inrush, and welds too: then nothing the BMS does lets go.
//!
//! Opened under load they draw an arc. Up to their breaking limit it goes out, and takes a little of the tips with it each time, the more
//! the harder the current; past it the arc stays and runs the tips together, and only the pack's fuse ([`super::Fuse`]) ends it.
//!
//! A pack stands clear of the car's chassis. Insulation gone to `R` lets nothing flow by itself, since the other pole is
//! clear; it lets a body that touches the live side complete the loop through `R`.

use kn_units::{Amps, Ohms, Volts};

/// The current they are rated to break all their life, A, and how many times (TE Connectivity's EV200: 500 A; the count an **estimate**).
const RATED: (f64, f64) = (500.0, 1000.0);

/// How a pack's contactors are commanded and what became of their tips.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Poles {
    /// Whether the positive and the negative contactor's tips have welded.
    pub(crate) welded: [bool; 2],
    /// Whether each carried the pack at the last step.
    made: [bool; 2],
    /// The making current that welds them, A.
    pub(crate) making: f64,
    /// The largest inrush they have made, A.
    pub(crate) inrush: f64,
    /// The most current they can break, A.
    pub(crate) breaking: f64,
    /// How much of their tips breaking currents has cost, 1 all of them.
    pub(crate) worn: f64,
    /// The current through them at the last step, A.
    pub(crate) carried: f64,
    /// The voltage on the load's side, where it is measured.
    pub(crate) load: Option<f64>,
    /// Whether the pre-charge resistor has burnt open.
    pub(crate) burnt: bool,
    /// The insulation's resistance to the chassis, Ω.
    pub(crate) insulation: f64,
}

impl Poles {
    /// Sound contactors that make up to 650 A (a 500 A EV contactor's limit "to avoid welding", TE Connectivity's EV200) and break
    /// up to 2,000 A (the same one's most, at 320 V), and insulation without a leak.
    pub(crate) const SOUND: Self = Self {
        welded: [false; 2],
        made: [false; 2],
        making: 650.0,
        inrush: 0.0,
        breaking: 2000.0,
        worn: 0.0,
        carried: 0.0,
        load: None,
        burnt: false,
        insulation: f64::INFINITY,
    };

    /// What stands in the pack's path with its contactors told `[positive, negative]` and its pre-charge relay `pre`
    /// through `resistor` Ω: `None` where it is open.
    pub(crate) fn path(&self, told: [bool; 2], pre: bool, resistor: f64) -> Option<f64> {
        let [positive, negative] = self.closed(told);
        match (negative, positive, pre && !self.burnt) {
            (true, true, _) => Some(0.0),
            (true, false, true) => Some(resistor),
            _ => None,
        }
    }

    const fn closed(&self, told: [bool; 2]) -> [bool; 2] {
        let ([p, n], [wp, wn]) = (told, self.welded);
        [p || wp, n || wn]
    }

    /// The contactors as they stand this step, before it: one that has just made the pack's path onto a load of another
    /// voltage takes its inrush, from a pack of open voltage `volts` behind `resistance` Ω.
    pub(crate) fn make(&mut self, told: [bool; 2], (volts, resistance): (f64, f64)) {
        let now = self.closed(told);
        let whole = now == [true; 2];
        let fresh = [0, 1].map(|k| now.get(k) == Some(&true) && self.made.get(k) == Some(&false));
        if whole
            && fresh != [false; 2]
            && let Some(load) = self.load
        {
            let inrush = (volts - load).abs() / resistance.max(1e-6);
            self.inrush = self.inrush.max(inrush);
            if inrush > self.making {
                for (w, f) in self.welded.iter_mut().zip(fresh) {
                    *w |= f;
                }
            }
        }
        self.made = now;
    }

    /// They are told to open, from `told`: the arc of what they carry goes out, or welds them.
    pub(crate) const fn part(&mut self, told: [bool; 2]) {
        let [positive, negative] = self.closed(told);
        if !positive || !negative {
            return;
        }
        let load = self.carried.abs();
        let (rated, times) = RATED;
        self.worn += load * load / (rated * rated * times);
        if load > self.breaking || self.worn >= 1.0 {
            self.welded = [true; 2];
        }
    }

    /// The current through a body of `body` Ω touching one pole and the chassis, the other pole's insulation this pack's.
    pub(crate) fn touched(&self, volts: Volts, body: Ohms) -> Amps {
        Amps::new(volts.value().abs() / (body.value().max(1.0) + self.insulation))
    }
}
