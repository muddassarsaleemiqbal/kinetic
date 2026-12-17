//! The analytic belt's ground run: discrete shoe slots that advance with the belt (`tracks.md` §4.2, the LOD tier).
//!
//! A run of contact length `L` carries `N = ⌈L / p⌉ + 2` slots a pitch `p` apart, each a shoe of length `p` centred at
//! `s`, measured from the run's front rearward. Its contact fraction is the share of `[s − p/2, s + p/2]` inside
//! `[0, L]`: it ramps in over the first pitch, is whole along the run and ramps out over the last. The slots tile the
//! line, so their fractions add up to `L / p` at any phase, and the run carries all its load at any phase.
//!
//! The belt's own travel moves every slot by the same distance. A slot leaving the window `[−p, (N − 1) p)` at one end
//! comes back at the other as a fresh shoe touching down, its bristle at rest. The window's ends lie a half pitch clear
//! of the run, and the belt advances in pieces of at most a quarter pitch, so a shoe always wraps with no contact.
//!
//! **Contact in a piece is exact.** A shoe's bristle is stepped at the mean of its contact fraction over the stretch
//! it travels in the piece, from the fraction's piecewise-quadratic integral `W(s)`. Since the bristle's decay
//! depends only on `∫ w |u| dt`, a shoe sheared one way at a constant slip ends exactly where the shoe-sum closed form
//! says, `j(s) = i W(s)` at slip `i`, whatever the step (TR-01).

use kn_units::{Meters, MetersPerSecond, Newtons, Seconds};

use super::bristle::Bristle;

/// What the ground puts on a track's run, about the run's middle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wrench {
    /// The force along (forward) and across (left).
    pub force: [Newtons; 2],
    /// The moment about the vertical (anticlockwise seen from above), N·m.
    pub moment: f64,
}

/// One slot of the ground run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot {
    /// Its centre, from the run's front rearward.
    pub centre: Meters,
    /// Its shear state.
    pub bristle: Bristle,
}

/// A track's ground run as discrete shoes.
#[derive(Clone, Debug, PartialEq)]
pub struct Belt {
    run: Meters,
    pitch: Meters,
    slots: Vec<Slot>,
}

impl Belt {
    /// A run of contact length `run` of shoes `pitch` long, its slots at rest from the window's front; `None` unless
    /// `run ≥ pitch > 0`.
    #[must_use]
    pub fn new(run: Meters, pitch: Meters) -> Option<Self> {
        let (l, p) = (run.value(), pitch.value());
        if p.is_nan() || p <= 0.0 || l.is_nan() || l < p {
            return None;
        }
        let mut slots = Vec::new();
        let mut s = -p;
        while s < l + p {
            slots.push(Slot { centre: Meters::new(s), bristle: Bristle::default() });
            s += p;
        }
        Some(Self { run, pitch, slots })
    }

    /// The slots.
    #[must_use]
    pub fn slots(&self) -> &[Slot] {
        &self.slots
    }

    /// The run's contact length `L`.
    #[must_use]
    pub fn run(&self) -> Meters {
        self.run
    }

    /// The pitch `p`.
    #[must_use]
    pub fn pitch(&self) -> Meters {
        self.pitch
    }

    /// The window's length `N p`.
    fn window(&self) -> f64 {
        self.pitch.value() * (self.slots.iter().map(|_| 1.0).sum::<f64>())
    }

    /// The contact fraction of a shoe centred at `centre`.
    #[must_use]
    pub fn weight(&self, centre: Meters) -> f64 {
        let (l, p, s) = (self.run.value(), self.pitch.value(), centre.value());
        ((s + p / 2.0).min(l + p / 2.0 - s) / p).clamp(0.0, 1.0)
    }

    /// `W(s) = ∫ w`, from no contact ahead of the run to `L` behind it.
    #[must_use]
    pub fn covered(&self, centre: Meters) -> Meters {
        let (l, p, s) = (self.run.value(), self.pitch.value(), centre.value());
        let w = if s <= -p / 2.0 {
            0.0
        } else if s <= p / 2.0 {
            (s + p / 2.0) * (s + p / 2.0) / (2.0 * p)
        } else if s <= l - p / 2.0 {
            s
        } else if s <= l + p / 2.0 {
            let behind = l + p / 2.0 - s;
            l - p / 2.0 + (p * p - behind * behind) / (2.0 * p)
        } else {
            l
        };
        Meters::new(w)
    }

    /// The mean contact fraction over a shoe's travel from `from` to `to`.
    fn mean_weight(&self, from: f64, to: f64) -> f64 {
        let span = to - from;
        if span.abs() < 1e-15 {
            return self.weight(Meters::new(from));
        }
        ((self.covered(Meters::new(to)) - self.covered(Meters::new(from))).value() / span).clamp(0.0, 1.0)
    }

    /// Advances the belt by `travel` (rearward along the run positive) over a step `h`, shearing each shoe at the slip
    /// velocity `slip(s)` gives at its centre, against the soil's modulus `modulus`.
    pub fn advance(
        &mut self,
        travel: Meters,
        h: Seconds,
        modulus: Meters,
        slip: impl Fn(Meters) -> [MetersPerSecond; 2],
    ) {
        let p = self.pitch.value();
        let d = travel.value();
        let pieces = (d.abs() / (p / 4.0)).ceil().clamp(1.0, 1.0e6);
        let (step, dt) = (d / pieces, h / pieces);
        let window = self.window();
        let mut done = 0.0;
        while done < pieces {
            for k in 0..self.slots.len() {
                let Some(slot) = self.slots.get(k).copied() else { continue };
                let from = slot.centre.value();
                let to = from + step;
                let mut bristle = slot.bristle;
                let mid = Meters::new(0.5 * (from + to));
                bristle.step(slip(mid), self.mean_weight(from, to), dt, modulus);
                let wrapped = -p + (to + p).rem_euclid(window);
                if (wrapped - to).abs() > 1e-9 * window {
                    bristle = Bristle::default();
                }
                if let Some(s) = self.slots.get_mut(k) {
                    *s = Slot { centre: Meters::new(wrapped), bristle };
                }
            }
            done += 1.0;
        }
    }

    /// What the ground puts on the track, about the run's middle: the force along (forward) and across (left) and
    /// the moment about the vertical, the shoe at `s` holding at most `strength(s, w)` along and across.
    #[must_use]
    pub fn wrench(&self, modulus: Meters, residual: f64, strength: impl Fn(Meters, f64) -> [Newtons; 2]) -> Wrench {
        let middle = self.run.value() / 2.0;
        let mut out = Wrench::default();
        for slot in &self.slots {
            let w = self.weight(slot.centre);
            if w <= 0.0 {
                continue;
            }
            let [along, across] = strength(slot.centre, w).map(Newtons::value);
            let [x, y] = slot.bristle.share(modulus, residual);
            let (fx, fy) = (-along * x, -across * y);
            out.force[0] += Newtons::new(fx);
            out.force[1] += Newtons::new(fy);
            out.moment += (middle - slot.centre.value()) * fy;
        }
        out
    }
}
