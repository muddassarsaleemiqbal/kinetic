//! A control cable (`docs/catalogue/joints.md`, `control_cable`; decisions §829): a wire in a conduit that a hand or a foot pulls at one end, and a throttle, a
//! brake or a latch pulls back at the other.
//!
//! - **Its bends take pull.** Over bends of `θ` altogether the wire rubs as a rope does on a post, so what comes out is `T e^{−μθ} − D`, and on the way back it
//!   takes `T e^{μθ} + D` to hold it (Euler and Eytelwein). `D` is what grime and rust bind it with however slack it is.
//! - **So it lags.** Between those two its far end stands still, which a hand feels as slop and a rider sees as a throttle that does not come back.
//! - **It stretches** by the pull along it, `T L (1 − e^{−μθ}) / (μθ E A)`, and slack comes out first.
//! - **It fails** by rust, that raises both; by ice, that locks it until somebody pulls hard enough to break it out; and strand by strand, until it parts.

use kn_units::{Meters, Newtons};

/// The friction of wire in a lined conduit, new, and in a rusted one; and what binds it, N a metre, new and rusted (estimates; makers give a lined cable 80 to 90 %
/// through 90°, and sheaths catalogued without a liner half of that).
const RUBS: [f64; 2] = [0.08, 0.28];
const BINDS: [f64; 2] = [1.5, 35.0];
/// What ice in it holds, N a metre (estimate: a wire frozen over some of its length).
const ICE: f64 = 480.0;

/// How one is made.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CableSpec {
    /// Its length.
    pub length: Meters,
    /// All its bends together, rad.
    pub bends: f64,
    /// Its wire's stiffness, `E A`, N, and what it parts at.
    pub stiffness: Newtons,
    /// What it parts at.
    pub strength: Newtons,
    /// Its slack as it is adjusted.
    pub slack: Meters,
}

impl CableSpec {
    /// A motorcycle's or a hand brake's: 1.9 mm of strand, 1.4 m round some 200° of bends (estimates of the class).
    pub const BRAKE: Self = Self {
        length: Meters::new(1.4),
        bends: 3.5,
        stiffness: Newtons::new(1.75e5),
        strength: Newtons::new(2.9e3),
        slack: Meters::new(2e-3),
    };
    /// A throttle's: 1.2 mm.
    pub const THROTTLE: Self = Self {
        length: Meters::new(1.1),
        bends: 2.8,
        stiffness: Newtons::new(7e4),
        strength: Newtons::new(1.1e3),
        slack: Meters::new(1e-3),
    };
}

/// What pulls back at its far end: a spring's push with it let go, and what that gains a metre, N/m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Returns {
    /// The push with it let go.
    pub rest: Newtons,
    /// What that gains a metre, N/m.
    pub rate: f64,
}

/// A cable as it stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ControlCable {
    /// How it is made.
    pub spec: CableSpec,
    /// How rusted and dirty it is, 0 to 1.
    pub rust: f64,
    /// Whether it is frozen in.
    pub frozen: bool,
    /// The share of its strands that are whole.
    pub strands: f64,
    out: f64,
    pull: f64,
    snapped: bool,
}

impl ControlCable {
    /// A new one, let go.
    #[must_use]
    pub const fn new(spec: CableSpec) -> Self {
        Self { spec, rust: 0.0, frozen: false, strands: 1.0, out: 0.0, pull: 0.0, snapped: false }
    }

    /// How far its far end is pulled.
    #[must_use]
    pub const fn out(&self) -> Meters {
        Meters::new(self.out)
    }

    /// The pull at the hand's end.
    #[must_use]
    pub const fn pull(&self) -> Newtons {
        Newtons::new(self.pull)
    }

    /// Whether it has parted.
    #[must_use]
    pub const fn snapped(&self) -> bool {
        self.snapped
    }

    /// `μθ`, and what binds it, N.
    fn rubs(&self) -> (f64, f64) {
        let mixed = |[new, old]: [f64; 2]| new + (old - new) * self.rust.clamp(0.0, 1.0);
        let ice = if self.frozen { ICE } else { 0.0 };
        (mixed(RUBS) * self.spec.bends, (mixed(BINDS) + ice) * self.spec.length.value())
    }

    /// The share of the hand's pull that comes out at its far end, but for what binds it.
    #[must_use]
    pub fn passes(&self) -> f64 {
        libm::exp(-self.rubs().0)
    }

    /// Its stiffness from end to end, N/m, by the pull at the hand's end.
    fn stiff(&self) -> f64 {
        let rubs = self.rubs().0;
        // The pull falls along it, so it stretches less than its far end alone would tell.
        let falls = if rubs > 1e-6 { -libm::expm1(-rubs) / rubs } else { 1.0 };
        self.spec.stiffness.value() * self.strands.max(1e-3) / (self.spec.length.value() * falls)
    }

    /// Its hand's end is pulled out to `at` against what `returns` it; gives how far its far end comes.
    pub fn draw(&mut self, at: Meters, returns: Returns) -> Meters {
        let k = self.stiff();
        let taut = at.value() - self.spec.slack.value();
        // The pull with its far end at `x`, and where that end stands when a share `s` of the pull less `d` holds what returns it.
        let balance = |s: f64, d: f64| (s * k * taut - d - returns.rest.value()) / (returns.rate + s * k);
        let (rubs, binds) = self.rubs();
        // A wire cannot push: let go slack, only what binds it holds against the spring.
        let slack = (binds - returns.rest.value()) / returns.rate.max(1e-3);
        self.settle(balance(libm::exp(-rubs), binds), balance(libm::exp(rubs), -binds).max(slack));
        self.part((k * (taut - self.out)).max(0.0))
    }

    /// Its hand's end is pulled with `pull`; gives how far its far end comes.
    pub fn haul(&mut self, pull: Newtons, returns: Returns) -> Meters {
        let (rubs, binds) = self.rubs();
        let stands = |out: f64| (out - returns.rest.value()) / returns.rate.max(1e-3);
        let t = pull.value().max(0.0);
        self.settle(stands(t * libm::exp(-rubs) - binds), stands(t * libm::exp(rubs) + binds));
        self.part(t)
    }

    /// Its far end stands anywhere between where pulling brings it and where letting go does.
    fn settle(&mut self, pulled: f64, let_go: f64) {
        let was = self.out;
        self.out = self.out.max(pulled).min(let_go.max(pulled)).max(0.0);
        // Ice breaks as soon as it gives.
        self.frozen &= (self.out - was).abs() < 1e-4;
    }

    /// Parts it if `pull` is more than its whole strands bear.
    fn part(&mut self, pull: f64) -> Meters {
        self.snapped |= pull > self.strands * self.spec.strength.value();
        if self.snapped {
            (self.out, self.pull) = (0.0, 0.0);
        } else {
            self.pull = pull;
        }
        Meters::new(self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const THROTTLE: Returns = Returns { rest: Newtons::new(12.0), rate: 500.0 };

    /// Pulled with 100 N it passes `e^{−μθ}` of it, less what binds it; let back it holds until the spring has overcome both again.
    #[test]
    fn it_passes_what_its_bends_leave() {
        let mut c = ControlCable::new(CableSpec::BRAKE);
        let soft = Returns { rest: Newtons::ZERO, rate: 1e4 };
        let out = c.haul(Newtons::new(100.0), soft).value() * 1e4;
        assert!((out - (100.0 * (-0.28_f64).exp() - 2.1)).abs() < 1e-9 && (c.passes() - 0.756).abs() < 1e-3);
        // It lags: it stays to 55 N, where 73.5 N at its end have as much as the rest and its rubbing.
        for t in [80.0, 60.0, 56.0] {
            assert!((c.haul(Newtons::new(t), soft).value() * 1e4 - out).abs() < 1e-9, "{t}");
        }
        assert!(c.haul(Newtons::new(40.0), soft).value() * 1e4 < 0.8 * out);
    }

    /// New, a throttle comes back when it is let go. Rusted, what binds it holds more than its spring has, and it stays most of the way open.
    #[test]
    fn a_rusted_throttle_stays_open() {
        let back = |rust: f64| {
            let mut c = ControlCable { rust, ..ControlCable::new(CableSpec::THROTTLE) };
            let open = c.draw(Meters::new(0.022), THROTTLE).value();
            (open, c.draw(Meters::ZERO, THROTTLE).value())
        };
        let ((new, shut), (old, stuck)) = (back(0.0), back(1.0));
        println!("{:.1} mm then {:.1}; rusted {:.1} then {:.1}", 1e3 * new, 1e3 * shut, 1e3 * old, 1e3 * stuck);
        assert!(new > 0.0205 && shut < 1e-9);
        assert!(old > 0.018 && stuck > 0.9 * old);
    }

    /// Frozen it does not stir for a light pull; a hard one breaks it out, and then it goes as before. A frayed one parts at what a whole one bears.
    #[test]
    fn ice_locks_it_and_a_frayed_one_parts() {
        let brake = Returns { rest: Newtons::new(25.0), rate: 4e4 };
        let mut c = ControlCable { frozen: true, ..ControlCable::new(CableSpec::BRAKE) };
        assert_eq!(c.haul(Newtons::new(300.0), brake), Meters::ZERO);
        assert!(c.haul(Newtons::new(1_200.0), brake).value() > 1e-3 && !c.frozen);
        assert!(!c.snapped());
        c.strands = 0.2;
        assert_eq!(c.haul(Newtons::new(700.0), brake), Meters::ZERO);
        assert!(c.snapped());
    }
}
