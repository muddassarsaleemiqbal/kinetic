//! The flow view's power balance per machine (`flow-view.md` §3.3; `flow-view-energy-engineering.md` §1.1): what went
//! in, what came out as work, what was lost and by which kind, and the rate stored energy rose, over a window, each
//! from the term the machine's own model computes. What the terms do not account for is shown as the residual
//! ([`PowerBalance::unaccounted`]), never hidden behind a guessed efficiency.
//!
//! - **An engine** ([`EngineMeter`]): in, the fuel's heat `ṁ_f LHV`; out, the brake work at the shaft
//!   (`(τ − c ω) ω`, what it hands the driveline); lost, friction, wall heat, the exhaust's enthalpy over the charge's,
//!   blow-by and the fuel's heat not released, all from its own books (`kn_engine::engine::Books`). The crank's and
//!   flywheel's kinetic energy is the shaft's (the coupling's), not the engine's.
//! - **A synchronous machine** ([`MachineMeter`]): in, the shaft's power into it, `−τ ω_m` of its drive at the shaft's
//!   rate; out, `Re Σ V I*` at its terminals; lost, the stator's copper `Σ |I|² R_a` and the slip power its amortisseur
//!   takes, `D (ω_e − ω_ref)` per unit times `ω_m` (its damping). Its flux linkages' stored energy is not a state of the
//!   model (the classical EMF behind `X″`), so its rate is zero.
//! - **A pack** ([`PackMeter`]): in and out, `V I` at its terminals as the network solved them; lost, its cells' heat,
//!   its bleed and pre-charge resistors (copper) and the charge its cells lost to side reactions; the stored rate, its
//!   chemistry's from its own books (`kn_storage::pack::Power`).

mod pack;

pub use pack::PackMeter;

use kn_electric_machine::synchronous::SyncMachine;
use kn_engine::engine::{Books, Outputs};
use kn_units::{RadiansPerSecond, Seconds, Watts};

use crate::grid::Terminal;

/// A kind of loss.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Loss {
    /// Mechanical friction (an engine's rubbing and pumping friction, bearings).
    Friction,
    /// Heat to the walls and the coolant.
    Wall,
    /// The exhaust's enthalpy over the charge's.
    Exhaust,
    /// Blow-by past the rings.
    Blowby,
    /// Fuel's heat not released.
    Unburnt,
    /// Resistive heat in windings and conductors.
    Copper,
    /// Slip power in an amortisseur's bars.
    Damper,
    /// A cell's heat: Joule, polarisation, hysteresis, reversible, a short's and its decomposition reactions'.
    Cell,
    /// Charge lost to side reactions and self-discharge.
    Side,
}

impl Loss {
    /// Every kind, in the order a balance keeps them.
    pub const ALL: [Self; 9] = [
        Self::Friction,
        Self::Wall,
        Self::Exhaust,
        Self::Blowby,
        Self::Unburnt,
        Self::Copper,
        Self::Damper,
        Self::Cell,
        Self::Side,
    ];

    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Friction => "friction",
            Self::Wall => "wall heat",
            Self::Exhaust => "exhaust",
            Self::Blowby => "blow-by",
            Self::Unburnt => "unburnt",
            Self::Copper => "copper",
            Self::Damper => "damper",
            Self::Cell => "cell heat",
            Self::Side => "side reactions",
        }
    }

    const fn index(self) -> usize {
        match self {
            Self::Friction => 0,
            Self::Wall => 1,
            Self::Exhaust => 2,
            Self::Blowby => 3,
            Self::Unburnt => 4,
            Self::Copper => 5,
            Self::Damper => 6,
            Self::Cell => 7,
            Self::Side => 8,
        }
    }
}

/// A machine's power balance over a window: mean powers.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PowerBalance {
    /// What it took in (fuel's heat, shaft power, electrical power).
    pub input: Watts,
    /// What it gave out as work (brake power, electrical power).
    pub output: Watts,
    /// The rate its stored energy rose.
    pub stored: Watts,
    losses: [Watts; 9],
}

impl PowerBalance {
    /// The mean loss of `kind`.
    #[must_use]
    pub fn loss(&self, kind: Loss) -> Watts {
        self.losses.get(kind.index()).copied().unwrap_or(Watts::ZERO)
    }

    /// Sets the mean loss of `kind`.
    pub fn set_loss(&mut self, kind: Loss, power: Watts) {
        if let Some(l) = self.losses.get_mut(kind.index()) {
            *l = power;
        }
    }

    /// Every loss.
    #[must_use]
    pub fn lost(&self) -> Watts {
        self.losses.iter().fold(Watts::ZERO, |s, &l| s + l)
    }

    /// What the terms do not account for: in, less out, the losses and the stored rate.
    #[must_use]
    pub fn unaccounted(&self) -> Watts {
        self.input - self.output - self.lost() - self.stored
    }

    /// The residual as a fraction of what went in (zero with nothing in).
    #[must_use]
    pub fn residual(&self) -> f64 {
        let input = self.input.value().abs();
        if input > 0.0 { self.unaccounted().value() / input } else { 0.0 }
    }
}

/// An engine's balance over a window, from its books and the brake work it gave its shaft.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EngineMeter {
    start: Books,
    brake: f64,
    time: f64,
}

impl EngineMeter {
    /// A window starting at the engine's books now.
    #[must_use]
    pub fn new(books: &Books) -> Self {
        Self { start: *books, brake: 0.0, time: 0.0 }
    }

    /// Records one step of `dt` whose drive was `out` at the shaft's rate `omega` (the rate the shaft took over the
    /// step).
    pub fn record(&mut self, out: &Outputs, omega: RadiansPerSecond, dt: Seconds) {
        let w = omega.value();
        let p = (out.torque - out.damping * w) * w;
        if p.is_finite() {
            self.brake += p * dt.value();
        }
        self.time += dt.value();
    }

    /// The window's length.
    #[must_use]
    pub const fn time(&self) -> Seconds {
        Seconds::new(self.time)
    }

    /// The mean balance over the window, the engine's books now `books`.
    #[must_use]
    pub fn balance(&self, books: &Books) -> PowerBalance {
        if self.time <= 0.0 {
            return PowerBalance::default();
        }
        let s = self.start;
        let mean = |x: f64| Watts::new(x / self.time);
        let mut b =
            PowerBalance { input: mean(books.chemical - s.chemical), output: mean(self.brake), ..Default::default() };
        b.set_loss(Loss::Friction, mean(books.friction - s.friction));
        b.set_loss(Loss::Wall, mean(books.wall - s.wall));
        b.set_loss(Loss::Exhaust, mean(books.exhaust - s.exhaust));
        b.set_loss(Loss::Blowby, mean(books.blowby - s.blowby));
        b.set_loss(Loss::Unburnt, mean(books.unburnt() - s.unburnt()));
        b
    }
}

/// A synchronous machine's balance over a window, step by step.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MachineMeter {
    input: f64,
    output: f64,
    copper: f64,
    damper: f64,
    time: f64,
}

impl MachineMeter {
    /// An empty window.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Records one step of `dt` after the machine's commit: its terminals as the link read them, its shaft's rate
    /// `omega` (the one its motion was set with) and the island's reference frequency `reference` (electrical).
    pub fn record(
        &mut self,
        machine: &SyncMachine,
        terminal: &Terminal,
        omega: RadiansPerSecond,
        reference: RadiansPerSecond,
        dt: Seconds,
    ) {
        let p = *machine.params();
        let (w, h) = (omega.value(), dt.value());
        let air_gap = -machine.torque().value() * w;
        // The amortisseur's torque `−c (ω_m − ω_ref / p)` (its drive's damping), its slip power on the shaft.
        let c = machine.drive().damping.value();
        let damper = c * (w - 2.0 * reference.value() / f64::from(p.poles)) * w;
        let r = machine.impedance().0.value();
        let copper = terminal.currents.iter().fold(0.0, |s, i| s + i.norm_sqr() * r);
        let (out, _) = terminal.power();
        if [air_gap, damper, copper, out].iter().all(|x| x.is_finite()) {
            self.input += (air_gap + damper) * h;
            self.output += out * h;
            self.copper += copper * h;
            self.damper += damper * h;
        }
        self.time += h;
    }

    /// The mean balance over the window.
    #[must_use]
    pub fn balance(&self) -> PowerBalance {
        if self.time <= 0.0 {
            return PowerBalance::default();
        }
        let mean = |x: f64| Watts::new(x / self.time);
        let mut b = PowerBalance { input: mean(self.input), output: mean(self.output), ..Default::default() };
        b.set_loss(Loss::Copper, mean(self.copper));
        b.set_loss(Loss::Damper, mean(self.damper));
        b
    }
}

#[cfg(test)]
mod tests;
