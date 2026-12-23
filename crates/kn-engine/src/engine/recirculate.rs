//! Exhaust let back into the intake through a cooler and a valve (`machines-engines.md` §2.2), worked by the engine's own controller: it
//! takes the place of air a part load does not need, and its cooler flame makes less NOx. In the cold, with no load, and near full load, where
//! every part of the air is wanted, the valve shuts.
//!
//! **It fouls** (`damage-wear-wear-faults.md` §2.10). What soot and unburnt fuel the gas carries settle on the cooler's walls and in the
//! valve, the more the colder the coolant (DOE's bench tests of coolers at 40 and 90 °C found more settle, and denser, at 40, where half
//! of it was unburnt fuel). The layer is nearly all gas, 0.03 to 0.10 g/cm³, and so insulates: the cooler passes less heat, the valve less
//! gas, and in the end the valve no longer moves. Stuck open, the engine gets exhaust when it wants air: it smokes, and pulls worse. Stuck
//! shut, it makes the NOx it was fitted to save. A cooler loses effectiveness fastest at first and then levels off.
//!
//! The rates are **estimates** (`docs/decisions.md` §1166).

use super::io::Inputs;
use super::step::Engine;

/// The share of what soot and unburnt fuel goes through that stays, at a warm coolant, and how many times that at a cold one's.
const STAYS: (f64, f64) = (0.03, 3.0);
/// The coolant's heat between which that changes, K.
const COOLANT: [f64; 2] = [313.0, 363.0];
/// The deposit, kg for each square metre of the valve's opening, that halves the cooler's effectiveness's reach, and that at which the
/// valve sticks.
const FOULS: [f64; 2] = [30.0, 250.0];
/// The least the cooler keeps of its effectiveness (coolers level off at some three fifths).
const KEEPS: f64 = 0.55;
/// The rack at which it begins to open, stands wide, begins to shut and has shut, shares of full; and how long it takes to
/// open, and to shut, s: its controller opens it slowly, so that a rack on its way past does not find it open. An engine
/// that only turns keeps it shut: it would foul with fuel that did not burn, and take the turbocharger's gas from the load that comes next.
const RACK: [f64; 4] = [0.12, 0.25, 0.35, 0.70];
const MOVES: [f64; 2] = [1.5, 0.1];
/// The coolant's heat below which it stays shut, K.
const COLD: f64 = 313.0;

/// The valve and the cooler, as they stand.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Recirculator {
    /// How far the valve stands open, 0 to 1.
    pub open: f64,
    /// How far its controller has it, 0 to 1.
    pub asked: f64,
    /// What has settled in it, kg for each square metre of its opening.
    pub fouled: f64,
    /// The cooler's effectiveness, clean.
    cooler: f64,
    /// The valve's opening, clean, m².
    area: f64,
}

impl Recirculator {
    /// Whether the valve no longer moves.
    #[must_use]
    pub fn stuck(&self) -> bool {
        self.fouled >= FOULS[1]
    }

    /// What the cooler has left of its effectiveness.
    #[must_use]
    pub fn cools(&self) -> f64 {
        KEEPS + (1.0 - KEEPS) * FOULS[0] / (FOULS[0] + self.fouled)
    }

    /// Fouls it until its valve sticks where it stands.
    pub const fn stick(&mut self) {
        self.fouled = FOULS[1];
    }

    /// Takes it out and cleans it.
    pub const fn clean(&mut self) {
        self.fouled = 0.0;
    }

    /// The controller's opening at `rack` of full load, and with the coolant at `t_coolant`, K.
    fn wants(rack: f64, t_coolant: f64) -> f64 {
        let [opens, wide, narrows, shut] = RACK;
        let part = ((rack - opens) / (wide - opens)).min((shut - rack) / (shut - narrows));
        if t_coolant < COLD { 0.0 } else { part.clamp(0.0, 1.0) }
    }

    /// `dt` s with `flow` kg/s through it carrying `dirt`, the share of it that is soot and unburnt fuel.
    fn step(&mut self, wants: f64, (flow, dirt): (f64, f64), t_coolant: f64, dt: f64) {
        self.asked = wants;
        if !self.stuck() {
            let [opens, shuts] = MOVES;
            let lag = if wants > self.open { opens } else { shuts };
            self.open += (wants - self.open) * dt / (lag + dt);
        }
        let ([cold, warm], (stays, more)) = (COOLANT, STAYS);
        let chill = ((warm - t_coolant) / (warm - cold)).clamp(0.0, 1.0);
        let settles = stays * (1.0 + (more - 1.0) * chill);
        self.fouled += settles * flow.max(0.0) * dirt.max(0.0) * dt / self.area.max(1e-9);
    }
}

impl Engine {
    /// Fits it with a valve that opens `area`, m², and a cooler of `effectiveness`, and a controller that works it.
    pub const fn fit_recirculation(&mut self, area: f64, effectiveness: f64) {
        (self.spec.air.egr, self.spec.air.egr_cooler) = (area, effectiveness);
        self.recirculator = Some(Recirculator { open: 0.0, asked: 0.0, fouled: 0.0, cooler: effectiveness, area });
    }

    /// How far its valve stands open over the step: as its controller has it, or as it was told where it has none.
    pub(super) fn recirculates(&mut self, i: &Inputs) -> f64 {
        let Some(mut r) = self.recirculator else { return i.egr };
        let wants = if i.omega > super::step::REST { Recirculator::wants(self.rack, i.t_coolant) } else { 0.0 };
        let gas = self.air.flow_cylinders.max(1e-6);
        let dirt = self.dirt / gas;
        r.step(wants, (self.air.flow_egr, dirt), i.t_coolant, i.dt);
        self.spec.air.egr_cooler = r.cooler * r.cools();
        self.recirculator = Some(r);
        r.open
    }
}
