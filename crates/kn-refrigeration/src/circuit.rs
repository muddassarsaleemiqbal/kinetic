//! A circuit of refrigerant: a compressor on a clutch, a condenser with its receiver, an expansion valve and an evaporator.
//!
//! What it does follows from where its refrigerant is. Two lumps, one for each side of the valve, each a coil's metal with the liquid and the
//! vapour in it, at the temperature that liquid boils at:
//!
//! - **The compressor** takes `V N η ρ` of vapour from the evaporator, `η` falling as the pressures part (the gas left in its clearance), and
//!   heats it by its work.
//! - **The condenser** gives that heat to the air blown at it. Liquid past what the receiver holds stands in the coil, and shuts that much of it.
//! - **The valve** lets liquid through as `C_d A √(2 ρ Δp)`, opened by a bulb that feels how far past boiling the vapour leaves the
//!   evaporator, so that all but the last of the coil is wet. With the charge low vapour comes with the liquid, and little gets
//!   through: the bubbles in a sight glass.
//! - **The evaporator** cools what is blown through it towards its fins, and below that air's dew point dries it: heat and vapour alike by one
//!   contact factor (ASHRAE Handbook, *Fundamentals*, ch. 1, the bypass factor). Under 0 °C what settles is frost, which shuts it.
//!
//! Its switches guard it: one on the fins, one against a high pressure when no air cools the condenser, and one against a low one, which also keeps it still in
//! frost and when its charge has leaked away.

use core::f64::consts::TAU;

use kn_math::det;
use kn_units::{
    CubicMeters, Kelvin, Kilograms, KilogramsPerSecond, NewtonMeters, Pascals, RadiansPerSecond, Seconds, SquareMeters,
    Watts,
};

use crate::fluid;

mod coil;

pub use coil::{Blown, Coil};

/// The longest step it takes, s.
const STEP: f64 = 0.1;
/// Its refrigerant's gas constant times its compressibility near its boiling point, J/(kg·K).
const GAS: f64 = 74.0;
/// The liquid at a coil's end that lets no vapour past, kg.
const SEALS: f64 = 0.03;
/// How long the valve's bulb takes to feel its pipe, s.
const FEELS: f64 = 4.0;
/// How far the valve stands open at the least, of its bore: its bleed notch, by which the sides level out when it stands.
const NOTCH: f64 = 0.03;
/// Aluminium's and the refrigerant liquid's heats, J/(kg·K).
const METAL: f64 = 900.0;
const LIQUID: f64 = 1_400.0;
/// The torque a compressor drags with, N·m.
const DRAGS: f64 = 1.5;

/// A compressor's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Compressor {
    /// What it sweeps for each radian its shaft turns.
    pub sweeps: CubicMeters,
    /// How much of that it fills with no pressure against it, and the share of it left when its pistons stand at their top.
    pub fills: [f64; 2],
    /// The least work's share of what it takes.
    pub efficiency: f64,
}

/// An expansion valve's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Valve {
    /// Its bore wide open, with its discharge.
    pub bore: SquareMeters,
    /// How far past boiling it wants the vapour before it opens, K, and how much further has it wide open, K.
    pub superheat: [f64; 2],
}

/// A circuit's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CircuitSpec {
    /// Its charge.
    pub charge: Kilograms,
    /// Its compressor.
    pub compressor: Compressor,
    /// Its valve.
    pub valve: Valve,
    /// The coil that takes heat in.
    pub evaporator: Coil,
    /// The coil that gives it out.
    pub condenser: Coil,
    /// Its receiver.
    pub receiver: CubicMeters,
    /// The temperatures of its evaporator's fins its clutch drops out at and comes back at, K.
    pub fins: [f64; 2],
    /// The pressures on its high side that drop it out: too low and back, too high and back, Pa.
    pub guards: [f64; 4],
}

impl CircuitSpec {
    /// A pickup's: 160 cm³ a turn on the engine's belt, 0.65 kg of R-134a. The sizes are estimates of usual practice; its switches are a usual dual
    /// switch's (0.20 and 3.14 MPa over the air's).
    pub const PICKUP: Self = Self {
        charge: Kilograms::new(0.65),
        compressor: Compressor { sweeps: CubicMeters::new(160e-6 / TAU), fills: [0.88, 0.04], efficiency: 0.65 },
        valve: Valve { bore: SquareMeters::new(1.8e-6), superheat: [4.0, 6.0] },
        evaporator: Coil {
            metal: Kilograms::new(1.6),
            room: CubicMeters::new(0.6e-3),
            air: 170.0,
            rated: KilogramsPerSecond::new(0.12),
            inside: 900.0,
            blocks: Kilograms::new(0.8),
        },
        condenser: Coil {
            metal: Kilograms::new(2.6),
            room: CubicMeters::new(0.9e-3),
            air: 480.0,
            rated: KilogramsPerSecond::new(0.7),
            inside: 2_500.0,
            blocks: Kilograms::new(5.0),
        },
        receiver: CubicMeters::new(0.35e-3),
        fins: [274.15, 277.15],
        guards: [0.30e6, 0.33e6, 3.24e6, 2.65e6],
    };
}

/// How it is run over a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Runs {
    /// Whether it is switched on.
    pub on: bool,
    /// Its compressor's pulley.
    pub speed: RadiansPerSecond,
    /// The air blown at its evaporator.
    pub inside: Blown,
    /// The air drawn through its condenser.
    pub outside: Blown,
}

/// What it does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// Whether its clutch is in.
    pub engaged: bool,
    /// The pressures in its evaporator and its condenser.
    pub pressures: [Pascals; 2],
    /// Where its refrigerant boils in the first and settles in the second.
    pub boils: [Kelvin; 2],
    /// Its evaporator's fins.
    pub fins: Kelvin,
    /// How far past boiling the vapour leaves its evaporator, K.
    pub superheat: f64,
    /// The share of clear liquid in its sight glass, 0 to 1; the rest is bubbles.
    pub clear: f64,
    /// What it takes from the air inside, its vapour's settling included, and what it gives the air outside.
    pub heat: [Watts; 2],
    /// The torque at its pulley.
    pub torque: NewtonMeters,
    /// The water it takes out of the air inside.
    pub dries: KilogramsPerSecond,
    /// The frost on its evaporator.
    pub frost: Kilograms,
    /// What is left of its charge.
    pub charge: Kilograms,
}

/// A circuit.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Circuit {
    /// Its make.
    pub spec: CircuitSpec,
    /// Its charge now, and what of it is in its evaporator, kg.
    held: [f64; 2],
    /// Its evaporator's and its condenser's temperatures, K.
    at: [f64; 2],
    /// Its evaporator's fins, K, and the frost on them, kg.
    fins: [f64; 2],
    /// How far past boiling its bulb feels the vapour, K.
    bulb: f64,
    /// Whether its fins' switch, its low guard and its high one are closed.
    closed: [bool; 3],
    /// What it did last: its clutch, and the superheat, the liquid's share at the valve, the two heats, the shaft's power and the drying.
    engaged: bool,
    did: [f64; 6],
    speed: f64,
}

/// What `mass` kg in `room` m³ at `t` is: its liquid, kg, the most vapour the room holds beside it, kg, and the share of that there is.
fn stands(mass: f64, room: f64, t: Kelvin) -> [f64; 3] {
    let (gas, liquid) = (fluid::vapour(t), fluid::liquid(t));
    let settled = (mass - room * gas) / (1.0 - gas / liquid);
    if settled > 0.0 { [settled, mass - settled, 1.0] } else { [0.0, room * gas, mass / (room * gas)] }
}

/// A switch that opens past `off` and closes again past `on`.
fn switch(closed: &mut bool, at: f64, off: f64, on: f64) {
    if off < on {
        *closed = if *closed { at > off } else { at > on };
    } else {
        *closed = if *closed { at < off } else { at < on };
    }
}

fn warm(t: f64) -> Kelvin {
    Kelvin::new(det::clamp(t, 200.0, 370.0)).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

impl Circuit {
    /// One that has stood at `t`, its liquid in its receiver.
    #[must_use]
    pub fn new(spec: CircuitSpec, t: Kelvin) -> Self {
        let inside = spec.evaporator.room.value() * fluid::vapour(t);
        let t = t.value();
        let held = [spec.charge.value(), inside];
        Self {
            spec,
            held,
            at: [t; 2],
            fins: [t, 0.0],
            bulb: 0.0,
            closed: [true; 3],
            engaged: false,
            did: [0.0; 6],
            speed: 0.0,
        }
    }

    /// `dt` of refrigerant lost through a hole of `area` on its high side, out to the air.
    pub fn leak(&mut self, area: SquareMeters, dt: Seconds) {
        let [_, high] = self.reading().pressures;
        let [_, hot] = self.at;
        // Choked: `p A √(k / (R T)) (2 / (k + 1))^((k + 1) / (2 (k − 1)))`, 0.63 of `p A / √(R T)`; and still at the air's own pressure.
        let over = high.value() - 101_325.0;
        if over > 0.0 {
            let goes = 0.63 * area.value() * high.value() / det::sqrt(GAS * hot) * dt.value();
            let [charge, inside] = self.held;
            let room = self.spec.condenser.room.value() + self.spec.receiver.value();
            let stays = inside + room * 101_325.0 / (GAS * hot);
            self.held = [(charge - goes).max(stays).min(charge), inside];
        }
    }

    /// `dt` passes with it run as `runs`; the air inside as it leaves.
    pub fn step(&mut self, runs: &Runs, dt: Seconds) -> Blown {
        let steps = (dt.value() / STEP).ceil().max(1.0);
        let step = dt.value() / steps;
        let (mut left, mut air) = (steps, runs.inside);
        while left > 0.0 {
            left -= 1.0;
            air = self.tick(runs, step);
        }
        air
    }

    fn tick(&mut self, runs: &Runs, dt: f64) -> Blown {
        let spec = self.spec;
        let [cold, hot] = self.at.map(warm);
        let [charge, inside] = self.held;
        let [wets, holds, full] = stands(inside, spec.evaporator.room.value(), cold);
        let high = spec.condenser.room.value() + spec.receiver.value();
        let [settled, _, filled] = stands(charge - inside, high, hot);
        let low = fluid::pressure(cold).value() * full;
        let push = fluid::pressure(hot).value() * filled;
        let clear = (settled / SEALS).min(1.0);
        self.guard(push, runs.on);
        self.speed = runs.speed.value().abs();

        // What the compressor takes, and the heat of it as it comes and as it goes.
        let wet = (wets / (0.2 * spec.evaporator.room.value() * fluid::liquid(cold))).min(1.0);
        let gas = fluid::vapour(cold) * full * cold.value() / (cold.value() + self.did[0]);
        let (takes, work) = self.squeezes((low, gas, push));
        // From a dry coil no more than its gas; from a wet one no more than there is.
        let takes =
            (takes / (1.0 + (1.0 - (wets / SEALS).min(1.0)) * takes * dt / holds.max(1e-6))).min(0.8 * inside / dt);
        let past = runs.inside.at.value() - cold.value();
        let superheat = if takes > 1e-6 {
            past.max(0.0) * (1.0 - det::exp(-0.7 * spec.evaporator.air * (1.0 - wet) / (takes * fluid::VAPOUR)))
        } else {
            past.max(0.0) * (1.0 - wet)
        };
        let leaves = fluid::settled(cold) + fluid::latent(cold) + fluid::VAPOUR * superheat;

        // What the valve lets through: liquid, or what bubbles there are with it.
        self.bulb += (superheat - self.bulb) * dt / (FEELS + dt);
        let [opens, wide] = spec.valve.superheat;
        let open = det::clamp((self.bulb - opens) / wide, NOTCH, 1.0);
        let dense = 1.0 / (clear / fluid::liquid(hot) + (1.0 - clear) / (fluid::vapour(hot) * filled));
        let bore = open * spec.valve.bore.value();
        let (flows, brings) = if push >= low {
            let flows = bore * det::sqrt(2.0 * dense * (push - low));
            (flows.min(0.5 * (charge - inside) / dt), fluid::settled(hot) + (1.0 - clear) * fluid::latent(hot))
        } else {
            // Vapour goes back through it where the evaporator is the warmer side.
            ((-bore * det::sqrt(2.0 * gas * (low - push))).max(-0.5 * inside / dt), leaves)
        };

        // The air through each coil.
        let given = spec.condenser.warms(&runs.outside, hot, self.flooded(settled, hot));
        let through = spec.evaporator.cools(&runs.inside, wet, &mut self.fins, dt);
        let felt = through.takes + takes * fluid::VAPOUR * superheat;
        self.fins[0] += (cold.value() + felt / spec.evaporator.inside - self.fins[0]) * dt / (1.0 + dt);

        // Each side's heat, what it holds more of being as liquid where there is liquid.
        let kept = |t: Kelvin, liquid: f64| fluid::settled(t) + (1.0 - (liquid / SEALS).min(1.0)) * fluid::latent(t);
        let (gains, loses) = (flows - takes, takes - flows);
        let cools = felt + flows * brings - takes * leaves - gains * kept(cold, wets);
        let warms = takes * (leaves + work) - flows * brings - given - loses * kept(hot, settled);
        let heat = |coil: &Coil, liquid: f64| coil.metal.value() * METAL + liquid * LIQUID;
        self.at = [
            cold.value() + cools * dt / heat(&spec.evaporator, wets),
            hot.value() + warms * dt / heat(&spec.condenser, settled),
        ];
        self.held = [charge, inside + gains * dt];
        self.did = [superheat, clear, felt, given, takes * work, through.dries];
        let carries = through.air.flow.value().max(1e-6) * coil::HEAT;
        Blown { at: warm(through.air.at.value() - takes * fluid::VAPOUR * superheat / carries), ..through.air }
    }

    /// The share of its condenser that stands full of liquid.
    fn flooded(&self, settled: f64, hot: Kelvin) -> f64 {
        let over = settled / fluid::liquid(hot) - self.spec.receiver.value();
        det::clamp(over / self.spec.condenser.room.value(), 0.0, 1.0)
    }

    /// Its clutch, by its switches with `push` Pa on its high side.
    fn guard(&mut self, push: f64, on: bool) {
        let ([off, back], [low, risen, high, fallen]) = (self.spec.fins, self.spec.guards);
        let [fins, lows, highs] = &mut self.closed;
        switch(fins, self.fins[0], off, back);
        switch(lows, push, low, risen);
        switch(highs, push, high, fallen);
        self.engaged = on && self.closed == [true; 3];
    }

    /// What its compressor takes from `low` Pa and gas of `density` to `push` Pa, kg/s, and its work on each kilogram, J.
    fn squeezes(&self, (low, density, push): (f64, f64, f64)) -> (f64, f64) {
        if !self.engaged || low <= 0.0 {
            return (0.0, 0.0);
        }
        let Compressor { sweeps, fills: [full, clearance], efficiency } = self.spec.compressor;
        let grows = det::pow((push / low).max(1.0), 1.0 / fluid::SQUEEZES) - 1.0;
        let fills = (full - clearance * grows).max(0.0);
        let work = fluid::work(Pascals::new(low), density, Pascals::new(push)) / efficiency;
        (sweeps.value() * self.speed * fills * density, work)
    }

    /// What it does now.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let spec = &self.spec;
        let [cold, hot] = self.at.map(warm);
        let [charge, inside] = self.held;
        let [_, _, full] = stands(inside, spec.evaporator.room.value(), cold);
        let [_, _, filled] = stands(charge - inside, spec.condenser.room.value() + spec.receiver.value(), hot);
        let [superheat, clear, takes, gives, work, dries] = self.did;
        let torque = if self.engaged { DRAGS + work / self.speed.max(1.0) } else { 0.0 };
        Reading {
            engaged: self.engaged,
            pressures: [fluid::pressure(cold) * full, fluid::pressure(hot) * filled],
            boils: [cold, hot],
            fins: warm(self.fins[0]),
            superheat,
            clear,
            heat: [Watts::new(takes), Watts::new(gives)],
            torque: NewtonMeters::new(torque),
            dries: KilogramsPerSecond::new(dries),
            frost: Kilograms::new(self.fins[1]),
            charge: Kilograms::new(charge),
        }
    }
}

#[cfg(test)]
mod tests;
