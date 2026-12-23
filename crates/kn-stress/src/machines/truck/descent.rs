//! The truck's brakes on a long hill down (`damage-wear-wear-faults.md` §2.2, `machines-drivetrain.md` §3.2): its driver holds a
//! speed with the pedal, or with a retarder first.
//!
//! - **The discs** take what the pads' slip gives them and lose it to the wind of the road and by radiation. Past their
//!   fade the pads give less for the same pedal.
//! - **The fluid** behind the pistons warms after them. Once it boils, its vapour takes the whole of the pedal's stroke
//!   and the truck has no brakes. Fluid three years old boils 75 K sooner than new.
//! - **An eddy-current retarder** on the box's output, before the prop shaft. Its rotor heats too, and hot iron
//!   resists more, which moves its peak to a higher speed.
//! - **Or an oil one** in the same place, whose heat goes into the engine's water: as much as the engine's own at full power, with the fan and
//!   the pump at whatever speed the gear gives them. Its control lets go of it as the water nears its boil, and the pads have the rest.
//! - **Or the engine itself** (`kn_engine::engine::Slowing`): a flap that shuts its exhaust, or its exhaust valves let each charge out
//!   as it is squeezed. Neither is let on by halves: it comes on once the truck runs ahead of the speed wanted, and goes off as
//!   it has fallen behind or the engine nears its idle. What it holds goes by the gear.

use kn_drivetrain::retarder::RetarderLaw;
use kn_units::{Joules, Kelvin, Meters, NewtonMeters, RadiansPerSecond, Seconds, SquareMeters};
use kn_wear::{BrakeFluid, Grade, Pad};

/// All four discs' iron, J/K, and what the air takes from them standing and for each m/s, W/K; their faces, m², that radiate at
/// 0.8 (estimates of a 7.5 t truck's).
const DISCS: (f64, [f64; 2], f64) = (44e3, [20.0, 5.0], 0.6);
const RADIATES: f64 = 0.8 * 5.670_374e-8;
/// The pistons and the fluid behind them, J/K, and their hold on the pads and on the air, W/K (estimates).
const PISTONS: (f64, [f64; 2]) = (4e3, [13.0, 12.0]);
/// How long the truck's fluid has been in it, s: three years.
const AGED: f64 = 3.0 * 31_557_600.0;
/// The superheat whose vapour takes a whole stroke of the pedal, K: WR-02's fluid makes 41 mL of it a kelvin, twice what
/// a master cylinder moves.
const STROKE: f64 = 0.5;
/// The retarder's peak torque, N·m, and its speed cold, rad/s, its rotors' iron, J/K, and what its vanes throw off for each rad/s, W/K
/// (estimates of the class).
const RETARDER: (f64, f64, f64, f64) = (700.0, 90.0, 18e3, 1.2);
/// The oil retarder's torque, N·m, from which speed of its rotor it has it, rad/s, and the water's temperatures its control begins to let go at and has
/// let go at, K (estimates: makers hold the water to some 100 °C).
const HYDRAULIC: (f64, f64) = (700.0, 60.0);
const LETS_GO: [f64; 2] = [373.15, 381.15];
/// Iron's resistivity's rise, 1/K.
const RESISTS: f64 = 6e-3;
/// How hard the driver goes for the speed wanted: the share of the brakes for each m/s over it, and its build-up, 1/s.
const FOOT: (f64, f64) = (0.12, 0.25);
/// The engine's brakes: how much of the brakes the driver must ask for before they come on, how far under the speed held they go off,
/// m/s, and the engine's speed they go off at, rad/s (estimates).
const ENGINE: [f64; 3] = [0.03, 0.8, 105.0];
/// The air's temperature, K.
const AIR: f64 = 293.15;

/// What the truck has besides its pads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slower {
    /// An eddy-current retarder.
    Eddies,
    /// A hydrodynamic one, which heats the engine's water.
    Oil,
    /// A flap in the engine's exhaust.
    Flap,
    /// Its exhaust valves, opened at the top of compression.
    Valves,
}

/// The brakes and the retarder.
#[derive(Clone, Copy, Debug)]
pub(super) struct Descent {
    pads: Pad,
    pub(super) fluid: BrakeFluid,
    /// The discs', the pistons' and the retarder's rotors' temperatures, K.
    discs: f64,
    pistons: f64,
    rotors: f64,
    /// The speed the driver holds down a hill, m/s, if any.
    pub(super) held: Option<f64>,
    /// The retarder it has switched on, if any.
    pub(super) retarder: Option<Slower>,
    /// What the driver has built up, and asks of the brakes in all, 0 to 1, and how much of it the retarder has.
    built: f64,
    foot: f64,
    share: f64,
    /// Whether the engine's own brake is on now.
    engine: bool,
}

fn kelvin(t: f64) -> Kelvin {
    Kelvin::new(t).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

impl Descent {
    /// Cold, on fluid three years old.
    pub(super) fn new() -> Self {
        let mut fluid = BrakeFluid::fresh(Grade::Dot4);
        fluid.soak(Seconds::new(AGED));
        Self {
            pads: Pad::organic(SquareMeters::new(0.064), Meters::new(0.015)),
            fluid,
            discs: AIR,
            pistons: AIR,
            rotors: AIR,
            held: None,
            retarder: None,
            built: 0.0,
            foot: 0.0,
            share: 0.0,
            engine: false,
        }
    }

    /// The retarder's law, its rotors as hot as they are.
    pub(super) fn law(&self) -> RetarderLaw {
        if self.retarder == Some(Slower::Oil) {
            let (rated, speed) = HYDRAULIC;
            return RetarderLaw::hydrodynamic(NewtonMeters::new(rated), RadiansPerSecond::new(speed));
        }
        let (peak, critical, ..) = RETARDER;
        RetarderLaw::EddyCurrent { peak, critical: critical * (1.0 + RESISTS * (self.rotors - AIR)) }
    }

    /// The share of the brakes' torque that a pedal on the floor gives now: the pads' fade and the fluid's vapour.
    pub(super) fn grip(&self) -> f64 {
        let vapour = (self.fluid.superheat(kelvin(self.pistons)).value() / STROKE).min(1.0);
        self.pads.friction_at(kelvin(self.discs)) / self.pads.friction * (1.0 - vapour)
    }

    /// What the driver asks for at `speed`, m/s, over a step of `dt`, `floored` with the pedal on the floor whatever the
    /// speed: the pedal and the retarder's control. The brakes' full torque is `most` N·m, the engine's water at `water` K.
    pub(super) fn drive(&mut self, speed: f64, floored: bool, (most, water): (f64, f64), dt: f64) -> (f64, f64) {
        let (hard, builds) = FOOT;
        if let Some(held) = self.held {
            let over = speed - held;
            self.built = (self.built + builds * hard * over * dt).clamp(0.0, 1.0);
            self.foot = if speed > 0.1 { (self.built + hard * over).clamp(0.0, 1.0) } else { 0.0 };
        } else {
            (self.built, self.foot) = (0.0, 0.0);
        }
        // The retarder has the first of it, up to its peak.
        let [begins, gone] = LETS_GO;
        let (peak, lets) = match self.retarder {
            Some(Slower::Eddies) => (RETARDER.0, 1.0),
            Some(Slower::Oil) => (HYDRAULIC.0, ((gone - water) / (gone - begins)).clamp(0.0, 1.0)),
            Some(Slower::Flap | Slower::Valves) | None => (RETARDER.0, 0.0),
        };
        self.share = (self.foot * most / peak).min(lets);
        let rest = self.foot - self.share * peak / most;
        // An eddy-current one's torque goes as the square of its excitation, an oil one's as its fill.
        let control = if self.retarder == Some(Slower::Oil) { self.share } else { kn_math::det::sqrt(self.share) };
        (if floored { 1.0 } else { rest.max(0.0) }, control)
    }

    /// Which of the engine's own brakes is on, its valves or its flap, at `speed`, m/s, with the engine at `turning`, rad/s.
    pub(super) fn engine(&mut self, speed: f64, turning: f64) -> [bool; 2] {
        let [asks, under, idle] = ENGINE;
        let which = [Slower::Valves, Slower::Flap].map(|s| self.retarder == Some(s));
        let behind = self.held.is_none_or(|held| speed < held - under);
        self.engine = which.contains(&true) && !behind && turning > idle && (self.engine || self.foot > asks);
        which.map(|w| w && self.engine)
    }

    /// Heats and cools it all over a step of `dt`: the pads gave the discs `brakes` watts and the retarder made `eddies`, at
    /// `speed` m/s with the rotors turning at `turning` rad/s.
    pub(super) fn settle(&mut self, (brakes, eddies): (f64, f64), (speed, turning): (f64, f64), dt: f64) {
        let (iron, [still, wind], face) = DISCS;
        let lost = |t: f64, by: f64| by * (t - AIR);
        let four = |t: f64| t * t * t * t;
        let radiated = RADIATES * face * (four(self.discs) - four(AIR));
        let (mass, [pads, air]) = PISTONS;
        let through = pads * (self.discs - self.pistons);
        self.pads.absorb(Joules::new(brakes * dt), kelvin(self.discs));
        self.discs += dt * (brakes - lost(self.discs, still + wind * speed.abs()) - radiated - through) / iron;
        self.pistons += dt * (through - lost(self.pistons, air)) / mass;
        let (.., rotor, vanes) = RETARDER;
        self.rotors += dt * (eddies - lost(self.rotors, vanes * turning.abs())) / rotor;
    }

    /// Whether the pedal goes to the floor: the fluid has boiled.
    pub(super) fn boiled(&self) -> bool {
        self.fluid.boils(kelvin(self.pistons))
    }

    /// The discs', the fluid's and the retarder's temperatures, °C.
    pub(super) fn celsius(&self) -> [f64; 3] {
        [self.discs, self.pistons, self.rotors].map(|t| t - 273.15)
    }

    /// What the driver asks of the brakes in all, 0 to 1.
    pub(super) const fn foot(&self) -> f64 {
        self.foot
    }

    /// New pads, new fluid, all of it cold.
    pub(super) fn renew(&mut self) {
        self.pads.renew();
        self.fluid = BrakeFluid::fresh(Grade::Dot4);
        (self.discs, self.pistons, self.rotors) = (AIR, AIR, AIR);
    }
}
