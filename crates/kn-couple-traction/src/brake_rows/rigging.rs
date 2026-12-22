//! Brake rigging: a cylinder's net force, `p A − F_spring` (the return spring holding the blocks off until the
//! pressure overcomes it), multiplied by the levers to the total block force, shared over the wheelset's blocks, each
//! block's friction its lining's at its force and the wheel's speed; the torque on a wheelset is its blocks' friction
//! at the tread's radius (`rail.md` §7, the brake rigging; UIC 541-4 for the linings).
//!
//! - **Cast iron:** friction falls with speed and with the block's force, by Karwatzki's formula
//!   `μ = 0.6 (16 K + 100) / (80 K + 100) · (v + 100) / (5 v + 100)`, `K` the block's force in tonnes-force and `v`
//!   the speed in km/h (Wende, *Fahrdynamik des Schienenverkehrs*, Teubner 2003, on block brakes): about 0.3 at a
//!   standstill and 0.1 at 100 km/h for a 2 t block, as `rail.md` §7 has it.
//! - **Steady:** composite blocks and disc pads, nearly the same at every speed (`rail.md` §7: K-blocks 0.25,
//!   LL-blocks 0.15, discs 0.35), until their binder gives way in the heat ([`Lining::fade`]).
//!
//! An empty wagon braked as a loaded one locks its wheels, so its levers change over by its weight
//! ([`Rigging::weighed`]).

use kn_units::{Kelvin, Meters, MetersPerSecond, NewtonMeters, Newtons, Pascals, SquareMeters};

/// One tonne-force, N (standard gravity, 9.806 65 m/s², on 1,000 kg).
const TONNE_FORCE: f64 = 9_806.65;

/// Where a composite lining begins to fade, K, over how many kelvin it does, and what is left of its friction: an organic
/// pad's, as `kn-wear` has them (`Pad::organic`, SAE J866's codes F and E).
const FADES: f64 = 573.15;
const FADE_SPAN: f64 = 150.0;
const FADED: f64 = 0.75;

/// A brake block's or pad's lining.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lining {
    /// Cast iron, by Karwatzki's formula.
    CastIron,
    /// A composite whose friction is this at every speed and force while it is not hot.
    Steady(f64),
}

impl Lining {
    /// Its friction for a block pressed with `force` on a tread moving at `speed`.
    #[must_use]
    pub fn friction(self, force: Newtons, speed: MetersPerSecond) -> f64 {
        match self {
            Self::CastIron => {
                let k = force.value().abs() / TONNE_FORCE;
                let v = speed.value().abs() * 3.6;
                0.6 * (16.0 * k + 100.0) / (80.0 * k + 100.0) * (v + 100.0) / (5.0 * v + 100.0)
            }
            Self::Steady(mu) => mu.max(0.0),
        }
    }

    /// The share of its cold friction it has on a face at `temperature`. A cast-iron block has nothing in it to burn, and
    /// what its face's heat costs it at speed is in Karwatzki's formula.
    #[must_use]
    pub fn fade(self, temperature: Kelvin) -> f64 {
        match self {
            Self::CastIron => 1.0,
            Self::Steady(_) => 1.0 - (1.0 - FADED) * ((temperature.value() - FADES) / FADE_SPAN).clamp(0.0, 1.0),
        }
    }

    /// The share of a tread brake's heat it leaves in the wheel ([`super::Rubbed`]).
    #[must_use]
    pub const fn leaves(self) -> f64 {
        match self {
            Self::CastIron => 0.82,
            Self::Steady(_) => 0.95,
        }
    }
}

/// A vehicle's brake rigging from one cylinder to its wheelsets' blocks.
#[derive(Clone, Copy, Debug)]
pub struct Rigging {
    /// The cylinder's piston area.
    pub piston: SquareMeters,
    /// Its return spring's force against the pressure.
    pub spring: Newtons,
    /// The total block force per unit of the cylinder's net force: the levers' ratio.
    pub leverage: f64,
    /// The blocks on each wheelset.
    pub blocks: u32,
    /// The wheelsets it brakes.
    pub wheelsets: u32,
    /// Its blocks' lining.
    pub lining: Lining,
    /// The wheels' tread radius.
    pub radius: Meters,
}

impl Rigging {
    /// The force on each block at gauge pressure `cylinder`.
    #[must_use]
    pub fn block_force(&self, cylinder: Pascals) -> Newtons {
        let net = (cylinder.value() * self.piston.value() - self.spring.value()).max(0.0);
        let blocks = f64::from(self.blocks.max(1)) * f64::from(self.wheelsets.max(1));
        Newtons::new(net * self.leverage / blocks)
    }

    /// The brake torque on each wheelset at gauge pressure `cylinder`, its tread moving at `speed` and at `temperature`.
    #[must_use]
    pub fn torque(&self, cylinder: Pascals, speed: MetersPerSecond, temperature: Kelvin) -> NewtonMeters {
        let force = self.block_force(cylinder);
        let mu = self.lining.friction(force, speed) * self.lining.fade(temperature);
        NewtonMeters::new(f64::from(self.blocks) * mu * force.value() * self.radius.value())
    }

    /// The same rigging as the weight on its wheelsets sets it: its levers at `empty` of their ratio where they bear
    /// `borne`, less than `over`, the weight its empty-load valve changes at (`rail.md` §7, a half).
    #[must_use]
    pub fn weighed(self, borne: Newtons, (over, empty): (Newtons, f64)) -> Self {
        let leverage = if borne.value() < over.value() { self.leverage * empty } else { self.leverage };
        Self { leverage, ..self }
    }
}
