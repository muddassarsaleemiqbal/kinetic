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
//!   LL-blocks 0.15, discs 0.35).

use kn_units::{Meters, MetersPerSecond, NewtonMeters, Newtons, Pascals, SquareMeters};

/// One tonne-force, N (standard gravity, 9.806 65 m/s², on 1,000 kg).
const TONNE_FORCE: f64 = 9_806.65;

/// A brake block's or pad's lining.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lining {
    /// Cast iron, by Karwatzki's formula.
    CastIron,
    /// A lining whose friction is this at every speed and force.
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

    /// The brake torque on each wheelset at gauge pressure `cylinder`, its tread moving at `speed`.
    #[must_use]
    pub fn torque(&self, cylinder: Pascals, speed: MetersPerSecond) -> NewtonMeters {
        let force = self.block_force(cylinder);
        let mu = self.lining.friction(force, speed);
        NewtonMeters::new(f64::from(self.blocks) * mu * force.value() * self.radius.value())
    }
}
