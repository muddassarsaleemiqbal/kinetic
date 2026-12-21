//! A burning pool in the world (`damage-wear-impacts.md` §7.1–7.2): lit only when fuel, oxygen and heat meet
//! ([`kn_fire::ignites`]), burning at its pool's rate times the room's oxygen share, and fought:
//!
//! - **Dry powder** breaks the flame's chain reaction while it is sprayed: the fire goes out at once, but powder cools
//!   nothing, so a surface still past the fuel's autoignition lights it again once the spraying stops.
//! - **Foam** blankets the pool: the share it covers stops burning, and a whole blanket puts it out.
//!
//! A CO₂ flood is the room's ([`kn_fire::Room`]).

use kn_fire::{Pool, Source, ignites};
use kn_units::{Kelvin, Watts};

/// What is being sprayed on a fire.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Agent {
    /// Dry powder.
    Powder,
    /// Foam covering this share of the pool.
    Foam {
        /// The share covered, 0 to 1.
        cover: f64,
    },
}

/// A pool that may be burning.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fire {
    /// The pool.
    pub pool: Pool,
    /// Whether it burns.
    pub burning: bool,
    /// What is being sprayed on it now.
    pub agent: Option<Agent>,
}

impl Fire {
    /// A pool not burning.
    #[must_use]
    pub fn unlit(pool: Pool) -> Self {
        Self { pool, burning: false, agent: None }
    }

    /// Offers it `source` in air of `oxygen` share; gives whether it is burning now.
    pub fn offer(&mut self, source: Source, oxygen: f64) -> bool {
        let smothered = matches!(self.agent, Some(Agent::Powder)) || self.covered() >= 1.0;
        if !self.burning && !smothered && ignites(&self.pool.fuel, source, oxygen) {
            self.burning = true;
        }
        self.burning
    }

    /// The share of the pool foam covers.
    fn covered(&self) -> f64 {
        match self.agent {
            Some(Agent::Foam { cover }) => cover.clamp(0.0, 1.0),
            _ => 0.0,
        }
    }

    /// One step with `agent` sprayed (or none), the hottest surface over the pool at `surface`, in air of `oxygen`
    /// share burning at `oxygen_factor` of the free rate; gives the heat it releases.
    pub fn step(&mut self, agent: Option<Agent>, surface: Kelvin, oxygen: f64, oxygen_factor: f64) -> Watts {
        self.agent = agent;
        if matches!(agent, Some(Agent::Powder)) || self.covered() >= 1.0 {
            self.burning = false;
        } else if !self.burning {
            self.offer(Source::Surface(surface), oxygen);
        }
        if !self.burning {
            return Watts::new(0.0);
        }
        let share = (1.0 - self.covered()) * oxygen_factor.clamp(0.0, 1.0);
        Watts::new(self.pool.heat_release().value() * share)
    }
}

#[cfg(test)]
mod tests;
