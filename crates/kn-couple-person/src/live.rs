//! A hand on something live: the current the network puts through it ([`kn_person_physio::Shock`]), the hand that draws away, and the one that cannot.

use kn_person_physio::Shock;
use kn_physics::World;
use kn_units::{Amps, Seconds};

use crate::hands::Grasp;

/// How long a hand takes to be drawn off what hurts it once its muscles are its own again, s: 0.1 for the withdrawal reflex to begin (Skljarevski and
/// Ramadan, "The nociceptive flexion reflex in humans", Pain 96, 2002: 90 to 130 ms in the arm's and the leg's flexors) and as long for the fingers to open.
const REFLEX: f64 = 0.2;

/// A hand that may take hold of something live.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct LiveHand {
    grasp: Option<Grasp>,
    shock: Shock,
    /// How long it has hurt, or has since it last held the hand shut, s; and whether it has been drawn away.
    hurts: Option<f64>,
    burnt: bool,
}

impl LiveHand {
    /// It takes hold by `grasp`.
    pub const fn takes(&mut self, grasp: Grasp) {
        self.grasp = Some(grasp);
    }

    /// Whether it is on the thing: what the network's person (`kn_net_ac::Touch`) is told.
    #[must_use]
    pub const fn on(&self) -> bool {
        self.grasp.is_some()
    }

    /// Its hold, where it has one.
    #[must_use]
    pub const fn grasp(&self) -> Option<&Grasp> {
        self.grasp.as_ref()
    }

    /// What the current has done.
    #[must_use]
    pub const fn shock(&self) -> &Shock {
        &self.shock
    }

    /// Whether it was drawn away from a shock, and does not take hold again.
    #[must_use]
    pub const fn burnt(&self) -> bool {
        self.burnt
    }

    /// A step of `dt` with `current` through the hand: it lets go in `world` a reflex after it is hurt, unless the current holds it shut, and then not until
    /// that ends. One whose heart has stopped lets go as soon as nothing holds it.
    pub fn step(&mut self, world: &mut World, current: Amps, dt: Seconds) {
        self.shock.step(current, dt);
        if self.shock.felt() {
            self.hurts = self.hurts.or(Some(0.0));
        }
        let Some(hurts) = &mut self.hurts else { return };
        *hurts = if self.shock.held() { 0.0 } else { *hurts + dt.value() };
        if *hurts >= REFLEX
            && let Some(grasp) = self.grasp.take()
        {
            grasp.release(world);
            self.burnt = true;
        }
    }
}
