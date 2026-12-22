//! A world's step changed between steps (`docs/design/lod-mechanical.md` §7): a far machine in a world of its own is
//! stepped at 60 or 30 Hz, and at the master clock's 240 Hz again as something comes near it.

use kn_units::Seconds;

use super::World;

impl World {
    /// Makes the coming steps `step` long. The impulses kept to start the next solve from are read as the forces they
    /// were, so nothing is pushed harder or softer for the change; what the last step left (poses, velocities, contacts,
    /// sleep) stays. False, and nothing changed, for a step that is not a positive, finite length.
    pub fn set_step(&mut self, step: Seconds) -> bool {
        let sound = step.value() > 0.0 && step.value().is_finite();
        if sound {
            self.settings.step = step;
            if self.impulse_step > 0.0 {
                let substeps = self.settings.substeps.max(1);
                self.rescale_impulses(self.settings.substep_length(substeps).value());
            }
        }
        sound
    }

    /// Counts its steps as `steps` so far ([`World::steps`]), everything stamped with the count moved with it: a world
    /// stepped less often than another counts the master clock's ticks, so that the two can be joined
    /// ([`World::absorb`]).
    pub fn recount(&mut self, steps: u64) {
        let was = self.steps;
        let moved = |at: u64| if at <= was { steps.saturating_sub(was - at) } else { steps + (at - was) };
        self.steps = steps;
        self.reload_due = self.reload_due.map(moved);
        for r in &mut self.reloads {
            r.recount(moved);
        }
        if let Some(cargo) = self.cargo.as_mut() {
            cargo.welds.iter_mut().for_each(|w| w.made = moved(w.made));
        }
    }
}
