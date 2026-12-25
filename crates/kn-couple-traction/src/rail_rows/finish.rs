//! Reading a wheelset's rows back after the step: what the next step's rows are built from.

use kn_math::DVec3;
use kn_physics::World;

use super::Wheelset;

impl Wheelset {
    /// After the step: each patch's normal and tangential forces, the tangential deflections the solver carried on,
    /// and its slip velocity over the rail, kept as the state the next step's rows are frozen from; and the rolling
    /// speed.
    pub fn finish(&mut self, world: &World) {
        let read = |row| world.external_row_force(row).unwrap_or(0.0);
        let bend = |row| world.external_row_position(row).unwrap_or(0.0);
        let motion = world.velocity(self.axle.body);
        self.heat = (read(self.hinge) * world.external_row_rate(self.hinge).unwrap_or(0.0)).abs();
        for patch in self.wheels.iter_mut().flat_map(|w| w.patches.iter_mut()) {
            let [normal, along, across] = patch.rows;
            patch.state.load = read(normal);
            patch.state.force = [read(along), read(across)];
            patch.state.bend = [bend(along), bend(across)];
            if let Some((v, w)) = motion {
                // The wheel's material at the contact point slides over the still rail at `v + ω × r`. The point stays
                // where it was under the centre, not where the centre stood a step ago: read from the centre's new
                // place, it would lag the rolling wheel by a step's travel `v Δt`, and the spin would carry it up or
                // down at `ω v Δt` (0.23 m/s at 5 m/s and 240 Hz), a slip that is not there.
                let at = v + w.cross(patch.state.lever);
                let [_, t, s] = patch.state.frame;
                patch.state.slip = [at.dot(t), at.dot(s)];
            }
        }
        // Along the rail as any wheel that meets one has it: a wheel clear of its own has no frame there.
        let mut frames = self.wheels.iter().flat_map(|w| &w.patches).map(|p| p.state.frame);
        let met = frames.find(|f| f[1] != DVec3::ZERO);
        if let (Some((v, _)), Some([_, tangent, _])) = (motion, met) {
            self.speed = v.dot(tangent).abs();
            self.ran = self.speed * world.settings().step.value();
        }
        if !self.derailed {
            self.wear_treads(world);
        }
    }
}
