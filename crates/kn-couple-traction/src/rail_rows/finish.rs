//! Reading a wheelset's rows back after the step: what the next step's rows are built from.

use kn_physics::World;

use super::Wheelset;

impl Wheelset {
    /// After the step: each wheel's normal and tangential forces, the patch's tangential deflections the solver carried
    /// on, and its slip velocity over the rail, kept as the state the next step's rows are frozen from; and the rolling
    /// speed.
    pub fn finish(&mut self, world: &World) {
        let read = |row| world.external_row_force(row).unwrap_or(0.0);
        let bend = |row| world.external_row_position(row).unwrap_or(0.0);
        let pose = world.pose(self.axle.body);
        let motion = world.velocity(self.axle.body);
        for wheel in &mut self.wheels {
            let [normal, along, across] = wheel.rows;
            wheel.state.load = read(normal);
            wheel.state.force = [read(along), read(across)];
            wheel.state.bend = [bend(along), bend(across)];
            if let (Some(pose), Some((v, w))) = (pose, motion) {
                // The wheel's material at the contact point slides over the still rail at `v + ω × r`.
                let at = v + w.cross(wheel.state.point - pose.position);
                wheel.state.slip = wheel.state.dirs.map(|d| at.dot(d));
            }
        }
        if let (Some((v, _)), Some(wheel)) = (motion, self.wheels.first()) {
            let [tangent, _] = wheel.state.dirs;
            self.speed = v.dot(tangent).abs();
        }
    }
}
