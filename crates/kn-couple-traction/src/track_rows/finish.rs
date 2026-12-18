//! Reading a track's rows back after the step: what the next step's rows are built from.

use kn_physics::World;

use super::Track;

impl Track {
    /// After the step: each station's normal and tangential forces and the tangential deflections the solver carried
    /// on, and the belt's speed over the frame, kept as the state the next step's rows are frozen from.
    pub fn finish(&mut self, world: &World) {
        let read = |row| world.external_row_force(row).unwrap_or(0.0);
        let bend = |row| world.external_row_position(row).unwrap_or(0.0);
        for station in &mut self.stations {
            let [normal, along, across] = station.rows;
            station.state.load = read(normal);
            station.state.force = [read(along), read(across)];
            station.state.bend = [bend(along), bend(across)];
        }
        let spin = world.velocity(self.gear.sprocket).zip(world.velocity(self.gear.frame));
        let axle = world.pose(self.gear.sprocket).map(|p| p.rotation * self.gear.axle);
        if let (Some(((_, ws), (_, wf))), Some(axle)) = (spin, axle) {
            // A forward roll turns the sprocket backward about the axle toward the track's left (`Track::turn`).
            self.speed = -(ws - wf).dot(axle) * self.turn * self.gear.radius.value();
        }
    }
}
