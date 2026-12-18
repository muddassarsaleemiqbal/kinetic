//! Reading a track's rows back after the step: what the next step's rows are built from.

use kn_physics::World;

use super::Track;

impl Track {
    /// After the step: each station's normal and tangential forces, the tangential deflections the solver carried on,
    /// its shoes' slip and sheared travel, and the belt's speed over the frame, kept as the state the next step's rows
    /// are frozen from.
    pub fn finish(&mut self, world: &World) {
        let read = |row| world.external_row_force(row).unwrap_or(0.0);
        let bend = |row| world.external_row_position(row).unwrap_or(0.0);
        let rate = |row| world.external_row_rate(row).unwrap_or(0.0);
        let h = world.settings().step.value();
        for station in &mut self.stations {
            let [normal, along, across] = station.rows;
            let state = &mut station.state;
            state.load = read(normal);
            state.force = [read(along), read(across)];
            state.bend = [bend(along), bend(across)];
            // A grounded station's shoes slip at their rows' rates; unloaded, they forget their sheared travel.
            if state.load > 0.0 {
                state.slip = libm::hypot(rate(along), rate(across));
                state.travel += state.slip * h;
            } else {
                state.slip = 0.0;
                state.travel = 0.0;
            }
        }
        let spin = world.velocity(self.gear.sprocket).zip(world.velocity(self.gear.frame));
        let axle = world.pose(self.gear.sprocket).map(|p| p.rotation * self.gear.axle);
        if let (Some(((_, ws), (_, wf))), Some(axle)) = (spin, axle) {
            // A forward roll turns the sprocket backward about the axle toward the track's left (`Track::turn`).
            self.speed = -(ws - wf).dot(axle) * self.turn * self.gear.radius.value();
        }
    }
}
