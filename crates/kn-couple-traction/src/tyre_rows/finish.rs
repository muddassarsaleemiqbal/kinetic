//! Reading a tyre's rows back after the step: what the next step's rows are built from.

use kn_physics::World;

use super::Tyre;

impl Tyre {
    /// After the step: the normal and tangential forces the solve found, the carcass deflections the solver carried
    /// on, the contact point's slip speed and the brake's heat, kept as the state the next step's rows are frozen from
    /// (`tyres-tracks-rail.md` §4.2, a W-method). A tyre clear of its road keeps nothing. A tyre
    /// with a life of its own then ages by the step (`super::life`).
    pub fn finish(&mut self, world: &World) {
        let [_, _, _, _, brake, _] = self.rows;
        let read = |row| world.external_row_force(row).unwrap_or(0.0);
        let rate = |row| world.external_row_rate(row).unwrap_or(0.0);
        // The brake works on the hub, in the air too; friction work is heat whichever way the hub turns against it.
        self.state.heat = (read(brake) * rate(brake)).abs();
        if self.state.touching {
            self.read_contact(world);
            self.strike();
        }
        self.age(world);
    }

    /// What the contact's rows left.
    fn read_contact(&mut self, world: &World) {
        let [normal, along, across, _, _, turn] = self.rows;
        let read = |row| world.external_row_force(row).unwrap_or(0.0);
        let rate = |row| world.external_row_rate(row).unwrap_or(0.0);
        let bend = |row| world.external_row_position(row).unwrap_or(0.0);
        self.state.load = read(normal);
        // The row's force is `−k (x + h J v) − c J v`: its spring's part is the force plus the damper's `c J v`.
        self.state.spring = self.state.load + self.state.damper * rate(normal);
        self.state.force = [read(along), read(across)];
        self.state.bend = [bend(along), bend(across)];
        self.state.twist = bend(turn);
        self.state.turn = read(turn);
        self.state.slip = libm::hypot(rate(along), rate(across));
        self.state.ahead = rate(along);
    }
}
