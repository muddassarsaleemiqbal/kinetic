//! What the level of detail asks of an island (`crate::lod`): its step's length changed, its driver's clock given it,
//! and its state read out and put back.

use kn_implicit::{BodyState, Solver};
use kn_math::{DQuat, DVec3};

use super::{Driver, ImplicitIsland};
use crate::scenes::vehicle::train::{Live, Train};
use crate::stage::Split;

/// What a rig is while it is far: its bodies' states and what its network holds.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct ParkedRig {
    bodies: Vec<BodyState>,
    network: Vec<u8>,
}

impl ParkedRig {
    /// Its size, bytes.
    pub(crate) fn bytes(&self) -> usize {
        size_of_val(self.bodies.as_slice()) + self.network.len()
    }
}

/// An island's whole state.
#[derive(serde::Serialize, serde::Deserialize)]
pub(crate) struct SavedIsland {
    solver: Vec<u8>,
    network: Vec<u8>,
    train: Option<Live>,
    shapes: usize,
    dt: f64,
    loop_gap: f64,
}

impl ImplicitIsland {
    /// Steps by `dt` seconds from the next step on.
    pub(crate) fn set_step(&mut self, dt: f64) {
        self.solver.set_step(dt);
        self.dt = dt;
        if let Driver::Train(train) = &mut self.driver {
            train.set_step(kn_units::Seconds::new(dt));
        }
    }

    /// Adds its joints' loads, its bodies and its network to `out`.
    pub(crate) fn read(&self, out: &mut crate::readings::Readings) {
        out.loads.extend(self.map.iter().flatten().map(|&(k, _)| self.solver.joint_force(k).length()));
        for i in 0..self.shapes.len() {
            out.places.push(self.solver.body_pose(i).0);
            out.speeds.push(self.solver.body_velocity(i).0.length());
        }
        out.potentials.extend(self.coupled.net.nodes().map(|n| self.coupled.net.potential(n)));
    }

    /// One step, its driver at its own time `t` (s), numbered `step`.
    pub(crate) fn go_at(&mut self, t: f64, step: u64) -> Split {
        self.go(t, step)
    }

    /// The solver, to read.
    pub(crate) const fn solver(&self) -> &Solver {
        &self.solver
    }

    /// Its train, if it is one.
    pub(crate) fn train(&self) -> Option<&Train> {
        if let Driver::Train(train) = &self.driver { Some(train) } else { None }
    }

    /// Its train with its solver.
    pub(crate) fn train_mut(&mut self) -> Option<(&mut Train, &mut Solver)> {
        if let Driver::Train(train) = &mut self.driver { Some((train, &mut self.solver)) } else { None }
    }

    /// Deletes a part from its train's first wagon.
    pub(crate) fn edit(&mut self, step: u64) {
        if let Driver::Train(train) = &mut self.driver {
            train.edit_implicit(&mut self.solver, &mut self.shapes, step);
        }
    }

    /// Breaks the end off one of its train's wagons.
    pub(crate) fn break_off(&mut self, step: u64) {
        if let Driver::Train(train) = &mut self.driver {
            train.break_implicit(&mut self.solver, &mut self.shapes, step);
        }
    }

    /// The fastest any point of its bodies' surfaces near their joints goes: the largest of every joint's rate, m/s or
    /// rad/s.
    pub(crate) fn liveliest(&self) -> f64 {
        let rates = self.map.iter().flatten().map(|&(k, _)| self.solver.joint_motion(k).1.abs());
        rates.fold(0.0, kn_math::det::max)
    }

    /// What is kept of it while it is far.
    ///
    /// # Errors
    ///
    /// A network that cannot be written.
    pub(crate) fn park_rig(&self) -> Result<ParkedRig, String> {
        let bodies = (0..self.shapes.len()).map(|i| self.solver.body_state(i)).collect();
        let network = self.coupled.net.put_away().map_err(|e| format!("putting a rig's network away: {e}"))?;
        Ok(ParkedRig { bodies, network })
    }

    /// Makes a rig freshly built the one `parked` tells of.
    ///
    /// # Errors
    ///
    /// A network that is not this one's.
    pub(crate) fn unpark_rig(&mut self, parked: ParkedRig) -> Result<(), String> {
        self.coupled.net.take_out(&parked.network).map_err(|e| format!("taking a rig's network out: {e}"))?;
        self.solver.set_body_states(parked.bodies.into_iter().enumerate());
        Ok(())
    }

    /// Its whole state.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub(crate) fn saved(&self) -> Result<SavedIsland, String> {
        Ok(SavedIsland {
            solver: self.solver.save().map_err(|e| format!("saving a machine solver: {e}"))?,
            network: self.coupled.net.save().map_err(|e| format!("saving a network: {e}"))?,
            train: self.train().map(Train::live),
            shapes: self.shapes.len(),
            dt: self.dt,
            loop_gap: self.loop_gap,
        })
    }

    /// Goes back to `saved`, an island of its design's.
    ///
    /// # Errors
    ///
    /// A save that is not of its design.
    pub(crate) fn set_saved(&mut self, saved: SavedIsland) -> Result<(), String> {
        self.solver = Solver::restore(&saved.solver).map_err(|e| format!("reading a machine solver: {e}"))?;
        self.coupled.net.load(&saved.network).map_err(|e| format!("reading a network: {e}"))?;
        (self.dt, self.loop_gap) = (saved.dt, saved.loop_gap);
        if let (Driver::Train(train), Some(live)) = (&mut self.driver, saved.train) {
            self.shapes.extend(train.set_live(live));
        }
        if self.shapes.len() == saved.shapes { Ok(()) } else { Err("the save has other bodies".to_owned()) }
    }

    /// Its train's mean speed along +x, m/s, its wagons alike.
    pub(crate) fn train_speed(&self) -> f64 {
        let Some(train) = self.train() else { return 0.0 };
        let (mut sum, mut n) = (0.0, 0.0);
        for i in train.chassis() {
            sum += self.solver.body_velocity(i).0.x;
            n += 1.0;
        }
        if n > 0.0 { sum / n } else { 0.0 }
    }

    /// Sets a parked train rolling at `speed` m/s along +x in place of the speed it was parked at, its wheels turned on
    /// by `turned` rad since.
    pub(crate) fn roll(&mut self, speed: f64, turned: f64, radius: f64) {
        let was = self.train_speed();
        let Some(train) = self.train() else { return };
        let (sin, cos) = kn_math::det::sin_cos(-0.5 * turned);
        let states: Vec<(usize, BodyState)> = train
            .rolling()
            .map(|(i, wheel)| {
                let mut s = self.solver.body_state(i);
                s.velocity.x += speed - was;
                if wheel {
                    // About its own axle, its frame's x, taken the way it points along +z.
                    let x = s.turn * DVec3::X;
                    let axle = if x.z < 0.0 { -x } else { x };
                    s.spin -= axle * ((speed - was) / radius);
                    let by = axle * sin;
                    s.turn = DQuat::from_xyzw(by.x, by.y, by.z, cos) * s.turn;
                }
                (i, s)
            })
            .collect();
        self.solver.set_body_states(states);
    }
}
