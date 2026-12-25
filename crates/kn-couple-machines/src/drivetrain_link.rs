//! A driveline on a world's hinges (`machines-drivetrain.md` §1.1): each shaft one hinge, each row an external row
//! of the world's solve (`docs/decisions.md` §123) and each ratio coupling a `CouplingDesc`, so the driveline's
//! clutches, stops and springs are solved with the joints, exactly, in every substep.
//!
//! Each step: [`DrivelineLink::before`] reads the hinges' angles and rates, lets the driveline's parts set their rows
//! and torques, sets each changed row's kind and each shaft's drive; the world steps; [`DrivelineLink::after`] reads
//! back each row's force, rate and position and each coupling's force, and the parts settle. The driveline owns its
//! shafts' drives: anything else that turns a shaft (an engine, a load) applies its torque through the driveline
//! ([`Driveline::apply`]).

use kn_drivetrain::{Driveline, RowKind};
use kn_math::DVec3;
use kn_physics::{
    Burden, CouplingDesc, CouplingId, Drive, Effort, ExternalKind, ExternalRowId, JointError, JointId, JointMotion,
    RowSide, World,
};
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters};

/// A driveline's shafts, rows and couplings in a world.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct DrivelineLink {
    joints: Vec<JointId>,
    rows: Vec<ExternalRowId>,
    couplings: Vec<CouplingId>,
    angle: Vec<f64>,
    rate: Vec<f64>,
    /// Each row's force, rate and position and each coupling's force as last seen solved ([`Self::observe`]).
    #[serde(skip)]
    solved: (Vec<Solved>, Vec<f64>),
}

/// A row's force, rate and position, solved.
type Solved = (f64, f64, Option<f64>);

impl DrivelineLink {
    /// Links `line` to `world`, its shafts to `joints` (one hinge a shaft, by shaft index), adding its rows and
    /// couplings.
    ///
    /// # Errors
    ///
    /// [`JointError::NotCouplable`] when there are fewer joints than shafts, or the world's error for a row or
    /// coupling it refuses.
    pub fn new(world: &mut World, line: &mut Driveline, joints: &[JointId]) -> Result<Self, JointError> {
        if joints.len() < line.shafts() {
            return Err(JointError::NotCouplable);
        }
        let mut link = Self { joints: joints.to_vec(), ..Self::default() };
        link.sync(world, line)?;
        Ok(link)
    }

    /// Adds the rows and couplings made on `line` since it was linked or last synced.
    ///
    /// # Errors
    ///
    /// The world's error for a row or coupling it refuses, or [`JointError::NotCouplable`] for a shaft with no joint.
    pub fn sync(&mut self, world: &mut World, line: &mut Driveline) -> Result<(), JointError> {
        for row in line.rows().iter().skip(self.rows.len()) {
            let mut sides = vec![self.side(row.first)?];
            if let Some(second) = row.second {
                sides.push(self.side(second)?);
            }
            self.rows.push(world.add_external_row(&sides, kind(row.kind))?);
        }
        for c in line.couplings().iter().skip(self.couplings.len()) {
            let terms =
                c.terms.iter().map(|&(s, r)| self.joint(s.index()).map(|j| (j, r))).collect::<Result<Vec<_>, _>>()?;
            self.couplings.push(world.add_coupling(&CouplingDesc { terms })?);
        }
        line.taken();
        Ok(())
    }

    /// Before the world's step: the parts set their rows and torques from the hinges' motion, and the world gets them.
    /// [`Self::sense`], [`Self::solve`] and [`Self::set_rows`] in turn, and each shaft's drive set.
    pub fn before(&mut self, world: &mut World, line: &mut Driveline) {
        self.sense(world);
        self.solve(line, world.settings().step.value());
        self.put(world, line);
    }

    /// Sets in the world what [`Self::solve`] found: the rows the parts changed ([`Self::set_rows`]), and each shaft's drive.
    pub fn put(&self, world: &mut impl Burden, line: &mut Driveline) {
        self.set_rows(world, line);
        for (joint, effort, damping) in self.lines(line) {
            let drive =
                Drive::Torque { torque: NewtonMeters::new(effort), damping: NewtonMeterSecondsPerRadian::new(damping) };
            world.set_joint_drive(joint, drive);
        }
    }

    /// Reads every shaft's angle and rate.
    pub fn sense(&mut self, world: &World) {
        self.angle.clear();
        self.rate.clear();
        for &j in &self.joints {
            let (a, r) = match world.joint_motion(j) {
                Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
                Some(JointMotion::Sliding { travel, rate }) => (travel.value(), rate.value()),
                None => (0.0, 0.0),
            };
            self.angle.push(a);
            self.rate.push(r);
        }
    }

    /// A shaft's angle and rate as last read.
    #[must_use]
    pub fn motion(&self, shaft: kn_drivetrain::Shaft) -> (f64, f64) {
        let of = |v: &[f64]| v.get(shaft.index()).copied().unwrap_or(0.0);
        (of(&self.angle), of(&self.rate))
    }

    /// The parts set their rows and torques for a step of `step` seconds from the motion last read.
    pub fn solve(&self, line: &mut Driveline, step: f64) {
        line.prepare(&self.angle, &self.rate, step);
    }

    /// The rows the parts changed, set in the world.
    pub fn set_rows(&self, world: &mut impl Burden, line: &mut Driveline) {
        for (row, id) in line.rows().iter().zip(&self.rows) {
            if row.moved
                && let Ok(first) = self.side(row.first)
            {
                match row.second.and_then(|s| self.side(s).ok()) {
                    Some(second) => world.set_external_row_sides(*id, &[first, second]),
                    None => world.set_external_row_sides(*id, &[first]),
                };
            }
            if row.changed {
                world.set_external_row(*id, kind(row.kind));
            }
        }
        line.taken();
    }

    /// Each shaft's hinge with the torque its parts and what was applied to it give it at rest, N·m, and that torque's
    /// fall with its rate, N·m·s/rad: for a coupling that puts other drives on the same hinges (an oil pump's on an
    /// engine's crank) and sets them all together.
    pub fn lines<'a>(&'a self, line: &'a Driveline) -> impl Iterator<Item = (JointId, f64, f64)> + 'a {
        line.drives().iter().zip(&self.joints).map(|(d, &j)| (j, d.effort, d.damping))
    }

    /// After the world's step: the parts read what was solved ([`Self::observe`], [`Self::settle`]).
    pub fn after(&mut self, world: &World, line: &mut Driveline) {
        self.observe(world, line);
        self.settle(line, world.settings().step.value());
    }

    /// Reads the shafts' motion and what the world solved for the driveline's rows and couplings, telling the parts
    /// nothing yet: a step that may be taken again reads each try and settles on the last.
    pub fn observe(&mut self, world: &World, line: &Driveline) {
        self.sense(world);
        let row = |&id: &ExternalRowId| {
            let force = world.external_row_force(id).unwrap_or(0.0);
            let rate = world.external_row_rate(id).unwrap_or(0.0);
            (force, rate, world.external_row_position(id))
        };
        let force = |(c, &id): (&kn_drivetrain::Coupling, &CouplingId)| {
            let Some(&(shaft, ratio)) = c.terms.first() else { return 0.0 };
            match self.joints.get(shaft.index()).and_then(|&j| world.coupling_effort(id, j)) {
                Some(Effort::Torque(t)) if ratio != 0.0 => t.value() / ratio,
                Some(Effort::Force(f)) if ratio != 0.0 => f.value() / ratio,
                _ => 0.0,
            }
        };
        let rows = self.rows.iter().map(row).collect();
        let forces = line.couplings().iter().zip(&self.couplings).map(force).collect();
        self.solved = (rows, forces);
    }

    /// The parts settle on what was last observed, over a step of `step` seconds.
    pub fn settle(&self, line: &mut Driveline, step: f64) {
        let (rows, forces) = &self.solved;
        let row = |i: usize| rows.get(i).copied().unwrap_or((0.0, 0.0, None));
        line.settle(&self.angle, &self.rate, step, row, |i| forces.get(i).copied().unwrap_or(0.0));
    }

    /// One step of the world with the driveline on it.
    pub fn step(&mut self, world: &mut World, line: &mut Driveline) {
        self.before(world, line);
        world.step();
        self.after(world, line);
    }

    /// A shaft's hinge.
    #[must_use]
    pub fn joint_of(&self, shaft: kn_drivetrain::Shaft) -> Option<JointId> {
        self.joints.get(shaft.index()).copied()
    }

    /// Its rows in the world, in the order made: what is taken out of the world with it.
    #[must_use]
    pub fn rows(&self) -> &[ExternalRowId] {
        &self.rows
    }

    /// A row's external row in the world.
    #[must_use]
    pub fn row_of(&self, row: kn_drivetrain::RowId) -> Option<ExternalRowId> {
        self.rows.get(row.index()).copied()
    }

    /// A shaft's hinge.
    fn joint(&self, shaft: usize) -> Result<JointId, JointError> {
        self.joints.get(shaft).copied().ok_or(JointError::NotCouplable)
    }

    /// A row's term as a side on its shaft's hinge.
    fn side(&self, (shaft, ratio): (kn_drivetrain::Shaft, f64)) -> Result<RowSide, JointError> {
        Ok(RowSide::Joint { joint: self.joint(shaft.index())?, j: DVec3::X * ratio })
    }
}

/// The world's kind for a driveline row's.
fn kind(kind: RowKind) -> ExternalKind {
    match kind {
        RowKind::Bounded { cap, slope, rate } => ExternalKind::Bounded { cap, slope, rate },
        RowKind::OneWay { rate } => ExternalKind::OneWay { rate },
        RowKind::Unilateral { gap } => ExternalKind::Unilateral { gap },
        RowKind::Compliant { stiffness, damping, position, least, most } => {
            ExternalKind::Compliant { stiffness, damping, position, least, most }
        }
    }
}
