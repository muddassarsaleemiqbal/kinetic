//! A door's handle as a body: a bar on a pivot in the door, its spring and the pawl it drags off the claw
//! (`kn_impact::handle`).

use kn_impact::Handle;
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointDesc, JointError, JointId, JointKind, JointMotion, Material,
    Pose, RowSide, Shape, World,
};
use kn_units::{KilogramsPerCubicMeter, Newtons, Radians};

/// How thick and how high a handle's bar is, m.
const BAR: (f64, f64) = (0.02, 0.03);

/// Where a handle goes on its door, in the door's own axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fit {
    /// Its pivot.
    pub pivot: DVec3,
    /// Which way the bar lies from it, and which way it is pulled.
    pub along: DVec3,
    /// See [`Self::along`].
    pub out: DVec3,
    /// Its collision group: that of whoever's fingers close round it, which boxes for hands cannot.
    pub group: u32,
}

/// A handle on a door.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lever {
    /// What it is.
    pub handle: Handle,
    /// Its bar, whose own x lies along it from the pivot and y the way it is pulled.
    pub bar: BodyId,
    /// Whether its lock is on: it turns and lifts nothing.
    pub locked: bool,
    joint: JointId,
    rows: Option<[ExternalRowId; 2]>,
}

impl Lever {
    /// Hangs `handle` on `door`.
    ///
    /// # Errors
    ///
    /// As [`World::add_joint`]'s, or [`JointError::NoSuchBody`] for a door not in `world` or a bar it will not take.
    pub fn hang(world: &mut World, door: BodyId, handle: Handle, fit: Fit) -> Result<Self, JointError> {
        let unknown = JointError::NoSuchBody;
        let on = world.pose(door).ok_or(unknown)?;
        let (mass, centre) = handle.bar;
        // A bar whose middle is its centre reaches as far past it as the pivot is short of it.
        let size = DVec3::new(2.0 * centre.value(), BAR.0, BAR.1);
        let material =
            Material { density: KilogramsPerCubicMeter::new(mass.value() / size.element_product()), ..Material::STEEL };
        let up = fit.along.cross(fit.out);
        let turned = DQuat::from_mat3(&kn_math::DMat3::from_cols(fit.along, fit.out, up));
        let at = Pose::new(fit.pivot + fit.along * centre.value(), turned);
        let bar = world
            .add_body(&BodyDesc::dynamic(Shape::cuboid(size), material, on.compose(&at)))
            .map_err(|_| JointError::NoSuchBody)?;
        world.set_group(bar, fit.group);
        let limits = Some([Radians::new(0.0), handle.throw]);
        let kind = JointKind::Hinge { limits };
        let mut desc = JointDesc::new(kind, fit.pivot, DVec3::NEG_X * centre.value(), up);
        desc.frame_child = turned.inverse() * desc.frame_parent;
        let joint = world.add_joint(door, bar, &desc)?;
        Ok(Self { handle, bar, locked: false, joint, rows: None })
    }

    /// Where fingers pull it, world; `None` for a bar not in `world`.
    #[must_use]
    pub fn grip(&self, world: &World) -> Option<DVec3> {
        let from_middle = self.handle.grip.value() - self.handle.bar.1.value();
        world.pose(self.bar).map(|p| p.transform_point(DVec3::X * from_middle))
    }

    /// How far it is turned.
    #[must_use]
    pub fn turned(&self, world: &World) -> Radians {
        match world.joint_motion(self.joint) {
            Some(JointMotion::Turning { angle, .. }) => angle,
            _ => Radians::new(0.0),
        }
    }

    /// Sets its spring and its pawl's drag for the next step, `load` on the striker. Whether it lifts the latch.
    pub(super) fn prepare(&mut self, world: &mut World, load: Newtons) -> Result<bool, JointError> {
        let turned = self.turned(world);
        let [rest, stop] = self.handle.spring;
        let rate = (stop - rest).value() / self.handle.throw.value();
        let spring = ExternalKind::Compliant {
            stiffness: rate,
            damping: 0.0,
            position: turned.value() + rest.value() / rate,
            least: -2.0 * stop.value(),
            most: 0.0,
        };
        let cap = if self.locked { 0.0 } else { self.handle.drag(turned, load).value() };
        let drag = ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 };
        if let Some(rows) = self.rows {
            for (row, kind) in rows.into_iter().zip([spring, drag]) {
                world.set_external_row(row, kind);
            }
        } else {
            let side = [RowSide::Joint { joint: self.joint, j: DVec3::X }];
            self.rows = Some([world.add_external_row(&side, spring)?, world.add_external_row(&side, drag)?]);
        }
        Ok(!self.locked && self.handle.lifted(turned))
    }
}
