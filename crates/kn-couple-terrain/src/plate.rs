//! The soil that a tree turned out by its roots takes with it (`terrain.md` §3.9).
//!
//! As its roots let go the bowl of ground they hold comes up out of the terrain, to the tick ([`Uprooted::tear`], [`Uprooted::fill`]), and leaves a hole. While the tree goes over, that
//! soil's weight is a part of what its roots hold it with (they were pulled over with it on); once it is down the plate is a body on its foot, as heavy as what came out
//! ([`Uprooted::hang`]): it stands on its edge beside the hole and holds the butt up.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Pose, Shape, World};
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::Ledger;
use kn_terrain_world::{CellPos, UNIT, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters};

use crate::Rest;
use crate::cutter::{centre, f64_of, whole};

/// Soil's friction on soil, as roots hold it (loam's `tan 31°`).
const FRICTION: f64 = 0.6;

/// A root plate's soil.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Uprooted {
    /// Its number in the terrain's commits.
    id: u32,
    soil: Ledger,
    /// Where the foot stood, and how far the bowl reaches from it and down, m.
    foot: DVec3,
    reach: f64,
    deep: f64,
    torn: bool,
    /// It as a body, on the ground.
    stands: Option<(BodyId, Rest)>,
}

impl Uprooted {
    /// The plate of the tree whose foot is at `foot` (world), a bowl reaching `reach` from it and `deep` down, numbered `id` in the terrain's commits; still in the ground.
    #[must_use]
    pub const fn new(id: u32, foot: DVec3, reach: Meters, deep: Meters) -> Self {
        Self { id, soil: Ledger::new(), foot, reach: reach.value(), deep: deep.value(), torn: false, stands: None }
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// The soil in it.
    #[must_use]
    pub const fn soil(&self) -> &Ledger {
        &self.soil
    }

    /// Whether it has come out of the ground.
    #[must_use]
    pub const fn torn(&self) -> bool {
        self.torn
    }

    /// Its body, once it is one, and that body's size, m.
    #[must_use]
    pub fn body(&self) -> Option<(BodyId, DVec3)> {
        self.stands.as_ref().map(|(b, _)| (*b, self.size()))
    }

    /// Its size as a body, thickness first: a square slab as wide over and as big as the bowl.
    fn size(&self) -> DVec3 {
        let side = self.reach * libm::sqrt(core::f64::consts::PI);
        DVec3::new(2.0 / 3.0 * self.deep, side, side)
    }

    /// The cuts that take the bowl out of `ground`, the first time; none after.
    pub fn tear(&mut self, ground: &Ground) -> Vec<Commit> {
        if core::mem::replace(&mut self.torn, true) {
            return Vec::new();
        }
        let of = |x: f64, z: f64| CellPos::under(Meters::new(x), Meters::new(z));
        let (lo, hi) = (
            of(self.foot.x - self.reach, self.foot.z - self.reach),
            of(self.foot.x + self.reach, self.foot.z + self.reach),
        );
        let cells = (lo.z..=hi.z).flat_map(|z| (lo.x..=hi.x).map(move |x| CellPos::new(x, z)));
        let mut out = Vec::new();
        for cell in cells {
            let off = (centre(cell) - self.foot).with_y(0.0).length() / self.reach;
            let deep = self.deep * libm::sqrt((1.0 - off * off).max(0.0));
            let floor = whole((self.foot.y - deep) / UNIT.value());
            let units = ground.solid_units(cell) - floor;
            if off < 1.0 && units > 0 {
                let edits = [
                    Edit::Scoop { cell, floor, part: u16::MAX },
                    Edit::Cut { cell, units },
                    // It was torn, not pressed.
                    Edit::Loosen { cell },
                ];
                for edit in edits {
                    let sub = u32::try_from(out.len()).unwrap_or(u32::MAX);
                    out.push(Commit { body: self.id, sub, edit });
                }
            }
        }
        out
    }

    /// Phase 4: takes in the `soil` the terrain cut for it.
    pub fn fill(&mut self, soil: &mut Ledger) -> bool {
        self.soil.absorb(soil)
    }

    /// Hangs it on the tree's `log` as a body, its foot at `foot` and its stem along that's `y` (the log's frame): under the foot, fast to it. `None` where it holds no soil or the world
    /// refused a part.
    pub fn hang(&mut self, world: &mut World, log: BodyId, foot: Pose) -> Option<BodyId> {
        let size = self.size();
        let volume = size.x * size.y * size.z;
        let mass = self.soil.mass();
        if mass.value() <= 0.0 || self.stands.is_some() {
            return None;
        }
        let shape = Shape::cuboid(size);
        // The slab's `x` lies along the stem, and its top is at the foot.
        let own = Pose::new(DVec3::Y * (-0.5 * size.x), DQuat::from_rotation_arc(DVec3::X, DVec3::Y));
        let on = Pose::new(foot.transform_point(own.position), foot.rotation * own.rotation);
        let (at, (v, w)) = (world.pose(log)?, world.velocity(log)?);
        let place = Pose::new(at.transform_point(on.position), at.rotation * on.rotation);
        let earth = Material {
            density: KilogramsPerCubicMeter::new(mass.value() / volume),
            friction: FRICTION,
            ..Material::CONCRETE
        };
        let mut desc = BodyDesc::dynamic(shape, earth, place).with_mass(MassProperties::of(&shape, &earth));
        (desc.velocity, desc.angular_velocity) = (v + w.cross(place.position - at.position), w);
        let body = world.add_body(&desc).ok()?;
        world.ignore_contacts(body, log);
        let mut joint = JointDesc::new(JointKind::Fixed, on.position, DVec3::ZERO, DVec3::X);
        joint.frame_parent = on.rotation;
        world.add_joint(log, body, &joint).ok()?;
        self.stands = Some((body, Rest::new(body, shape, FRICTION)?));
        Some(body)
    }

    /// Phase 1: where it is a body, it stands on the ground as it is. False where the world refused its rows.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        self.stands.as_mut().is_none_or(|(_, rest)| rest.prepare(world, ground))
    }

    /// How deep the hole was torn at its middle, m, of what the ground stands at there now.
    #[must_use]
    pub fn hole(&self, ground: &Ground) -> f64 {
        let cell = CellPos::under(Meters::new(self.foot.x), Meters::new(self.foot.z));
        if self.torn { self.foot.y - f64_of(ground.solid_units(cell)) * UNIT.value() } else { 0.0 }
    }
}
