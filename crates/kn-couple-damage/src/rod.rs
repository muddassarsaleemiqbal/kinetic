//! A hydraulic cylinder's rod that buckles (`damage-wear-structure.md` §3.2, item 4): the push its oil puts through it
//! against what it carries at its reach as a stepped column ([`Stepped`]). Buckled, the rod is bent for good and wedged in
//! its gland: the cylinder moves no more ([`Cylinder::seize`]), its oil pushes nothing, and what is left between its two
//! pins is the fold's plastic hinge, which carries less the further it folds.

use kn_net_core::{Handle, Network};
use kn_net_fluid::Cylinder;
use kn_physics::{JointFriction, JointId, JointMotion, World};
use kn_structure::Stepped;
use kn_units::{Meters, Newtons};

/// The change of its reach, as a share, at which what it carries is worked out again.
const MOVED: f64 = 0.005;

/// A rod's fold: the push it buckled at and its joint's travel there.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Fold {
    held: Newtons,
    travel: f64,
}

/// A cylinder's rod as a column between its pins.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RodColumn {
    /// The cylinder with its rod all the way in.
    column: Stepped,
    /// The slider its two halves move on, and its oil.
    joint: JointId,
    cylinder: Handle<Cylinder>,
    /// The travel its resistance was last worked out at, m, and the resistance.
    checked: Option<(f64, Newtons)>,
    fold: Option<Fold>,
}

impl RodColumn {
    /// The rod of `cylinder`, whose halves move on the slider `joint`; `shut` is the column it is with its rod all the
    /// way in, its rod's length that from the gland to its eye there.
    #[must_use]
    pub const fn new(shut: Stepped, joint: JointId, cylinder: Handle<Cylinder>) -> Self {
        Self { column: shut, joint, cylinder, checked: None, fold: None }
    }

    /// The column it is at `travel`.
    fn at(&self, travel: f64) -> Stepped {
        let [barrel, rod] = self.column.lengths;
        Stepped { lengths: [barrel, rod + Meters::new(travel.max(0.0))], ..self.column }
    }

    /// What it carries at the reach it was last checked at: before the first, nothing is known of it.
    #[must_use]
    pub fn resistance(&self) -> Option<Newtons> {
        self.checked.map(|(_, held)| held)
    }

    /// Whether it has buckled.
    #[must_use]
    pub const fn is_buckled(&self) -> bool {
        self.fold.is_some()
    }

    /// After a step of the world and its oil: checks the push against what the rod carries, and once it has buckled, has
    /// the slider carry what its fold still does. Returns whether it buckled now.
    pub fn step(&mut self, net: &mut Network<f64>, world: &mut World) -> bool {
        let Some(JointMotion::Sliding { travel, .. }) = world.joint_motion(self.joint) else { return false };
        let travel = travel.value();
        if let Some(fold) = self.fold {
            let left = self.at(fold.travel).after(Meters::new(fold.travel - travel), fold.held);
            self.carry(world, left);
            return false;
        }
        let Some(cylinder) = net.get_mut(self.cylinder) else { return false };
        let push = cylinder.force();
        let reach = self.at(travel).lengths[1].value();
        let held = match self.checked {
            Some((was, held)) if (travel - was).abs() <= MOVED * reach => held,
            _ => {
                let held = self.at(travel).resistance();
                self.checked = Some((travel, held));
                held
            }
        };
        if push <= held {
            return false;
        }
        cylinder.seize();
        self.fold = Some(Fold { held, travel });
        self.carry(world, held);
        true
    }

    /// Has the slider carry `most` and no more, either way.
    fn carry(&self, world: &mut World, most: Newtons) {
        world.set_joint_friction(self.joint, JointFriction { force: most, ..JointFriction::default() });
    }
}
