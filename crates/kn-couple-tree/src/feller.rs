//! A standing tree sawn off its stump, step by step (`world-buildings-vegetation.md` §2.4).
//!
//! While it stands it is as it was planted, and the cut in it is `kn_tree::Felling`'s. Once its hinge gives, or its stem splits, it goes on as a body.

use kn_math::{DVec3, det};
use kn_physics::World;
use kn_tree::{Bite, Felling, Goes, Saw, Wedge};
use kn_units::{Joules, Meters, MetersPerSecond, Newtons, Radians};

use crate::raise::turned;
use crate::split::Splits;
use crate::tree::{How, Tree};

/// The shortest split that takes the tree off its hinge, m: a shorter one only pulls some fibre.
const SHORT: f64 = 0.3;

/// What is done to it in a step.
#[derive(Clone, Copy, Debug)]
pub enum Work<'a> {
    /// The back cut goes on.
    Saws(&'a Saw),
    /// A wedge in it is struck.
    Strikes(&'a Wedge, Joules),
    /// The strap at its back is cut.
    Releases,
    /// Nothing.
    Rests,
}

/// A tree being felled.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Feller {
    /// Its cut.
    pub felling: Felling,
    /// Which way it is to go (world), level.
    pub way: DVec3,
    /// What the saw last met.
    pub met: Bite,
}

impl Feller {
    /// Notches `tree` `notch` deep `up` over its foot towards `fall`, and leaves a `strap` at its back until last. None where `fall` points nowhere or `tree` is down.
    #[must_use]
    pub fn new(tree: &Tree, up: Meters, fall: DVec3, [notch, strap]: [Meters; 2]) -> Option<Self> {
        let way = DVec3::new(fall.x, 0.0, fall.z).normalize_or_zero();
        if way == DVec3::ZERO || tree.down().is_some() {
            return None;
        }
        let stands = turned(tree.anchorage.set) * DVec3::Y;
        let lean = Radians::new(det::atan2(stands.dot(way), stands.y));
        let met = Bite { closed: Meters::new(0.0), grip: Newtons::new(0.0), rate: MetersPerSecond::new(0.0) };
        Some(Self { felling: Felling::new(tree.planted.stem, up, lean, [notch, strap]), way, met })
    }

    /// Before a step of the world, `work` is done on `tree`, the one it was made for. How it went, in the step it goes.
    pub fn before(&mut self, world: &mut World, tree: &mut Tree, work: Work<'_>) -> Option<How> {
        if tree.down().is_some() {
            return None;
        }
        match work {
            Work::Saws(saw) => self.met = self.felling.saws(saw, world.settings().step),
            Work::Strikes(wedge, blow) => {
                let _ = self.felling.strikes(wedge, blow);
            }
            Work::Releases => self.felling.releases(),
            Work::Rests => {}
        }
        let up = self.felling.up;
        let over = [self.felling.ahead().value(), self.felling.turned().value()];
        let gone = match self.felling.goes() {
            Goes::Stands => return None,
            Goes::Splits(far) if far.value() >= SHORT => {
                let split = Splits::new(&self.felling, far, self.way);
                let ahead = split.ahead(&tree.planted.stem, up);
                tree.goes_over(world, up, self.way, [ahead, 0.0], Some(&split))
            }
            // Torn off its hinge it turns over the back of its stump.
            Goes::Back => {
                let back = 0.5 * self.felling.kerf.thick.value();
                tree.goes_over(world, up, -self.way, [back, 0.0], None)
            }
            Goes::Falls | Goes::Splits(_) => tree.goes_over(world, up, self.way, over, None),
        };
        if gone { tree.down().map(|d| d.how) } else { None }
    }
}
