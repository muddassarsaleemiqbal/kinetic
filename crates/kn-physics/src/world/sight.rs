//! What stands between two points (#147): the first body a hand, or whatever goes from one to the other, would meet.

use kn_body::Place;
use kn_contact::probe::Face;
use kn_math::DVec3;
use kn_units::Meters;

use super::{BodyId, World};

impl World {
    /// The first body that a ball of `radius` going straight from `from` to `to` (world) meets, of those `mover`
    /// collides with and that are not in `except`, and the share of the way it meets it at. A body the way starts in
    /// is passed over. `None` with nothing between, or for a `mover` not in this world.
    ///
    /// Every body is looked at, most by their distance from the way alone: for a question asked now and then, not of
    /// every body every step.
    #[must_use]
    pub fn first_between(
        &self,
        mover: BodyId,
        (from, to): (DVec3, DVec3),
        radius: Meters,
        except: &[BodyId],
    ) -> Option<(BodyId, f64)> {
        let mover = self.at(mover);
        self.bodies.get(mover)?;
        let except: Vec<usize> = except.iter().map(|&b| self.at(b)).collect();
        let mut first: Option<(usize, f64)> = None;
        for (i, body) in self.bodies.iter().enumerate() {
            if i == mover || matches!(body.place, Place::Removed) || except.contains(&i) {
                continue;
            }
            let Some(share) = kn_contact::probe::struck(body, self.pose_of(i), (from, to), radius.value()) else {
                continue;
            };
            if first.is_none_or(|(_, s)| share < s) && self.collidable((mover.min(i), mover.max(i))) {
                first = Some((i, share));
            }
        }
        first.map(|(i, share)| (self.body_id(i), share))
    }

    /// A body's surface as it stands now ([`Face::met`]), whatever it collides with; `None` for a body not in this world.
    #[must_use]
    pub fn face(&self, body: BodyId) -> Option<Face> {
        let bi = self.at(body);
        let entry = self.bodies.get(bi).filter(|b| !matches!(b.place, Place::Removed))?;
        Some(Face::of(entry, self.pose_of(bi)))
    }
}
