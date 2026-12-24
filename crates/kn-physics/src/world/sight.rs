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
    /// Every body is looked at, nearly all by a ball about it alone, found once a step for all who ask (`asked.rs`).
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
        self.each_body_along((from, to), radius.value(), |i| {
            let Some(body) = self.bodies.get(i) else { return };
            if i == mover || matches!(body.place, Place::Removed) || except.contains(&i) {
                return;
            }
            let Some(share) = kn_contact::probe::struck(body, self.pose_of(i), (from, to), radius.value()) else {
                return;
            };
            if first.is_none_or(|(_, s)| share < s) && self.collidable((mover.min(i), mover.max(i))) {
                first = Some((i, share));
            }
        });
        first.map(|(i, share)| (self.body_id(i), share))
    }

    /// The first body that a straight rod on `mover`, given by its two ends (world), meets as it sweeps from lying at
    /// `from` to lying at `to`: a rotor's blade over a step (`air-water-aero.md` §4.1). Of the bodies `mover` collides
    /// with and that are not in `except`; the share of the sweep done and the point (world) with it. `None` if it passes
    /// clear.
    #[must_use]
    pub fn first_swept(
        &self,
        mover: BodyId,
        from: [DVec3; 2],
        to: [DVec3; 2],
        except: &[BodyId],
    ) -> Option<(BodyId, f64, DVec3)> {
        let mover = self.at(mover);
        self.bodies.get(mover)?;
        let mut first: Option<(usize, f64, DVec3)> = None;
        for (i, body) in self.bodies.iter().enumerate() {
            if i == mover || matches!(body.place, Place::Removed) || except.contains(&self.body_id(i)) {
                continue;
            }
            let Some((share, at)) = kn_contact::probe::swept(body, self.pose_of(i), from, to) else { continue };
            if first.is_none_or(|(_, s, _)| share < s) && self.collidable((mover.min(i), mover.max(i))) {
                first = Some((i, share, at));
            }
        }
        first.map(|(i, share, at)| (self.body_id(i), share, at))
    }

    /// A body's surface as it stands now ([`Face::met`]), whatever it collides with; `None` for a body not in this world.
    #[must_use]
    pub fn face(&self, body: BodyId) -> Option<Face> {
        let bi = self.at(body);
        let entry = self.bodies.get(bi).filter(|b| !matches!(b.place, Place::Removed))?;
        Some(Face::of(entry, self.pose_of(bi)))
    }
}
