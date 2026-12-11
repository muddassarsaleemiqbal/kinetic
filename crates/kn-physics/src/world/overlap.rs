//! A scene's check before its first step: the deepest overlap between bodies that collide.

use kn_units::Meters;

use super::World;
use crate::BodyId;

impl World {
    /// The deepest overlap between two bodies that collide, at their poses now, found by the step's own detection
    /// (the broad phase's pairs, the narrow phase's points), and how deep it is; `None` if nothing overlaps. Meant
    /// for a scene just built, before its first step: a body placed inside another is thrown out at the solver's
    /// push speed and then rests against it, energy and contacts a real machine does not have (scene A's tag weights
    /// started 0.12 m inside its tyres: the round 11b review, finding 2). The world's kept contacts are untouched.
    pub fn deepest_overlap(&mut self) -> Option<(BodyId, BodyId, Meters)> {
        let pairs = self.broad_phase();
        let (mut found, mut spare) = (kn_contact::ContactSet::default(), kn_contact::ContactSet::default());
        let dt = self.settings.step.value();
        kn_contact::narrow_phase(&mut found, &mut spare, &pairs, &self.now, &self.bodies, dt);
        let mut deepest: Option<(BodyId, BodyId, f64)> = None;
        for pair in found.pairs() {
            let (Some(pa), Some(pb)) = (self.now(pair.a).pose, self.now(pair.b).pose) else { continue };
            for p in found.points_of(pair) {
                let (ra, rb) = p.arms(pa.rotation, pb.rotation);
                let depth = -((pb.position + rb) - (pa.position + ra)).dot(p.normal);
                if depth > 0.0 && deepest.is_none_or(|(_, _, d)| depth > d) {
                    deepest = Some((BodyId(pair.a), BodyId(pair.b), depth));
                }
            }
        }
        deepest.map(|(a, b, d)| (a, b, Meters::new(d)))
    }
}
