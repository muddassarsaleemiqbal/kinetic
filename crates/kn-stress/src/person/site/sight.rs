//! Who on a site has a full body and who is one body seen from afar, by where the observer is (decisions §1622).

use kn_couple_person::Person;
use kn_math::DVec3;
use kn_person::body::Segment;
use kn_person::crowd::LodPolicy;
use kn_physics::{BodyId, Pose, Shape, World};

use super::{Observer, Party, Site};

/// Who is whole in a scene as it is played: the nearest twelve within 25 m, 5 m of leeway either way: twice the design's six
/// (`person-body-balance.md` §5).
pub const PLAYED: LodPolicy = LodPolicy { full_count: 12, ..LodPolicy::DESIGN };
/// Steps between two looks at who is near: 30 a second, the crowd's own.
const LOOKS: u64 = 8;
/// The most that are made whole at a look, and that go afar, but for those somebody pushes: so that no frame has many.
const AT_ONCE: usize = 1;

/// How somebody is seen, whole or not.
#[derive(Clone, Debug)]
pub struct Seen {
    /// Whether they are one body, seen from afar.
    pub afar: bool,
    /// What the world holds of them, which is not to be drawn where their segments are.
    pub bodies: Vec<BodyId>,
    /// Each segment's shape.
    pub shapes: [Shape; 15],
    /// Where each segment is.
    pub poses: [Pose; 15],
}

impl Party {
    /// Has the walkers and the riders far from `observer` be one body each from now on, by `policy`; at once. The crowd's levels stay
    /// reckoned from its own ([`Party::set_crowd`]).
    pub fn see_by(&mut self, world: &mut World, policy: LodPolicy, observer: Observer) {
        self.policy = Some((policy, observer));
        self.sort_by_sight(world, usize::MAX);
    }

    /// Before a step: whoever has been pushed is whole again, and now and then the nearest are and the others are not.
    pub(super) fn look_round(&mut self, world: &mut World) {
        if self.policy.is_none() {
            return;
        }
        // One whose body the world refuses goes on as they are.
        for (w, _) in self.walkers.iter_mut().filter(|(w, _)| w.is_shoved()) {
            let _ = w.make_whole(world);
        }
        for (r, _) in self.riders.iter_mut().filter(|(r, _)| r.is_shoved()) {
            let _ = r.make_whole(world);
        }
        if self.steps.is_multiple_of(LOOKS) {
            self.sort_by_sight(world, AT_ONCE);
        }
    }

    /// Makes the nearest whole and the others one body, `most` of each at once, the nearest first and the farthest first.
    fn sort_by_sight(&mut self, world: &mut World, most: usize) {
        let Some((policy, observer)) = self.policy else { return };
        let from = observer.at(crate::time_of(self.steps, crate::DT_COUPLED));
        let walkers = self.walkers.iter().map(|(w, _)| (w.place(world), w.is_afar()));
        let riders = self.riders.iter().map(|(r, _)| (r.place(world), r.is_afar()));
        let mut all: Vec<(f64, usize, bool)> = walkers
            .chain(riders)
            .enumerate()
            .filter_map(|(k, (at, afar))| {
                let off = (at? - from).with_y(0.0).length();
                // Whoever is whole counts as so much nearer: nobody goes back and forth at the edge.
                Some((if afar { off + policy.hysteresis } else { off - policy.hysteresis }, k, afar))
            })
            .collect();
        all.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let near = all.iter().take(policy.full_count).take_while(|(off, ..)| *off < policy.full).count();
        let (near, far) = all.split_at(near);
        for (_, k, _) in near.iter().filter(|(.., afar)| *afar).take(most) {
            let _ = match self.walkers.get_mut(*k) {
                Some((w, _)) => w.make_whole(world),
                None => self.riders.get_mut(k - self.walkers.len()).map_or(Ok(()), |(r, _)| r.make_whole(world)),
            };
        }
        let mut left = most;
        for (_, k, _) in far.iter().rev().filter(|(.., afar)| !*afar) {
            if left == 0 {
                break;
            }
            let went = match self.walkers.get_mut(*k) {
                Some((w, _)) => w.may_go_afar() && w.put_afar(world).is_ok(),
                None => {
                    let rider = self.riders.get_mut(k - self.walkers.len());
                    rider.is_some_and(|(r, _)| r.may_go_afar() && r.put_afar(world).is_ok())
                }
            };
            left -= usize::from(went);
        }
    }

    /// How many are whole, and how many one body seen from afar, of the workers and the riders.
    #[must_use]
    pub fn by_sight(&self) -> [usize; 2] {
        let walkers = self.walkers.iter().filter(|(w, _)| w.is_afar()).count();
        let afar = walkers + self.riders.iter().filter(|(r, _)| r.is_afar()).count();
        [self.walkers.len() + self.riders.len() - afar, afar]
    }
}

impl Site {
    /// [`Party::see_by`] on this site.
    pub fn see_by(&mut self, policy: LodPolicy, observer: Observer) {
        self.party.see_by(&mut self.world, policy, observer);
    }

    /// Has the walkers and riders of a scene as it is played be seen from `at` from now on: who is near then is whole within a second or so.
    pub fn watch_from(&mut self, at: DVec3) {
        if let Some((_, observer)) = &mut self.party.policy {
            *observer = Observer::At(at);
        }
    }

    /// The walkers, then the riders, as they are seen, where some are one body: none for who is not there.
    #[must_use]
    pub fn seen(&self) -> Vec<Option<Seen>> {
        if self.party.policy.is_none() {
            return Vec::new();
        }
        let walkers = self.party.walkers.iter().map(|(w, _)| w.seen(&self.world));
        walkers.chain(self.party.riders.iter().map(|(r, _)| r.seen(&self.world))).collect()
    }
}

impl Seen {
    /// Somebody whole, of `person`'s segments.
    pub(crate) fn whole(world: &World, person: &Person) -> Option<Self> {
        let mut poses = [Pose::at(DVec3::ZERO); 15];
        let mut bodies = Vec::with_capacity(16);
        for (slot, segment) in poses.iter_mut().zip(Segment::ALL) {
            let body = person.body(segment)?;
            *slot = world.pose(body)?;
            bodies.push(body);
        }
        Some(Self { afar: false, bodies, shapes: person.layout().segments.map(|s| s.shape), poses })
    }

    /// Somebody who is the one `body` there, seen as `figure`.
    pub(crate) fn afar(body: BodyId, figure: [(Shape, Pose); 15]) -> Self {
        Self { afar: true, bodies: vec![body], shapes: figure.map(|f| f.0), poses: figure.map(|f| f.1) }
    }
}

#[cfg(test)]
mod tests {
    use kn_couple_person::afar::Fade;
    use kn_math::DVec3;
    use kn_physics::Pose;

    use super::Seen;
    use crate::person::PersonKind;

    /// Where the centre of mass of all that is seen of somebody is, over the ground.
    fn centre(s: &Seen) -> DVec3 {
        let masses = s.shapes.map(|s| s.volume().value());
        let sum = s.poses.iter().zip(masses).map(|(p, m)| p.position * m).sum::<DVec3>();
        (sum / masses.iter().sum::<f64>()).with_y(0.0)
    }

    /// The site with somebody walking across its lanes, one a second: the nearest twelve are whole within a second of her coming near, the others one
    /// body each. Both walk their laps, and who changes stays where they were: their centre goes on as they walk, and as they are drawn, over a
    /// third of a second, no limb leaps.
    #[test]
    fn the_nearest_are_whole_and_the_others_walk_their_laps() {
        let mut site = PersonKind::SitePlayed.build(1).unwrap();
        assert_eq!(site.by_sight(), [12, 88]);
        let (mut changes, mut moved, mut leaps, mut drawn) = (0, 0.0_f64, 0.0_f64, 0.0_f64);
        let mut last = site.seen();
        for second in 0..24 {
            site.watch_from(DVec3::new(5.0, 0.0, 150.0 + 2.2 * f64::from(second)));
            for _ in 0..60 {
                let laps: Vec<_> = site.walkers().map(|w| w.laps).collect();
                let _ = site.frame();
                let now = site.seen();
                for ((was, is), (w, laps)) in last.iter().zip(&now).zip(site.walkers().zip(laps)) {
                    let (Some(was), Some(is)) = (was, is) else { continue };
                    if was.afar == is.afar || w.laps != laps {
                        continue;
                    }
                    changes += 1;
                    let far = (centre(is) - centre(was)).length();
                    moved = moved.max(far);
                    let most = |a: &[Pose; 15], b: &[Pose; 15]| {
                        a.iter().zip(b).map(|(a, b)| (a.position - b.position).length()).fold(0.0, f64::max)
                    };
                    leaps = leaps.max(most(&was.poses, &is.poses));
                    let seen = Fade::between(&was.poses, &is.poses).unwrap().on(1.0 / 60.0, &is.poses).unwrap();
                    drawn = drawn.max(most(&was.poses, &seen));
                }
                last = now;
            }
            assert!(site.by_sight()[0] >= 12, "{:?}", site.by_sight());
        }
        let laps = |afar: bool| site.walkers().filter(|w| w.is_afar() == afar).map(|w| w.laps).sum::<u32>();
        eprintln!(
            "{changes} changes, centres {moved} m, limbs {leaps} m, drawn {drawn} m; laps {}, {}",
            laps(true),
            laps(false)
        );
        assert!(changes > 20, "{changes}");
        assert!(moved < 0.03, "{moved} m at a change, 0.023 in a frame of walking");
        assert!(drawn < 0.005, "{drawn} m seen of {leaps} at a change");
        let slow: Vec<_> = site.walkers().filter(|w| w.laps == 0).map(|w| (w.lane.kind, w.falls)).collect();
        assert!(slow.len() <= 10, "{slow:?}");
        assert!(site.finite());
    }
}
