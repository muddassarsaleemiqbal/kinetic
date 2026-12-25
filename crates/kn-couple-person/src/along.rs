//! Where a person means to put their feet goes on with what they stand on (`docs/decisions.md` §1509).
//!
//! A step, a walk and a rise lay out places in the world: where a foot left the ground and where it comes down, the hands as
//! planted, the way the centre of mass is to go. On a boat, a train or a truck's bed they are places on the deck, and by the
//! time the foot comes down the deck has gone on. So once a step of the world all of them are moved as the ground under the
//! feet has moved since: along with it, and round with its turning about the upright.

use kn_math::DVec3;
use kn_person_balance::fall::State;
use kn_physics::World;

use crate::lunge::Lunge;
use crate::rig::Person;
use crate::step::{Gait, Swing, flat};

/// After how many steps of the world with no posture asked for what was laid out is left where it is (estimate: they were
/// doing something else).
const AWAY: u64 = 10;

/// How the ground under the feet has moved.
#[derive(Clone, Copy, Debug)]
struct Moved {
    /// The middle between the ankles, world, and how far the ground there has gone, m, and turned about the upright, rad.
    about: DVec3,
    by: DVec3,
    turned: f64,
}

impl Moved {
    /// Where the point of the ground, or over it, that was at `p` is.
    fn on(&self, p: DVec3) -> DVec3 {
        p + self.by + DVec3::Y.cross(p - self.about) * self.turned
    }

    /// The same of a point on the ground plane.
    fn on_plane(&self, p: DVec3) -> DVec3 {
        flat(self.on(p))
    }

    fn swing(&self, sw: Swing) -> Swing {
        Swing {
            from: self.on(sw.from),
            ground: sw.ground + self.by.y,
            stands: self.on_plane(sw.stands),
            predicted: self.on_plane(sw.predicted),
            plan: sw.plan.map(|p| p.moved(|at| self.on(at), self.by.y)),
            ..sw
        }
    }

    fn lunge(&self, l: Lunge) -> Lunge {
        Lunge {
            foot: self.on(l.foot),
            from: self.on(l.from),
            rear: self.on(l.rear),
            at: self.on(l.at),
            path: l.path.map(|p| p.moved(|at| self.on(at), self.by.y)),
            wrists: l.wrists.map(|w| w.map(|w| self.on(w))),
            place: l.place.map(|p| self.on(p)),
            ..l
        }
    }
}

impl Person {
    /// Takes what the person has laid out along with the ground under their feet, as far as it has gone since the last step of
    /// the world; asked again in the same step, no farther.
    pub(crate) fn goes_along(&mut self, world: &World) {
        let since = self.support.along.replace(world.steps()).map_or(0, |last| world.steps().saturating_sub(last));
        if since == 0 || since > AWAY {
            return;
        }
        let dt = world.settings().step.value();
        let under = self.under_the_ankles(world).map(|(_, v, w)| (v, w.y));
        // In a run's flight, and a hop's, the ground they left goes on as it did; one who lies on it need not lie on their feet.
        let left = || match self.fall_state() {
            State::Lying { .. } | State::GettingUp(_) => Some(self.borne_along(world)),
            _ => self.run.map(|r| r.over).or_else(|| Some(self.support.carries_on(dt)?.1)),
        };
        let Some((v, turns)) = under.or_else(|| Some((left()?, 0.0))) else { return };
        if v == DVec3::ZERO && turns == 0.0 {
            return;
        }
        let time = core::iter::repeat_n(dt, usize::try_from(since).unwrap_or(0)).sum::<f64>();
        let moved = Moved { about: self.ankles(world).unwrap_or(DVec3::ZERO), by: v * time, turned: turns * time };
        self.gait = match self.gait {
            Gait::Swinging(sw) => Gait::Swinging(moved.swing(sw)),
            Gait::Lunging(l) => Gait::Lunging(moved.lunge(l)),
            other => other,
        };
        self.senses.go_along(|at| moved.on(at), moved.by.y);
        self.run = self.run.map(|r| r.moved(|at| moved.on(at), moved.by.y));
        if let Some(w) = self.walk.as_mut() {
            w.next = w.next.map(|p| p.moved(|at| moved.on(at), moved.by.y));
            w.placed = w.placed.map(|p| moved.on_plane(p));
            w.line = w.line.map(|l| l.moved(|at| moved.on_plane(at)));
        }
        if let Some(l) = self.landing.as_mut() {
            (l.predicted, l.ankle, l.capture) =
                (moved.on_plane(l.predicted), moved.on_plane(l.ankle), moved.on_plane(l.capture));
        }
    }
}
