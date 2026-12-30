//! A worker seen from afar: one body on legs that walks the same laps ([`kn_couple_person::afar`], decisions §1622).

use kn_couple_person::afar::{Afar, Footing, LOOKS};
use kn_math::DVec3;
use kn_person::balance::fall::State;
use kn_person::body::Segment;
use kn_person::motion::gait::Ground;
use kn_physics::World;

use super::super::lane::LaneKind;
use super::super::site::Seen;
use super::{Phase, SiteError, Under, WAIT, Walker, steps};

/// How well boots grip a lane that says nothing else: a dry floor.
const GRIPS: f64 = 0.7;

impl Walker {
    /// Whether what they do now is done as well from afar: standing or walking on ground that needs no hands, and not falling.
    pub(crate) fn may_go_afar(&self) -> bool {
        let lane = &self.lane;
        matches!(self.phase, Phase::Waiting(_) | Phase::Walking(_) | Phase::Stopping(_))
            && lane.water().is_none()
            && lane.edge().is_none()
            && lane.ice().is_none()
            && !self.pinned
            && self.person.fall_state() == State::Standing
    }

    /// Whether they are one body now, seen from afar.
    #[must_use]
    pub const fn is_afar(&self) -> bool {
        self.afar.is_some()
    }

    /// Whether somebody has pushed them while they were one body.
    pub(crate) fn is_shoved(&self) -> bool {
        self.afar.is_some_and(|a| a.is_shoved())
    }

    /// Where they are.
    pub(crate) fn place(&self, world: &World) -> Option<DVec3> {
        let whole = || self.person.body(Segment::Pelvis).and_then(|b| world.pose(b)).map(|p| p.position);
        self.afar.map_or_else(whole, |a| Some(a.centre(world)?.0))
    }

    /// Makes one body of them.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub(crate) fn put_afar(&mut self, world: &mut World) -> Result<(), SiteError> {
        let crate_ = self.carried.map(|c| c.body);
        self.afar = Some(Afar::of(world, &self.person, crate_, self.group).map_err(|_| SiteError)?);
        self.carried = None;
        Ok(())
    }

    /// Makes them whole again, where they are and going as they go, with their crate in their hands.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub(crate) fn make_whole(&mut self, world: &mut World) -> Result<(), SiteError> {
        let Some(afar) = self.afar.take() else { return Ok(()) };
        let under = Under { lane: &self.lane, mire: self.mire.as_ref() };
        let velocity = afar.centre(world).map_or(DVec3::ZERO, |c| c.1);
        self.person =
            afar.made_whole(world, self.person.layout().clone(), &under, self.group).map_err(|_| SiteError)?;
        if self.lane.kind == LaneKind::Carrying {
            self.take_crate(world)?;
            if let Some(body) = self.carried.map(|c| c.body)
                && let Some(pose) = world.pose(body)
            {
                let _ = world.teleport(body, pose, velocity, DVec3::ZERO);
            }
        }
        Ok(())
    }

    /// Has them walk on for the next step.
    pub(super) fn go_afar(&mut self, world: &mut World) {
        let Some((at, v)) = self.afar.and_then(|a| a.centre(world)) else { return };
        let under = Under { lane: &self.lane, mire: self.mire.as_ref() };
        let x = at.x + LOOKS * v.x;
        let grip = under.grip(at.x, at.z).unwrap_or(GRIPS);
        let on = Footing { height: under.height(x, at.z), moves: DVec3::ZERO, on: None, grip };
        let speed = if matches!(self.phase, Phase::Walking(_)) { self.pace().value() } else { 0.0 };
        // Back to the lane's middle.
        let aside = (self.lane.z - at.z).clamp(-0.2, 0.2);
        if let Some(afar) = &mut self.afar {
            afar.go(world, (DVec3::new(speed, 0.0, aside), DVec3::X), &on);
        }
    }

    /// Moves the lap on after a step, as a whole one's goes.
    pub(super) fn advance_afar(&mut self, world: &mut World) {
        let Some((at, v)) = self.afar.and_then(|a| a.centre(world)) else { return };
        let end = self.lane.start + self.lane.run();
        self.phase = match self.phase {
            Phase::Waiting(0) => Phase::Walking(0),
            Phase::Waiting(n) => Phase::Waiting(n - 1),
            Phase::Walking(_) if at.x >= end => Phase::Stopping(0),
            Phase::Walking(n) if n >= steps(self.lane.run() / self.pace().value().max(0.1) + 8.0) => Phase::Stopping(0),
            Phase::Stopping(_) if v.length() < 0.1 => {
                self.laps += u32::from(at.x >= end - 0.5);
                let [start, here] = [self.lane.start, at.x].map(|x| self.lane.height_at(x));
                let shift = DVec3::new(self.lane.start - at.x, start - here, self.lane.z - at.z);
                if let Some(afar) = &mut self.afar {
                    afar.put(world, shift);
                }
                Phase::Waiting(WAIT)
            }
            Phase::Walking(n) => Phase::Walking(n + 1),
            Phase::Stopping(n) => Phase::Stopping(n + 1),
            other => other,
        };
    }

    /// Them as they are seen.
    pub(crate) fn seen(&self, world: &World) -> Option<Seen> {
        let Some(afar) = self.afar else { return Seen::whole(world, &self.person) };
        let (at, _) = afar.centre(world)?;
        let under = Under { lane: &self.lane, mire: self.mire.as_ref() };
        let carry = self.lane.kind == LaneKind::Carrying;
        Some(Seen::afar(afar.body(), afar.figure(world, self.person.layout(), under.height(at.x, at.z), carry)?))
    }
}
