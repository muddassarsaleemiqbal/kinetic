//! A rider seen from afar: one body on legs that stands on the same deck ([`kn_couple_person::afar`], decisions §1622).

use kn_couple_person::afar::{Afar, Footing};
use kn_math::DVec3;
use kn_person::balance::fall::State;
use kn_person::body::Segment;
use kn_physics::World;

use super::super::site::Seen;
use super::{DECK_SIZE, Deck, Rider, SiteError};

/// How fast they go back to where they stood, 1/s: a step's length in about a second (estimate).
const RETURNS: f64 = 2.0;

impl Deck {
    /// The deck's top under `at`, and how it moves there; none where the deck is gone.
    fn under(&self, world: &World, at: DVec3) -> Option<(f64, DVec3)> {
        let (pose, (v, w)) = (world.pose(self.body)?, world.velocity(self.body)?);
        let up = pose.rotation * DVec3::Y;
        let middle = pose.position + up * (0.5 * DECK_SIZE.y);
        let off = (at - middle).with_y(0.0);
        let height = middle.y - off.dot(up) / up.y;
        Some((height, v + w.cross(at.with_y(height) - pose.position)))
    }
}

impl Rider {
    /// Whether they stand, which is done as well from afar.
    pub(crate) fn may_go_afar(&self) -> bool {
        self.fallen.is_none() && self.person.fall_state() == State::Standing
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

    /// Makes one body of them, their hands off the rail.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub(crate) fn put_afar(&mut self, world: &mut World) -> Result<(), SiteError> {
        self.afar = Some(Afar::of(world, &self.person, None, self.group).map_err(|_| SiteError)?);
        if let Some(rail) = &mut self.rail {
            rail.let_go(world);
        }
        Ok(())
    }

    /// Makes them whole again where they stand, going with the deck.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub(crate) fn make_whole(&mut self, world: &mut World) -> Result<(), SiteError> {
        let Some(afar) = self.afar.take() else { return Ok(()) };
        let top = afar.centre(world).and_then(|(at, _)| self.deck.under(world, at)).map_or(0.0, |u| u.0);
        let ground = move |_: f64, _: f64| top;
        self.person =
            afar.made_whole(world, self.person.layout().clone(), &ground, self.group).map_err(|_| SiteError)?;
        Ok(())
    }

    /// Has them stand on for the next step.
    pub(super) fn stand_afar(&mut self, world: &mut World) {
        let Some((at, _)) = self.afar.and_then(|a| a.centre(world)) else { return };
        let (Some((height, moves)), Some(deck)) = (self.deck.under(world, at), world.pose(self.deck.body)) else {
            return;
        };
        let to = deck.position + self.spot;
        let back = ((to - at).with_y(0.0) * RETURNS).clamp_length_max(0.5);
        let on = Footing { height, moves, on: Some(self.deck.body), grip: super::PAIR };
        if let Some(afar) = &mut self.afar {
            afar.go(world, (back, self.facing), &on);
        }
    }

    /// Them as they are seen.
    pub(crate) fn seen(&self, world: &World) -> Option<Seen> {
        let Some(afar) = self.afar else { return Seen::whole(world, &self.person) };
        let (height, _) = self.deck.under(world, afar.centre(world)?.0)?;
        Some(Seen::afar(afar.body(), afar.figure(world, self.person.layout(), height, false)?))
    }
}
