//! A person scene saved part way through and read back into one never stepped goes on bit for bit (`person.md` §6.7):
//! its world's own save, and the people, their tasks, the near bodies and the crowd, all plain data written whole.

use kn_person::PersonId;
use kn_person::crowd::LodPolicy;
use kn_physics::World;

use super::heated::Heated;
use super::{Observer, Party, Site};
use crate::person::live::{Live, Saved};
use crate::person::slopes::Sloper;
use crate::person::tools::Tools;
use crate::person::{Athletes, Gale, PersonKind};
use crate::save::part::{read, write};
use crate::save::{RoundTrip, Whole, go_on};

impl Party {
    /// The party's save: the people, their tasks, the near bodies and the crowd.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let tasks = (
            &self.walkers,
            (&self.decks, &self.trams),
            &self.riders,
            &self.cabs,
            &self.drivers,
            &self.climbers,
            &self.pushers,
        );
        let heated = self.heated.as_ref().map(Heated::save).transpose()?;
        let live = (self.live.as_ref().map(Live::save).transpose()?, &self.doorman, &self.shafts);
        let tools = self.tools.as_ref().map(Tools::save).transpose()?;
        let kept = (
            (&self.climate, &self.rained),
            (&self.push, self.unbuckles, &self.pinned),
            &self.near,
            &self.observer,
            &self.changes,
            self.changed,
            self.steps,
        );
        let rest = ((self.gale, self.policy), self.storm, tools, &self.slopers, &self.athletes);
        write(&(&self.people, tasks, kept, heated, live, rest), "the people")
    }

    /// Reads [`Party::save`]'s bytes back, over any party: nothing of this one is left.
    ///
    /// # Errors
    ///
    /// Bytes that are not a party's save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        type Parts = (
            Option<Vec<u8>>,
            Option<Saved>,
            ((Gale, Option<(LodPolicy, Observer)>), bool, Option<Vec<u8>>, Vec<(Sloper, PersonId)>, Option<Athletes>),
        );
        let (people, tasks, kept, heated, (live, doorman, shafts), rest) = read(bytes, "the people")?;
        let (heated, live, ((gale, policy), storm, tools, slopers, athletes)): Parts = (heated, live, rest);
        (self.gale, self.policy, self.storm, self.slopers, self.athletes) = (gale, policy, storm, slopers, athletes);
        self.tools = tools.as_deref().map(Tools::load).transpose()?;
        self.shafts = shafts;
        self.live = live.as_ref().map(Live::load).transpose()?;
        self.doorman = doorman;
        self.heated = heated.as_deref().map(Heated::load).transpose()?;
        self.people = people;
        (self.walkers, (self.decks, self.trams), self.riders, self.cabs, self.drivers, self.climbers, self.pushers) =
            tasks;
        (
            (self.climate, self.rained),
            (self.push, self.unbuckles, self.pinned),
            self.near,
            self.observer,
            self.changes,
            self.changed,
            self.steps,
        ) = kept;
        Ok(())
    }
}

impl Site {
    /// The site's save: its world's and its people's ([`Party::save`]).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving the world: {e}"))?;
        write(&(world, self.party.save()?), "the site")
    }

    /// Reads [`Site::save`]'s bytes back, over any site: nothing of this one is left.
    ///
    /// # Errors
    ///
    /// Bytes that are not a site's save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, party): (Vec<u8>, Vec<u8>) = read(bytes, "the site")?;
        self.world = World::restore(&world).map_err(|e| format!("reading the world: {e}"))?;
        self.party.load(&party)
    }
}

impl Whole for Site {
    fn frame(&mut self) {
        let _ = Self::frame(self);
    }

    fn hash(&self) -> u64 {
        Self::hash(self)
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        Self::save(self)
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        Self::load(self, bytes)
    }
}

/// [`crate::save::go_on`] for `kind` at `scale`: saved after `before` frames and run `after` more; `None` for a scene
/// that cannot be built.
#[must_use]
pub fn round_trip(kind: PersonKind, scale: u32, before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    let (a, b) = (kind.build(scale).ok()?, kind.build(scale).ok()?);
    Some(go_on(a, b, before, after).map_err(|e| format!("{}: {e}", kind.name())))
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_person::crowd::routes::scatter;
    use kn_person::crowd::{Crowd, LodPolicy, Route};

    use crate::person::{
        Cab, Climber, Deck, Doorman, Driver, Lane, LaneKind, Live, Motion, Observer, Rider, Site, Walker,
    };
    use crate::save::go_on;

    /// One at each task on one site, 20 m apart: a worker carrying a crate, a rider on a braking truck bed, a cab and
    /// its operator, a driver at a seat, a climber, and ten crowd people about the camera, one of them in a full body
    /// and some reduced.
    fn one_of_each() -> Site {
        let mut site = Site::new();
        let route = Route::new(&[DVec3::new(-20.0, 0.0, 200.0), DVec3::new(20.0, 0.0, 200.0)]).unwrap();
        let routes = vec![route];
        let plans = scatter(7, 10, &routes);
        let policy = LodPolicy { full_count: 1, ..LodPolicy::DESIGN };
        site.set_crowd(Crowd::new(routes, &plans, policy), Observer::At(DVec3::Z * 200.0));
        let lane = |kind, z| Lane { kind, start: 0.0, z, floor: 0.0 };
        for (k, kind) in [LaneKind::Carrying, LaneKind::Level].into_iter().enumerate() {
            let lane = lane(kind, 4.0 * f64::from(u32::try_from(k).unwrap()));
            lane.build(site.world_mut()).unwrap();
            let w = Walker::new(site.world_mut(), lane, 1 + u32::try_from(k).unwrap(), 0).unwrap();
            site.add_walker(w);
        }
        let deck = Deck::new(site.world_mut(), DVec3::Z * 20.0, 1.0, Motion::Truck).unwrap();
        site.add_deck(deck);
        let rider = Rider::new(site.world_mut(), deck, DVec3::ZERO, DVec3::X, false, 3).unwrap();
        site.add_rider(rider);
        let cab = Cab::new(site.world_mut(), DVec3::Z * 40.0, 4).unwrap();
        site.add_cab(cab);
        lane(LaneKind::Level, 60.0).build(site.world_mut()).unwrap();
        let driver = Driver::new(site.world_mut(), DVec3::new(2.0, 0.0, 60.0), 5).unwrap();
        site.add_driver(driver);
        let climber = Climber::new(site.world_mut(), DVec3::Z * 80.0, false, 6).unwrap();
        site.add_climber(climber);
        lane(LaneKind::Level, 100.0).build(site.world_mut()).unwrap();
        let mut group = 6;
        let live = Live::new(site.world_mut(), DVec3::Z * 100.0, || {
            group += 1;
            group
        });
        site.add_live(live.unwrap());
        lane(LaneKind::Level, 120.0).build(site.world_mut()).unwrap();
        let doorman = Doorman::new(site.world_mut(), DVec3::new(2.0, 0.0, 120.0), [20, 21]).unwrap();
        site.add_doorman(doorman);
        site
    }

    /// Those who run, jump and crouch too, saved as the runner is in the middle of a stride.
    #[test]
    fn a_runner_goes_on_from_a_save() {
        let r = crate::person::PersonBench::Athletes;
        let r = go_on(r.build(false).unwrap(), r.build(false).unwrap(), 200, 60).unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
        assert_ne!(r.saved, r.after[0]);
    }

    /// Saved 80 frames in, the workers a third of a second into their walk, the climber on the ladder and the driver
    /// sitting down, everyone goes on bit for bit as the site it was saved from.
    #[test]
    fn everyone_goes_on_bit_for_bit_from_a_save() {
        let r = go_on(one_of_each(), one_of_each(), 80, 40).unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
        assert_ne!(r.saved, r.after[0]);
    }
}
