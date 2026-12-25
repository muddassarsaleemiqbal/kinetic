//! Who and what is on the site: put there, asked for, and told to do something.

use kn_couple_person::Person;
use kn_couple_person::lod::{Body, Near};
use kn_math::DVec3;
use kn_person::physio::thermal::{Surroundings, Wet};
use kn_units::{Amps, Meters};
use kn_weather_lightning::{Earth, Shock, Stroke};

use super::Party;
use super::heated::Heated;
use crate::person::athletes::Athletes;
use crate::person::cab::Cab;
use crate::person::climber::Climber;
use crate::person::deck::{Deck, Rider};
use crate::person::doorman::Doorman;
use crate::person::driver::Driver;
use crate::person::live::Live;
use crate::person::pusher::Pusher;
use crate::person::shaft::Shafts;
use crate::person::slopes::Sloper;
use crate::person::tools::Tools;
use crate::person::tram::Tram;
use crate::person::walker::Walker;

impl Party {
    /// Everyone on the site with a full body, whatever they do: the workers first, those of the crowd last, and the
    /// operators of cabs left out, who are a block as often as a body.
    pub fn persons(&self) -> impl Iterator<Item = &Person> {
        let near = self.near.people().filter_map(|e| match &e.body {
            Body::Full(p) => Some(p.as_ref()),
            Body::Reduced(_) => None,
        });
        self.walkers()
            .map(|w| &w.person)
            .chain(self.riders().map(|r| &r.person))
            .chain(self.drivers().map(|d| &d.person))
            .chain(self.climbers().map(|c| &c.person))
            .chain(self.doorman().map(|d| &d.person))
            .chain(self.pushers().map(|p| &p.person))
            .chain(self.slopers().map(|s| &s.person))
            .chain(self.live().into_iter().flat_map(Live::people))
            .chain(self.shafts().into_iter().flat_map(Shafts::people))
            .chain(self.tools().into_iter().flat_map(Tools::people))
            .chain(self.athletes().into_iter().flat_map(Athletes::people))
            .chain(near)
    }

    /// The first full body on the site, for the first-person camera.
    #[must_use]
    pub fn first_person(&self) -> Option<&Person> {
        self.persons().next()
    }

    /// The crowd's people in bodies here.
    #[must_use]
    pub fn near(&self) -> &Near {
        &self.near
    }

    /// The camera's place now.
    #[must_use]
    pub fn observer(&self) -> DVec3 {
        self.observer.at(crate::time_of(self.steps, crate::DT_COUPLED))
    }

    /// Adds a worker.
    pub fn add_walker(&mut self, walker: Walker) {
        let id = self.people.add(walker.person.layout().build);
        self.walkers.push((walker, id));
    }

    /// Adds a moving deck, driven by its motion from now on.
    pub fn add_deck(&mut self, deck: Deck) {
        self.decks.push(deck);
    }

    /// The trams among the crowd.
    pub fn trams(&self) -> impl Iterator<Item = &Tram> {
        self.trams.iter()
    }

    /// Adds a tram, which drives itself from now on.
    pub fn add_tram(&mut self, tram: Tram) {
        self.trams.push(tram);
    }

    /// Adds a worker standing on a deck.
    pub fn add_rider(&mut self, rider: Rider) {
        let id = self.people.add(rider.person.layout().build);
        self.riders.push((rider, id));
    }

    /// Adds a cab and its seated operator (its vehicle driven by the cab).
    pub fn add_cab(&mut self, cab: Cab) {
        let id = self.people.add(kn_person::body::Build::REFERENCE);
        self.cabs.push((cab, id));
    }

    /// Adds a worker at a cab's seat and wheel.
    pub fn add_driver(&mut self, driver: Driver) {
        let id = self.people.add(driver.person.layout().build);
        self.drivers.push((driver, id));
    }

    /// Adds a climber.
    pub fn add_climber(&mut self, climber: Climber) {
        let id = self.people.add(climber.person.layout().build);
        self.climbers.push((climber, id));
    }

    /// Adds a worker who pushes a truck.
    pub fn add_pusher(&mut self, pusher: Pusher) {
        let id = self.people.add(pusher.person.layout().build);
        self.pushers.push((pusher, id));
    }

    /// Those who push a truck.
    pub fn pushers(&self) -> impl Iterator<Item = &Pusher> {
        self.pushers.iter().map(|(p, _)| p)
    }

    /// Breaks the rung under every climber's hand; whether one broke.
    pub fn break_rung(&mut self) -> bool {
        self.climbers.iter_mut().fold(false, |any, (c, _)| c.break_rung() || any)
    }

    /// Has `rain` fall on worker `walker` (by the order added), as a depth of water.
    pub fn set_rain(&mut self, walker: usize, rain: kn_units::MetersPerSecond) {
        self.rained.retain(|(w, _)| *w != walker);
        self.rained.push((walker, Wet { rain, ..Wet::DRY }));
    }

    /// Puts worker `walker` (by the order added) in `around` instead of still air at 20 °C, for their physiology.
    pub fn set_climate(&mut self, walker: usize, around: Surroundings) {
        self.climate.retain(|(w, _)| *w != walker);
        self.climate.push((walker, around));
    }

    /// Stands the seated ones' cabs in a winter gale, cold, with the heater on.
    pub fn freeze_cabs(&mut self) {
        self.heated = Some(Heated::new());
    }

    /// Adds a worker at a cab's door.
    pub fn add_doorman(&mut self, doorman: Doorman) {
        let id = self.people.add(doorman.person.layout().build);
        self.doorman = Some((doorman, id));
    }

    /// That worker.
    #[must_use]
    pub fn doorman(&self) -> Option<&Doorman> {
        self.doorman.as_ref().map(|(d, _)| d)
    }

    /// Has every cab's operator take their belt off at the next step, or put it on.
    pub fn unbuckle(&mut self) {
        self.unbuckles = true;
    }

    /// Locks their door, or unlocks it.
    pub fn lock(&mut self) {
        if let Some((d, _)) = &mut self.doorman {
            d.lock();
        }
    }

    /// Adds the workers who take hold of live machines.
    pub fn add_live(&mut self, live: Live) {
        self.live = Some(live);
    }

    /// Those workers.
    #[must_use]
    pub const fn live(&self) -> Option<&Live> {
        self.live.as_ref()
    }

    /// Adds a worker on a slope too steep to walk.
    pub fn add_sloper(&mut self, sloper: Sloper) {
        let id = self.people.add(sloper.person.layout().build);
        self.slopers.push((sloper, id));
    }

    /// Those workers.
    pub fn slopers(&self) -> impl Iterator<Item = &Sloper> {
        self.slopers.iter().map(|(s, _)| s)
    }

    /// Adds those who run, jump and crouch.
    pub fn add_athletes(&mut self, athletes: Athletes) {
        self.athletes = Some(athletes);
    }

    /// Those who run, jump and crouch.
    #[must_use]
    pub const fn athletes(&self) -> Option<&Athletes> {
        self.athletes.as_ref()
    }

    /// Adds the workers with tools in their hands.
    pub fn add_tools(&mut self, tools: Tools) {
        self.tools = Some(tools);
    }

    /// Adds the workers who reach over drive shafts.
    pub fn add_shafts(&mut self, shafts: Shafts) {
        self.shafts = Some(shafts);
    }

    /// Those workers.
    #[must_use]
    pub const fn tools(&self) -> Option<&Tools> {
        self.tools.as_ref()
    }

    /// Those workers, to be told something.
    pub const fn tools_mut(&mut self) -> Option<&mut Tools> {
        self.tools.as_mut()
    }

    /// The workers at drive shafts.
    #[must_use]
    pub const fn shafts(&self) -> Option<&Shafts> {
        self.shafts.as_ref()
    }

    /// Switches the live machines' supply off, and the drive shafts' tractors.
    pub fn switch_off(&mut self) {
        if let Some(live) = &mut self.live {
            live.switch_off();
        }
        if let Some(shafts) = &mut self.shafts {
            shafts.switch_off();
        }
    }

    /// The breath on the inside of the heated cab's glass, g/m², and the share of the view that is clear of it.
    #[must_use]
    pub fn cab_mist(&self) -> Option<(f64, f64)> {
        self.heated.as_ref().map(Heated::mist)
    }

    /// What the seated ones sit in, where their cab has a climate of its own.
    #[must_use]
    pub fn cab_air(&self) -> Option<Surroundings> {
        self.heated.as_ref().map(Heated::around)
    }

    /// Turns the wind blower to its next speed.
    pub fn blow(&mut self) {
        self.gale.turn();
    }

    /// Has P2's storm blow over the decks from now on.
    pub const fn storm(&mut self) {
        self.storm = true;
    }

    /// The wind blower.
    #[must_use]
    pub const fn gale(&self) -> &crate::person::Gale {
        &self.gale
    }

    /// Pushes worker `walker`'s pelvis with `impulse` (N·s, world) over the next step (PER-02's push).
    pub fn push(&mut self, walker: usize, impulse: DVec3) {
        self.push = Some((walker, impulse));
    }

    /// A 30 kA stroke of lightning goes into moist ground 12 m from worker `walker`: enough to drop their legs.
    pub fn strike(&mut self, walker: usize) {
        let shock = Shock::step(&Stroke { peak: Amps::new(30e3), positive: false }, Earth::Moist, Meters::new(12.0));
        if let Some((w, _)) = self.walkers.get_mut(walker) {
            w.person.shocked(&shock);
        }
    }

    /// Lets a 5 kg block come down on worker `walker`'s head at 7 m/s over the next step, from 2.5 m over it.
    pub fn drop_on(&mut self, walker: usize) {
        self.block = Some(walker);
    }

    /// Knocks worker `walker` down and sets 300 kg on their chest, or takes the load off again.
    pub fn pin(&mut self, walker: usize) {
        self.pinning = Some(walker);
    }
}
