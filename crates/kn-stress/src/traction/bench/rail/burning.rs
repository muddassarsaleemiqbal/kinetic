//! A loaded wagon with a broken bearing in its leading axle box (`rail.md` §4.5): it runs hot, seizes, and burns its axle off.
//!
//! The heat of the first is an hour's work, so its clock runs sixty times as fast as the wagon until the bearing seizes, and four times from then on.

use kn_align::Piece;
use kn_couple_traction::HotBox;
use kn_fire::yield_reduction;
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_rail::creep::Railhead;
use kn_rail::hotbox::{Bearing, Journal, State};
use kn_rail_network::{EdgeEnd, End, Network};
use kn_units::{Kelvin, Meters, MetersPerSecond, NewtonMeters, Newtons, RadiansPerSecond, Seconds};

use super::stock::{Stock, level};
use crate::traction::train::profile::{RADIUS, table};
use crate::traction::train::vehicle::{Laid, Y25, add};

/// The track's length and where on it the wagon starts, m.
const TRACK: f64 = 8_000.0;
const START: f64 = 25.0;
/// How far under the rails' tops the ground beside the track lies, m, under its sleepers and 0.28 m of ballast; and how wide and thick it is.
const GROUND: [f64; 3] = [0.45, 60.0, 1.0];
/// The wagon's speed, m/s, and how hard it is hauled to hold it, N per m/s.
const SPEED: f64 = 80.0 / 3.6;
const HAUL: f64 = 1.0e5;
/// The air, K: a winter's evening, as at East Palestine.
const AIR: f64 = 271.0;
/// How many times as fast as the wagon the heat's clock runs, before the bearing seizes and after.
const LAPSE: [f64; 2] = [60.0, 4.0];
/// How far it has run already, km: sound, and since it broke.
const RUN: [f64; 2] = [100.0, 40.0];
/// How long it goes on once a wheelset is off its rails, s, and what slows it then: the train's brakes, m/s².
const AFTER: f64 = 12.0;
const SLOWS: f64 = 1.0;

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// The wagon's speed, m/s.
    pub speed: f64,
    /// How the bearing is.
    pub state: State,
    /// How much warmer than the air its cup is, which a detector by the track sees, and its journal, K.
    pub warmer: [f64; 2],
    /// What the bearing takes from the train, W.
    pub takes: f64,
    /// What its box carries, N.
    pub load: f64,
    /// How near its journal's end is to bending off: its stress as a share of what it bears so hot.
    pub near: f64,
    /// What the frame's corner stands on the sleepers with, N.
    pub down: f64,
    /// How many of its wheelsets have derailed.
    pub derailed: usize,
}

/// The wagon.
pub struct Burning {
    stock: Stock,
    broken: bool,
    braked: bool,
    since: f64,
}

impl Burning {
    /// The wagon rolling, its leading right box's bearing sound or `broken` 40 km ago. `None` if it cannot be built.
    #[must_use]
    pub fn new(broken: bool) -> Option<Self> {
        let table = table()?;
        let mut network = Network::new();
        let edge = level(&mut network, (0.0, 0.0, 0.0), &[Piece::Line { length: Meters::new(TRACK) }])?;
        for end in [End::Start, End::Finish] {
            network.buffer(EdgeEnd { edge, end });
        }
        let mut world = World::new(Settings::default());
        let [under, wide, thick] = GROUND;
        let shape = Shape::cuboid(DVec3::new(TRACK, thick, wide));
        let ground = Pose::at(DVec3::new(0.5 * TRACK, -under - 0.5 * thick, 0.0));
        world.add_body(&BodyDesc::fixed(shape, Material::CONCRETE, ground)).ok()?;
        let lift = table.at(Meters::new(0.0)).lift.value();
        let laid = Laid { network: &network, edge, mid: START, speed: SPEED, lift };
        let mut wagon = add(&mut world, &Y25, &laid)?;
        let mut stock = {
            let bearing = ran(broken)?;
            let hot = HotBox::new(&mut world, (wagon.sets.first()?, wagon.boxes.first()?), bearing).ok()?;
            wagon.hot = Some((0, hot));
            Stock::new(world, network, table, vec![wagon])
        };
        let _ = stock.step(|_| Railhead::Dry.adhesion());
        Some(Self { stock, broken, braked: false, since: 0.0 })
    }

    /// Whether its bearing had broken when it set out.
    #[must_use]
    pub const fn broken(&self) -> bool {
        self.broken
    }

    /// One step. True at the track's end or a while after it has derailed.
    pub fn step(&mut self) -> bool {
        let dt = self.stock.world.settings().step.value();
        let Some(body) = self.stock.vehicles.first().map(|v| v.body) else { return true };
        let (Some(pose), Some((v, _))) = (self.stock.world.pose(body), self.stock.world.velocity(body)) else {
            return true;
        };
        if self.stock.derailed() > 0 {
            self.brake();
            self.since += dt;
        } else {
            self.stock.world.apply_force(body, DVec3::X * (HAUL * (SPEED - v.x)), pose.position);
        }
        let _ = self.stock.step(|_| Railhead::Dry.adhesion());
        if let Some(wagon) = self.stock.vehicles.first_mut()
            && let Some((k, hot)) = &mut wagon.hot
            && let (Some(set), Some(on)) = (wagon.sets.get(*k / 2), wagon.boxes.get_mut(*k))
        {
            let [slow, fast] = LAPSE;
            let lapse = if matches!(hot.bearing.state(), State::Seized | State::Burnt) { fast } else { slow };
            hot.finish(&self.stock.world, (set, on), (air(), lapse), yield_reduction);
        }
        self.since > AFTER || self.stock.front().0.x > TRACK - START
    }

    /// Puts the train's brakes on.
    fn brake(&mut self) {
        if self.braked {
            return;
        }
        self.braked = true;
        for set in self.stock.vehicles.iter_mut().flat_map(|v| &mut v.sets) {
            set.set_brake(NewtonMeters::new(SLOWS * 0.25 * Y25.mass() * RADIUS));
        }
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let mut shown =
            Reading { speed: self.stock.front().1.value(), derailed: self.stock.derailed(), ..Reading::default() };
        let world = &self.stock.world;
        if let Some(wagon) = self.stock.vehicles.first()
            && let Some((k, hot)) = &wagon.hot
            && let Some(on) = wagon.boxes.get(*k)
        {
            let load = if on.broken_off() { Newtons::new(0.0) } else { on.load(world) };
            let [cup, core] = hot.bearing.temperatures();
            let bears = hot.bearing.journal.strength.value() * yield_reduction(core);
            shown.state = hot.bearing.state();
            shown.warmer = [cup, core].map(|t| t.value() - AIR);
            shown.takes = hot.bearing.drag(load).value() * shown.speed / RADIUS;
            shown.load = load.value();
            shown.near = hot.bearing.journal.stress(load).value() / bears.max(1.0);
            shown.down = hot.down(world).value();
        }
        shown
    }

    /// Where its hot box is in the world, how hot the axle's end in it is, K, and whether that has broken off.
    #[must_use]
    pub fn journal(&self) -> Option<(Pose, f64, bool)> {
        let wagon = self.stock.vehicles.first()?;
        let (k, hot) = wagon.hot.as_ref()?;
        let on = wagon.boxes.get(*k)?;
        let [_, core] = hot.bearing.temperatures();
        Some((on.place(&self.stock.world)?, core.value(), on.broken_off()))
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.stock.world
    }

    /// Its wheelsets' bodies, to draw their wheels.
    #[must_use]
    pub fn axles(&self) -> Vec<BodyId> {
        self.stock.axles()
    }

    /// The track, to draw.
    #[must_use]
    pub const fn network(&self) -> &Network {
        &self.stock.network
    }

    /// Where the wagon is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.stock.front().0
    }
}

fn air() -> Kelvin {
    Kelvin::new(AIR).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

/// A bearing that has run warm, and on since it broke where it is `broken`, under the wagon's own load. `None` where it has seized already.
fn ran(broken: bool) -> Option<Bearing> {
    let mut b = Bearing::new(Journal::CLASS_F, air());
    let load = Newtons::new(9.806_65 * (Y25.body + 2.0 * Y25.frame) / 8.0);
    let [sound, since] = RUN;
    for (km, hurt) in [(sound, false), (if broken { since } else { 0.0 }, true)] {
        if hurt && broken {
            b.hurt();
        }
        let mut left = km * 1e3;
        while left > 0.0 {
            let motion = (load, RadiansPerSecond::new(SPEED / RADIUS));
            b.step(motion, (air(), MetersPerSecond::new(SPEED)), yield_reduction, Seconds::new(1.0));
            left -= SPEED;
        }
    }
    matches!(b.state(), State::Sound | State::Failing).then_some(b)
}
