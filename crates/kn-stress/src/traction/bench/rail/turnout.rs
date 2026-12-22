//! The wagon through a 1:9 turnout, its frog and check rails, and the split switch (`rail.md` §6.2).

use kn_align::Piece;
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail_network::{EdgeEnd, EdgeId, End, Network, SwitchId, SwitchState};
use kn_units::{Meters, RadiansPerMeter};

use super::stock::{Stock, level};
use crate::traction::train::profile::{FLANGEWAY, table};
use crate::traction::train::vehicle::{Laid, WAGON, add};

/// The straight before the turnout's toe, its diverging curve and the straight after it, m; the curve's radius.
const APPROACH: f64 = 60.0;
const CURVE: f64 = 30.0;
const AFTER: f64 = 150.0;
const RADIUS: f64 = 190.0;
/// The wagon's speed, m/s: 40 km/h, RL-06's for such a turnout.
const SPEED: f64 = 40.0 / 3.6;
/// How near a route's end, m, or how slow, m/s, the wagon's run is over.
const OVER: (f64, f64) = (15.0, 1.0);

/// What the wagon shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// Its speed, m/s.
    pub speed: f64,
    /// Whether the blades stand for the diverging route.
    pub diverging: bool,
    /// How many of its wheelsets are on the straight route and on the diverging one, past the toe.
    pub routes: [usize; 2],
    /// How many have derailed, and how many of them at the frog, a wheel on the wrong side of its nose.
    pub derailed: usize,
    pub picked: usize,
    /// Whether its check rails are laid.
    pub checked: bool,
}

impl Reading {
    /// Whether its bogies have parted, some on each route.
    #[must_use]
    pub const fn split(&self) -> bool {
        self.routes[0] > 0 && self.routes[1] > 0
    }
}

/// The wagon and its turnout.
pub struct Turnout {
    stock: Stock,
    switch: SwitchId,
    routes: [EdgeId; 2],
    diverging: bool,
}

impl Turnout {
    /// The wagon on the approach at 40 km/h, the blades set for the diverging route or the straight one. `None` if it
    /// cannot be built.
    #[must_use]
    pub fn new(diverging: bool) -> Option<Self> {
        let table = table()?;
        let mut network = Network::new();
        let line = |length: f64| Piece::Line { length: Meters::new(length) };
        let arc = Piece::Arc { length: Meters::new(CURVE), curvature: RadiansPerMeter::new(1.0 / RADIUS) };
        let approach = level(&mut network, (0.0, 0.0, 0.0), &[line(APPROACH)])?;
        let main = level(&mut network, (APPROACH, 0.0, 0.0), &[line(CURVE + AFTER)])?;
        let siding = level(&mut network, (APPROACH, 0.0, 0.0), &[arc, line(AFTER)])?;
        let at = |edge, end| EdgeEnd { edge, end };
        let switch = network.turnout(at(approach, End::Finish), at(main, End::Start), at(siding, End::Start));
        if !network.frog(switch, Meters::new(FLANGEWAY)) {
            return None;
        }
        network.buffer(at(main, End::Finish));
        network.buffer(at(siding, End::Finish));
        let mut world = World::new(Settings::default());
        let lift = table.at(Meters::new(0.0)).lift.value();
        let laid = Laid { network: &network, edge: approach, mid: 0.5 * WAGON.length + 2.0, speed: SPEED, lift };
        let wagon = add(&mut world, &WAGON, &laid)?;
        let stock = Stock::new(world, network, table, vec![wagon]);
        let mut out = Self { stock, switch, routes: [main, siding], diverging: !diverging };
        out.throw();
        Some(out)
    }

    /// Throws the blades over, whatever stands on them.
    pub fn throw(&mut self) {
        self.diverging = !self.diverging;
        let state = if self.diverging { SwitchState::Reverse } else { SwitchState::Normal };
        self.stock.network.throw(self.switch, state);
    }

    /// Takes the check rails up.
    pub fn lift_checks(&mut self) {
        self.stock.network.lift_checks();
    }

    /// One step. True once its run is over: near a route's end, or stopped.
    pub fn step(&mut self) -> bool {
        let _ = self.stock.step(|_| Railhead::Dry.adhesion());
        let (near, slow) = OVER;
        let done = self.stock.sets().next().is_none_or(|s| {
            let c = s.cursor();
            let left = self.stock.network.edge(c.edge).map_or(0.0, |e| e.length().value() - c.station.value());
            self.routes.contains(&c.edge) && left < near
        });
        done || self.stock.front().1.value() < slow
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let on = |route: EdgeId| self.stock.sets().filter(|s| s.cursor().edge == route).count();
        Reading {
            speed: self.stock.front().1.value(),
            diverging: self.diverging,
            routes: self.routes.map(on),
            derailed: self.stock.derailed(),
            picked: self.stock.sets().filter(|s| s.picked_nose()).count(),
            checked: !self.stock.network.checks().is_empty(),
        }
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
