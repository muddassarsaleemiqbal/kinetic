//! A loaded wagon shunted to and fro round an old siding's curve, a stretch of it on sleepers that no longer hold their spikes
//! (`rail.md` §4.2): the flanges push the rails apart until a wheel has no rail under it.

use kn_align::Piece;
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail_network::{EdgeEnd, EdgeId, End, Network};
use kn_units::{Meters, Newtons, NewtonsPerMeter, RadiansPerMeter};

use super::stock::{Stock, level};
use crate::traction::train::profile::table;
use crate::traction::train::vehicle::{Laid, Y25, add};

/// The straight before the curve and after it, the curve's sound track either side of its bad stretch, and that stretch, m.
const STRAIGHT: f64 = 40.0;
const SOUND: f64 = 18.0;
const BAD: f64 = 12.0;
/// The curve's radius, m: about the tightest that a four-axle wagon is taken round.
const RADIUS: f64 = 150.0;
/// The wagon's speed, m/s, and how hard it is hauled to hold it, N per m/s.
const SPEED: f64 = 10.0 / 3.6;
const HAUL: f64 = 5.0e4;
/// How near the track's ends its middle turns back, m.
const TURNS: f64 = 14.0;
/// How long it goes on once a wheel is down, s.
const AFTER: f64 = 4.0;

/// What the bad stretch's rails are held by.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Sleepers {
    /// Concrete sleepers and clips.
    Sound,
    /// Old timber and spikes.
    Aged,
    /// The same, its spikes working loose.
    Loose,
    /// Timber gone soft round its spikes.
    #[default]
    Rotten,
}

impl Sleepers {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Sound => Self::Aged,
            Self::Aged => Self::Loose,
            Self::Loose => Self::Rotten,
            Self::Rotten => Self::Sound,
        }
    }

    /// Each rail's stiffness sideways, N/m, and what it gives way at, N: `rail.md` §4.2's middles for concrete and for aged timber, whose
    /// stiffness is the least the FRA's gauge widening tests measured (1994); near its least of 55 kN for the loose; and half of that for the
    /// rotten (an estimate).
    const fn holds(self) -> [f64; 2] {
        match self {
            Self::Sound => [80.0e6, 200.0e3],
            Self::Aged => [40.4e6, 70.0e3],
            Self::Loose => [40.4e6, 58.0e3],
            Self::Rotten => [20.0e6, 27.5e3],
        }
    }
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// The wagon's speed along the track, m/s, back less than nothing.
    pub speed: f64,
    /// How many times it has been through.
    pub passes: u32,
    /// How far apart past their gauge the rails stand where they are worst, m.
    pub wide: f64,
    /// The hardest any wheel pushes its rail outward now, N.
    pub push: f64,
    /// How many of its wheelsets have derailed.
    pub derailed: usize,
}

/// The wagon and its siding.
pub struct Siding {
    stock: Stock,
    sleepers: Sleepers,
    bad: EdgeId,
    /// Which way it is hauled, and how far along the whole track it is.
    way: f64,
    gone: f64,
    ends: [f64; 2],
    passes: u32,
    down: f64,
}

impl Siding {
    /// The wagon on the straight before the curve, rolling. `None` if it cannot be built.
    #[must_use]
    pub fn new(sleepers: Sleepers) -> Option<Self> {
        let [stiffness, gives] = sleepers.holds();
        let table = table()?;
        let mut network = Network::new();
        let line = [Piece::Line { length: Meters::new(STRAIGHT) }];
        let arc =
            |length: f64| [Piece::Arc { length: Meters::new(length), curvature: RadiansPerMeter::new(1.0 / RADIUS) }];
        let pieces: [&[Piece]; 5] = [&line, &arc(SOUND), &arc(BAD), &arc(SOUND), &line];
        let (mut at, mut edges) = ((0.0, 0.0, 0.0), Vec::new());
        for piece in pieces {
            let edge = level(&mut network, at, piece)?;
            let f = network.edge(edge)?;
            let end = f.frame(f.length());
            let [x, _, z] = end.position.map(Meters::value);
            let ahead = DVec3::from(end.tangent);
            at = (x, z, libm::atan2(ahead.z, ahead.x));
            if let Some(&last) = edges.last() {
                network.join(EdgeEnd { edge: last, end: End::Finish }, EdgeEnd { edge, end: End::Start });
            }
            edges.push(edge);
        }
        let (first, bad, last) = (*edges.first()?, *edges.get(2)?, *edges.last()?);
        network.buffer(EdgeEnd { edge: first, end: End::Start });
        network.buffer(EdgeEnd { edge: last, end: End::Finish });
        if !network.fasten(bad, NewtonsPerMeter::new(stiffness), Newtons::new(gives)) {
            return None;
        }
        let mut world = World::new(Settings::default());
        let lift = table.at(Meters::new(0.0)).lift.value();
        let laid = Laid { network: &network, edge: first, mid: TURNS, speed: SPEED, lift };
        let wagon = add(&mut world, &Y25, &laid)?;
        let whole = 2.0 * (STRAIGHT + SOUND) + BAD;
        let ends = [TURNS, whole - TURNS];
        let stock = Stock::new(world, network, table, vec![wagon]);
        Some(Self { stock, sleepers, bad, way: 1.0, gone: TURNS, ends, passes: 0, down: 0.0 })
    }

    /// What its bad stretch lies on.
    #[must_use]
    pub const fn sleepers(&self) -> Sleepers {
        self.sleepers
    }

    /// One step. True a while after a wheel is down.
    pub fn step(&mut self) -> bool {
        let dt = self.stock.world.settings().step.value();
        let speed = self.speed();
        self.gone += speed * dt;
        let [near, far] = self.ends;
        if (self.way > 0.0 && self.gone > far) || (self.way < 0.0 && self.gone < near) {
            self.way = -self.way;
            self.passes += 1;
        }
        if self.stock.derailed() > 0 {
            self.down += dt;
        } else if let Some(body) = self.stock.vehicles.first().map(|v| v.body)
            && let Some(pose) = self.stock.world.pose(body)
        {
            let pull = HAUL * (self.way * SPEED - speed);
            self.stock.world.apply_force(body, pose.rotation * DVec3::X * pull, pose.position);
        }
        let _ = self.stock.step(|_| Railhead::Dry.adhesion());
        self.down > AFTER
    }

    /// Its speed along itself, m/s.
    fn speed(&self) -> f64 {
        let Some(body) = self.stock.vehicles.first().map(|v| v.body) else { return 0.0 };
        let ahead = self.stock.world.pose(body).map_or(DVec3::X, |p| p.rotation * DVec3::X);
        self.stock.world.velocity(body).map_or(0.0, |v| v.0.dot(ahead))
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let wide = self.stock.network.bed(self.bad).map_or(0.0, |bed| {
            let sleepers = (0..=60).map(|n| bed.set_at(Meters::new(BAD * f64::from(n) / 60.0)));
            sleepers.map(|[a, b]| a.value() + b.value()).fold(0.0, f64::max)
        });
        let push = self.stock.sets().filter_map(|s| self.stock.wheels(s)).flatten().map(|w| w.side).fold(0.0, f64::max);
        Reading { speed: self.speed(), passes: self.passes, wide, push, derailed: self.stock.derailed() }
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
