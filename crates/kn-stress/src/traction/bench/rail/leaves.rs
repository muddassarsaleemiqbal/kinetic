//! The train through the leaves (`rail.md` §3; Arias-Cuevas et al. 2010; Lewis et al. 2011).

use kn_align::Piece;
use kn_math::DVec3;
use kn_physics::{BodyId, Drive, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail_network::Network;
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters};

use super::stock::{Stock, level};
use crate::traction::train::consist::couple;
use crate::traction::train::profile::{RADIUS, table};
use crate::traction::train::vehicle::{LOCOMOTIVE, Laid, WAGON, add};

/// The track's length, m, and where the leaves lie on it.
const TRACK: f64 = 6_000.0;
const LEAVES: [f64; 2] = [250.0, 850.0];
/// How finely the head's state is kept along it, m.
const CELL: f64 = 5.0;
/// The locomotive's middle at the start, m, and the train's speed, m/s.
const START: f64 = 200.0;
const SPEED: f64 = 10.0;
/// Wagons behind it.
const WAGONS: u32 = 4;
/// The tractive effort a notch asks for, N, the notches, and the power its motors give at most, W: a 3.2 MW six-axle
/// locomotive's 320 kN.
const NOTCH: f64 = 40e3;
const NOTCHES: u8 = 8;
const POWER: f64 = 3.2e6;

/// What the train shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// The train's speed, m/s, and how far its locomotive has come along the track, m.
    pub speed: f64,
    /// The locomotive's middle along the track, m.
    pub along: f64,
    /// The tractive effort its motors turn the wheels with, and what its wheels get from the rail, N.
    pub asked: f64,
    /// What the rail gives its wheels.
    pub got: f64,
    /// The effort got over the weight on its wheels.
    pub adhesion: f64,
    /// How much faster than the train its fastest wheel's rim turns, m/s.
    pub slip: f64,
    /// The head under its leading wheelset.
    pub head: Railhead,
    /// Whether it is sanding.
    pub sanding: bool,
}

/// The locomotive and its wagons.
pub struct Leaves {
    stock: Stock,
    /// The rail head's state along the track, cell by cell.
    head: Vec<Railhead>,
    /// The driver's notch.
    notch: u8,
    /// Whether the sanders run.
    pub sanding: bool,
    asked: f64,
}

/// The cell of the head at `station`.
#[expect(clippy::as_conversions, clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a cell's index")]
fn cell(station: f64) -> usize {
    (station.max(0.0) / CELL) as usize
}

impl Leaves {
    /// The train on dry track before the leaves, its driver in notch 5. `None` if it cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        Self::with(WAGONS)
    }

    /// Where the leaves lie along the track, m.
    #[must_use]
    pub const fn lying() -> [f64; 2] {
        LEAVES
    }

    /// The locomotive with `wagons` behind it.
    pub(super) fn with(wagons: u32) -> Option<Self> {
        let table = table()?;
        let mut network = Network::new();
        let edge = level(&mut network, (0.0, 0.0, 0.0), &[Piece::Line { length: Meters::new(TRACK) }])?;
        let lift = table.at(Meters::new(0.0)).lift.value();
        let mut world = World::new(Settings::default());
        let mut designs = vec![LOCOMOTIVE];
        designs.extend((0..wagons).map(|_| WAGON));
        let (mut vehicles, mut mid, mut last) = (Vec::new(), START, LOCOMOTIVE.length);
        for d in &designs {
            mid -= 0.5 * (last + d.length);
            last = d.length;
            let laid = Laid { network: &network, edge, mid: mid + LOCOMOTIVE.length, speed: SPEED, lift };
            vehicles.push(add(&mut world, d, &laid)?);
        }
        let couplers = couple(&mut world, &vehicles, &designs)?;
        let mut stock = Stock::new(world, network, table, vehicles);
        stock.couplers = couplers;
        let head = (0..=cell(TRACK))
            .map(|i| {
                let at = CELL * f64::from(u32::try_from(i).unwrap_or(u32::MAX));
                let [from, to] = LEAVES;
                if (from..to).contains(&at) { Railhead::Leaves } else { Railhead::Dry }
            })
            .collect();
        Some(Self { stock, head, notch: 5, sanding: false, asked: 0.0 })
    }

    /// The driver's notch, 0 to 8.
    #[must_use]
    pub const fn notch(&self) -> u8 {
        self.notch
    }

    /// A notch more or less.
    pub fn set_notch(&mut self, more: bool) {
        self.notch = if more { (self.notch + 1).min(NOTCHES) } else { self.notch.saturating_sub(1) };
    }

    /// The head's state at `station`.
    fn head_at(&self, station: f64) -> Railhead {
        self.head.get(cell(station)).copied().unwrap_or(Railhead::Dry)
    }

    /// One step. True at the track's end, where it must be started again.
    pub fn step(&mut self) -> bool {
        self.drive();
        if self.sanding
            && let Some(lead) = self.stock.sets().next().map(|s| s.cursor().station.value())
            && let Some(state) = self.head.get_mut(cell(lead))
            && *state != Railhead::Dry
        {
            *state = Railhead::Sanded;
        }
        let head = &self.head;
        let _ = self.stock.step(|c| head.get(cell(c.station.value())).copied().unwrap_or(Railhead::Dry).adhesion());
        self.stock.sets().next().is_none_or(|s| s.cursor().station.value() > TRACK - START)
    }

    /// Sets each of the locomotive's motors: its sixth of the notch's effort at the rim, no more than its sixth of the
    /// power at the speed its own wheels turn.
    fn drive(&mut self) {
        let Some(loco) = self.stock.vehicles.first() else { return };
        let each = 1.0 / f64::from(2 * LOCOMOTIVE.axles);
        let mut asked = 0.0;
        for s in &loco.sets {
            let spin = self.stock.world.velocity(s.axle().body).map_or(0.0, |v| v.1.length());
            let rim = spin * RADIUS;
            let most = if rim > 0.1 { POWER * each / rim } else { f64::INFINITY };
            let force = (NOTCH * f64::from(self.notch) * each).min(most);
            asked += force;
            // Rolling forward turns a wheelset back about its axle.
            let torque = NewtonMeters::new(-force * RADIUS);
            let drive = Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(0.0) };
            self.stock.world.set_joint_drive(s.axle().hinge, drive);
        }
        self.asked = asked;
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let speed = self.stock.front().1.value();
        let (mut got, mut load, mut slip) = (0.0, 0.0, 0.0_f64);
        let sets = self.stock.vehicles.first().map(|v| v.sets.as_slice()).unwrap_or_default();
        for s in sets {
            got += s.forces().iter().map(|[along, _]| along.value()).sum::<f64>();
            load += s.loads().iter().map(|l| l.value()).sum::<f64>();
            let spin = self.stock.world.velocity(s.axle().body).map_or(0.0, |v| v.1.length());
            slip = slip.max(spin * RADIUS - speed);
        }
        let lead = sets.first().map_or(0.0, |s| s.cursor().station.value());
        Reading {
            speed,
            along: lead,
            asked: self.asked,
            got,
            adhesion: if load > 0.0 { got / load } else { 0.0 },
            slip,
            head: self.head_at(lead),
            sanding: self.sanding,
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

    /// Where the locomotive is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.stock.front().0
    }
}
