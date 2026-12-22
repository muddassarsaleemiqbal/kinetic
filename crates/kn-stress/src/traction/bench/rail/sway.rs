//! The lone wheelset (Klingel 1883; Wickens, *Fundamentals of Rail Vehicle Dynamics*, 2003, ch. 2).

use core::f64::consts::TAU;

use kn_align::Piece;
use kn_couple_traction::Wheelset;
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail::table::Pair;
use kn_rail::worn::{STEEL, rolled_off};
use kn_rail_network::Network;
use kn_units::{Meters, MetersPerSecond, NewtonMeters, Newtons, Pascals};

use super::lone::{At, TAPING, lone};
use super::stock::{Stock, level};
use crate::traction::train::profile::{RADIUS, pair, table, table_of};

/// The mass on its axle boxes, kg: a light load, so that its creep steers it as Klingel's massless wheelset.
const BOXES: f64 = 5_000.0;
/// The track's length and where the wheelset starts on it, m; and how far off its centre.
const TRACK: f64 = 6_000.0;
const START: f64 = 20.0;
const OFF: f64 = 0.003;
/// How many metres each metre the S1002 rolls wears it by, and the most steel it loses in a step, m² of its section: a
/// flange that strikes grinds off far more in a metre than a tread does, and stands for fewer.
const TIMES: f64 = 1.0e6;
const MOST: f64 = 5.0e-8;
/// The drag of the S1002's brake blocks, N·m: enough for its treads to creep a little all the time.
const DRAG: f64 = 200.0;
/// How much deeper it wears before its contact table is made again, m.
const REMADE: f64 = 5.0e-5;
/// Its speeds, m/s: least, most and a key's step.
const SPEEDS: (f64, f64, f64) = (5.0, 80.0, 5.0);
/// The amplitude a profile's equivalent conicity is quoted at, m (EN 15302).
const QUOTED: f64 = 0.003;
/// Zero crossings kept for the wavelength.
const KEPT: usize = 4;

/// Its wheels' treads.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Tread {
    /// A new 1:40 cone.
    #[default]
    New,
    /// A 1:10 cone, which stands for a worn tread by its conicity.
    Hollow,
    /// The S1002 on the 60E1, wearing by its own creep as it rolls, each metre standing for many.
    Wearing,
}

impl Tread {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::New => Self::Hollow,
            Self::Hollow => Self::Wearing,
            Self::Wearing => Self::New,
        }
    }
}

/// How an S1002 has worn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wear {
    /// How far it has run since it was new, m, by [`TIMES`].
    pub run: f64,
    /// The deeper wheel's hollow, m, and the radius the lathe has taken off, m.
    pub hollow: f64,
    pub turned: f64,
}

/// What it shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// Its speed, m/s.
    pub speed: f64,
    /// Its shift off the track's centre and the widest since it last crossed it, m.
    pub shift: f64,
    /// The widest shift of the last half wave.
    pub swing: f64,
    /// Its sway's last whole wavelength, m.
    pub wave: Option<f64>,
    /// Klingel's, `2π √(r₀ s₀ / λ)`, `λ` the profiles' equivalent conicity at 3 mm (EN 15302), m.
    pub klingel: Option<f64>,
    /// That conicity.
    pub conicity: f64,
    /// How its treads have worn, where they wear.
    pub wear: Option<Wear>,
    /// Whether a flange bears.
    pub flanging: bool,
    /// Whether it has derailed.
    pub derailed: bool,
}

/// The lone wheelset on its straight track.
pub struct Sway {
    stock: Stock,
    speed: f64,
    tread: Tread,
    /// The new pair of an S1002 that wears, how far it has run, and its hollow when its table was last made.
    wearing: Option<(Pair, f64, f64)>,
    /// Where along the track it last crossed the centre, latest last.
    crossings: Vec<f64>,
    last: f64,
    widest: f64,
    swing: f64,
}

impl Sway {
    /// The wheelset rolling at `speed` m/s, on `tread`. `None` if it cannot be built.
    #[must_use]
    pub fn new(speed: f64, tread: Tread) -> Option<Self> {
        let (table, wearing) = match tread {
            Tread::New => (table_of(1.0 / 40.0)?, None),
            Tread::Hollow => (table_of(1.0 / 10.0)?, None),
            Tread::Wearing => (table()?, Some((pair()?, 0.0, 0.0))),
        };
        let mut network = Network::new();
        let edge = level(&mut network, (0.0, 0.0, 0.0), &[Piece::Line { length: Meters::new(TRACK) }])?;
        let mut world = World::new(Settings::default());
        let at = At { edge, station: START, off: OFF, speed };
        let mut vehicle = lone(&mut world, (&network, &table), BOXES, &at)?;
        if wearing.is_some() {
            vehicle.sets.iter_mut().for_each(|s| s.set_brake(NewtonMeters::new(DRAG)));
        }
        let stock = Stock::new(world, network, table, vec![vehicle]);
        Some(Self { stock, speed, tread, wearing, crossings: Vec::new(), last: OFF, widest: OFF, swing: OFF })
    }

    /// Its speed asked and its treads.
    #[must_use]
    pub const fn setting(&self) -> (f64, Tread) {
        (self.speed, self.tread)
    }

    /// Wears an S1002 by the last step, and makes its contact table again where it has gone deep enough to tell.
    fn wear(&mut self) {
        let Some((new, run, made)) = &mut self.wearing else { return };
        let Some(set) = self.stock.vehicles.iter_mut().flat_map(|v| v.sets.iter_mut()).next() else { return };
        if set.derailed() {
            return;
        }
        // What its creep takes off its two sections in the step, by the law's first regime.
        let speed = set.speed().value().abs().max(0.1);
        let work = |(f, w): ([Newtons; 2], [f64; 2])| f.iter().zip(w).map(|(f, w)| f.value() * w).sum::<f64>().abs();
        let slips = set.slips().map(|s| s.map(MetersPerSecond::value));
        let treads: f64 = set.forces().into_iter().zip(slips).map(work).sum();
        // A flange slides at its friction, 0.35 of its load.
        let rubs = |(load, slip): (Newtons, [MetersPerSecond; 2])| {
            0.35 * load.value() * libm::hypot(slip[0].value(), slip[1].value())
        };
        let work = treads + set.flange_loads().into_iter().zip(set.flange_slips()).map(rubs).sum::<f64>();
        let each = rolled_off(Pascals::new(1e6)) * 1e-6 * work / STEEL.value() / (TAU * RADIUS);
        let ran = speed * self.stock.world.settings().step.value();
        let times = if each > 0.0 { TIMES.min(MOST / (each / speed * ran)) } else { TIMES };
        set.wear_profile(&self.stock.world, times);
        *run += ran * times;
        let hollow = set.worn().iter().map(|w| w.hollow().value()).fold(0.0, f64::max);
        if hollow - *made > REMADE
            && let Some(table) = set.profile(new)
        {
            self.stock.table = table;
            *made = hollow;
        }
    }

    /// Turns an S1002's treads to their own profile again on a wheel lathe, as deep as they are hollow. False where they
    /// are cones, or the turned wheel would not meet its rail.
    pub fn turn(&mut self) -> bool {
        let Some((new, _, made)) = &mut self.wearing else { return false };
        let Some(set) = self.stock.vehicles.iter_mut().flat_map(|v| v.sets.iter_mut()).next() else { return false };
        let _ = set.turn_wheels();
        let Some(table) = set.profile(new) else { return false };
        self.stock.table = table;
        *made = 0.0;
        true
    }

    /// The speed a key's step faster or slower than `speed`.
    #[must_use]
    pub fn step_speed(speed: f64, faster: bool) -> f64 {
        let (least, most, step) = SPEEDS;
        (speed + if faster { step } else { -step }).clamp(least, most)
    }

    /// One step. True at the track's end, where it must be started again.
    pub fn step(&mut self) -> bool {
        let _ = self.stock.step(|_| Railhead::Dry.adhesion());
        self.wear();
        let Some(set) = self.stock.sets().next() else { return true };
        let (station, shift) = (set.cursor().station.value(), self.stock.shift(set).unwrap_or(0.0));
        self.widest = self.widest.max(shift.abs());
        if self.last * shift < 0.0 {
            // Back along the last step to where the shift was nought, the step's travel shared in a straight line.
            let travel = set.speed().value() * self.stock.world.settings().step.value();
            self.crossings.push(station - travel * shift / (shift - self.last));
            if self.crossings.len() > KEPT {
                self.crossings.remove(0);
            }
            self.swing = self.widest;
            self.widest = 0.0;
        }
        self.last = shift;
        station > TRACK - START
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let set = self.stock.sets().next();
        let wave = match self.crossings.as_slice() {
            [.., a, _, c] => Some(c - a),
            _ => None,
        };
        let conicity = self.stock.table.conicity(Meters::new(QUOTED)).filter(|c| *c > 0.0);
        Reading {
            speed: set.map_or(0.0, |s| s.speed().value()),
            shift: self.last,
            swing: self.swing,
            wave,
            conicity: conicity.unwrap_or(0.0),
            wear: self.wearing.as_ref().zip(set).map(|((_, run, _), set)| Wear {
                run: *run,
                hollow: set.worn().iter().map(|w| w.hollow().value()).fold(0.0, f64::max),
                turned: set.worn().iter().map(|w| w.turned().value()).fold(0.0, f64::max),
            }),
            klingel: conicity.map(|c| TAU * libm::sqrt(RADIUS * TAPING / c)),
            flanging: set.is_some_and(|s| s.flange_loads().iter().any(|l| l.value() > 0.0)),
            derailed: set.is_some_and(Wheelset::derailed),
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

    /// Where it is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.stock.front().0
    }
}
