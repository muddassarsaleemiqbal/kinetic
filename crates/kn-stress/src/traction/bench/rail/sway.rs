//! The lone wheelset (Klingel 1883; Wickens, *Fundamentals of Rail Vehicle Dynamics*, 2003, ch. 2).

use kn_align::Piece;
use kn_couple_traction::Wheelset;
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail_network::Network;
use kn_units::Meters;

use super::lone::{At, TAPING, lone};
use super::stock::{Stock, level};
use crate::traction::train::profile::{RADIUS, table_of};

/// The mass on its axle boxes, kg: a light load, so that its creep steers it as Klingel's massless wheelset.
const BOXES: f64 = 5_000.0;
/// The track's length and where the wheelset starts on it, m; and how far off its centre.
const TRACK: f64 = 6_000.0;
const START: f64 = 20.0;
const OFF: f64 = 0.003;
/// The tread's cone, new and worn.
const CONES: [f64; 2] = [1.0 / 40.0, 1.0 / 10.0];
/// Its speeds, m/s: least, most and a key's step.
const SPEEDS: (f64, f64, f64) = (5.0, 80.0, 5.0);
/// The amplitude a profile's equivalent conicity is quoted at, m (EN 15302).
const QUOTED: f64 = 0.003;
/// Zero crossings kept for the wavelength.
const KEPT: usize = 4;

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
    /// Whether a flange bears.
    pub flanging: bool,
    /// Whether it has derailed.
    pub derailed: bool,
}

/// The lone wheelset on its straight track.
pub struct Sway {
    stock: Stock,
    speed: f64,
    worn: bool,
    /// Where along the track it last crossed the centre, latest last.
    crossings: Vec<f64>,
    last: f64,
    widest: f64,
    swing: f64,
}

impl Sway {
    /// The wheelset rolling at `speed` m/s, its treads new or worn. `None` if it cannot be built.
    #[must_use]
    pub fn new(speed: f64, worn: bool) -> Option<Self> {
        let [new, hollow] = CONES;
        let table = table_of(if worn { hollow } else { new })?;
        let mut network = Network::new();
        let edge = level(&mut network, (0.0, 0.0, 0.0), &[Piece::Line { length: Meters::new(TRACK) }])?;
        let mut world = World::new(Settings::default());
        let at = At { edge, station: START, off: OFF, speed };
        let vehicle = lone(&mut world, (&network, &table), BOXES, &at)?;
        let stock = Stock::new(world, network, table, vec![vehicle]);
        Some(Self { stock, speed, worn, crossings: Vec::new(), last: OFF, widest: OFF, swing: OFF })
    }

    /// Its speed asked and whether its treads are worn.
    #[must_use]
    pub const fn setting(&self) -> (f64, bool) {
        (self.speed, self.worn)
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
            klingel: conicity.map(|c| core::f64::consts::TAU * libm::sqrt(RADIUS * TAPING / c)),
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
