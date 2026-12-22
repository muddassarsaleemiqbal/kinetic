//! A site's genset in parallel with the grid (MECH-06's engine and its alternator, `machines::farm`'s set): an
//! auto-synchroniser brings it onto its street, its governor's set speed then moves until it carries its share, and its
//! regulator's set voltage until it gives no reactive power. A set on the grid turns in the grid's own frame, its
//! rotor angle its own.
//!
//! Its breaker is tripped with its feeder's (an intertrip): a street cut off from the grid is not kept alive by the set
//! alone. It synchronises again a while after its street is back.

use kn_electric_machine::synchronous::synchroscope::{Side, SyncCheck, read};
use kn_math::Complex;
use kn_net::ac::Breaker;
use kn_net::{Handle, Network};
use kn_units::{Radians, RadiansPerSecond};

use crate::machines::farm::Set;
use crate::machines::specs::{self, OMEGA_50, SET_SPEED, alternator};

/// What a set carries on the grid, a share of its rated 80 kW, and how fast its set speed and voltage move toward it
/// (per second, per unit of the error; estimates).
const CARRIES: f64 = 0.6;
const LOADS: f64 = 0.05;
const BALANCES: f64 = 0.2;
/// The slip it is brought on at, Hz, a little fast so it takes load as it closes, and its governor's droop.
const SLIP: f64 = 0.08;
pub(super) const DROOP: f64 = 0.04;
/// Steps its street must have been live before it synchronises again: 2 s.
const WAITS: u64 = 480;

/// A set on a street.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Genset {
    set: Set,
    pub(super) street: usize,
    /// The breakers between it and the station.
    ways: Vec<Handle<Breaker>>,
    /// The bus it is joined to, phase A.
    bus: kn_net::Node,
    live: Option<u64>,
    /// How often it has been brought on.
    pub(super) joined: u32,
}

impl Genset {
    /// A set, off the grid and turning, its phase A `turned` (electrical, rad) at the start, on `bus` of `street`, `ways` the breakers between it and its station; `None` if
    /// its engine cannot be built.
    pub(super) fn new(
        net: &mut Network<Complex>,
        bus: [kn_net::Node; 4],
        (street, turned): (usize, f64),
        ways: Vec<Handle<Breaker>>,
    ) -> Option<Self> {
        let [a, b, c, _] = bus;
        let rpm = SET_SPEED * 30.0 / core::f64::consts::PI;
        let mut set = Set::new(net, specs::Genset::Hundred, [a, b, c], (rpm, DROOP), false)?;
        set.turn(turned);
        Some(Self { set, street, ways, bus: a, live: None, joined: 0 })
    }

    /// Whether its breaker is closed.
    pub(super) fn closed(&self, net: &Network<Complex>) -> bool {
        net.get(self.set.breaker).is_some_and(Breaker::closed)
    }

    /// Its frame: the grid's, `angle` now, while it is on it, its own while it is not.
    fn frame(&self, net: &Network<Complex>, angle: f64) -> (f64, f64) {
        if self.closed(net) { (angle, OMEGA_50) } else { self.set.own }
    }

    /// Before the network's step at `step`, the grid's frame at `angle`: its breaker opened if its way to the station
    /// is, then its motion stamped.
    pub(super) fn before(&mut self, net: &mut Network<Complex>, step: u64, angle: f64) {
        let through = self.ways.iter().all(|&b| net.get(b).is_some_and(Breaker::closed));
        self.live = if through { self.live.or(Some(step)) } else { None };
        if !through
            && self.closed(net)
            && let Some(b) = net.get_mut(self.set.breaker)
        {
            b.open();
        }
        let frame = self.frame(net, angle);
        self.set.stamp(net, frame);
    }

    /// After it: the machine, its engine and its shaft over `dt`, then its synchroniser or its share.
    pub(super) fn after(&mut self, net: &mut Network<Complex>, step: u64, angle: f64, dt: f64) {
        let frame = self.frame(net, angle);
        self.set.advance(net, frame, dt);
        if self.closed(net) {
            let rated = 0.8 * alternator().rating.value();
            let r = self.set.reading();
            let speed = self.set.setpoint() + dt * LOADS * (CARRIES - r.power / rated) * SET_SPEED;
            self.set.set_setpoint(speed);
            self.set.nudge_voltage(-dt * BALANCES * r.reactive / rated);
            // Off the grid later, it goes on from the angle it had on it.
            self.set.own = (angle + dt * OMEGA_50, self.set.electrical());
        } else {
            let electrical = self.set.electrical();
            self.set.own = (self.set.own.0 + dt * electrical, electrical);
            if self.live.is_some_and(|since| step >= since + WAITS) {
                self.synchronise(net, angle, dt);
            }
        }
    }

    /// The auto-synchroniser's step (`machines-electric.md` §4.3): the set trimmed to the bus's voltage and a slip of
    /// [`SLIP`], its breaker closed when the sync-check relay permits.
    fn synchronise(&mut self, net: &mut Network<Complex>, angle: f64, dt: f64) {
        let bus = Side {
            voltage: net.potential(self.bus),
            frame: Radians::new(angle + dt * OMEGA_50),
            frequency: RadiansPerSecond::new(OMEGA_50),
        };
        let mine = Side {
            voltage: self.set.phasor(),
            frame: Radians::new(self.set.own.0),
            frequency: RadiansPerSecond::new(self.set.own.1),
        };
        let r = read(mine, bus);
        let target = OMEGA_50 + 2.0 * core::f64::consts::PI * SLIP;
        let p = f64::from(alternator().poles) / 2.0;
        self.set.set_setpoint(self.set.setpoint() + dt * 0.5 * (target - self.set.electrical()) / p);
        self.set.set_voltage(bus.voltage.abs() / alternator().phase_voltage());
        if bus.voltage.abs() > 0.5 * alternator().phase_voltage()
            && SyncCheck::IEEE_1547.permits(&r)
            && let Some(b) = net.get_mut(self.set.breaker)
        {
            b.close();
            self.joined += 1;
        }
    }

    /// Its output, W.
    pub(super) const fn power(&self) -> f64 {
        self.set.reading().power
    }

    /// Its motion and its output, for the scene's hash.
    pub(super) fn mix(&self, h: &mut crate::Hasher) {
        let r = self.set.reading();
        for v in [r.rpm, r.delta, r.power, r.reactive, r.field, r.rack, self.set.own.0] {
            h.f64(v);
        }
        h.u64(u64::from(self.joined));
    }
}
