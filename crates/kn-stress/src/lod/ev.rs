//! An electric car on a street's charging post: its pack cell by cell (`specs::ev_pack`) behind an 11 kW three-phase
//! on-board charger. The charger holds a constant current, then the pack's top voltage, and draws its power from the
//! grid; it lets go when the supply leaves its band and starts again a while after it returns.
//!
//! Far away the pack is stepped at 60 or 10 Hz, each step covering the ticks since its last (`lod-networks.md` §5), so
//! it takes every coulomb it is given at any rate; whatever changes, a supply that leaves its band or comes back to it, is
//! met on its own tick. Its charger stands as one impedance between two of its steps, so a street of cars charging
//! leaves the grid's matrix as it was at most ticks.

use kn_lod_net::Cadence;
use kn_math::Complex;
use kn_net::ac::Rectifier;
use kn_net::{Handle, Network, Node};
use kn_storage::cell::Chemistry;
use kn_storage::lithium::cell;
use kn_storage::pack::Pack;
use kn_units::{Amps, Seconds, Volts, Watts};

use crate::machines::specs::{EV_AMP_HOURS, ev_pack};

/// The charger's efficiency and its DC current limit, A (11 kW into a 355 V pack; estimates of an on-board charger), and
/// the pack's top voltage, V.
pub(super) const EFFICIENCY: f64 = 0.94;
const CURRENT: f64 = 30.0;
const TOP: f64 = 4.2 * 96.0;
/// The supply's band, shares of its 400 V line to line: the charger lets go outside the first, and comes back inside
/// the second (EN 50160 allows a supply ±10 %; the lower limits are estimates of a charger's own).
const LETS_GO: (f64, f64) = (0.80, 1.15);
const COMES_BACK: (f64, f64) = (0.85, 1.10);
/// Steps the supply must have been good before it starts again: 2 s, and up to 2 s more by the car, so a street's cars
/// do not all start at once.
const WAITS: u64 = 480;

/// A car charging.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Ev {
    pack: Pack,
    post: Handle<Rectifier>,
    pub(super) street: usize,
    pub(super) at: (f64, f64),
    key: u64,
    cadence: Cadence,
    divisor: u64,
    /// Whether it charges now, and since when the supply has been good.
    pub(super) on: bool,
    good: Option<u64>,
    /// The current into the pack, A, and the power it asks of the post for it, W.
    current: f64,
    asks: f64,
    /// What the post has given it, J, and what has gone into the pack at its last step, J and C.
    pub(super) given: f64,
    taken: f64,
    coulombs: f64,
}

impl Ev {
    /// A car numbered `key` on a post at `bus`, its pack between a third and four fifths full; `None` if a pack cannot be
    /// built.
    pub(super) fn new(net: &mut Network<Complex>, bus: [Node; 4], key: u64, at: (usize, (f64, f64))) -> Option<Self> {
        let [a, b, c, _] = bus;
        let mut pack = ev_pack()?;
        pack.spread(key, 0.01, 0.05);
        let full = 1.0 / 3.0 + 0.45 * f64::from(u32::try_from(key * 7 % 20).unwrap_or(0)) / 20.0;
        let spec = cell(Chemistry::Nmc, EV_AMP_HOURS);
        for c in pack.cells_mut() {
            c.set_state_of_charge(&spec, full);
        }
        let post = net.add(Rectifier::new([a, b, c], Volts::new(400.0)));
        let (street, at) = at;
        Some(Self {
            pack,
            post,
            street,
            at,
            key,
            cadence: Cadence::new(1, key, 0),
            divisor: 1,
            on: false,
            good: None,
            current: 0.0,
            asks: 0.0,
            given: 0.0,
            taken: 0.0,
            coulombs: 0.0,
        })
    }

    /// The step `now`'s end, `tick` long: what the post gave is counted, the supply is judged, and the pack is stepped if
    /// its cadence at `divisor` is due.
    pub(super) fn step(&mut self, net: &mut Network<Complex>, now: u64, tick: f64, divisor: u64) {
        let Some(post) = net.get(self.post) else { return };
        self.given += post.input().re * tick;
        let supply = post.line_voltage().value() / 400.0;
        let within = |(least, most): (f64, f64)| supply > least && supply < most;
        let was = self.on;
        if self.on && !within(LETS_GO) {
            (self.on, self.good) = (false, None);
        } else if !self.on {
            self.good = if within(COMES_BACK) { self.good.or(Some(now)) } else { None };
            self.on = self.good.is_some_and(|since| now >= since + WAITS + self.key * 37 % WAITS);
        }
        // Whatever changes brings the pack up to now at the current it has carried since its last step; at rest, waiting
        // for its supply, it is stepped no oftener than it is charging.
        let mut due = if divisor < self.divisor { self.cadence.set_divisor(divisor, self.key, now) } else { None };
        if divisor > self.divisor {
            let _ = self.cadence.set_divisor(divisor, self.key, now);
        }
        self.divisor = divisor;
        due = due.or_else(|| self.cadence.due(now)).or_else(|| (was != self.on).then(|| now - self.cadence.last()));
        let Some(ticks) = due.filter(|&t| t > 0) else { return };
        self.cadence.stepped(now);
        self.charge(tick * f64::from(u32::try_from(ticks).unwrap_or(u32::MAX)));
        if let Some(post) = net.get_mut(self.post) {
            post.hold(divisor > 1);
            post.set_power(Watts::new(self.asks));
        }
    }

    /// The pack over the last `dt` seconds at the current it carried, then the current it carries until its next step
    /// and what the charger asks of the post for it.
    fn charge(&mut self, dt: f64) {
        let h = Seconds::new(dt);
        let volts = self.pack.advance(Amps::new(-self.current), h).value();
        self.taken += volts * self.current * dt;
        self.coulombs += self.current * dt;
        let allowed = self.pack.limits().map_or(CURRENT, |(_, c)| kn_math::det::min(c.value(), CURRENT));
        self.current = match self.pack.stamp(h).filter(|_| self.on) {
            Some((e, r)) if r.value() > 0.0 => kn_math::det::clamp((TOP - e.value()) / r.value(), 0.0, allowed),
            _ => 0.0,
        };
        self.asks = volts * self.current / EFFICIENCY;
    }

    /// What has gone into its pack by step `now`, J, and the charge, C: since its last step at the current it carries.
    pub(super) fn charged(&self, now: u64, tick: f64) -> (f64, f64) {
        let since = tick * f64::from(u32::try_from(now.saturating_sub(self.cadence.last())).unwrap_or(0));
        (self.taken + self.asks * EFFICIENCY * since, self.coulombs + self.current * since)
    }

    /// Its pack, its power and its charge, for the scene's hash.
    pub(super) fn mix(&self, h: &mut crate::Hasher) {
        for v in self.pack.volts() {
            h.f64(*v);
        }
        for v in [self.asks, self.given, self.taken, self.coulombs] {
            h.f64(v);
        }
        h.u64(u64::from(self.on));
    }
}
