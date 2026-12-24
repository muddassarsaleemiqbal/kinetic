//! A loader's payload weigher: what is in the bucket, worked out from the lift cylinders' pressure as the arms rise
//! through a band of their travel at a steady speed, the way weighing systems on loaders and handlers work.
//!
//! A weigher taps both ends of the lift cylinders and watches the rods. While the arms rise through the band it was
//! set up for, it averages the force the oil makes on the rods. Take away what the empty arms and bucket take, and
//! what is left is the load, through the arms' leverage. The pins and seals take their share both ways, so a weighing
//! on the way up reads high and one on the way down reads low by about the same; averaging the two cancels it, which
//! is why a careful weighing is made in both directions. Weighed off the band, or with the arms being snatched about,
//! it has nothing to go on and says so.
//!
//! Set-up and the sizes of the band are a machine's own, so they are the spec's. What a weigher reads is only as good
//! as the leverage it was given: the arms' geometry changes through the travel, and a real system fits a curve to it.
//! This one takes one number for the band it weighs over, which is what a band is for.
//!
//! A machine that weighs as it drives rocks on its tyres, and all it lifts feels heavier and lighter by turns. A weigher made for that has an
//! accelerometer at its arms' end ([`Weigher::watch_felt`]), and sets what it reads against how heavy things were on the way up.

use kn_units::{Kilograms, Meters, MetersPerSecond, Newtons, Pascals, Seconds};

/// How much of the band a weighing has to cover to count: a real system weighs over the whole of it, and this leaves
/// a little for the arms settling at either end (estimate).
const COVERS: f64 = 0.8;

/// How a machine's weigher is set up.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WeigherSpec {
    /// The lift cylinders' bore.
    pub bore: Meters,
    /// Their rod.
    pub rod: Meters,
    /// How many of them work the arms.
    pub rams: f64,
    /// What the empty arms and bucket take from the rods over the band, N: the weigher's calibration.
    pub empty: Newtons,
    /// What the pins, seals and hoses take over the band, N, the same size either way.
    pub friction: Newtons,
    /// What greased pins take besides, as a share of the rods' force: they rub by what they bear.
    pub rub: f64,
    /// The rod speeds it will weigh between, m/s.
    pub band: (MetersPerSecond, MetersPerSecond),
    /// The rod travel it weighs over, m: from where it starts gathering to where it finishes.
    pub over: (Meters, Meters),
    /// What a kilogram in the bucket takes from the rods over the band, N/kg: gravity through the arms' leverage.
    pub lever: f64,
}

impl WeigherSpec {
    /// The force the oil makes along the rods at `pressures`, cap end first, N.
    #[must_use]
    pub fn force(&self, pressures: [Pascals; 2]) -> Newtons {
        let area = |d: Meters| core::f64::consts::PI * 0.25 * d.value() * d.value();
        let cap = area(self.bore);
        let ring = cap - area(self.rod);
        Newtons::new(self.rams * (pressures[0].value() * cap - pressures[1].value() * ring))
    }
}

/// What a weighing came to and which way the arms were moving.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Weighing {
    /// What the weigher made of the load, kg.
    pub load: Kilograms,
    /// True when the arms were rising.
    pub rising: bool,
}

/// A payload weigher watching one machine's arms.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Weigher {
    spec: WeigherSpec,
    /// The work the oil did on the rods so far, J, over how far, m, and how long, s: its force is taken by the metre, not by the second, so that
    /// rods that pick up speed over the band count no more for where they were slow.
    sum: f64,
    way: f64,
    span: f64,
    /// How heavy things were over that way, as a share of what they are at rest, m.
    heft: f64,
    /// How long the rods have gone at another speed since, s: the machine shook on its tyres.
    lost: f64,
    /// Where the rods stood when the gathering started and where they stand now, m.
    from: f64,
    to: f64,
    /// Which way the arms were going when the gathering started.
    rising: bool,
    /// The last weighing each way, kg, and the last of all.
    up: Option<f64>,
    down: Option<f64>,
    last: Option<Weighing>,
}

impl Weigher {
    /// A weigher set up as `spec` says, with nothing weighed yet.
    #[must_use]
    pub fn new(spec: WeigherSpec) -> Self {
        Self {
            spec,
            sum: 0.0,
            way: 0.0,
            span: 0.0,
            heft: 0.0,
            lost: 0.0,
            from: 0.0,
            to: 0.0,
            rising: true,
            up: None,
            down: None,
            last: None,
        }
    }

    /// How it is set up.
    #[must_use]
    pub fn spec(&self) -> WeigherSpec {
        self.spec
    }

    /// What it last made of the load, until the arms move again off the band.
    #[must_use]
    pub fn weighed(&self) -> Option<Weighing> {
        self.last
    }

    /// What it made of the load the last time the arms rose with it, kg.
    #[must_use]
    pub fn raised(&self) -> Option<Kilograms> {
        self.up.map(Kilograms::new)
    }

    /// The load from a weighing each way, kg, with what the pins and seals take cancelled between them. `None` until
    /// the arms have been weighed rising and falling.
    #[must_use]
    pub fn both(&self) -> Option<Kilograms> {
        let (up, down) = (self.up?, self.down?);
        Some(Kilograms::new(0.5 * (up + down)))
    }

    /// Forgets every weighing, as a fresh load asks for.
    pub fn clear(&mut self) {
        (self.sum, self.way, self.span, self.lost, self.heft) = (0.0, 0.0, 0.0, 0.0, 0.0);
        self.up = None;
        self.down = None;
        self.last = None;
    }

    /// Watches the arms for `dt`: the lift cylinders' `pressures`, cap end first, and where the rods stand and how
    /// fast they go. A weighing finishes when the rods leave the band of travel they were gathered over.
    pub fn watch(&mut self, pressures: [Pascals; 2], at: Meters, speed: MetersPerSecond, dt: Seconds) {
        self.watch_felt(pressures, at, speed, 1.0, dt);
    }

    /// [`Self::watch`] with an accelerometer at the arms' end: `heft` is how heavy things are there now, one for as heavy as they are at rest.
    pub fn watch_felt(&mut self, pressures: [Pascals; 2], at: Meters, speed: MetersPerSecond, heft: f64, dt: Seconds) {
        let (low, high) = (self.spec.band.0.value(), self.spec.band.1.value());
        let steady = (low..=high).contains(&speed.value().abs());
        let (from, to) = (self.spec.over.0.value(), self.spec.over.1.value());
        let inside = (from..=to).contains(&at.value());
        if steady && inside {
            if self.span == 0.0 {
                self.rising = speed.value() > 0.0;
                self.from = at.value();
            }
            if self.rising == (speed.value() > 0.0) {
                let way = speed.value().abs() * dt.value();
                self.sum += self.spec.force(pressures).value() * way;
                self.way += way;
                self.heft += heft * way;
                self.span += dt.value();
                self.to = at.value();
                return;
            }
        } else if inside && self.span > 0.0 {
            // A moment's shake does not spoil it: what is gathered of the rest counts, if that is most of it.
            self.lost += dt.value();
            return;
        }
        self.finish();
    }

    /// Works out the load from what was gathered, if most of the band was covered, and most of the time steadily.
    fn finish(&mut self) {
        let band = self.spec.over.1.value() - self.spec.over.0.value();
        let steady = self.span >= COVERS * (self.span + self.lost);
        if self.way > 0.0 && self.heft > 0.0 && steady && (self.to - self.from).abs() >= COVERS * band {
            let up = if self.rising { 1.0 } else { -1.0 };
            let lifts = self.sum * (1.0 - up * self.spec.rub) - up * self.spec.friction.value() * self.way;
            let load = (lifts / self.heft - self.spec.empty.value()) / self.spec.lever;
            if self.rising {
                self.up = Some(load);
            } else {
                self.down = Some(load);
            }
            self.last = Some(Weighing { load: Kilograms::new(load), rising: self.rising });
        }
        (self.sum, self.way, self.span, self.lost, self.heft) = (0.0, 0.0, 0.0, 0.0, 0.0);
    }
}

#[cfg(test)]
mod tests;
