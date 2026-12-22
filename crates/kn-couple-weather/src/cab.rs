//! A cab's own climate (`person-physiology-camera.md` §1.2, `weather-radiation.md` §3.3): shut in the sun its glass lets light in onto the dash and the seats,
//! whose heat the air cannot carry off, and it bakes; in frost its heater's core takes heat out of the engine's coolant and its blower brings it in; and an
//! open door or window lets the day through.
//!
//! It is a heat network of the machine's kind (`kn_net::heat`): the glass, the roof with its lining, what the sun falls on inside and the air, the
//! outside of it [`Soaked`]'s. Fresh air comes in three ways, each carrying `ṁ c_p` of the difference:
//!
//! - **Its vents,** shut, with what its doors and floor pass through in the shade.
//! - **What stands open.** One side of a room open `A` m² changes `0.025 A V` m³/s with a wind `V` past it, or by the warmth inside alone
//!   `(C_d A / 3) √(g H ΔT / T)` with `C_d` 0.61, whichever is more (BS 5925:1991, tables 9 and 10).
//! - **The blower,** through the heater's core: a cross-flow exchanger (`kn_net::heat::effectiveness`) between the coolant and the day's air.
//!
//! [`CabSpec::PICKUP`]'s sizes are an ordinary double cab's and its inside films ISO 6946:2017's still-air ones: estimates. A shut car's air stands about 22 K over
//! the day's after an hour in the sun, four fifths of it in the first half (C. McLaren, J. Null and J. Quinn, "Heat stress from enclosed vehicles",
//! *Pediatrics* 116(1), 2005), which its test holds it to.

use kn_math::{DQuat, DVec3, det};
use kn_net::heat::{Conductance, HeatCapacity, HeatSource, Outside, Sky, effectiveness};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{
    CubicMetersPerSecond, JoulesPerKelvin, Kelvin, MetersPerSecond, Seconds, SquareMeters, Watts, WattsPerKelvin,
    WattsPerSquareMeter,
};

use crate::soak::{Day, Panel, Soaked};

/// The longest step of its network, s.
const STEP: f64 = 10.0;
/// Air's heat, J/(m³·K), and the gravity that lifts it, m/s².
const AIR: f64 = 1.2 * 1_005.0;
const GRAVITY: f64 = 9.806_65;
/// How tall an open door or window stands, m, and its discharge coefficient (BS 5925:1991).
const TALL: f64 = 0.8;
const DISCHARGE: f64 = 0.61;
/// The heat a seated driver gives the air, W: 1.2 met over 1.9 m², less what they sweat and breathe out (ASHRAE Handbook, *Fundamentals*, ch. 18: 70 W).
const PERSON: f64 = 70.0;
/// The way the blower's air spreads in, m²: past a driver it is this wide.
const SPREAD: f64 = 0.5;

/// A cab's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CabSpec {
    /// Its panes, each the way it faces, body axes, and its area, m²: the windscreen, the back light and the sides.
    pub panes: [(DVec3, f64); 4],
    /// The shares of sunlight its glass lets through to stay inside and takes in, and its longwave emissivity.
    pub glass: [f64; 3],
    /// Its roof's area, m², and the shares of sunlight it takes in and of longwave it gives out.
    pub roof: [f64; 3],
    /// What the glass, the roof with its lining, the skin of the dash and seats, and the air hold, J/K.
    pub holds: [f64; 4],
    /// How freely the air inside takes heat from the glass, from the roof through its lining, and from the dash and seats, W/K.
    pub takes: [f64; 3],
    /// How freely the dash and seats glow at the glass, and the air gives its heat out through shut vents, doors and floor, W/K.
    pub gives: [f64; 2],
    /// Its heater core's conductance, W/K.
    pub core: f64,
}

impl CabSpec {
    /// A pickup's double cab, painted black: 3.1 m² of 4 mm green glass that lets through 0.60 of the sun, 0.15 of which a dark trim throws back out; 31 kg of it,
    /// 14 kg of roof with 3 kg of lining, 3 m³ of air; a core that gives 6 kW at 90 K and full blast.
    pub const PICKUP: Self = Self {
        panes: [
            (DVec3::new(0.80, 0.60, 0.0), 1.0),
            (DVec3::new(-0.98, 0.20, 0.0), 0.5),
            (DVec3::new(0.0, 0.34, 0.94), 0.8),
            (DVec3::new(0.0, 0.34, -0.94), 0.8),
        ],
        glass: [0.51, 0.33, 0.84],
        roof: [2.2, 0.98, 0.98],
        holds: [26e3, 11e3, 24e3, 3.6e3],
        takes: [24.0, 6.0, 38.0],
        gives: [20.0, 14.0],
        core: 100.0,
    };
}

/// How a cab is set.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Controls {
    /// How much of its doors and windows stands open.
    pub open: SquareMeters,
    /// What the blower brings in.
    pub blower: CubicMetersPerSecond,
    /// The coolant at its heater's tap, and what the flow through the core carries for each kelvin; none with the tap shut.
    pub coolant: Option<(Kelvin, WattsPerKelvin)>,
    /// How many sit in it.
    pub people: u8,
}

/// What it is like inside.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Within {
    /// The air's temperature.
    pub air: Kelvin,
    /// The mean temperature of the glass, the lining and the trim, by their areas: what a body in there radiates to.
    pub radiant: Kelvin,
    /// How fast the air moves past someone in it.
    pub speed: MetersPerSecond,
}

/// A cab.
pub struct Cab {
    spec: CabSpec,
    net: Network<f64>,
    outside: Soaked,
    /// The glass, the roof, the trim and the air.
    parts: [Handle<HeatCapacity>; 4],
    /// The day's air through what is open and the shut vents, and the blower's.
    ways: [Handle<Outside>; 2],
    people: Handle<HeatSource>,
    set: Controls,
    drawn: Watts,
}

/// Air at `air` carrying `ua` for each kelvin.
fn through(air: Kelvin, ua: f64) -> Sky {
    let none = (Watts::new(0.0), WattsPerSquareMeter::new(0.0));
    Sky { air, ua: WattsPerKelvin::new(ua), sunlight: none.0, longwave: none.1 }
}

impl Cab {
    /// One of `spec`, as warm as the air at `start` all through.
    #[must_use]
    pub fn new(spec: CabSpec, start: Kelvin) -> Self {
        let mut net = Network::default();
        let nodes = [(); 4].map(|()| net.node(Domain::Thermal));
        let [glass, roof, trim, air] = nodes;
        let mut hold = |node: Node, holds: f64| net.add(HeatCapacity::new(node, JoulesPerKelvin::new(holds), start));
        let [a, b, c, d] = spec.holds;
        let parts = [hold(glass, a), hold(roof, b), hold(trim, c), hold(air, d)];
        for (node, freely) in [glass, roof, trim].into_iter().zip(spec.takes) {
            net.add(Conductance::new(node, air, WattsPerKelvin::new(freely)));
        }
        let [glow, vents] = spec.gives;
        net.add(Conductance::new(trim, glass, WattsPerKelvin::new(glow)));
        let ways = [vents, 0.0].map(|ua| net.add(Outside::new(air, SquareMeters::new(0.0), 0.0, through(start, ua))));
        let people = net.add(HeatSource::new(air));
        let mut outside = Soaked::new(&mut net, Some(trim));
        for (faces, area) in spec.panes {
            let [passes, takes, emits] = spec.glass;
            let pane = Panel { faces: faces.normalize(), area: SquareMeters::new(area), takes, emits, passes };
            outside.panel(&mut net, glass, pane, start);
        }
        let [area, takes, emits] = spec.roof;
        let top = Panel { faces: DVec3::Y, area: SquareMeters::new(area), takes, emits, passes: 0.0 };
        outside.panel(&mut net, roof, top, start);
        Self { spec, net, outside, parts, ways, people, set: Controls::default(), drawn: Watts::new(0.0) }
    }

    /// How it is set.
    #[must_use]
    pub const fn set(&self) -> &Controls {
        &self.set
    }

    /// Sets it.
    pub fn adjust(&mut self, set: Controls) {
        self.set = set;
    }

    /// Whether it stands under a roof.
    pub fn house(&mut self, indoors: bool) {
        self.outside.indoors = indoors;
    }

    /// `dt` passes in `day`, the machine turned as `rotation` and moving at `v`, m/s.
    pub fn stand(&mut self, day: &Day, (rotation, v): (DQuat, DVec3), dt: Seconds) {
        let (outside, wind) = day.air;
        let still = self.within().air.value() - outside.value();
        let open = self.set.open.value().max(0.0);
        let lifted = DISCHARGE / 3.0 * det::sqrt(GRAVITY * TALL * still.abs() / outside.value());
        let changed = open * lifted.max(0.025 * (wind - v).length());
        let blown = self.set.blower.value().max(0.0) * AIR;
        let warmed = self.set.coolant.map_or(0.0, |(coolant, carries)| {
            let (low, high) = (blown.min(carries.value()), blown.max(carries.value()));
            effectiveness(low, high, self.spec.core) * low * (coolant.value() - outside.value())
        });
        self.drawn = Watts::new(warmed);
        let supply =
            if blown > 0.0 { Kelvin::new(outside.value() + warmed / blown).unwrap_or(outside) } else { outside };
        let [_, vents] = self.spec.gives;
        for (way, sky) in self.ways.into_iter().zip([through(outside, vents + changed * AIR), through(supply, blown)]) {
            if let Some(way) = self.net.get_mut(way) {
                way.set(sky);
            }
        }
        if let Some(people) = self.net.get_mut(self.people) {
            people.power = Watts::new(PERSON * f64::from(self.set.people));
        }
        self.outside.stand(&mut self.net, (rotation, v), day);
        let steps = (dt.value() / STEP).ceil().max(1.0);
        let mut left = steps;
        while left > 0.0 {
            left -= 1.0;
            let _ = self.net.step(Seconds::new(dt.value() / steps));
        }
    }

    /// The heat its heater took out of the coolant over the last step, for the engine's own network.
    #[must_use]
    pub const fn drawn(&self) -> Watts {
        self.drawn
    }

    /// What it is like inside.
    #[must_use]
    pub fn within(&self) -> Within {
        let at = |h: Handle<HeatCapacity>| self.net.get(h).map_or(Kelvin::STANDARD_AMBIENT, HeatCapacity::temperature);
        let [glass, roof, trim, air] = self.parts.map(at);
        let panes: f64 = self.spec.panes.iter().map(|(_, area)| area).sum();
        let [lining, ..] = self.spec.roof;
        // The dash, the seats, the doors' trim and the floor: twice the roof.
        let areas = [panes, lining, 2.0 * lining];
        let whole: f64 = areas.iter().sum();
        let mean = [glass, roof, trim].iter().zip(areas).map(|(t, a)| t.value() * a).sum::<f64>() / whole;
        Within {
            air,
            radiant: Kelvin::new(mean).unwrap_or(air),
            speed: MetersPerSecond::new((self.set.blower.value().max(0.0) / SPREAD).max(0.1)),
        }
    }

    /// Its state as bytes.
    ///
    /// # Errors
    /// Where its network cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        self.net.save().map_err(|e| format!("saving a cab's heat: {e}"))
    }

    /// Goes on from [`Self::save`]'s bytes, set as `set` was then.
    ///
    /// # Errors
    /// Where they are not a cab's of its make.
    pub fn load(&mut self, bytes: &[u8], set: Controls) -> Result<(), String> {
        self.set = set;
        self.net.load(bytes).map_err(|e| format!("loading a cab's heat: {e}"))
    }
}

#[cfg(test)]
mod tests;
