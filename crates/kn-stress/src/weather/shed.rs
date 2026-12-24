//! An off-grid shed (`validation.md` MKR-01; `weather.md` §8.2, bench 2's solar rig): two 400 W panels in series on 20 m of
//! 6 mm² cable, a charge controller, a 24 V 200 Ah iron-phosphate battery on 2 m of 35 mm², and an inverter for the shed's
//! fridge, lamps and kettle, all one network, the battery a real pack of cells on it.
//!
//! The yard's has its battery in a black steel box outside on its south wall ([`Shed::outside`], `weather-radiation.md` §3.3): the sun and the sky work
//! on that, the cells warm in it, and in a frost its controller gives them nothing while one is under 0 °C, until all are over 5 °C, since
//! lithium plates out on cold graphite.

use kn_couple_machines::PackBox;
use kn_couple_machines::grid::PackLink;
use kn_couple_weather::{Day, Panel as Side, Soaked, Tilted};
use kn_math::{DQuat, DVec3};
use kn_net::dc::{Inverter, Panel, PanelSpec, Resistor, Tracker};
use kn_net::{Domain, Handle, Network, Node};
use kn_storage::cell::Chemistry;
use kn_storage::lithium;
use kn_storage::pack::{Pack, Thermal};
use kn_units::{
    Amps, JoulesPerKelvin, Kelvin, Ohms, Radians, Seconds, SquareMeters, Volts, Watts, WattsPerKelvin,
    WattsPerSquareMeter,
};

use crate::save::part;

/// The panels' cable, both ways, and the battery's leads and inside together, Ω (IEC 60228: 6 mm² 3.08 Ω/km worked to the case's
/// 57.5 mΩ; 15 mΩ and 2 mΩ).
const STRING: f64 = 0.057_5;
const BANK: f64 = 0.017;
/// The controller's and the inverter's efficiency and the inverter's idle power, W.
const TRACKS: f64 = 0.96;
const INVERTS: f64 = 0.90;
const IDLE: Watts = Watts::new(15.0);
/// The battery: cells in series and their capacity, Ah, its charging voltage, V (3.45 a cell, where the cells' own curve ends full), and the inverter's cut-off and return.
const CELLS: usize = 8;
const HOURS: f64 = 200.0;
const CHARGES: Volts = Volts::new(27.6);
const CUTS: (Volts, Volts) = (Volts::new(21.0), Volts::new(25.0));
/// The battery's heat: 4 kg cells at about 1 kJ/(kg·K), each losing 2 W/K to a shed at 25 °C (estimates).
const CASE: Thermal = Thermal {
    heat_capacity: JoulesPerKelvin::new(4_000.0),
    adjacent: WattsPerKelvin::new(5.0),
    cooling: WattsPerKelvin::new(2.0),
    coolant: Kelvin::STANDARD_AMBIENT,
};
/// The box outside: its size, m, along the wall, up and out from it; what its steel and air take a kelvin, J/K; and its black paint's share of sunlight and
/// longwave.
const BOX: DVec3 = DVec3::new(0.7, 0.5, 0.3);
const STEEL: f64 = 1.5e4;
const PAINT: (f64, f64) = (0.90, 0.90);
/// The controller's most current, A, and where it stops charging cold cells and starts again, °C.
const MOST: Amps = Amps::new(40.0);
const FROZEN: (f64, f64) = (0.0, 5.0);
/// The shed's loads, W: what runs all day, the lamps, and the kettle.
const ALWAYS: f64 = 60.0;
const LAMPS: f64 = 40.0;
const KETTLE: f64 = 1_200.0;

/// What the shed has done.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tally {
    /// The energy its panels gave and its inverter drew, Wh.
    pub made: f64,
    /// What the inverter drew, Wh.
    pub used: f64,
    /// The battery's least charge, 0 to 1, and the least voltage at the inverter.
    pub least: f64,
    /// The least voltage at the inverter, V.
    pub lowest: f64,
}

/// The shed.
pub struct Shed {
    net: Network<f64>,
    panel: Handle<Panel>,
    tracker: Handle<Tracker>,
    inverter: Handle<Inverter>,
    bus: Node,
    link: PackLink,
    pack: Pack,
    /// The box its battery stands in outside, and that box's panels.
    case: Option<(PackBox, Soaked)>,
    /// Whether its controller holds off for cold cells.
    cold: bool,
    /// Its panels' slope and what lies on them.
    pub roof: Tilted,
    /// What it has done so far.
    pub tally: Tally,
}

/// The shed's load at `hour` of the day, W: the lamps from 18:00 to 23:00, and the kettle for half an hour at 19:00.
#[must_use]
pub fn load(hour: f64) -> Watts {
    let lamps = if (18.0..23.0).contains(&hour) { LAMPS } else { 0.0 };
    let kettle = if (19.0..19.5).contains(&hour) { KETTLE } else { 0.0 };
    Watts::new(ALWAYS + lamps + kettle)
}

impl Shed {
    /// The shed with its battery at `charge`, 0 to 1, and its panels sloped 40° to the south.
    #[must_use]
    pub fn new(charge: f64) -> Self {
        let mut net = Network::<f64>::default();
        let [string, input, bus, terminal] = [(); 4].map(|()| net.node(Domain::Electric));
        let earth = Node::REFERENCE;
        let panel = net.add(Panel::new(string, earth, PanelSpec::mono_400(), 2.0));
        net.add(Resistor::new(string, input, Ohms::new(STRING)));
        let limits = (CHARGES, MOST);
        let tracker = net.add(Tracker::new([input, earth], [bus, earth], TRACKS, limits, Volts::new(150.0)));
        let spec = lithium::cell(Chemistry::Lfp, HOURS);
        let own = 1.9 * spec.r0.value() * 8.0;
        net.add(Resistor::new(bus, terminal, Ohms::new((BANK - own).max(1e-4))));
        let link = PackLink::new(&mut net, terminal, earth);
        let inverter = net.add(Inverter::new([bus, earth], INVERTS, IDLE, CUTS, Volts::new(26.0)));
        let mut pack = Pack::new(spec.clone(), CELLS, CASE);
        for cell in pack.cells_mut() {
            cell.set_state_of_charge(&spec, charge);
        }
        let south = |d: f64| Radians::new(d * core::f64::consts::PI / 180.0);
        let roof = Tilted::new(south(40.0), south(180.0));
        let tally = Tally { least: charge, lowest: f64::MAX, ..Tally::default() };
        Self { net, panel, tracker, inverter, bus, link, pack, case: None, cold: false, roof, tally }
    }

    /// The same with its battery in a black steel box outside on its south wall, all of it at `air`.
    #[must_use]
    pub fn outside(mut self, air: Kelvin) -> Self {
        let mut stands = PackBox::new(JoulesPerKelvin::new(STEEL), air);
        let node = stands.node();
        let mut skin = Soaked::new(&mut stands.heat, None);
        // North is −z (`kn_weather_radiation`), so the box stands out from the wall along +z.
        let sides = [
            (DVec3::Z, BOX.x * BOX.y),
            (DVec3::Y, BOX.x * BOX.z),
            (DVec3::X, BOX.y * BOX.z),
            (-DVec3::X, BOX.y * BOX.z),
        ];
        for (faces, area) in sides {
            let side = Side { faces, area: SquareMeters::new(area), takes: PAINT.0, emits: PAINT.1, passes: 0.0 };
            skin.panel(&mut stands.heat, node, side, air);
        }
        self.pack.set_temperature(air.value());
        self.pack.thermal_mut().coolant = air;
        self.case = Some((stands, skin));
        self
    }

    /// Sets the weather round its box, if it has one.
    pub fn stand(&mut self, day: &Day) {
        if let Some((stands, skin)) = &mut self.case {
            skin.stand(&mut stands.heat, (DQuat::IDENTITY, DVec3::ZERO), day);
        }
    }

    /// How warm its box is inside, if it has one, its cells' least and most, and whether its controller holds off for the cold.
    #[must_use]
    pub fn cells(&self) -> (Option<Kelvin>, [Kelvin; 2], bool) {
        let all = self.pack.temperatures();
        let (least, most) = all.iter().fold((f64::MAX, 0.0_f64), |(l, m), &t| (l.min(t), m.max(t)));
        let kelvin = |t: f64| Kelvin::new(t).unwrap_or(Kelvin::STANDARD_AMBIENT);
        (self.case.as_ref().map(|(c, _)| c.temperature()), [kelvin(least), kelvin(most)], self.cold)
    }

    /// `dt` with `light` on the panels' cells, those at `cells`, and `load` on the inverter.
    pub fn step(&mut self, light: WattsPerSquareMeter, cells: Kelvin, load: Watts, dt: Seconds) {
        if let Some(panel) = self.net.get_mut(self.panel) {
            panel.shine(light, cells);
        }
        if let Some(inverter) = self.net.get_mut(self.inverter) {
            inverter.set_load(load);
        }
        self.link.before(&mut self.net, &mut self.pack, dt);
        if self.net.step(dt).is_err() {
            return;
        }
        let _ = self.link.after(&self.net, &mut self.pack, dt);
        if let Some((stands, _)) = &mut self.case {
            stands.step(&mut self.pack, dt);
            let least = self.cells().1[0].to_celsius();
            self.cold = least < FROZEN.0 || (self.cold && least < FROZEN.1);
            if let Some(tracker) = self.net.get_mut(self.tracker) {
                tracker.set_most(if self.cold { Amps::ZERO } else { MOST });
            }
        }
        let hours = dt.value() / 3_600.0;
        self.tally.made += self.makes().value() * hours;
        let volts = self.net.potential(self.bus);
        self.tally.used += self.net.get(self.inverter).map_or(0.0, |i| i.draws().value() * volts) * hours;
        self.tally.least = self.tally.least.min(self.charge());
        self.tally.lowest = self.tally.lowest.min(volts);
    }

    /// The power its panels give.
    #[must_use]
    pub fn makes(&self) -> Watts {
        self.net.get(self.panel).map_or(Watts::ZERO, Panel::power)
    }

    /// What its charge controller takes in.
    #[must_use]
    pub fn takes(&self) -> Watts {
        self.net.get(self.tracker).map_or(Watts::ZERO, Tracker::taken)
    }

    /// Its battery's charge, 0 to 1.
    #[must_use]
    pub fn charge(&self) -> f64 {
        self.pack.cells().first().map_or(0.0, kn_storage::cell::Cell::state_of_charge)
    }

    /// The voltage at its inverter.
    #[must_use]
    pub fn volts(&self) -> Volts {
        Volts::new(self.net.potential(self.bus))
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let net = self.net.save().map_err(|e| format!("saving the shed's network: {e}"))?;
        let case = self.case.as_ref().map(|(c, _)| c.heat.save()).transpose();
        let case = case.map_err(|e| format!("saving the shed's battery box: {e}"))?;
        part::write(&(net, &self.pack, &self.link, self.roof, self.tally, self.cold, case), "the shed")
    }

    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (net, case): (Vec<u8>, Option<Vec<u8>>);
        (net, self.pack, self.link, self.roof, self.tally, self.cold, case) = part::read(bytes, "the shed")?;
        if let (Some((stands, _)), Some(case)) = (&mut self.case, &case) {
            stands.heat.load(case).map_err(|e| format!("reading the shed's battery box: {e}"))?;
        }
        self.net.load(&net).map_err(|e| format!("reading the shed's network: {e}"))
    }

    /// Whether its inverter runs.
    #[must_use]
    pub fn on(&self) -> bool {
        self.net.get(self.inverter).is_some_and(Inverter::on)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// MKR-01 (`validation.md` §4): a clear day's half sine of light from 07:00 to 17:00, 706.9 W/m² at noon, on cells at 25 °C,
    /// and the shed's 2,240 Wh at its sockets. The inverter draws 2,240 / 0.9 + 15 × 24 = 2,849 Wh, the battery is down from
    /// 50 % to 38.8 % at dawn within 1.5 %, and the evening's 1,300 W pulls the inverter down by 0.97 V. The panels give the
    /// case's 800 W × 4.5 h = 3,600 Wh less the 3 % a real module loses in dim light, which the case leaves out; and as the
    /// cells fill at 26.6 V, not their nominal 25.6, the midnight's charge is the case's 61.5 % by its own energy's account.
    #[test]
    fn mkr01_a_shed_off_the_grid_for_a_day() {
        let mut shed = Shed::new(0.5);
        let (mut dawn, mut before, mut after) = (0.0, 0.0, 0.0);
        for n in 0..86_400_u32 {
            let hour = f64::from(n) / 3_600.0;
            let up = (7.0..17.0).contains(&hour);
            let sine = libm::sin(core::f64::consts::PI * (hour - 7.0) / 10.0);
            let light = if up { 706.9 * sine } else { 0.0 };
            shed.step(WattsPerSquareMeter::new(light), Kelvin::STANDARD_AMBIENT, load(hour), Seconds::new(1.0));
            match n {
                25_200 => dawn = shed.charge(),
                68_399 => before = shed.volts().value(),
                68_460 => after = shed.volts().value(),
                _ => {}
            }
        }
        let t = shed.tally;
        // What it made past its cable's 20 Wh and the controller, less what was drawn, at the cells' 26.4 V.
        let own = 0.5 + ((t.made - 20.0) * TRACKS - t.used) / (26.4 * HOURS);
        println!(
            "MKR-01: made {:.0} Wh, used {:.0} Wh, dawn {:.1} %, midnight {:.1} %, sag {:.2} V to {after:.2} V",
            t.made,
            t.used,
            dawn * 100.0,
            shed.charge() * 100.0,
            before - after
        );
        assert!((0.95..0.98).contains(&(t.made / 3_600.0)), "{} Wh", t.made);
        assert!((t.used / 2_849.0 - 1.0).abs() < 0.02, "{} Wh", t.used);
        // What the cells lose between a charge at 26.9 V and a draw at 26 is not in that account.
        let lost = own - shed.charge();
        assert!((dawn - 0.388).abs() < 0.015 && (0.0..0.025).contains(&lost), "{dawn} {}, {own}", shed.charge());
        assert!((before - after - 0.97 + 0.07).abs() < 0.1 && shed.on(), "{before} V to {after} V");
    }

    /// Its battery outside at −15 °C: the sun on its panels goes nowhere, since a cell under 0 °C must not be charged. In the summer's sun its box warms, and
    /// it charges again once the cells are over 5 °C.
    #[test]
    fn it_does_not_charge_a_frozen_battery() {
        use crate::machines::oil_tank::Site;
        let frost = Site::Frost.day();
        let mut shed = Shed::new(0.5).outside(frost.air.0);
        let mut hour = |site: Site, hours: u32| {
            shed.stand(&site.day());
            for _ in 0..3_600 * hours {
                shed.step(WattsPerSquareMeter::new(500.0), Kelvin::STANDARD_AMBIENT, Watts::ZERO, Seconds::new(1.0));
            }
            let (_, [least, _], cold) = shed.cells();
            (least.to_celsius(), cold, shed.charge())
        };
        let (frozen, holds, stays) = hour(Site::Frost, 2);
        let (thawed, still, fills) = hour(Site::Summer, 4);
        println!("{frozen:.1} °C {holds} {stays:.3}, then {thawed:.1} °C {still} {fills:.3}");
        assert!(frozen < -8.0 && holds && stays < 0.5);
        assert!(thawed > 10.0 && !still && fills > 0.52);
    }
}
