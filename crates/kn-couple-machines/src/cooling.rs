//! An engine's cooling as a placed circuit in the network solver (`machines-engines.md` §5): a pump on the crank drives the
//! coolant through the block's jacket to a wax thermostat, which sends it back by a bypass while it is cold and through the
//! radiator once it is warm; a fan on a viscous clutch and the ram of the way draw air through the core; and a closed
//! header with a spring-loaded cap takes the coolant's swelling. The block's metal, hot from the engine's walls, is what
//! the engine sees as its water (`kn_engine::engine::Inputs::t_coolant`), so whatever stops the heat on its way out, a
//! slipped belt, a stuck thermostat, a core full of chaff, a hole in a hose, comes back to the engine as a hotter block, and
//! from there to its walls, its gasket and its oil.
//!
//! - **Water:** [`Impeller`], [`Thermostat`] and orifices between three nodes, the pump's inlet, the jacket and the core;
//!   [`Header`] at the pump's inlet holds the whole circuit's liquid and the gas over it.
//! - **Heat:** the block, the coolant and what leaves the core as three heat capacities; the block gives its heat to the
//!   coolant over the wetted wall (as the flow to the 0.8, Dittus and Boelter), the coolant carries it, and the core gives
//!   it to the air by effectiveness and NTU ([`CrossFlowExchanger`]).
//! - **Boiling** (`steam`): coolant hotter than it can be at the header's pressure flashes, as much as its spare heat
//!   makes. The steam presses the header's gas together until the cap lifts: first the air goes, then the coolant the
//!   steam pushes ahead of it, and once that is out, the steam. What is gone is gone: the circuit cools down short.
//! - **Fording** ([`Cooling::wade`]): the core's and the fan's sunk share pass water (`kn_aero_duct::Dip`), which cools the
//!   core all at once, all but stops the fan on its clutch and bends its blades forward; far enough and they cut the core.
//! - **Gas in the water** (steam, air drawn in after a leak, or a failed gasket's gas) uncovers the jacket's walls from the
//!   top and robs the pump of its head, so an engine short of water stops cooling well before it is dry.
//!
//! The spec's numbers without a citation are estimates (`docs/decisions.md` §608).

mod steam;
#[cfg(test)]
mod tests;

use kn_aero_duct::{Blades, Dip, Duct, Fan, ViscousClutch};
use kn_math::{DVec3, det};
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_fluid::{COOLANT, Header, Impeller, Orifice, Thermostat};
use kn_net_heat::{Conductance, Convection, CrossFlowExchanger, HeatCapacity, HeatSource, Transport};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, JoulesPerKelvin, JoulesPerKilogramKelvin, Kelvin, KilogramsPerCubicMeter,
    KilogramsPerSecond, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, Pascals, RadiansPerSecond, Seconds,
    SquareMeters, Watts, WattsPerKelvin,
};

use steam::Gases;

/// Air's specific heat, J/(kg·K).
const AIR_HEAT: f64 = 1_005.0;
/// Water's, J/(kg·K).
const WATER_HEAT: f64 = 4_186.0;
/// A 50 % glycol coolant's volume expansion, 1/K (ASHRAE *Handbook: Fundamentals*, ch. 31, from its density at 20 and
/// 90 °C).
const SWELLS: f64 = 6.0e-4;
/// The share of the circuit's volume that, gas instead of coolant, leaves the pump's eye dry (estimate).
const DRY: f64 = 0.25;
/// The wall's conductance to coolant that stands still, over its rated flow's (estimate).
const STILL: f64 = 0.08;
/// How high the circuit stands from the bottom of the radiator to the top hose, m (estimate), and gravity.
const HEIGHT: f64 = 0.55;
const GRAVITY: f64 = 9.806_65;
/// The share of the circuit's coolant below its cylinder head, and the head of what stands over that in a full one, Pa (estimates: a
/// header 0.3 m up).
const HEAD: f64 = 0.6;
const STANDS: f64 = 3e3;
/// How many times the core gives its heat with water on its fins instead of air: the air's side is about four fifths of its
/// resistance (Kays and London, *Compact Heat Exchangers*, 3rd ed., 1984, ch. 2), and water all but takes that away.
const WET_CORE: f64 = 5.0;
/// The hole the blades cut in the core, m² (estimate: a few tubes), and how far below the top hose, m.
const CUT: (f64, f64) = (1e-4, 0.4);
/// The cap's opening once lifted, m² (an 8 mm hole).
const CAP: f64 = 5e-5;

/// How an engine's cooling circuit is built.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CoolingSpec {
    /// The pump's shut-off head, its free delivery and the crank speed both are at.
    pub pump: (Pascals, CubicMetersPerSecond, RadiansPerSecond),
    /// The thermostat's full opening, where it starts to open and where it is open, and its wax's lag.
    pub thermostat: (SquareMeters, Kelvin, Kelvin, Seconds),
    /// The core's passages as one opening, and the bypass's.
    pub passages: [SquareMeters; 2],
    /// How long and how wide the way round the circuit is, in all.
    pub lines: (Meters, Meters),
    /// The coolant in the block's jacket, in the whole circuit, and the header's own room.
    pub volumes: [CubicMeters; 3],
    /// How much of the header is filled, cold.
    pub fill: f64,
    /// What the block's metal holds.
    pub block: JoulesPerKelvin,
    /// The jacket's conductance from the metal to the coolant at the pump's rated flow.
    pub jacket: WattsPerKelvin,
    /// The block's loss to the air round it.
    pub skin: WattsPerKelvin,
    /// The core's conductance to the air.
    pub core: WattsPerKelvin,
    /// The air's way through the core, the fan and its clutch.
    pub air: (Duct, Fan, ViscousClutch),
    /// The fan's moment of inertia, kg·m², and its pulley's turns to one of the crank's.
    pub fan: (f64, f64),
    /// The fan's blades, and the gap from their tips to the core.
    pub blades: (Blades, Meters),
    /// The pressure the cap lifts at.
    pub cap: Pascals,
}

impl CoolingSpec {
    /// The cooling of a diesel that gives `heat` W to its water at full load, at a crank speed of `rated`: a tractor's or a
    /// lorry's 4.5 L at 70 kW, everything in proportion to the heat.
    #[must_use]
    pub fn diesel(heat: Watts, rated: RadiansPerSecond) -> Option<Self> {
        let x = heat.value() / 70e3;
        let side = det::sqrt(x.max(0.0));
        let duct = Duct { area: SquareMeters::new(0.40 * x), losses: 16.0, ram: 0.6, through: -DVec3::X, shutter: 1.0 };
        let fan = Fan {
            diameter: Meters::new(0.60 * side),
            shutoff: 0.017,
            free_delivery: 0.06,
            efficiency: 0.6,
            windage: 0.002,
        };
        let clutch = ViscousClutch {
            cold: NewtonMeterSecondsPerRadian::new(0.012 * x * x),
            ratio: 14.0,
            engage: Kelvin::from_celsius(55.0)?,
            locked: Kelvin::from_celsius(75.0)?,
        };
        Some(Self {
            pump: (Pascals::new(0.9e5), CubicMetersPerSecond::new(6.0e-3 * x), rated),
            thermostat: (
                SquareMeters::new(5e-4 * x),
                Kelvin::from_celsius(82.0)?,
                Kelvin::from_celsius(94.0)?,
                Seconds::new(15.0),
            ),
            passages: [SquareMeters::new(1.1e-3 * x), SquareMeters::new(2.5e-4 * x)],
            lines: (Meters::new(3.0), Meters::new(0.040 * side)),
            volumes: [7e-3, 15e-3, 4e-3].map(|v| CubicMeters::new(v * x)),
            fill: 0.4,
            block: JoulesPerKelvin::new(160e3 * x),
            jacket: WattsPerKelvin::new(7e3 * x),
            skin: WattsPerKelvin::new(25.0 * x),
            core: WattsPerKelvin::new(3.2e3 * x),
            air: (duct, fan, clutch),
            fan: (0.10 * x * x, 1.3),
            blades: (Blades::NYLON, Meters::new(0.035)),
            cap: Pascals::new(1.1e5),
        })
    }
}

/// What works on a cooling circuit over a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoolingInputs {
    /// The crank's speed, rad/s.
    pub omega: f64,
    /// The engine's heat to its water (`Outputs::q_coolant`), W.
    pub heat: f64,
    /// Heat put straight into the coolant: an oil cooler's, an EGR cooler's, W.
    pub cooler: f64,
    /// Gas from a failed head gasket (`Outputs::gas_to_coolant`), kg/s.
    pub gas: f64,
    /// The air's velocity past the machine, its axes, m/s, its density and its temperature.
    pub air: (DVec3, KilogramsPerCubicMeter, Kelvin),
}

/// What can go wrong with it from outside.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CoolingFaults {
    /// False once the belt that turns the pump and the fan is gone.
    pub belt: bool,
    /// Where the thermostat is stuck, 0 shut to 1 open.
    pub thermostat: Option<f64>,
    /// The share of the core's face that chaff, mud or a sheet of cardboard covers.
    pub covered: f64,
    /// A hole in the top hose, or lower.
    pub hole: SquareMeters,
    /// The share of the bottom hose's bore that is open: 1 but where something presses on it.
    #[serde(default = "whole")]
    pub hose: f64,
    /// How far below the top hose that hole is: what stands over it runs out of it by its own weight.
    pub depth: Meters,
    /// False with the cap off or its spring broken.
    pub cap: bool,
    /// False once the fan has lost its blades.
    pub fan: bool,
}

/// A hose nothing presses on.
const fn whole() -> f64 {
    1.0
}

impl Default for CoolingFaults {
    fn default() -> Self {
        Self {
            belt: true,
            thermostat: None,
            covered: 0.0,
            hole: SquareMeters::ZERO,
            hose: 1.0,
            depth: Meters::ZERO,
            cap: true,
            fan: true,
        }
    }
}

/// The water round a radiator.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ford {
    /// How deep the fan's lowest point is under.
    pub depth: Meters,
    /// The water's density.
    pub density: KilogramsPerCubicMeter,
    /// Its temperature.
    pub temperature: Kelvin,
    /// Its velocity past the machine, the machine's axes, m/s.
    pub past: DVec3,
}

/// An engine's cooling circuit laid in a network.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cooling {
    /// How it is built.
    pub spec: CoolingSpec,
    /// What is wrong with it.
    pub faults: CoolingFaults,
    parts: Parts,
    gases: Gases,
    ford: Option<Ford>,
    sea: Option<(KilogramsPerSecond, Kelvin)>,
    fan: f64,
    /// The air as it leaves the core, K, and how fast it comes at its grille, m/s.
    leaving: f64,
    drawn: f64,
    before: f64,
    lost: f64,
}

/// The circuit's elements and nodes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Parts {
    pump: Handle<Impeller>,
    thermostat: Handle<Thermostat>,
    core: Handle<Orifice>,
    bypass: Handle<Orifice>,
    hole: Handle<Orifice>,
    header: Handle<Header>,
    walls: Handle<Conductance>,
    engine: Handle<HeatSource>,
    boiling: Handle<HeatSource>,
    skin: Handle<Convection>,
    radiator: Handle<CrossFlowExchanger>,
    back: Handle<Transport>,
    block: Node,
    coolant: Node,
    /// The top hose.
    water: Node,
}

impl Cooling {
    /// The circuit of `spec` laid in `net`, everything in it at `start`, its header filled as it says.
    pub fn lay(net: &mut Network<f64>, spec: &CoolingSpec, start: Kelvin) -> Self {
        let [jacket, circuit, room] = spec.volumes.map(|v| v.value());
        let (inlet, water, core) = (net.node(Domain::Coolant), net.node(Domain::Coolant), net.node(Domain::Coolant));
        let (head, free, rated) = spec.pump;
        let pump = net.add(Impeller::new((inlet, water), head, free, rated, spec.lines, COOLANT));
        let (area, opens, full, lag) = spec.thermostat;
        let thermostat = net.add(Thermostat::new(water, core, area, COOLANT, opens, full, lag));
        let [passage, round] = spec.passages;
        let core_h = net.add(Orifice::new(core, inlet, passage, COOLANT));
        let bypass = net.add(Orifice::new(water, inlet, round, COOLANT));
        let hole = net.add(Orifice::new(water, Node::REFERENCE, SquareMeters::ZERO, COOLANT));
        let liquid = circuit + spec.fill.clamp(0.0, 0.95) * room;
        let header = net.add(Header::new(inlet, CubicMeters::new(circuit + room), CubicMeters::new(liquid)));

        let (block, coolant, cooled) =
            (net.node(Domain::Thermal), net.node(Domain::Thermal), net.node(Domain::Thermal));
        let heat = |litres: f64| JoulesPerKelvin::new(litres * COOLANT.density.value() * COOLANT.specific_heat.value());
        net.add(HeatCapacity::new(block, spec.block, start));
        net.add(HeatCapacity::new(coolant, heat(jacket + 0.5 * (circuit - jacket)), start));
        net.add(HeatCapacity::new(cooled, heat(0.5 * (circuit - jacket)), start));
        let walls = net.add(Conductance::new(block, coolant, spec.jacket));
        let engine = net.add(HeatSource::new(block));
        let boiling = net.add(HeatSource::new(coolant));
        let skin = net.add(Convection::new(block, spec.skin, start));
        let air = JoulesPerKilogramKelvin::new(AIR_HEAT);
        let radiator = net.add(CrossFlowExchanger::new(coolant, cooled, spec.core, COOLANT.specific_heat, air));
        let back = net.add(Transport::new(cooled, coolant, COOLANT.specific_heat));
        let parts = Parts {
            pump,
            thermostat,
            core: core_h,
            bypass,
            hole,
            header,
            walls,
            engine,
            boiling,
            skin,
            radiator,
            back,
            block,
            coolant,
            water,
        };
        let t = start.value();
        Self {
            spec: *spec,
            faults: CoolingFaults::default(),
            parts,
            gases: Gases::air(room - spec.fill.clamp(0.0, 0.95) * room),
            ford: None,
            sea: None,
            fan: 0.0,
            leaving: t,
            drawn: 0.0,
            before: t,
            lost: 0.0,
        }
    }

    /// Sets the circuit going for a step of `dt` with `i` working on it, from where the last step of `net` left it.
    pub fn drive(&mut self, net: &mut Network<f64>, i: &CoolingInputs, dt: Seconds) {
        let (dt, p, f) = (dt.value(), self.parts, self.faults);
        let turning = if f.belt { i.omega } else { 0.0 };
        let t = self.coolant(net);
        let boiled = self.fill(net, i, (t, dt));
        let void = self.void(net);
        let [jacket, circuit, _] = self.spec.volumes.map(|v| v.value());
        let (bare, dry) = ((void / jacket).min(1.0), (void / (DRY * circuit)).min(1.0));

        if let Some(pump) = net.get_mut(p.pump) {
            pump.drive(RadiansPerSecond::new(turning), (1.0 - dry) * (1.0 - dry));
        }
        let mut open = 0.0;
        if let Some(wax) = net.get_mut(p.thermostat) {
            wax.stick(f.thermostat);
            wax.set_coolant(Kelvin::new(t).unwrap_or(Kelvin::STANDARD_AMBIENT));
            open = wax.opening();
        }
        // The thermostat's foot shuts the bypass as its head opens the way to the core.
        if let Some(round) = net.get_mut(p.bypass) {
            round.set_area(SquareMeters::new(self.spec.passages[1].value() * (1.0 - 0.9 * open)));
        }
        if let Some(core) = net.get_mut(p.core) {
            core.set_area(self.spec.passages[0] * f.hose.clamp(1e-3, 1.0));
        }
        // A hole at the top hose runs until the coolant is below it.
        let below = net.get(p.header).map_or(0.0, |h| (h.liquid().value() / (0.2 * circuit)).min(1.0));
        // The rest of the way down to a lower one runs out by its own weight.
        let level = HEIGHT * net.get(p.header).map_or(0.0, |h| (h.liquid().value() / circuit).min(1.0));
        let over = (level - (HEIGHT - f.depth.value())).max(0.0);
        let head = COOLANT.density.value() * GRAVITY * over;
        let runs = net.potential(p.water) + head > 0.0;
        if let Some(hole) = net.get_mut(p.hole) {
            hole.set_area(SquareMeters::new(if runs { f.hole.value() * below } else { 0.0 }));
            hole.set_head(Pascals::new(head));
        }

        let rho = COOLANT.density.value();
        let through = net.get(p.core).map_or(0.0, |c| c.flow().value());
        let round = net.get(p.pump).map_or(0.0, |c| c.flow().value().abs());
        let rate = det::pow((round / self.spec.pump.1.value()).max(1e-6), 0.8).max(STILL);
        if let Some(walls) = net.get_mut(p.walls) {
            // Its rated flow is what the pump moves round the open circuit, about two thirds of its free delivery.
            walls.set(WattsPerKelvin::new(self.spec.jacket.value() * (rate / 0.72).min(1.2) * (1.0 - bare)));
        }
        if let Some(engine) = net.get_mut(p.engine) {
            // What should have gone to the coolant stays in the metal once there is none.
            engine.power = Watts::new(i.heat + i.cooler * (1.0 - below));
        }
        if let Some(boiling) = net.get_mut(p.boiling) {
            boiling.power = Watts::new(i.cooler * below - boiled);
        }
        self.blow(net, i, turning, dt);
        let flow = KilogramsPerSecond::new(rho * through);
        if let Some(core) = net.get_mut(p.radiator) {
            core.liquid_flow = flow;
        }
        if let Some(back) = net.get_mut(p.back) {
            back.mass_flow = flow;
        }
    }

    /// The water its radiator stands in from now on, or none.
    pub const fn wade(&mut self, ford: Option<Ford>) {
        self.ford = ford;
    }

    /// Its core is an exchanger with sea water on its other side from now on, a boat's (`crate::RawWater`), so much of it at a temperature; or air
    /// again with none. The core's conductance is then that exchanger's.
    pub const fn sea(&mut self, water: Option<(KilogramsPerSecond, Kelvin)>) {
        self.sea = water;
    }

    /// Turns the fan and draws the air, and the water it stands in, through the core.
    fn blow(&mut self, net: &mut Network<f64>, i: &CoolingInputs, turning: f64, dt: f64) {
        if let Some(skin) = net.get_mut(self.parts.skin) {
            skin.set_air(i.air.2);
        }
        if let Some((flow, temperature)) = self.sea {
            // It has no fan.
            (self.drawn, self.fan) = (0.0, 0.0);
            if let Some(core) = net.get_mut(self.parts.radiator) {
                // As so much air of the same heat capacity, as a ford's water is.
                core.air_flow = KilogramsPerSecond::new(flow.value() * WATER_HEAT / AIR_HEAT);
                core.air_in = temperature;
                core.ua = self.spec.core;
                self.leaving = core.air_out().value();
            }
            return;
        }
        let (mut duct, fan, clutch) = self.spec.air;
        let (inertia, ratio) = self.spec.fan;
        duct.shutter = 1.0 - self.faults.covered.clamp(0.0, 1.0);
        let (air, density, t_air) = i.air;
        let ford = self.ford.filter(|f| f.depth.value() > 0.0);
        let depth = ford.map_or(Meters::ZERO, |f| f.depth);
        let (water, past, t_water) = ford.map_or((density, air, t_air), |f| (f.density, f.past, f.temperature));
        let dip = Dip { disc: (fan.diameter, depth), density: [density, water], past: [air, past] };
        let sunk = dip.sunk().0;
        let bladed = self.faults.fan.then_some(&fan);
        let grip = Kelvin::new(self.leaving).map_or(0.0, |t| clutch.damping(t).value());
        let point = dip.operate(&duct, bladed, RadiansPerSecond::new(self.fan));
        self.fan = match bladed {
            // Water stops it within a step, so its own torque is implicit there too.
            Some(fan) if sunk > 0.0 => {
                let drive = |w: f64| grip * (ratio * turning - w);
                dip.spin((&duct, fan), RadiansPerSecond::new(self.fan), inertia.max(1e-6), drive, dt).value()
            }
            // Implicit in the clutch's drag, which holds a light fan far more tightly than a step.
            _ => {
                let inertia = inertia.max(1e-6);
                ((inertia * self.fan + dt * (grip * ratio * turning - point.torque.value())) / (inertia + dt * grip))
                    .max(0.0)
            }
        };
        let (blades, gap) = self.spec.blades;
        let pressure = dip.operate(&duct, bladed, RadiansPerSecond::new(self.fan)).pressure;
        // Dry, the air bends the whole of them.
        let wet = if sunk > 0.0 { depth } else { fan.diameter };
        let bent = blades.bend(&fan, pressure, wet);
        if self.faults.fan && (bent.tip.value() > gap.value() || bent.stress.value() > blades.material.1.value()) {
            self.faults.fan = false;
            if bent.tip.value() > gap.value() {
                self.faults.hole = SquareMeters::new(self.faults.hole.value().max(CUT.0));
                self.faults.depth = Meters::new(self.faults.depth.value().max(CUT.1));
            }
        }
        let [through, wet] = point.flow.map(|m| m.value().max(0.0));
        self.drawn = through / (density.value() * duct.area.value()).max(1e-9);
        // The water beside the air, as so much more air of the same heat capacity.
        let as_air = wet * WATER_HEAT / AIR_HEAT;
        let all = through + as_air;
        let share = if all > 0.0 { as_air / all } else { 0.0 };
        if let Some(core) = net.get_mut(self.parts.radiator) {
            core.air_flow = KilogramsPerSecond::new(all);
            core.air_in = Kelvin::new(t_air.value() + share * (t_water.value() - t_air.value())).unwrap_or(t_air);
            core.ua = WattsPerKelvin::new(self.spec.core.value() * duct.shutter * (1.0 + (WET_CORE - 1.0) * sunk));
            self.leaving = core.air_out().value();
        }
    }

    /// Settles the header's gas for the step: the coolant swells with its warming, boils or takes its steam back, a
    /// failed gasket blows in, and the cap lets out what is over its pressure, or air back in. Gives the heat the boiling
    /// takes, W.
    fn fill(&mut self, net: &mut Network<f64>, i: &CoolingInputs, (t, dt): (f64, f64)) -> f64 {
        let Some(header) = net.get_mut(self.parts.header) else { return 0.0 };
        let [jacket, circuit, room] = self.spec.volumes.map(|v| v.value());
        let liquid = header.liquid().value();
        header.change(CubicMeters::new(liquid * SWELLS * (t - self.before)));
        self.before = t;
        self.gases.blown(i.gas * dt, t);
        let rho = COOLANT.density.value();
        let holds = rho * COOLANT.specific_heat.value() * (jacket + 0.5 * (circuit - jacket)).min(liquid);
        let space = header.space().value();
        let steamed = self.gases.flash(space, t, holds);
        header.change(CubicMeters::new(-steamed / rho));
        if self.faults.hole.value() > 0.0 {
            self.gases.breathe(header.space().value());
        }
        let cap = if self.faults.cap { self.spec.cap.value() } else { 0.0 };
        // The steam gathers in the jacket and drives the coolant ahead of it to the cap; it gets there itself once it
        // has the jacket and half the rest.
        let neck = jacket + 0.5 * (circuit - jacket);
        let wet = (2.0 * header.liquid().value() / circuit - 1.0).clamp(0.0, 1.0);
        let out = self.gases.vent(header.space().value(), (cap, CAP), (0.02 * room, neck, wet), (t, dt));
        header.change(CubicMeters::new(-out.liquid));
        self.lost += out.liquid * rho + out.steam;
        header.set_gas(CubicMeters::new(self.gases.content()));
        steamed * steam::LATENT / dt.max(1e-9)
    }

    /// The gas in the circuit outside its header, m³.
    fn void(&self, net: &Network<f64>) -> f64 {
        let space = net.get(self.parts.header).map_or(0.0, |h| h.space().value());
        let room = self.spec.volumes[2].value();
        self.gases.outside(space, room)
    }

    /// The block's metal behind the engine's walls, K: what the engine takes for its water.
    #[must_use]
    pub fn block(&self, net: &Network<f64>) -> f64 {
        net.potential(self.parts.block)
    }

    /// How warm its core stands, which the back of its grille sees, and how fast air is drawn through that. The metal is as warm as the
    /// water in it, from the top hose to the bottom; with the thermostat shut that has stood until it is as cold as the air.
    #[must_use]
    pub fn face(&self, net: &Network<f64>) -> (Kelvin, MetersPerSecond) {
        let [through, _] = self.flows(net);
        let carries = through.value() * COOLANT.density.value() * COOLANT.specific_heat.value();
        let core = if carries > 1.0 {
            (self.coolant(net) - 0.5 * self.given(net) / carries).max(self.leaving)
        } else {
            self.leaving
        };
        (Kelvin::new(core).unwrap_or(Kelvin::STANDARD_AMBIENT), MetersPerSecond::new(self.drawn))
    }

    /// The coolant leaving the jacket, K: what the gauge reads, while there is any round its bulb.
    #[must_use]
    pub fn coolant(&self, net: &Network<f64>) -> f64 {
        net.potential(self.parts.coolant)
    }

    /// The header's pressure over the atmosphere's, Pa.
    #[must_use]
    pub fn pressure(&self, net: &Network<f64>) -> f64 {
        net.get(self.parts.header).map_or(0.0, |h| h.pressure().value())
    }

    /// The coolant in the circuit and its header.
    #[must_use]
    pub fn liquid(&self, net: &Network<f64>) -> CubicMeters {
        net.get(self.parts.header).map_or(CubicMeters::new(0.0), Header::liquid)
    }

    /// The coolant's pressure behind the cylinder head over the atmosphere's, Pa: none once it has fallen below the head.
    #[must_use]
    pub fn at_head(&self, net: &Network<f64>) -> f64 {
        let [_, circuit, _] = self.spec.volumes.map(|v| v.value());
        if self.liquid(net).value() > HEAD * circuit { self.pressure(net).max(0.0) + STANDS } else { 0.0 }
    }

    /// Takes `kg` of coolant out of the circuit, gone through a failed gasket into a cylinder.
    pub fn lose(&mut self, net: &mut Network<f64>, kg: f64) {
        if let Some(header) = net.get_mut(self.parts.header) {
            header.change(CubicMeters::new(-kg.max(0.0) / COOLANT.density.value()));
        }
    }

    /// How far open the thermostat is, 0 to 1.
    #[must_use]
    pub fn opening(&self, net: &Network<f64>) -> f64 {
        net.get(self.parts.thermostat).map_or(0.0, Thermostat::opening)
    }

    /// The flow through the core, and all the pump moves.
    #[must_use]
    pub fn flows(&self, net: &Network<f64>) -> [CubicMetersPerSecond; 2] {
        let zero = CubicMetersPerSecond::ZERO;
        [net.get(self.parts.core).map_or(zero, Orifice::flow), net.get(self.parts.pump).map_or(zero, Impeller::flow)]
    }

    /// The heat the core gave the air over the last step, W.
    #[must_use]
    pub fn given(&self, net: &Network<f64>) -> f64 {
        net.get(self.parts.radiator).map_or(0.0, |r| r.heat().value())
    }

    /// The fan's speed, rad/s, and the torque it takes at the crank, N·m: neither with sea water in its core, which needs none.
    #[must_use]
    pub fn fan(&self, omega: f64) -> (f64, f64) {
        let ratio = self.spec.fan.1;
        let grip = Kelvin::new(self.leaving).map_or(0.0, |t| self.spec.air.2.damping(t).value());
        let slip = if self.faults.belt && self.sea.is_none() { ratio * omega - self.fan } else { 0.0 };
        (self.fan, ratio * grip * slip)
    }

    /// The steam in the circuit, kg, and the coolant and steam its cap has let out since it was filled, kg.
    #[must_use]
    pub const fn boiled(&self) -> (f64, f64) {
        (self.gases.steam, self.lost)
    }

    /// Fills the header up cold again, `litres` at most, the way a jug does; gives what went in.
    pub fn top_up(&mut self, net: &mut Network<f64>, most: CubicMeters) -> CubicMeters {
        let [_, circuit, room] = self.spec.volumes.map(|v| v.value());
        let Some(header) = net.get_mut(self.parts.header) else { return CubicMeters::new(0.0) };
        let wanted = circuit + self.spec.fill * room - header.liquid().value();
        let poured = wanted.min(most.value()).max(0.0);
        header.change(CubicMeters::new(poured));
        // The cap is off for it: what gas is left stands at the atmosphere's pressure.
        self.gases = Gases::air(header.space().value());
        header.set_gas(CubicMeters::new(self.gases.content()));
        CubicMeters::new(poured)
    }
}
