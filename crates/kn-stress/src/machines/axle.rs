//! Bench 3's e-axle (`machines.md` §6.2; EM-05 coupled): EM-05's interior PMSM and its traction inverter
//! (`kn-electric-machine`'s `TractionDrive`) on a 1 mF DC link fed by the EV pack (`kn-storage`), driving an inertia
//! dyno that stands for a car through its reduction: the car's mass as the rotor's inertia and its road load as a
//! torque (SAE J2264's road-load form, `F = A + C v²`, with `A` the rolling resistance and `C` the drag).
//!
//! The pack feeds the link as a battery behind its Thevenin line over the step (`Pack::companion`), which the link
//! holds implicitly (`DcLink`'s backward Euler); after the step the pack advances with the current that line carried,
//! `(E − v)/R`, so its terminal voltage is the link's. Its contactors pre-charge the link through their resistor
//! first, and the inverter is enabled once they have closed. Opening them leaves the link unfed: braking then charges its capacitor to the trip (EM-05's case).
//!
//! The accelerator asks a share of [`PEAK`]; the controller gives the least current for it or the envelope where it
//! asks more (`pmsm::foc`): maximum torque per ampere below base speed, field weakening above it, maximum torque per
//! volt far above. No torque is asked above the rotor's [`TOP`] speed.
//!
//! Its inverter can be switched off or its machine shorted ([`Gates`]) and the car towed on a rope: over some 100 km/h the
//! magnets drive the inverter's diodes, which charge the pack and brake the car on their own. The machine warms
//! (`kn_electric_machine::thermal`), and its magnets, too hot for the current against them, lose strength for good; its coolant can be
//! made hot to show it.
//!
//! The inverter's own devices sit on a cold plate on a loop of its own ([`HeatSink`]). With its pump stopped they warm in half a minute of hard driving, and its
//! controller gives the car less and less, until it has let go of all of it.
//!
//! The cable from the pack can be crushed ([`Axle::crush`]): a dead short across the link. The pack's BMS opens on the current, which is
//! past what its contactors can break, so they weld and the main fuse ends it. If someone has put a truck's fuse in for it ([`Axle::misfuse`]), made for
//! 58 V, that melts as fast and burns on, and the short goes on until its cells cook.

use core::f64::consts::PI;

use kn_couple_machines::{PackMeter, PackReading, PowerBalance};
use kn_electric_machine::drive::dc_link::{DcLink, Feed};
use kn_electric_machine::drive::heatsink::{HeatSink, HeatSinkSpec};
pub use kn_electric_machine::pmsm::Gates;
use kn_electric_machine::pmsm::{Foc, Point, TractionDrive};
use kn_electric_machine::thermal::{Losses, MachineHeat, copper_factor};
use kn_storage::pack::{Contactors, Fuse, Pack};
use kn_units::{
    Amps, Farads, JoulesPerKelvin, Kelvin, NewtonMeters, Ohms, RadiansPerSecond, Seconds, Volts, Watts, WattsPerKelvin,
};

use super::specs::{EM05_IRON, em05, em05_heat, em05_magnet, ev_pack, traction_inverter};

const DT: f64 = 1.0 / 240.0;
/// The torque the accelerator's full travel asks, N·m (above EM-05's machine's most, so full travel is its envelope).
pub const PEAK: f64 = 300.0;
/// The rotor's top speed, rpm (an estimate for a machine of this size).
pub const TOP: f64 = 12_000.0;
/// The car (estimates of a compact car's): its mass, kg, wheel radius, m, the e-axle's reduction, its rolling
/// resistance coefficient and its drag area, m²; the air at ISA sea level, kg/m³; the rotor's own inertia, kg·m².
const MASS: f64 = 1_600.0;
const WHEEL: f64 = 0.33;
const REDUCTION: f64 = 9.0;
const ROLLING: f64 = 0.010;
const DRAG_AREA: f64 = 0.65;
const RHO: f64 = 1.225;
const ROTOR: f64 = 0.05;
/// The link: 1 mF, tripping at 500 V (EM-05's).
const LINK: f64 = 1e-3;
/// The resistor the inverter drains it through once the pack is off and the car stands, Ω (an **estimate**: a second to a
/// few volts), and the rotor speed it takes for standing, rad/s.
const DISCHARGE: f64 = 300.0;
const CRAWL: f64 = 1.0;
/// A wetted pack's insulation from the car, Ω: a tenth of what its BMS asks for.
const WET: f64 = 20e3;
const TRIP: f64 = 500.0;
/// The pack's main fuse, A (an estimate: the step under the BMS's own 400 A limit), and a crushed cable's resistance, Ω (an **estimate**).
const FUSE: f64 = 350.0;
/// What a truck's strip fuse is made for, V (ISO 8820-5).
const TRUCKS: f64 = 58.0;
const CRUSHED: f64 = 2e-3;
/// The tow: its speed, km/h, the time its rope takes to bring the car to it, s, and the most it pulls, N.
pub const TOWED: f64 = 110.0;
const ROPE: f64 = 0.1;
const PULL: f64 = 5_000.0;
/// Its coolant at the start, °C, where its figures stand as given.
const COOLANT: f64 = 20.0;
/// The inverter's cold plate: from its six devices to the plate and from that to its coolant, W/K, what each holds, J/K, the devices' temperatures at which it holds back
/// and lets go, °C, and what is left of its cooling with the pump stopped (estimates of a 100 kW inverter's).
const PLATE: ([f64; 2], [f64; 2], [f64; 2], f64) = ([40.0, 45.0], [12.0, 1_500.0], [125.0, 150.0], 0.05);
/// The pack's state of charge at the start (an estimate: room to regenerate).
const CHARGE: f64 = 0.8;

/// Where the machine works.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Region {
    /// No current.
    Idle,
    /// Below base speed: maximum torque per ampere.
    Mtpa,
    /// Above base speed at the current limit, along the voltage limit.
    FieldWeakening,
    /// Far above base speed, the voltage limit's most torque inside the current limit.
    Mtpv,
    /// Its inverter tripped on the link's overvoltage.
    Tripped,
    /// Its inverter off, or tripped, its diodes charging the link.
    Rectifying,
    /// Its terminals shorted.
    Shorted,
}

impl Region {
    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Mtpa => "MTPA",
            Self::FieldWeakening => "field weakening",
            Self::Mtpv => "MTPV",
            Self::Tripped => "tripped",
            Self::Rectifying => "braked by its own diodes",
            Self::Shorted => "shorted",
        }
    }
}

/// What the bench shows each step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxleReading {
    /// Time, s.
    pub time: f64,
    /// The rotor's speed, rpm.
    pub rpm: f64,
    /// The car's speed, km/h.
    pub kmh: f64,
    /// The torque asked, N·m.
    pub demand: f64,
    /// The torque the machine gave, N·m (negative braking).
    pub torque: f64,
    /// Where it works.
    pub region: Region,
    /// Its current in the rotor's frame, A (phase peaks).
    pub current: Point,
    /// The link's voltage, V.
    pub link: f64,
    /// The pack's current, A (discharge positive).
    pub amps: f64,
    /// The pack's lowest and highest cell state of charge.
    pub charge: (f64, f64),
    /// The power the inverter drew from the link, W (negative returned).
    pub dc_power: f64,
    /// The machine's copper and the inverter's losses, W.
    pub losses: f64,
    /// Whether the pack's contactors are closed.
    pub connected: bool,
    /// What its inverter's devices do.
    pub gates: Gates,
    /// The pull on the tow rope, N (none untowed).
    pub tow: Option<f64>,
    /// Its winding's temperature, °C.
    pub winding: f64,
    /// Its magnets', °C.
    pub magnets: f64,
    /// The share of their strength its magnets have left.
    pub strength: f64,
    /// The inverter's devices' temperature, °C, and the share of its current its controller allows it.
    pub devices: (f64, f64),
}

/// The e-axle bench.
pub struct Axle {
    drive: TractionDrive,
    foc: Foc,
    link: DcLink,
    pack: Pack,
    meter: PackMeter,
    balance: PowerBalance,
    share: f64,
    heat: MachineHeat,
    plate: HeatSink,
    gates: Gates,
    towed: bool,
    /// Whether the pack's insulation is wet, and whether the inverter's high-voltage plug is out.
    wet: bool,
    unplugged: bool,
    /// Whether its cable is crushed, shorting it.
    crushed: bool,
    /// Whether the inverter is enabled: once the pack's contactors have closed (the link pre-charged).
    ready: bool,
    omega: f64,
    time: f64,
    reading: AxleReading,
}

/// The car's inertia at the rotor, kg·m²: `m r² / G²` and the rotor's own.
fn inertia() -> f64 {
    MASS * WHEEL * WHEEL / (REDUCTION * REDUCTION) + ROTOR
}

/// The road load at rotor speed `omega` (rad/s), N·m at the rotor: rolling and drag, against the motion.
fn road(omega: f64) -> f64 {
    let v = omega * WHEEL / REDUCTION;
    let force = MASS * 9.81 * ROLLING + 0.5 * RHO * DRAG_AREA * v * v;
    if omega.abs() < 1e-9 { 0.0 } else { force.copysign(v) * WHEEL / REDUCTION }
}

/// The inverter's cold plate, at `at`.
fn plate(at: Kelvin) -> Option<HeatSink> {
    let ([over, out], [chips, sink], [begins, stops], _) = PLATE;
    let spec = HeatSinkSpec {
        chips: (WattsPerKelvin::new(over), JoulesPerKelvin::new(chips)),
        sink: (WattsPerKelvin::new(out), JoulesPerKelvin::new(sink)),
        holds: [Kelvin::from_celsius(begins)?, Kelvin::from_celsius(stops)?],
    };
    Some(HeatSink::new(spec, at))
}

impl Axle {
    /// The bench at rest, the pack at 80 % charge and its contactors closing. `None` if the pack cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut pack = ev_pack()?;
        let spec = pack.spec().clone();
        for c in pack.cells_mut() {
            c.set_state_of_charge(&spec, CHARGE);
        }
        pack.fit_fuse(Amps::new(FUSE));
        let link = DcLink::new(Farads::new(LINK), Feed::None, Volts::new(TRIP), Volts::ZERO);
        let reading = AxleReading {
            time: 0.0,
            rpm: 0.0,
            kmh: 0.0,
            demand: 0.0,
            torque: 0.0,
            region: Region::Idle,
            current: Point::default(),
            link: 0.0,
            amps: 0.0,
            charge: (CHARGE, CHARGE),
            dc_power: 0.0,
            losses: 0.0,
            connected: false,
            gates: Gates::Driven,
            tow: None,
            winding: COOLANT,
            magnets: COOLANT,
            strength: 1.0,
            devices: (COOLANT, 1.0),
        };
        let coolant = Kelvin::from_celsius(COOLANT).unwrap_or(Kelvin::STANDARD_AMBIENT);
        Some(Self {
            drive: TractionDrive::new(Foc::new(em05()), traction_inverter())
                .with_iron(EM05_IRON)
                .with_magnet(em05_magnet()),
            foc: Foc::new(em05()),
            link,
            pack,
            meter: PackMeter::new(),
            balance: PowerBalance::default(),
            share: 0.0,
            heat: em05_heat(coolant),
            plate: plate(coolant)?,
            gates: Gates::Driven,
            towed: false,
            wet: false,
            unplugged: false,
            crushed: false,
            ready: false,
            omega: 0.0,
            time: 0.0,
            reading,
        })
    }

    /// The accelerator's share, −1 (full regeneration) to 1.
    pub const fn set_demand(&mut self, share: f64) {
        self.share = share.clamp(-1.0, 1.0);
    }

    /// The accelerator's share.
    #[must_use]
    pub const fn demand(&self) -> f64 {
        self.share
    }

    /// Opens the pack's contactors (the battery disconnected).
    pub fn disconnect(&mut self) {
        if let Some(b) = self.pack.bms_mut() {
            b.open();
        }
    }

    /// Pulls the inverter's high-voltage plug, or pushes it home: the pack opens on its interlock, and stays open until it is asked
    /// to close.
    pub const fn unplug(&mut self) {
        self.unplugged = !self.unplugged;
        if let Some(b) = self.pack.bms_mut() {
            b.unplug(self.unplugged);
        }
    }

    /// Whether the high-voltage plug is out.
    #[must_use]
    pub const fn unplugged(&self) -> bool {
        self.unplugged
    }

    /// Clears the pack's fault and asks it to close again.
    pub fn connect(&mut self) {
        if let Some(b) = self.pack.bms_mut() {
            b.reset();
            b.close();
            self.ready = false;
        }
    }

    /// Burns the pack's pre-charge resistor open and has its BMS go by the current alone, so it closes onto an empty link.
    pub fn spoil_precharge(&mut self) {
        if let Some(b) = self.pack.bms_mut() {
            b.burn_precharge();
            b.watches = false;
        }
    }

    /// Wets the pack's insulation down to 20 kΩ, or dries it.
    pub fn wet(&mut self) {
        self.wet = !self.wet;
        if let Some(b) = self.pack.bms_mut() {
            b.set_insulation(Ohms::new(if self.wet { WET } else { f64::INFINITY }));
        }
    }

    /// Crushes the cable between the pack and the inverter: a dead short.
    pub const fn crush(&mut self) {
        self.crushed = true;
    }

    /// Puts a truck's fuse of the same rating in for its main one, which looks much the same.
    pub fn misfuse(&mut self) {
        self.pack.put_fuse(Fuse::new(Amps::new(FUSE)).made_for(Volts::new(TRUCKS)));
    }

    /// Whether that cable is crushed.
    #[must_use]
    pub const fn crushed(&self) -> bool {
        self.crushed
    }

    /// Fits new contactors, a new pre-charge resistor, a new main fuse and a new cable under a BMS that watches them, and dries the pack.
    pub fn mend(&mut self) {
        self.crushed = false;
        self.pack.fit_fuse(Amps::new(FUSE));
        if self.wet {
            self.wet();
        }
        if let Some(b) = self.pack.bms_mut() {
            b.mend();
            b.watches = true;
        }
    }

    /// Whether its insulation is wet, and what 1 kΩ of body between a live pole and the car would carry.
    #[must_use]
    pub fn leak(&self) -> (bool, Amps) {
        let volts = Volts::new(self.pack.volts().iter().sum());
        (self.wet, self.pack.bms().map_or(Amps::ZERO, |b| b.touched(volts, Ohms::new(1000.0))))
    }

    /// Sets what its inverter's devices do.
    pub const fn set_gates(&mut self, gates: Gates) {
        self.gates = gates;
    }

    /// Puts the car on a tow rope, or takes it off.
    pub const fn tow(&mut self, on: bool) {
        self.towed = on;
    }

    /// Soaks the machine and its coolant to `celsius`.
    pub fn soak(&mut self, celsius: f64) {
        if let Some(t) = Kelvin::from_celsius(celsius) {
            self.heat = em05_heat(t);
        }
    }

    /// Stops the inverter's coolant pump, or starts it again; and says whether it is stopped.
    pub fn stop_pump(&mut self) -> bool {
        let stops = self.plate.cooled >= 1.0;
        self.plate.cooled = if stops { PLATE.3 } else { 1.0 };
        stops
    }

    /// Whether the inverter's coolant pump turns.
    #[must_use]
    pub fn pumped(&self) -> bool {
        self.plate.cooled >= 1.0
    }

    /// Its coolant, °C.
    #[must_use]
    pub const fn coolant(&self) -> f64 {
        self.heat.ambient.to_celsius()
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> AxleReading {
        self.reading
    }

    /// The pack, to read.
    #[must_use]
    pub const fn pack(&self) -> &Pack {
        &self.pack
    }

    /// The pack's power balance over the last whole second.
    #[must_use]
    pub const fn balance(&self) -> PowerBalance {
        self.balance
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let dt = Seconds::new(DT);
        if let Some(b) = self.pack.bms_mut() {
            b.sense(self.link.voltage());
        }
        let line = self.pack.companion(dt);
        if line.is_none() && self.omega.abs() < CRAWL {
            self.link.discharge(Ohms::new(DISCHARGE), dt);
        }
        self.link.feed = match (line, self.crushed) {
            (Some((e, r)), false) => Feed::Battery(e, r),
            // Thevenin's line of the pack with the short across it.
            (Some((e, r)), true) => {
                let share = CRUSHED / (r.value() + CRUSHED);
                Feed::Battery(e * share, r * share)
            }
            (None, true) => Feed::Battery(Volts::ZERO, Ohms::new(CRUSHED)),
            (None, false) => Feed::None,
        };
        let rpm = self.omega * 30.0 / PI;
        // No drive past the rotor's top speed, and no braking torque at a crawl (it would drive the car backwards).
        let held = (rpm >= TOP && self.share > 0.0) || (rpm <= 10.0 && self.share < 0.0);
        let demand = if held { 0.0 } else { PEAK * self.share };
        let vdc = self.link.voltage().value();
        let speed = RadiansPerSecond::new(self.omega);
        self.ready |= self.pack.bms().is_some_and(|b| b.contactors() == Contactors::Closed);
        self.drive.set_gates(if self.ready || self.gates == Gates::Shorted { self.gates } else { Gates::Off });
        self.drive.set_magnet(self.heat.rotor().to_celsius());
        self.drive.set_resistance(copper_factor(self.heat.winding()));
        let _ = self.plate.reset();
        self.drive.allow(self.plate.allows());
        let torque = self.drive.step(NewtonMeters::new(demand), speed, &mut self.link, dt).value();
        let coolant = Kelvin::from_celsius(COOLANT).unwrap_or(Kelvin::STANDARD_AMBIENT);
        self.plate.step(self.drive.device_loss(), coolant, dt);
        self.heat.step(&Losses { copper: self.drive.copper(), core: self.drive.core(), rotor: Watts::ZERO }, speed, dt);
        let v = self.link.voltage().value();
        let amps = line.map_or(0.0, |(e, r)| (e.value() - v) / r.value().max(1e-12));
        let amps = if amps.is_finite() { amps } else { 0.0 };
        let voltage = self.pack.advance(Amps::new(amps), dt);
        let reading = PackReading { current: Amps::new(amps), voltage, network: Volts::new(v) };
        self.meter.record(&self.pack, &reading, dt);
        if self.meter.time().value() >= 1.0 - 0.5 * DT {
            self.balance = self.meter.balance();
            self.meter = PackMeter::new();
        }
        let j = inertia();
        let free = self.omega + DT * (torque - road(self.omega)) / j;
        // The rope pulls as the car lags the tow at the step's end, and goes slack.
        let lever = WHEEL / REDUCTION;
        let pull = if self.towed {
            let lag = TOWED / 3.6 / lever - free;
            (lag * j / (ROPE + DT)).clamp(0.0, PULL * lever)
        } else {
            0.0
        };
        let next = free + DT * pull / j;
        self.reading.tow = self.towed.then_some(pull / lever);
        // The car does not roll backwards on its own: its road load stops it.
        self.omega = if self.omega > 0.0 && next < 0.0 && demand >= 0.0 { 0.0 } else { next };
        self.time += DT;
        self.read(demand, torque, vdc, amps);
    }

    fn read(&mut self, demand: f64, torque: f64, vdc: f64, amps: f64) {
        let params = em05();
        let psi = self.drive.flux();
        let we = f64::from(params.pole_pairs) * self.omega.abs();
        let vmax = vdc / libm::sqrt(3.0);
        let point = self.drive.point();
        let still = point.magnitude() < 1e-9;
        let region = if self.drive.gates() == Gates::Shorted && !still {
            Region::Shorted
        } else if self.drive.rectifying() {
            Region::Rectifying
        } else if self.link.tripped() {
            Region::Tripped
        } else if still {
            Region::Idle
        } else if we <= self.foc.base_speed(vmax, psi) {
            Region::Mtpa
        } else if self.foc.envelope(we, vmax, psi).magnitude() < params.current.value() * (1.0 - 1e-9) {
            Region::Mtpv
        } else {
            Region::FieldWeakening
        };
        let socs = self.pack.cells().iter().map(kn_storage::cell::Cell::state_of_charge);
        let charge = socs.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), z| (lo.min(z), hi.max(z)));
        let r = &mut self.reading;
        r.time = self.time;
        r.rpm = self.omega * 30.0 / PI;
        r.kmh = self.omega * WHEEL / REDUCTION * 3.6;
        r.demand = demand;
        r.torque = torque;
        r.region = region;
        r.current = point;
        r.link = self.link.voltage().value();
        r.amps = amps;
        r.charge = charge;
        r.dc_power = self.drive.dc_power().value();
        r.losses = self.drive.losses().value();
        r.gates = self.gates;
        (r.winding, r.magnets) = (self.heat.winding().to_celsius(), self.heat.rotor().to_celsius());
        r.strength = self.drive.strength();
        r.devices = (self.plate.chips().to_celsius(), self.plate.allows());
        r.connected = self.pack.companion(Seconds::new(DT)).is_some();
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
