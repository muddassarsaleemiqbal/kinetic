//! What the weather reaches on a vehicle that drives in it (`weather-precip.md` §4): its windscreen with its wipers and washer, its
//! headlamps, its engine's air filter, and its roof and glass under hail, all on its own battery.
//!
//! A [`Front`] is what the weather lands on. [`Wired`] is its part of the vehicle's harness: the wipers' motor and the two lamps,
//! each behind its own fuse and switch. So the lamps warm their lenses with the power that they really draw, blades dragging or
//! frozen load the motor, and a stalled one blows its fuse and leaves the driver with what is on the glass.
//!
//! Its driver ([`Front::minds`]) puts the wipers on when less than nine tenths of the view is left and the washer fluid can still
//! run, and off again when nothing has landed for a while; the blades run on to their parked end.

use kn_impact::glazing::{Glazing, Kind, Pane};
use kn_impact::{Character, Panel};
use kn_net::dc::{DcMotor, Fuse, Lamp, Resistor, Switch};
use kn_net::{Domain, Handle, Network, Node, PortMotion};
use kn_units::{
    Amps, CubicMetersPerSecond, Henries, Kelvin, KilogramsPerSecond, Meters, MetersPerSecond, NewtonMeters, Ohms,
    Pascals, Radians, Seconds, SquareMeters, VoltSecondsPerRadian, Volts, Watts,
};
use kn_weather::Hailfall;
use kn_weather_radiation::ground::Surroundings;
use kn_weather_synoptic::{PrecipKind, Sample};

use crate::hail::Battered;
use crate::lens::{Lens, Light};
use crate::screen::{Meets, Screen};
use crate::{Wash, WetFilter, Wiper};

/// A pickup's windscreen's rake, rad from level (55°).
const RAKE: Radians = Radians::new(0.96);
/// Its roof, bonnet and bed's sheet, and its windscreen: 0.7 mm of mild steel, 4.5 m² of it, and laminated glass that covers 0.8 m²
/// of ground.
const SKIN: Panel = Panel {
    thickness: Meters::new(0.7e-3),
    yield_strength: Pascals::new(210e6),
    ultimate: Pascals::new(330e6),
    ductility: 0.25,
    crease: 0.0,
    reach: Meters::new(0.3),
    character: Character::Ductile,
};
const TOP: SquareMeters = SquareMeters::new(4.5);
const PANE: SquareMeters = SquareMeters::new(0.8);
/// The wipers' motor and its fuse, as a pickup's.
const MOTOR: (VoltSecondsPerRadian, Ohms, Henries) =
    (VoltSecondsPerRadian::new(0.028), Ohms::new(0.35), Henries::new(2e-4));
const FUSED: Amps = Amps::new(20.0);
/// A headlamp's power, a filament's and a diode's.
const FILAMENT: f64 = 55.0;
const DIODE: f64 = 25.0;
const NOMINAL: Volts = Volts::new(12.0);
/// The view under which a driver reaches for the wipers, and how long after the last of it they go off, s.
const MINDS: f64 = 0.9;
const WAITS: f64 = 10.0;
/// How near its parked end, as a share of the crank's turn, the blades may stop.
const PARKED: f64 = 0.02;

/// How a vehicle drives into the weather for a while.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drives {
    /// Its speed.
    pub speed: MetersPerSecond,
    /// The air its engine draws.
    pub draws: CubicMetersPerSecond,
    /// Its cab's air, and whether the demister blows it on the glass.
    pub cab: (Kelvin, bool),
}

/// What the weather lands on.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Front {
    /// Its windscreen.
    pub glass: Screen,
    /// Its wipers.
    pub wiper: Wiper,
    /// Its washer.
    pub wash: Wash,
    /// Its headlamps' lenses.
    pub lamps: [Lens; 2],
    /// Its engine's air filter.
    pub filter: WetFilter,
    /// Its sheet and its glass under hail.
    pub top: Battered,
    /// How long since something was on the glass, s.
    since: f64,
}

/// Its part of the harness.
#[derive(Clone, Copy, Debug)]
pub struct Wired {
    motor: Handle<DcMotor>,
    fuse: Handle<Fuse>,
    wipes: Handle<Switch>,
    lit: Handle<Switch>,
    lamps: [Bulb; 2],
}

#[derive(Clone, Copy, Debug)]
enum Bulb {
    Filament(Handle<Lamp>),
    Diode(Handle<Resistor>),
}

impl Front {
    /// A pickup's, clean and dry at `start`, its lamps lit by `light`, its washer full of a mix that freezes at −20 °C.
    #[must_use]
    pub fn pickup(light: Light, start: Kelvin) -> Self {
        let glass = Glazing::new(Kind::Laminated { crack: 5.0, tear: 250.0 });
        let mut top = Battered::new((SKIN, TOP), (glass, PANE));
        top.rake = RAKE;
        Self {
            glass: Screen::new(RAKE, start),
            wiper: Wiper::pickup(),
            wash: Wash { litres: 4.0, freezes: Kelvin::from_celsius(-20.0).unwrap_or(start), at: start },
            lamps: [Lens::new(light, start), Lens::new(light, start)],
            filter: WetFilter::pickup(),
            top,
            since: WAITS,
        }
    }

    /// `dt` in the weather of `sample` with the sun, sky and wind of `around`, and `hail` where it falls, drawn as
    /// [`crate::hail::stones`] draws it; each lamp draws what `lit` says. The water that got through the filter into the engine.
    pub fn stand(
        &mut self,
        (sample, around): (&Sample, &Surroundings),
        hail: Option<(Hailfall, (u64, u64, u64))>,
        (drives, lit): (&Drives, [Watts; 2]),
        dt: Seconds,
    ) -> KilogramsPerSecond {
        let meets = Meets { around: *around, falls: (sample.kind, sample.rate), speed: drives.speed };
        self.glass.set_cab(drives.cab.0, drives.cab.1);
        self.glass.step(&meets, dt);
        for (lens, power) in self.lamps.iter_mut().zip(lit) {
            lens.step(&meets, power, dt);
        }
        self.wash.stand(sample.temperature, dt);
        if let Some((fall, key)) = hail {
            self.top.drive(&fall, drives.speed, dt, key);
        }
        let landing = sample.kind != PrecipKind::None && sample.rate.value() > 0.0;
        self.since = if landing || self.glass.clear() < MINDS { 0.0 } else { self.since + dt.value() };
        self.filter.step(sample, drives.draws, drives.speed, dt)
    }

    /// Whether its driver wants the wipers going.
    #[must_use]
    pub fn minds(&self) -> bool {
        self.since < WAITS
    }

    /// The share of the road its driver sees through the windscreen, 0 to 1: past what lies on it, and past its cracks.
    #[must_use]
    pub fn sees(&self) -> f64 {
        let whole = match self.top.glass.pane {
            Pane::Intact => 1.0,
            Pane::Cracked { density } => 1.0 - density,
            Pane::Bowed { share } => 1.0 - share,
            Pane::Diced | Pane::Torn { .. } => 0.0,
        };
        self.glass.clear() * whole
    }
}

impl Wired {
    /// The wipers' motor and the lamps of `front` put on `net` between `bus` and the frame, all of them off.
    pub fn lay(net: &mut Network<f64>, bus: Node, front: &Front) -> Self {
        let [fed, on, lamp_fed, lamp_on] = [(); 4].map(|()| net.node(Domain::Electric));
        let (k, ohms, henries) = MOTOR;
        let fuse = net.add(Fuse::blade(bus, fed, FUSED));
        let wipes = net.add(Switch::new(fed, on));
        let motor = net.add(DcMotor::new(on, Node::REFERENCE, k, ohms, henries));
        net.add(Fuse::blade(bus, lamp_fed, FUSED));
        let lit = net.add(Switch::new(lamp_fed, lamp_on));
        let lamps = front.lamps.each_ref().map(|lens| match lens.light() {
            Light::Filament => {
                Bulb::Filament(net.add(Lamp::new(lamp_on, Node::REFERENCE, NOMINAL, Watts::new(FILAMENT))))
            }
            Light::Diode | Light::Heated(_) => {
                let ohms = Ohms::new(NOMINAL.value() * NOMINAL.value() / DIODE);
                Bulb::Diode(net.add(Resistor::new(lamp_on, Node::REFERENCE, ohms)))
            }
        });
        Self { motor, fuse, wipes, lit, lamps }
    }

    /// The driver's switches for the coming step: the wipers', which stays closed until the blades are parked, and the lamps'.
    pub fn press(&self, net: &mut Network<f64>, front: &Front, lamps: bool) {
        let phase = front.wiper.phase();
        let away = phase > PARKED && phase < 1.0 - PARKED && front.wiper.motor().value() > 0.0;
        for (switch, closed) in [(self.wipes, front.minds() || away), (self.lit, lamps)] {
            if net.get(switch).is_some_and(|s| s.closed != closed)
                && let Some(s) = net.get_mut(switch)
            {
                s.closed = closed;
            }
        }
    }

    /// After the network's step of `dt`: the motor turns the blades of `front`, and is told how fast they let it turn.
    pub fn turn(&self, net: &mut Network<f64>, front: &mut Front, dt: Seconds) {
        let resting = front.wiper.motor().value() <= 0.0;
        if resting && !net.get(self.wipes).is_some_and(|s| s.closed) {
            return;
        }
        // What it gives turning at this speed, and by how much less it gives for each rad/s more over the step.
        let (k, ohms, henries) = MOTOR;
        let damping = k.value() * k.value() / (ohms.value() + henries.value() / dt.value().max(1e-6));
        let gives = net.get(self.motor).map_or(0.0, |m| m.torque().value());
        let torque = NewtonMeters::new(gives + damping * front.wiper.motor().value());
        front.wiper.turn((torque, damping), &mut front.glass, dt);
        let rate = front.wiper.motor();
        net.set_motion(self.motor, PortMotion::Turning { angle: Radians::new(0.0), rate });
    }

    /// The power each lamp draws.
    #[must_use]
    pub fn draws(&self, net: &Network<f64>) -> [Watts; 2] {
        self.lamps.map(|bulb| match bulb {
            Bulb::Filament(lamp) => net.get(lamp).map_or(Watts::ZERO, Lamp::power),
            Bulb::Diode(r) => net.get(r).map_or(Watts::ZERO, |r| r.voltage() * r.current()),
        })
    }

    /// Whether the wipers' fuse has blown.
    #[must_use]
    pub fn blown(&self, net: &Network<f64>) -> bool {
        net.get(self.fuse).is_some_and(Fuse::blown)
    }
}

#[cfg(test)]
mod tests;
