//! The icing cloud the light helicopter flies in (`air-water-aero.md` §2.6): a layer at −15 °C with 0.5 g/m³ of
//! supercooled water, between FAR 25 Appendix C's continuous and
//! intermittent maxima. Its blades ice up within a minute, the power they
//! take climbs by a tenth and more, and one blade throws its ice before the other and shakes the ship until the other follows. What they
//! throw flies on as pieces of ice in the world.
//!
//! Mats under the blades' leading edges clear them ([`kn_couple_air_water::Mats`]), a zone at a time, off the ship's own 28 V bus: a generator on the engine and a battery that has them alone
//! for some minutes when the generator is gone.

use kn_aero_surface::Icing;
use kn_couple_air_water::{Mats, Medium, RotorMount, Thrown};
use kn_math::{DVec3, det};
use kn_net_core::{Domain, Handle, Network, Node, PortMotion};
use kn_net_dc::{Alternator, Battery, Saturation};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::{
    Amps, Coulombs, Henries, Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, Ohms, PascalSeconds, Pascals,
    Radians, RadiansPerSecond, Seconds, SquareMeters, VoltSecondsPerRadian, Volts, Watts,
};

/// The cloud's temperature, K, water, kg/m³, and droplets' median diameter, m.
const CLOUD: (f64, f64, f64) = (258.15, 0.5e-3, 20.0e-6);
/// The air's density, kg/m³, and viscosity, Pa·s, at 258 K and one atmosphere (the ideal gas; Sutherland).
const AIR: (f64, f64) = (1.367, 1.640e-5);
/// The mats: what they take, W, at V, in how many zones, and a zone's surface on both blades, m²: 35 mm round the leading edge of a quarter of each.
const MATS: (f64, f64, u8, f64) = (4_200.0, 28.0, 4, 0.066);
/// The ship's battery, A·h and Ω, with the least charge it has left to give the mats after a start, and the speed its generator turns at with the rotor at its own, rad/s.
const BATTERY: (f64, f64, f64) = (17.0, 0.012, 0.8);
const GENERATOR: f64 = 950.0;
/// Steps between two looks at the ice: a second of flight is 240.
const EVERY: u32 = 24;
/// The most pieces kept in the world, and the lightest one, kg.
const PIECES: (usize, f64) = (32, 0.002);
/// Glaze: 917 kg/m³ and 9.3 GPa, breaking at about 1 MPa in tension with a Poisson's ratio of 0.33 (Petrovic, *Review:
/// mechanical properties of ice and snow*, J. Mater. Sci. 38, 2003); friction 0.1.
const ICE: Material = Material {
    density: KilogramsPerCubicMeter::new(917.0),
    youngs_modulus: Pascals::new(9.3e9),
    yield_strength: Pascals::new(1.0e6),
    ultimate_strength: Pascals::new(1.0e6),
    poissons_ratio: 0.33,
    crushes: None,
    friction: 0.1,
};

/// How the blades' mats are run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Heats {
    /// Off.
    #[default]
    Off,
    /// On, off the generator.
    On,
    /// On, the generator's drive sheared: off the battery.
    Battery,
}

/// The ship's bus.
struct Mains {
    net: Network<f64>,
    battery: Handle<Battery>,
    generator: Handle<Alternator>,
    mats: Mats,
    turned: f64,
}

impl Mains {
    fn new() -> Self {
        let mut net = Network::<f64>::default();
        let bus = net.node(Domain::Electric);
        let (hours, internal, left) = BATTERY;
        let cells = Battery::lead_acid(bus, Node::REFERENCE, 12, Ohms::new(internal), Coulombs::from_amp_hours(hours));
        let battery = net.add(cells.charged_to(left));
        let field = Saturation { saturated: 1.0, knee: Amps::new(3.0), residual: 0.02 };
        let generator = Alternator::new(
            (bus, Node::REFERENCE),
            VoltSecondsPerRadian::new(0.2),
            (Ohms::new(0.02), Henries::new(1.2e-4), 6),
            (Ohms::new(6.0), Henries::new(0.3), field),
        );
        let generator = net.add(generator.holding(Volts::new(28.0)));
        let (watts, volts, zones, area) = MATS;
        let mats = Mats::new(&mut net, bus, (Watts::new(watts), Volts::new(volts)), zones, SquareMeters::new(area));
        Self { net, battery, generator, mats, turned: 0.0 }
    }

    /// Runs it for `dt`; the heat its mats give.
    fn step(&mut self, heats: Heats, engine: f64, dt: Seconds) -> Watts {
        self.mats.switch(&mut self.net, heats != Heats::Off);
        let rate = RadiansPerSecond::new(if heats == Heats::Battery { 0.0 } else { GENERATOR * engine });
        self.turned = (self.turned + rate.value() * dt.value()).rem_euclid(core::f64::consts::TAU);
        self.net.set_motion(self.generator, PortMotion::Turning { rate, angle: Radians::new(self.turned) });
        // A step that finds no answer leaves the bus as it was.
        let _ = self.net.step(dt);
        self.mats.heat(&self.net)
    }

    fn reads(&self) -> [f64; 3] {
        let (volts, charge) =
            self.net.get(self.battery).map_or((0.0, 0.0), |b| (b.terminal_voltage().value(), b.state_of_charge()));
        [volts, self.net.get(self.generator).map_or(0.0, |g| g.current().value()), charge]
    }
}

/// The cloud and the ice thrown into it.
pub struct Cloud {
    icing: Icing,
    /// How the blades' mats are run.
    pub heats: Heats,
    mains: Mains,
    /// The ice thrown off since it flew in, kg.
    pub thrown: f64,
    pieces: Vec<BodyId>,
    wait: u32,
}

impl Cloud {
    /// The cloud, the mats off.
    pub(super) fn new() -> Option<Self> {
        let (temperature, water, droplet) = CLOUD;
        let icing = Icing {
            water: KilogramsPerCubicMeter::new(water),
            droplet: Meters::new(droplet),
            temperature: Kelvin::new(temperature)?,
            viscosity: PascalSeconds::new(AIR.1),
            density: KilogramsPerCubicMeter::new(AIR.0),
        };
        Some(Self { icing, heats: Heats::Off, mains: Mains::new(), thrown: 0.0, pieces: Vec::new(), wait: EVERY })
    }

    /// Its air: the speed of sound is `√(1.4 × 287.05 T)`.
    pub(super) fn medium(&self) -> Medium {
        Medium {
            wind: DVec3::ZERO,
            density: self.icing.density,
            viscosity: self.icing.viscosity,
            sound: MetersPerSecond::new(det::sqrt(1.4 * 287.05 * self.icing.temperature.value())),
        }
    }

    /// The bus's voltage, V, the current that the generator gives, A, and the battery's charge, 0 to 1.
    #[must_use]
    pub fn bus(&self) -> [f64; 3] {
        self.mains.reads()
    }

    /// Counts a step, and ten times a second ices `rotors`, clears them with the mats, the engine turning at `engine` of its speed, and lets fly what they throw.
    pub(super) fn step(&mut self, world: &mut World, medium: &Medium, rotors: [&mut RotorMount; 2], engine: f64) {
        self.wait = self.wait.saturating_sub(1);
        if self.wait > 0 {
            return;
        }
        self.wait = EVERY;
        let dt = Seconds::new(world.settings().step.value() * f64::from(EVERY));
        let heat = self.mains.step(self.heats, engine, dt);
        for rotor in rotors {
            let iced = rotor.state.iced(&rotor.rotor).map(|(.., thick)| thick.value()).fold(0.0, f64::max);
            let heat = self.mains.mats.clears(heat, Meters::new(iced), &self.icing);
            for piece in rotor.ice(world, medium, &self.icing, heat, dt) {
                self.thrown += piece.mass.value();
                self.fly(world, &piece);
            }
        }
    }

    /// Puts `piece` in the world as a flat bar six times as long as it is wide and three times as wide as it is thick,
    /// the oldest piece making room for it.
    fn fly(&mut self, world: &mut World, piece: &Thrown) {
        if piece.mass.value() < PIECES.1 {
            return;
        }
        let thick = det::pow(piece.mass.value() / (54.0 * ICE.density.value()), 1.0 / 3.0);
        let shape = Shape::cuboid(DVec3::new(18.0, 1.0, 3.0) * thick);
        let mut desc = BodyDesc::dynamic(shape, ICE, Pose::at(piece.at));
        desc.velocity = piece.velocity;
        if self.pieces.len() >= PIECES.0 {
            let _ = world.remove_body(self.pieces.remove(0));
        }
        self.pieces.extend(world.add_body(&desc));
    }
}
