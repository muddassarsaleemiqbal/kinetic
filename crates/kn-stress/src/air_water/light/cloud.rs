//! The icing cloud the light helicopter flies in (`air-water-aero.md` §2.6): a layer at −15 °C with 0.5 g/m³ of
//! supercooled water, between FAR 25 Appendix C's continuous and
//! intermittent maxima. Its blades ice up within a minute, the power they
//! take climbs by a tenth and more, and one blade throws its ice before the other and shakes the ship until the other follows. What they
//! throw flies on as pieces of ice in the world.

use kn_aero_surface::Icing;
use kn_couple_air_water::{Medium, RotorMount, Thrown};
use kn_math::{DVec3, det};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Pascals, Seconds};

/// The cloud's temperature, K, water, kg/m³, and droplets' median diameter, m.
const CLOUD: (f64, f64, f64) = (258.15, 0.5e-3, 20.0e-6);
/// The air's density, kg/m³, and viscosity, Pa·s, at 258 K and one atmosphere (the ideal gas; Sutherland).
const AIR: (f64, f64) = (1.367, 1.640e-5);
/// What the blades' heaters melt off with their switch on, m/s: a millimetre in two seconds.
const HEAT: f64 = 0.5e-3;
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
    friction: 0.1,
};

/// The cloud and the ice thrown into it.
pub struct Cloud {
    icing: Icing,
    /// Whether the blades' heaters are on.
    pub heated: bool,
    /// The ice thrown off since it flew in, kg.
    pub thrown: f64,
    pieces: Vec<BodyId>,
    wait: u32,
}

impl Cloud {
    /// The cloud, the heaters off.
    pub(super) fn new() -> Option<Self> {
        let (temperature, water, droplet) = CLOUD;
        let icing = Icing {
            water: KilogramsPerCubicMeter::new(water),
            droplet: Meters::new(droplet),
            temperature: Kelvin::new(temperature)?,
            viscosity: PascalSeconds::new(AIR.1),
            density: KilogramsPerCubicMeter::new(AIR.0),
        };
        Some(Self { icing, heated: false, thrown: 0.0, pieces: Vec::new(), wait: EVERY })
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

    /// Counts a step, and ten times a second ices `rotors` and lets fly what they throw.
    pub(super) fn step(&mut self, world: &mut World, medium: &Medium, rotors: [&mut RotorMount; 2]) {
        self.wait = self.wait.saturating_sub(1);
        if self.wait > 0 {
            return;
        }
        self.wait = EVERY;
        let dt = Seconds::new(world.settings().step.value() * f64::from(EVERY));
        let heat = MetersPerSecond::new(if self.heated { HEAT } else { 0.0 });
        for rotor in rotors {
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
