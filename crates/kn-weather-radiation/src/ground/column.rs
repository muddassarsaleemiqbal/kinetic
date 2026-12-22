//! A column of ground or deck: layers of cells stepped by backward Euler as one tridiagonal solve (the Thomas
//! algorithm; Conte & de Boor, *Elementary Numerical Analysis*, 3rd ed., 1980, §4.8), so a ten-minute time-skip step
//! never rings. Each cell holds one temperature; neighbours pass heat through their two half-thicknesses in series
//! (Patankar, *Numerical Heat Transfer and Fluid Flow*, 1980, §4.2).
//!
//! The skin's balance (Oke 1987, ch. 2; Incropera & DeWitt 2011, §1.3) is sunlight absorbed, the sky's longwave
//! absorbed, its own emission (εσT⁴, linearised at the step's start as 4εσT³), convection to the air, the heat rain at
//! the air's temperature takes off it (ṁ c_p (T_air − T_s), running off at the skin's temperature) and the latent heat
//! of dew or frost forming or drying ([`super::wet`]). The base is either deep ground held at the subsoil's
//! temperature, shut to heat, as behind a lined panel, or open to the air, as under a bridge, where it trades heat with the air and the ground below.

use kn_units::{
    JoulesPerCubicMeterKelvin, JoulesPerSquareMeterKelvin, Kelvin, KilogramsPerSquareMeterSecond, Meters,
    MetersPerSecond, Pascals, Seconds, WattsPerMeterKelvin, WattsPerSquareMeter, WattsPerSquareMeterKelvin,
};

use super::wet::{Latent, Wetness};
use crate::sky::STEFAN_BOLTZMANN;

/// The specific heat of water, J/(kg·K) (CRC Handbook, 20 °C).
const WATER_HEAT: f64 = 4_182.0;

/// One layer of the column, top down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Layer {
    /// How thick it is.
    pub thickness: Meters,
    /// Its thermal conductivity.
    pub conductivity: WattsPerMeterKelvin,
    /// Its heat capacity per volume, ρc.
    pub heat_capacity: JoulesPerCubicMeterKelvin,
    /// How many equal cells it is cut into.
    pub cells: u16,
}

/// What lies under the column.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Base {
    /// Deep ground: the bottom face is held at this temperature, the season's subsoil.
    Deep(Kelvin),
    /// Nothing: no heat passes the bottom face, as behind a vehicle's lined roof panel.
    Shut,
    /// Open air, as under a bridge: the underside convects to the air and trades longwave with the ground below, taken
    /// at the air's temperature, with this emissivity.
    Open {
        /// The underside's longwave emissivity.
        emissivity: f64,
    },
    /// A room's air, as behind a window: the inner face trades heat with it through this film.
    Room {
        /// The room's air at the glass.
        air: Kelvin,
        /// The film's conductance, convection and longwave together.
        film: WattsPerSquareMeterKelvin,
    },
}

/// The top face's optical properties.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Skin {
    /// The share of sunlight it reflects.
    pub albedo: f64,
    /// Its longwave emissivity, which is also its longwave absorptivity.
    pub emissivity: f64,
}

/// The weather over the column for one step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surroundings {
    /// The sunlight on the top face.
    pub sunlight: WattsPerSquareMeter,
    /// The sky's longwave radiation down onto it.
    pub longwave: WattsPerSquareMeter,
    /// The air's temperature.
    pub air: Kelvin,
    /// The air's vapour pressure.
    pub vapour: Pascals,
    /// The air's pressure.
    pub pressure: Pascals,
    /// The wind speed near the surface.
    pub wind: MetersPerSecond,
    /// The rain falling on it, at the air's temperature, which it takes or gives heat to as it runs off.
    pub rain: KilogramsPerSquareMeterSecond,
}

/// The convective heat transfer coefficient of a surface in wind of speed `wind`: h = 2.8 + 3.0 V (Watmuff, Charters
/// & Proctor 1977, as given by Duffie & Beckman 2013, §3.15), which leaves radiation out, as it is counted on its own.
#[must_use]
pub fn convection(wind: MetersPerSecond) -> WattsPerSquareMeterKelvin {
    WattsPerSquareMeterKelvin::new(2.8 + 3.0 * wind.value().max(0.0))
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Cell {
    thickness: f64,
    conductivity: f64,
    capacity: f64,
    temperature: f64,
}

impl Cell {
    /// Its heat capacity per area, J/(m²·K).
    fn storage(&self) -> f64 {
        self.capacity * self.thickness
    }
}

/// The conductance between two neighbouring cells' centres, W/(m²·K).
fn between(upper: &Cell, lower: &Cell) -> f64 {
    let resistance = 0.5 * upper.thickness / upper.conductivity + 0.5 * lower.thickness / lower.conductivity;
    if resistance > 0.0 { 1.0 / resistance } else { 0.0 }
}

/// A column of ground, road or deck under the weather, with the water on top of it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Column {
    cells: Vec<Cell>,
    skin: Skin,
    base: Base,
    /// The dew, ice and frost on the top face.
    pub wet: Wetness,
    #[serde(skip)]
    sweep: Vec<(f64, f64)>,
}

impl Column {
    /// A column of `layers`, top down, with `skin` on top and `base` below, every cell starting at `start`. Layers
    /// with no cells, no thickness or no conductivity are left out.
    #[must_use]
    pub fn new(layers: &[Layer], skin: Skin, base: Base, start: Kelvin) -> Self {
        let mut cells = Vec::new();
        for layer in layers {
            let (thickness, conductivity) = (layer.thickness.value(), layer.conductivity.value());
            if layer.cells == 0 || thickness <= 0.0 || conductivity <= 0.0 {
                continue;
            }
            let cell = Cell {
                thickness: thickness / f64::from(layer.cells),
                conductivity,
                capacity: layer.heat_capacity.value().max(0.0),
                temperature: start.value(),
            };
            cells.extend(core::iter::repeat_n(cell, usize::from(layer.cells)));
        }
        let sweep = Vec::with_capacity(cells.len());
        Self { cells, skin, base, wet: Wetness::default(), sweep }
    }

    /// The top face's temperature: the top cell's.
    #[must_use]
    pub fn surface(&self) -> Kelvin {
        self.cells.first().and_then(|cell| Kelvin::new(cell.temperature)).unwrap_or(Kelvin::ABSOLUTE_ZERO)
    }

    /// Every cell's temperature, top down.
    pub fn temperatures(&self) -> impl Iterator<Item = Kelvin> + '_ {
        self.cells.iter().filter_map(|cell| Kelvin::new(cell.temperature))
    }

    /// The top face's optical properties.
    #[must_use]
    pub fn skin(&self) -> Skin {
        self.skin
    }

    /// What lies under the column.
    #[must_use]
    pub fn base(&self) -> Base {
        self.base
    }

    /// Changes what lies under it: a cab warmed, a demister blowing on its glass.
    pub fn set_base(&mut self, base: Base) {
        self.base = base;
    }

    /// Steps the column over `dt` under `around`: the heat balance as one implicit solve, then the dew or frost that
    /// formed or dried, then the film freezing or melting with the skin's own heat.
    pub fn step(&mut self, dt: Seconds, around: &Surroundings) {
        self.step_settling(dt, around, |wet, skin, storage| {
            let mut temperature = skin.value();
            wet.settle(&mut temperature, storage.value());
            Kelvin::new(temperature).unwrap_or(skin)
        });
    }

    /// Steps the column as [`Self::step`] does, but leaves the film's freezing and melting to `settle`, for a surface
    /// whose water freezes elsewhere than at 0 °C, as a salted road's does. `settle` is given the film, the skin's
    /// temperature and the heat its top cell stores per kelvin, and returns the skin's temperature after the latent heat.
    pub fn step_settling(
        &mut self,
        dt: Seconds,
        around: &Surroundings,
        settle: impl FnOnce(&mut Wetness, Kelvin, JoulesPerSquareMeterKelvin) -> Kelvin,
    ) {
        let dt = dt.value();
        let Some(top) = self.cells.first().map(|cell| cell.temperature) else { return };
        if dt <= 0.0 || !dt.is_finite() {
            return;
        }
        let h = convection(around.wind).value();
        let latent = Latent::at(top, around, h, &self.wet);
        self.solve(dt, around, h, &latent);
        let Some(cell) = self.cells.first_mut() else { return };
        let mass = latent.mass(top, cell.temperature) * dt;
        let unmet = self.wet.exchange(mass, latent.frozen);
        let storage = cell.storage();
        if storage > 0.0 {
            cell.temperature += unmet * latent.heat / storage;
            if let Some(skin) = Kelvin::new(cell.temperature) {
                cell.temperature = settle(&mut self.wet, skin, JoulesPerSquareMeterKelvin::new(storage)).value();
            }
        }
    }

    /// The skin's linearised balance as (conductance to add, constant to add) on the top cell's row.
    fn skin_terms(&self, top: f64, around: &Surroundings, h: f64, latent: &Latent) -> (f64, f64) {
        let Skin { albedo, emissivity } = self.skin;
        let emitted = emissivity * STEFAN_BOLTZMANN * top * top * top * top;
        let rain = around.rain.value().max(0.0) * WATER_HEAT;
        let conductance = h + rain + 4.0 * emitted / top.max(1.0) + latent.conductance();
        let constant = (1.0 - albedo) * around.sunlight.value()
            + emissivity * around.longwave.value()
            + 3.0 * emitted
            + (h + rain) * around.air.value()
            + latent.constant(top);
        (conductance, constant)
    }

    /// The base's terms on the bottom cell's row.
    fn base_terms(&self, bottom: &Cell, around: &Surroundings, h: f64) -> (f64, f64) {
        match self.base {
            Base::Deep(deep) => {
                let g = 2.0 * bottom.conductivity / bottom.thickness.max(f64::MIN_POSITIVE);
                (g, g * deep.value())
            }
            Base::Shut => (0.0, 0.0),
            Base::Room { air, film } => (film.value(), film.value() * air.value()),
            Base::Open { emissivity } => {
                let (t, air) = (bottom.temperature, around.air.value());
                let emitted = emissivity * STEFAN_BOLTZMANN * t * t * t * t;
                let ground = emissivity * STEFAN_BOLTZMANN * air * air * air * air;
                (h + 4.0 * emitted / t.max(1.0), h * air + ground + 3.0 * emitted)
            }
        }
    }

    /// One backward-Euler step of every cell: each row −g₋ T₋ + b T − g₊ T₊ = d.
    fn solve(&mut self, dt: f64, around: &Surroundings, h: f64, latent: &Latent) {
        let count = self.cells.len();
        self.sweep.clear();
        let (mut previous, mut above) = ((0.0, 0.0), 0.0);
        for (i, cell) in self.cells.iter().enumerate() {
            let below = self.cells.get(i + 1).map_or(0.0, |next| between(cell, next));
            let storage = cell.storage() / dt;
            let (mut b, mut d) = (storage + above + below, storage * cell.temperature);
            if i == 0 {
                let (g, c) = self.skin_terms(cell.temperature, around, h, latent);
                (b, d) = (b + g, d + c);
            }
            if i + 1 == count {
                let (g, c) = self.base_terms(cell, around, h);
                (b, d) = (b + g, d + c);
            }
            let denominator = b - above * previous.0;
            let row = if denominator > 0.0 {
                (below / denominator, (d + above * previous.1) / denominator)
            } else {
                previous
            };
            self.sweep.push(row);
            (previous, above) = (row, below);
        }
        let mut next = 0.0;
        for (cell, &(carry, value)) in self.cells.iter_mut().rev().zip(self.sweep.iter().rev()) {
            cell.temperature = value + carry * next;
            next = cell.temperature;
        }
    }
}
