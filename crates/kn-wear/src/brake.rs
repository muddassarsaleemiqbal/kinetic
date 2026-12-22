//! Brake pads and blocks: Archard wear (Archard 1953, *J. Appl. Phys.* 24(8), 981–988) at a coefficient that rises
//! past the compound's fade onset, and a friction coefficient that falls there.
//!
//! dV = k(T) F_n ds, with k(T) = k₀ [1 + c_T e^((T − T_fade)/ΔT_w)] (`damage-wear-wear-faults.md` §2.2), so wear
//! barely moves below the fade onset and climbs steeply past it, the severe-wear transition of Lim & Ashby's wear
//! maps (1987, *Acta Metall.* 35(1), 1–24). Friction holds its operating value to the onset and falls linearly to
//! the compound's hot value over the next 150 K. Worn to the backing plate, steel rubs on iron at μ = 0.18.
//!
//! Under water ([`Pad::soak`]) a film covers the disc at once and the lining's pores fill over a minute. Water on the face carries
//! part of the load, and the pads give half their dry grip until braking has boiled it off: first the film, then what the
//! pores feed it, so the grip comes back a stop at a time.
//!
//! What the pads take off the disc ([`Pad::scrapes`]) goes with their compound: hardly any by an organic one, a fifth of their own loss
//! by a semi-metallic, and twenty-five times as much as it should once the backing plate rubs, which scores it.

use kn_math::det;
use kn_units::{Joules, Kelvin, Meters, Newtons, Seconds, SquareMeters};

/// How far past the fade onset friction reaches its hot value, in kelvin.
const FADE_SPAN: f64 = 150.0;

/// Steel backing plate on an iron disc.
const BACKING_PLATE: f64 = 0.18;

/// How many times the wear of an organic pad's disc a bare backing plate's is (`damage-wear-wear-faults.md` §2.2).
const SCORES: f64 = 25.0;

/// The share of its dry friction a pad gives with water on its face. A car's brakes, wet through, may ask a driver for about twice
/// the pedal before they have recovered (FMVSS 105 §5.1.5's 45 lb over a dry stop's); an estimate from that.
const WET: f64 = 0.5;
/// The share of a lining's volume that is pores (an organic lining's 10 to 20 %), and how long they take to fill, s.
const PORES: f64 = 0.15;
const FILLS: f64 = 60.0;
/// The water a face holds between itself and the disc, m.
const FILM: f64 = 1e-4;
/// What it takes to boil a kilogram of it off from 20 °C, J: 0.335 MJ to warm it and 2.257 MJ of latent heat.
const BOILS: f64 = 2.59e6;
/// The share of a brake's work that goes into the water at its face: what has a soaked car's brakes back within FMVSS 105's
/// five stops from 30 mph.
const DRIES: f64 = 0.15;
const WATER: f64 = 1_000.0;

/// A brake pad or block's friction material.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pad {
    /// The rubbing face's area.
    pub area: SquareMeters,
    /// The friction material's thickness when new, down to the backing plate.
    pub lining: Meters,
    /// Archard's wear coefficient below the fade onset, k₀, in m³/(N·m).
    pub wear: f64,
    /// The share c_T of k₀ that the thermal term adds at the fade onset.
    pub thermal: f64,
    /// The temperature rise ΔT_w over which the thermal term grows e-fold, in kelvin.
    pub rise: f64,
    /// The fade onset, T_fade.
    pub fade: Kelvin,
    /// The operating friction coefficient.
    pub friction: f64,
    /// The friction coefficient once fully faded.
    pub hot_friction: f64,
    /// What it takes off the disc for each volume it loses itself.
    #[serde(default)]
    pub bites: f64,
    /// The thickness worn so far, in metres.
    worn: f64,
    /// The water on its face, and in its pores, kg.
    #[serde(default)]
    wet: [f64; 2],
}

impl Pad {
    /// An organic (non-asbestos) pad of this face area and lining: k₀ = 1.5 × 10⁻¹⁴ m³/(N·m), μ = 0.40 (an
    /// SAE J866 code F, 0.35–0.45) fading from 300 °C, the middle of organics' 280–350 °C, to 0.30 (code E).
    #[must_use]
    pub fn organic(area: SquareMeters, lining: Meters) -> Self {
        Self {
            area,
            lining,
            wear: 1.5e-14,
            thermal: 0.05,
            rise: 25.0,
            fade: Kelvin::from_celsius(300.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
            friction: 0.40,
            hot_friction: 0.30,
            bites: 0.06,
            worn: 0.0,
            wet: [0.0; 2],
        }
    }

    /// An organic pad's numbers with these: `k₀`, μ and what it falls to, its fade onset, °C, and its bite
    /// (`damage-wear-wear-faults.md` §2.2's compounds).
    fn of(organic: Self, [wear, friction, hot_friction, fade, bites]: [f64; 5]) -> Self {
        let fade = Kelvin::from_celsius(fade).unwrap_or(organic.fade);
        Self { wear, friction, hot_friction, fade, bites, ..organic }
    }

    /// A ceramic pad: long-lived, easy on its disc, fading from 500 °C.
    #[must_use]
    pub fn ceramic(area: SquareMeters, lining: Meters) -> Self {
        Self::of(Self::organic(area, lining), [0.9e-14, 0.40, 0.32, 500.0, 0.05])
    }

    /// A semi-metallic pad: steel wool in resin, harder on its disc, fading from 400 °C.
    #[must_use]
    pub fn semi_metallic(area: SquareMeters, lining: Meters) -> Self {
        Self::of(Self::organic(area, lining), [1.2e-14, 0.38, 0.30, 400.0, 0.22])
    }

    /// A sintered or heavy truck pad, good to 650 °C.
    #[must_use]
    pub fn sintered(area: SquareMeters, lining: Meters) -> Self {
        Self::of(Self::organic(area, lining), [0.8e-14, 0.36, 0.30, 650.0, 0.15])
    }

    /// Fits new pads of the same lining: a service insert swapped (`damage-wear-wear-faults.md` §4.2).
    pub fn renew(&mut self) {
        self.worn = 0.0;
        self.wet = [0.0; 2];
    }

    /// The thickness worn so far.
    #[must_use]
    pub const fn worn(&self) -> Meters {
        Meters::new(self.worn)
    }

    /// Whether the lining is gone and the backing plate rubs.
    #[must_use]
    pub fn on_backing(&self) -> bool {
        self.worn >= self.lining.value()
    }

    /// The most water its face and its pores hold, kg.
    fn holds(&self) -> [f64; 2] {
        let area = self.area.value() * WATER;
        [area * FILM, area * PORES * (self.lining.value() - self.worn).max(0.0)]
    }

    /// How wet it is, 0 dry to 1 with water on all its face.
    #[must_use]
    pub fn wetness(&self) -> f64 {
        let full = self.holds();
        self.wet.iter().zip(full).map(|(w, f)| if f > 0.0 { (w / f).min(1.0) } else { 0.0 }).fold(0.0, det::max)
    }

    /// Stands under water for `time`.
    pub fn soak(&mut self, time: Seconds) {
        let [film, pores] = self.holds();
        let [_, held] = self.wet;
        self.wet = [film, held + (pores - held).max(0.0) * (1.0 - det::exp(-time.value().max(0.0) / FILLS))];
    }

    /// Boils off what `energy` of braking does: what is on the face, then what is in the pores.
    fn dry(&mut self, energy: Joules) {
        let mut gone = DRIES * energy.value().abs() / BOILS;
        for w in &mut self.wet {
            let off = gone.min(*w);
            *w -= off;
            gone -= off;
        }
    }

    /// The friction coefficient at this interface temperature, as wet as it is.
    #[must_use]
    pub fn friction_at(&self, temperature: Kelvin) -> f64 {
        if self.on_backing() {
            return BACKING_PLATE;
        }
        let past = det::clamp((temperature.value() - self.fade.value()) / FADE_SPAN, 0.0, 1.0);
        let dry = self.friction + (self.hot_friction - self.friction) * past;
        dry * (1.0 - (1.0 - WET) * self.wetness())
    }

    /// Archard's coefficient at this interface temperature, in m³/(N·m).
    #[must_use]
    pub fn wear_at(&self, temperature: Kelvin) -> f64 {
        self.wear * (1.0 + self.thermal * det::exp((temperature.value() - self.fade.value()) / self.rise))
    }

    /// What it takes off the disc for each volume it loses itself: its compound's bite, and [`SCORES`] times an organic pad's with its
    /// backing plate on the iron.
    #[must_use]
    pub fn scrapes(&self) -> f64 {
        if self.on_backing() { SCORES * 0.06 } else { self.bites }
    }

    /// Rubs `slide` under `normal` at this temperature, and gives the thickness worn.
    pub fn rub(&mut self, normal: Newtons, slide: Meters, temperature: Kelvin) -> Meters {
        let depth = self.wear_at(temperature) * normal.value() * slide.value().abs() / self.area.value();
        self.worn += depth;
        Meters::new(depth)
    }

    /// Absorbs `energy` of braking at this temperature: the normal force times the slide is the energy over μ.
    pub fn absorb(&mut self, energy: Joules, temperature: Kelvin) -> Meters {
        let work = energy.value().abs() / self.friction_at(temperature);
        self.dry(energy);
        self.rub(Newtons::new(work), Meters::new(1.0), temperature)
    }
}
