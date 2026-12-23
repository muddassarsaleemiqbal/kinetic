//! What lights a petrol engine's charge, and why it sometimes doesn't (`docs/catalogue/engines.md`, `ignition`): a spark jumps when what
//! its coil or magneto can still give, past the soot and the damp that lead it away, is more than its gap needs.
//!
//! - **What a gap needs**, kV: `4.3 + 136 p/T + 324 p d/T`, `p` the charge's pressure at the spark, bar, `T` its temperature, K, `d` the
//!   gap, mm: Paschen's law fitted to spark plugs (Pashley, Stone & Roberts, SAE 2000-01-0245). So a floored accelerator asks for
//!   more than an idle does, and a worn plug's wider gap more than a new one's. No two sparks need the same: it is spread by a
//!   seventh either way (estimate), so that a weak ignition misses now and then before it misses always.
//! - **What there is.** A coil's open voltage goes with its battery's. A magneto makes its own, by its speed, and wants no battery.
//!   Soot on the insulator and water on the lead lie across the gap, and the source's own resistance `Z` then drops
//!   `V = V₀ / (1 + Z G)` (Heywood, *Internal Combustion Engine Fundamentals*, 2nd ed., 2018, §9.5.2, fouled plugs).
//! - **The plug's nose** runs over its walls by the heat that crosses them. Above some 450 °C it burns its soot off, and one that never
//!   gets there, idling, on a rich mixture, fouls. Above some 950 °C it lights the charge before its spark does (the same, §9.5.2).
//! - **Each spark** takes a little of its electrodes: a plain plug's gap opens some 0.4 mm in 30 000 km.

use core::f64::consts::PI;

use super::cylinder::Finished;
use super::spec::EngineSpec;
use super::step::Engine;

/// The needed voltage's three terms, kV, and how far it spreads either way.
const NEEDS: [f64; 3] = [4.3, 136.0, 324.0];
const SPREAD: f64 = 0.15;
/// How the charge warms and rises as it is squeezed, unlit.
const SQUEEZED: f64 = 1.35;
/// The battery's voltage that a coil's is given at.
const BATTERY: f64 = 14.0;
/// What a wholly wet lead lets away, S, and how long it takes to dry off a warm engine, s (estimates).
const DAMP: f64 = 5e-6;
const DRIES: f64 = 400.0;
/// How far a plug's nose stands over its walls at no heat, K, and by how much for each W/m² across them (estimates: they put a
/// touring car's plug near 350 °C at idle and 770 at full power, inside every maker's 450 to 850 for work).
const NOSE: [f64; 2] = [150.0, 1.5e-3];
/// How long it takes to follow, s.
const FOLLOWS: f64 = 8.0;
/// Where it burns itself clean, and how fast 100 K over that, s; where it lights the charge by itself, and how much further on
/// it does so 40° early, K.
const CLEAN: (f64, f64) = (723.0, 30.0);
const GLOWS: (f64, f64) = (1_223.0, 100.0);
/// The soot a cold nose takes on, S a second for each part of fuel too much (estimate: a carburettor's rich mixture leaves a plug at a megohm in some
/// twenty minutes' idling).
const SOOT: f64 = 5.5e-9;
/// What each spark takes off a copper-nickel gap, m.
const ERODES: f64 = 1.3e-11;

/// What makes the voltage.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Source {
    /// A coil on its battery.
    Coil {
        /// The battery's voltage now, V: the rig's to set. A starter pulls it down.
        volts: f64,
    },
    /// A magneto, which makes its own.
    Magneto {
        /// The crank speed it gives half of its most at, rad/s.
        half: f64,
    },
}

impl Source {
    /// Its open voltage at `omega`, kV, and its resistance, Ω (estimates: 30 kV and half a megohm for a coil, twice that for a
    /// flywheel magneto, whose voltage rises slower).
    fn gives(self, omega: f64) -> (f64, f64) {
        match self {
            Self::Coil { volts } => (30.0 * (volts / BATTERY).clamp(0.0, 1.2), 0.5e6),
            Self::Magneto { half } => (30.0 * omega.max(0.0) / (omega.max(0.0) + half), 1.0e6),
        }
    }
}

/// A plug and its lead.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plug {
    /// Its gap, m.
    pub gap: f64,
    /// What the soot on its insulator lets away, S.
    pub soot: f64,
    /// How wet its lead is, 0 dry to 1.
    pub wet: f64,
    /// Its heat range: 1 as its engine wants it, more for a hotter plug.
    pub range: f64,
    /// Its nose's temperature, K.
    pub nose: f64,
    /// What its last spark needed and what there was, kV.
    pub last: [f64; 2],
}

impl Plug {
    /// A new one, dry, at `t`, K.
    #[must_use]
    pub const fn new(gap: f64, t: f64) -> Self {
        Self { gap, soot: 0.0, wet: 0.0, range: 1.0, nose: t, last: [0.0; 2] }
    }
}

/// An engine's ignition.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lighting {
    /// Its coils or its magneto.
    pub source: Source,
    /// A plug a cylinder, in the layout's order.
    pub plugs: Vec<Plug>,
    /// The sparks it has been asked for, and those that jumped.
    pub sparks: [u64; 2],
}

impl Engine {
    /// Fits it with `source` and new plugs. A diesel has no use for them.
    pub fn fit_ignition(&mut self, source: Source) {
        let t = self.walls().next().unwrap_or(293.15);
        self.lighting = Some(Lighting::new(source, self.spec.geometry.cylinders, t));
    }
}

/// The charge as its spark is due.
pub(super) struct Due<'a> {
    /// The engine, and the crank's speed.
    pub spec: &'a EngineSpec,
    /// See above.
    pub omega: f64,
    /// Its pressure, Pa, and its temperature, K, at the valve's closing, the volume there, m³, and the angle of its spark.
    pub charge: [f64; 4],
}

impl Lighting {
    /// New plugs of 0.8 mm for `cylinders`, at `t`, K.
    #[must_use]
    pub fn new(source: Source, cylinders: usize, t: f64) -> Self {
        Self { source, plugs: vec![Plug::new(0.8e-3, t); cylinders], sparks: [0; 2] }
    }

    /// Whether plug `k`'s spark jumps, and how much sooner than it the plug's own glow lights the charge, rad.
    pub(super) fn fires(&mut self, k: usize, due: &Due) -> (bool, f64) {
        let (open, inner) = self.source.gives(due.omega);
        let Some(plug) = self.plugs.get_mut(k) else { return (true, 0.0) };
        let [p, t, volume, spark] = due.charge;
        let ratio = volume / due.spec.geometry.volume(spark);
        let bar = p * kn_math::det::pow(ratio, SQUEEZED) / 1e5;
        let hot = t * kn_math::det::pow(ratio, SQUEEZED - 1.0);
        let [least, by, gap] = NEEDS;
        // The golden ratio's steps lie evenly over the spread, with no two sparks alike.
        let [asked, _] = self.sparks;
        let even = f64::from(u32::try_from(asked % 100_000).unwrap_or(0)) * 0.618_033_988_75;
        let spread = 1.0 + SPREAD * (2.0 * (even - even.floor()) - 1.0);
        let needs = (least + (by + gap * plug.gap * 1e3) * bar / hot) * spread;
        let away = plug.soot + DAMP * plug.wet.clamp(0.0, 1.0);
        let has = open / (1.0 + inner * away);
        plug.last = [needs, has];
        let (glows, over) = GLOWS;
        let early = ((plug.nose - glows) / over).clamp(0.0, 1.0) * 40.0 * PI / 180.0;
        let jumps = has >= needs;
        self.sparks[0] += 1;
        self.sparks[1] += u64::from(jumps);
        if jumps {
            plug.gap += ERODES;
        }
        (jumps || early > 0.0, early)
    }

    /// The plug after its cycle `f` of `lasted` s, on a charge of `lambda`, its walls at `wall`, K, and the engine's cover over the
    /// air by `warm`, K.
    pub(super) fn worked(
        &mut self,
        k: usize,
        f: &Finished,
        (lambda, lasted): (f64, f64),
        (wall, warm): (f64, f64),
        bore: f64,
    ) {
        let Some(plug) = self.plugs.get_mut(k) else { return };
        // The crown, the head and as much again of the bore: what a cycle's wall heat crosses.
        let across = f.wall / lasted.max(1e-6) / (1.5 * 0.5 * PI * bore * bore * 2.0);
        let [stands, by] = NOSE;
        let lit = if f.released > 0.0 { stands } else { 0.0 };
        let to = wall + lit + by * plug.range * across.max(0.0);
        plug.nose += (to - plug.nose) * lasted / (FOLLOWS + lasted);
        let (clean, takes) = CLEAN;
        if plug.nose > clean {
            plug.soot *= kn_math::det::exp(-lasted * (plug.nose - clean) / (100.0 * takes));
        } else if f.fuel > 0.0 {
            plug.soot += SOOT * (1.0 / lambda.max(0.1) - 1.0).max(0.0) * lasted;
        }
        plug.wet *= kn_math::det::exp(-lasted * (warm / 60.0).max(0.0) / DRIES);
    }
}
