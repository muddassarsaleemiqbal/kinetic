//! What watches the fire bay (`docs/catalogue/safety.md`, `fire_detection`): a smoke head and a heat head under its 5 m ceiling, an eye in a corner and a cable along the hose, on
//! a panel that floods the room with CO₂ on two of them.

use kn_couple_fire::plume::{Plume, radiant_flux};
use kn_fire::detector::{Called, FlameEye, HeatCable, HeatHead, Jet, Panel, SmokeHead, puffs};
use kn_math::{DVec3, det};
use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, Seconds, Watts};

/// The ceiling over the pool, m, and how far aside the smoke head and the heat head hang, m.
const CEILING: f64 = 5.0;
const ASIDE: [f64; 2] = [2.0, 3.0];
/// Where the eye is.
const EYE: DVec3 = DVec3::new(6.0, 4.0, 4.0);
/// Diesel's soot in a pool fire, kg to a joule let go (0.06 kg/kg: SFPE Handbook, 5th ed., table A.39, its middle distillates).
const SOOTY: f64 = 0.06 / 42.6e6;
/// A truck's dust drawn in through the door: kg/m³, m/s, and how long, s.
const TRUCK: [f64; 3] = [4e-4, 1.0, 8.0];
/// How fast the plume's gas goes by the hose, m/s (an estimate).
const BY: f64 = 5.0;

/// What the watch shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Watched {
    /// Whether its smoke head, its heat head, its eye and its cable call.
    pub calls: [bool; 4],
    /// Where its panel stands.
    pub called: Called,
    /// How near the smoke head is to calling, 1 there, and how warm the heat head is, °C.
    pub smoke: f64,
    /// See `smoke`.
    pub warm: f64,
}

/// The bay's detectors and their panel.
pub(super) struct Watch {
    smoke: SmokeHead,
    heat: HeatHead,
    eye: FlameEye,
    cable: HeatCable,
    panel: Panel,
    dusty: f64,
    pub(super) hold: bool,
    calls: [bool; 4],
}

impl Default for Watch {
    fn default() -> Self {
        let air = Kelvin::STANDARD_AMBIENT;
        Self {
            smoke: SmokeHead::default(),
            heat: HeatHead::common(air),
            eye: FlameEye::default(),
            cable: HeatCable::engine_bay(air),
            panel: Panel::default(),
            dusty: 0.0,
            hold: false,
            calls: [false; 4],
        }
    }
}

impl Watch {
    /// A truck goes by the open door on a dry yard.
    pub(super) const fn dust(&mut self) {
        self.dusty = TRUCK[2];
    }

    /// One frame of a fire of `heat`, W, on a pool `wide`, m; whether the panel lets the bottles go.
    pub(super) fn frame(&mut self, heat: f64, wide: f64, dt: Seconds) -> bool {
        let air = Kelvin::STANDARD_AMBIENT;
        let heat = Watts::new(heat);
        let [dust, speed, _] = TRUCK;
        let mut jets = ASIDE.map(|r| Jet::under(heat, Meters::new(CEILING), Meters::new(r), SOOTY, air));
        if self.dusty > 0.0 {
            self.dusty -= dt.value();
            for jet in &mut jets {
                jet.dust = KilogramsPerCubicMeter::new(dust);
                jet.speed = MetersPerSecond::new(det::max(jet.speed.value(), speed));
            }
        }
        let [near, far] = &jets;
        let flux = radiant_flux(heat, DVec3::Y, EYE, (DVec3::Y - EYE).normalize());
        let often = if heat.value() > 0.0 { puffs(Meters::new(wide)) } else { 0.0 };
        let by = Plume { heat, diameter: wide }.gas(1.5);
        self.calls = [
            self.smoke.step(near, dt),
            self.heat.step(far, dt),
            self.eye.step(flux, often, dt),
            self.cable.step(by, MetersPerSecond::new(if heat.value() > 0.0 { BY } else { 0.0 }), dt),
        ];
        self.panel.step(&self.calls, true, self.hold, dt) == Called::Released
    }

    pub(super) fn now(&self) -> Watched {
        Watched {
            calls: self.calls,
            called: self.panel.called,
            smoke: self.smoke.near(),
            warm: self.heat.own().to_celsius(),
        }
    }
}
