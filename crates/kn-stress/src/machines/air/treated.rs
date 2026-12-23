//! What stands on the wrench's lead: nothing, or a filter, regulator and lubricator, large or small; the water in the site's air; and the film of oil
//! on the wrench's vanes.

use kn_net::fluid::{ATMOSPHERE, AirMotor, Treatment, TreatmentSpec, Valve, condensate, mixing_ratio, saturation};
use kn_net::{Handle, Network};
use kn_units::{Kelvin, Pascals, Seconds};

/// What the unit is set to, bar: what a half-inch wrench is rated at.
const SET: f64 = 6.3;
/// The air's humidity where the compressor stands.
const HUMID: f64 = 0.8;
/// A mild day's temperature and a frosty night's, °C.
const DAYS: (f64, f64) = (20.0, -6.0);
/// How long a running motor's vanes keep their film with no oil coming, with water washing it off, and how long it takes to come back, s
/// (estimates: makers ask for oil every hour of use, and more after water).
const FILM: (f64, f64, f64) = (600.0, 120.0, 5.0);

/// Which unit is on the wrench's lead.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Unit {
    /// None: the line's own pressure, water and all.
    #[default]
    None,
    /// A G 1/2 one.
    Large,
    /// A G 1/8 one, for an airbrush.
    Small,
}

impl Unit {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::None => Self::Large,
            Self::Large => Self::Small,
            Self::Small => Self::None,
        }
    }

    const fn spec(self) -> Option<TreatmentSpec> {
        match self {
            Self::None => None,
            Self::Large => Some(TreatmentSpec::HALF),
            Self::Small => Some(TreatmentSpec::EIGHTH),
        }
    }
}

/// The wrench's lead's unit, with the plain pipe beside it.
pub(super) struct Treated {
    unit: Unit,
    treatment: Handle<Treatment>,
    plain: Handle<Valve>,
    cold: bool,
    film: f64,
    /// The water the line's air last dropped, kg for each kg of air, and the day, °C.
    wet: (f64, f64),
}

impl Treated {
    /// `treatment` and the pipe `plain` that goes round it, no unit fitted.
    pub(super) fn new(net: &mut Network<f64>, treatment: Handle<Treatment>, plain: Handle<Valve>) -> Self {
        let mut t = Self { unit: Unit::None, treatment, plain, cold: false, film: 1.0, wet: (0.0, DAYS.0) };
        t.fit(net, Unit::None);
        t
    }

    /// What the unit is set to.
    pub(super) const fn set() -> Pascals {
        Pascals::from_bar(SET)
    }

    pub(super) const fn unit(&self) -> Unit {
        self.unit
    }

    pub(super) const fn cold(&self) -> bool {
        self.cold
    }

    /// The water the line's air drops, kg for each kg of air, and the day it is dropping it on, °C. What a tool's
    /// exhaust ices over with is this water and this cold.
    pub(super) const fn wet(&self) -> (f64, f64) {
        self.wet
    }

    pub(super) const fn film(&self) -> f64 {
        self.film
    }

    pub(super) fn fit(&mut self, net: &mut Network<f64>, unit: Unit) {
        self.unit = unit;
        if let Some(t) = net.get_mut(self.treatment) {
            t.refit(unit.spec());
        }
        if let Some(v) = net.get_mut(self.plain) {
            v.set_opening(if matches!(unit, Unit::None) { 1.0 } else { 0.0 });
        }
    }

    /// A frosty night comes, or a mild day; says whether it is cold.
    pub(super) const fn weather(&mut self) -> bool {
        self.cold = !self.cold;
        self.cold
    }

    /// Drains the bowl; `None` with no unit, and whether it could.
    pub(super) fn drain(&self, net: &mut Network<f64>) -> Option<bool> {
        net.get_mut(self.treatment).filter(|_| !matches!(self.unit, Unit::None)).map(Treatment::drain)
    }

    /// The bowl's water, the lubricator's oil, and whether the bowl is ice.
    pub(super) fn bowls(&self, net: &Network<f64>) -> (f64, f64, bool) {
        let fitted = net.get(self.treatment).filter(|_| !matches!(self.unit, Unit::None));
        fitted.map_or((0.0, 0.0, false), |t| (t.bowls().0, t.bowls().1, t.iced()))
    }

    /// A step: the water in the line's air at `line`, and the film on the wrench's `motor`.
    pub(super) fn step(&mut self, net: &mut Network<f64>, line: Pascals, motor: Handle<AirMotor>, dt: Seconds) {
        let celsius = if self.cold { DAYS.1 } else { DAYS.0 };
        let air = Kelvin::from_celsius(celsius).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let ratio = mixing_ratio(Pascals::new(HUMID * saturation(air).value()), ATMOSPHERE);
        let wet = condensate(ratio, Pascals::new(line.value().max(0.0) + ATMOSPHERE.value()), air).value();
        self.wet = (wet, celsius);
        let mut slug = wet > 1e-3;
        let mut oiled = false;
        if let Some(t) = net.get_mut(self.treatment) {
            t.brings(wet, air);
            if !matches!(self.unit, Unit::None) {
                let (flow, water, drips) = t.passes();
                slug = water.value() > 0.3 * wet * flow.value() && wet > 1e-3;
                oiled = drips;
            }
        }
        let Some(m) = net.get_mut(motor) else { return };
        if m.flow().value() > 1e-4 {
            let (dries, washes, comes) = FILM;
            let (to, tau) = match (slug, oiled) {
                (true, _) => (0.0, washes),
                (false, true) => (1.0, comes),
                (false, false) => (0.0, dries),
            };
            self.film += (to - self.film) * dt.value() / tau;
        }
        m.set_film(self.film);
    }
}
