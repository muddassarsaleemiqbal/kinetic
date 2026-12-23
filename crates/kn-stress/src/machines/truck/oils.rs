//! The oil in the truck's gearbox and in its axle: what each drags, by its speed and by how cold it is, what its teeth
//! lose, and how these warm it ([`OilBath`], [`GearOil`]).
//!
//! Both hold a mineral SAE 80W-90 of 145 and 14.5 mm²/s at 40 and 100 °C. The box's countershaft lies in 6 L of it and
//! turns whenever its input does, in neutral too. The axle's crown wheel dips in 9 L. After a night of frost the oil is a
//! hundred times as thick and more, and both drag until their own losses have warmed them. The box's shafts and wheels,
//! 19 kg of steel, keep their own heat ([`Inners`]): with its oil out they glow in a case that is hardly warm, until their
//! teeth scuff and a bearing welds. The wheels' sizes, dips and bearings, the irons' heat and what the wind takes are
//! **estimates** of the class.

use kn_couple_machines::{GearOil, GearOilSpec};
use kn_drivetrain::bath::{Dipped, Inners, InnersSpec, OilBath, Rolling};
use kn_drivetrain::gearbox::{Synchro, SynchroBox};
use kn_drivetrain::{Handle, Shaft};
use kn_units::{
    CubicMeters, JoulesPerKelvin, Kelvin, Meters, NewtonMeters, NewtonsPerMeter, Seconds, SquareMetersPerSecond,
    WattsPerKelvin,
};
use kn_wear::Oil;

use super::super::stand::Stand;
use super::{GEARS, TRUCK};

/// The constant pair's ratio.
const PAIR: f64 = 1.8;
/// The efficiency through the box's two pairs, and through the axle's hypoid one (`machines-drivetrain.md` §4).
const TEETH: (f64, f64) = (0.975, 0.965);
/// The oils' volumes, m³, their cases' heat with them, J/K, and what the air takes from each standing and for each m/s of road, W/K.
const BOX: (f64, f64, [f64; 2]) = (6e-3, 48e3, [9.0, 1.6]);
const AXLE: (f64, f64, [f64; 2]) = (9e-3, 90e3, [11.0, 2.4]);
/// The oil's life ends quickly past here, °C.
const WARNS: f64 = 120.0;

/// An 80W-90.
fn grade() -> Oil {
    Oil::gear(SquareMetersPerSecond::new(145e-6), SquareMetersPerSecond::new(14.5e-6))
}

fn wheel(radius: f64, width: f64, teeth: f64, depth: f64, turns: f64) -> Dipped {
    let m = Meters::new;
    Dipped { radius: m(radius), width: m(width), teeth, depth: m(depth), turns }
}

fn taper(mean: f64, turns: f64) -> Rolling {
    Rolling::tapered(Meters::new(mean), turns)
}

/// The box's shafts and wheels: 19 kg, washed at 300 W/K and dry at 15, on a constant pair of 22 teeth and 40, and a
/// countershaft whose bearings stand 340 mm apart with 0.15 mm of play.
fn inside() -> InnersSpec {
    let (m, w) = (Meters::new, WattsPerKelvin::new);
    InnersSpec {
        heat: JoulesPerKelvin::new(9e3),
        gives: [w(300.0), w(15.0)],
        pinion: m(0.0389),
        width: m(0.030),
        teeth: (22.0, PAIR),
        bearings: (m(0.055), 1.0 / PAIR),
        span: (m(0.34), m(0.15e-3)),
        stiffness: NewtonsPerMeter::new(80e6),
        locks: NewtonMeters::new(2000.0),
    }
}

/// How the box is inside.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Inside {
    /// Its shafts and wheels, °C.
    pub shafts: f64,
    /// Where its teeth meet, °C.
    pub flanks: f64,
    /// How much of them is scuffed, 0 to 1.
    pub scuffed: f64,
    /// Whether a bearing has welded and holds its countershaft.
    pub seized: bool,
}

/// The two oils.
pub(super) struct Oils {
    baths: [Handle<OilBath>; 2],
    oils: [GearOil; 2],
    /// The air's temperature, K.
    air: f64,
}

impl Oils {
    /// Oils at `start` in the box, whose input is `input`, and in the axle behind `wheels`.
    pub(super) fn new(stand: &mut Stand, input: Shaft, wheels: Shaft, start: Kelvin) -> Option<Self> {
        let counter = 1.0 / PAIR;
        // The countershaft's cluster: the constant pair's wheel, then third's, fourth's and second's pinions.
        let cluster = vec![
            wheel(0.070, 0.030, 40.0, 0.055, counter),
            wheel(0.058, 0.026, 33.0, 0.043, counter),
            wheel(0.045, 0.028, 26.0, 0.030, counter),
            wheel(0.035, 0.030, 20.0, 0.020, counter),
        ];
        let hung = vec![taper(0.062, 1.0), taper(0.055, counter), taper(0.055, counter)];
        let crown = 1.0 / TRUCK.2;
        let ring = vec![wheel(0.160, 0.045, 41.0, 0.110, crown)];
        let pinion = vec![taper(0.075, 1.0), taper(0.065, 1.0), taper(0.100, crown), taper(0.100, crown)];
        let oil = |litres: f64| (CubicMeters::new(litres), grade().viscosity(start));
        let line = &mut stand.line;
        let gears = OilBath::new(line, input, (cluster, hung), oil(BOX.0), TEETH.0).holding(line, inside(), start);
        let axle = OilBath::new(line, wheels, (ring, pinion), oil(AXLE.0), TEETH.1);
        let baths = [line.add(gears), line.add(axle)];
        let oil = |(_, heat, [still, _]): (f64, f64, [f64; 2])| {
            let spec = GearOilSpec::splash(
                grade(),
                JoulesPerKelvin::new(heat),
                WattsPerKelvin::new(still),
                Kelvin::from_celsius(WARNS)?,
            );
            Some(GearOil::new(spec, start))
        };
        Some(Self { baths, oils: [oil(BOX)?, oil(AXLE)?], air: start.value() })
    }

    /// Before the step: tells each case what its teeth carried, those of the box `gears` and of the axle, which `prop` N·m drives, and how thick its oil is.
    pub(super) fn settle(&self, stand: &mut Stand, gears: Handle<SynchroBox>, prop: f64) {
        let into = stand.line.get(gears).map_or(0.0, |b| match b.state() {
            // The direct gear drives through no teeth.
            Synchro::Engaged(g) if GEARS.get(g).is_some_and(|i| *i != 1.0) => b.torque().value(),
            _ => 0.0,
        });
        for ((bath, oil), carried) in self.baths.iter().zip(&self.oils).zip([into, -prop]) {
            if let Some(b) = stand.line.get_mut(*bath) {
                b.carries(NewtonMeters::new(carried));
                b.thickness(oil.oil().viscosity(oil.temperature()));
                b.cased(oil.temperature());
            }
        }
    }

    /// After the step of `dt` at `road` m/s: each oil warms by what its case lost, and cools in the wind.
    pub(super) fn warm(&mut self, stand: &Stand, road: f64, dt: f64) {
        let air = Kelvin::new(self.air).unwrap_or(Kelvin::STANDARD_AMBIENT);
        for ((bath, oil), (_, _, [still, wind])) in self.baths.iter().zip(&mut self.oils).zip([BOX, AXLE]) {
            let Some(b) = stand.line.get(*bath) else { continue };
            oil.set_cooler(WattsPerKelvin::new(still + wind * road.abs()));
            oil.step(b.heat_given(), air, Seconds::new(dt));
        }
    }

    /// Sets both oils' temperature and the air's.
    pub(super) fn soak(&mut self, stand: &mut Stand, at: Kelvin, air: Kelvin) {
        self.air = air.value();
        let [gears, axle] = &mut self.oils;
        gears.set_temperature(at);
        axle.set_temperature(at);
        if let Some(b) = stand.line.get_mut(self.baths[0]) {
            b.soak(at);
        }
    }

    /// Fills the box to `share` of its oil; one that has seized is a new one.
    pub(super) fn fill(&self, stand: &mut Stand, share: f64) {
        if let Some(b) = stand.line.get_mut(self.baths[0]) {
            b.fill(share);
            if b.inners().is_some_and(Inners::seized) {
                b.renew();
            }
        }
    }

    /// How the box is inside.
    pub(super) fn inside(&self, stand: &Stand) -> Inside {
        let celsius = |t: Kelvin| t.value() - 273.15;
        stand.line.get(self.baths[0]).and_then(OilBath::inners).map_or_else(Inside::default, |i| Inside {
            shafts: celsius(i.temperature()),
            flanks: celsius(i.contact()),
            scuffed: i.scuffed(),
            seized: i.seized(),
        })
    }

    /// The box's and the axle's oils, °C, what each takes from its shaft now, N·m, and how full the box is.
    pub(super) fn reading(&self, stand: &Stand) -> ([f64; 2], [f64; 2], f64) {
        let [gears, axle] = self.baths.map(|b| stand.line.get(b));
        let took = |b: Option<&OilBath>| b.map_or(0.0, |b| b.torque().value().abs());
        let celsius = self.oils.map(|o| o.temperature().value() - 273.15);
        (celsius, [took(gears), took(axle)], gears.map_or(1.0, OilBath::filled))
    }
}
