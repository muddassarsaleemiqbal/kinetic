//! An engine's cooling circuit warming up, holding its temperature, and failing (`machines-engines.md` §5).

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_net_core::{Network, Settings};
use kn_units::{
    CubicMeters, Kelvin, KilogramsPerCubicMeter, KilogramsPerSecond, Meters, NewtonMeterSecondsPerRadian,
    RadiansPerSecond, Seconds, SquareMeters, Watts,
};

use kn_engine::engine::{Engine, EngineSpec, Inputs};

use super::{Cooling, CoolingInputs, CoolingSpec, Ford};
use crate::intake::tests::petrol_four;

const DT: f64 = 1.0 / 240.0;

fn celsius(t: f64) -> Kelvin {
    Kelvin::from_celsius(t).unwrap()
}

/// A bench: the circuit of a 4.5 L diesel, its crank at 2,200 rpm, in still air.
struct Bench {
    net: Network<f64>,
    cooling: Cooling,
    inputs: CoolingInputs,
}

impl Bench {
    fn new(start: f64, heat: f64, outside: f64) -> Self {
        let rated = 2_200.0 * PI / 30.0;
        let spec = CoolingSpec::diesel(Watts::new(70e3), RadiansPerSecond::new(rated)).unwrap();
        let mut net = Network::<f64>::new(Settings::default());
        let cooling = Cooling::lay(&mut net, &spec, celsius(start));
        let t = celsius(outside);
        let air = (DVec3::ZERO, KilogramsPerCubicMeter::new(101_325.0 / (287.05 * t.value())), t);
        let inputs = CoolingInputs { omega: rated, heat, cooler: 0.0, gas: 0.0, air };
        Self { net, cooling, inputs }
    }

    fn run(&mut self, seconds: u32, mut each: impl FnMut(&Self)) {
        for k in 0..seconds * 240 {
            self.cooling.drive(&mut self.net, &self.inputs, Seconds::new(DT));
            let r = self.net.step(Seconds::new(DT)).unwrap();
            assert!(r.converged, "{r:?} at {k}");
            if k % 240 == 239 {
                each(self);
            }
        }
    }

    /// The block's metal, the coolant, °C, and the header's pressure, bar.
    fn now(&self) -> [f64; 3] {
        let (c, n) = (&self.cooling, &self.net);
        [c.block(n) - 273.15, c.coolant(n) - 273.15, c.pressure(n) / 1e5]
    }
}

/// From cold at 20 °C a full load's 70 kW brings the coolant to its thermostat in under four minutes with the core
/// shut off; then it holds in the wax's band, the core giving the air what the engine gives the water, less the block's
/// own skin.
#[test]
fn a_cold_engine_warms_to_its_thermostat_and_holds_there() {
    let mut b = Bench::new(20.0, 70e3, 25.0);
    b.run(150, |b| assert!(b.cooling.opening(&b.net) <= 0.0 && b.cooling.given(&b.net) < 2e3));
    b.run(90, |_| ());
    assert!(b.now()[1] > 81.0, "{:?}", b.now());
    b.run(150, |_| ());
    let [block, coolant, pressure] = b.now();
    assert!((82.0..88.0).contains(&coolant) && (92.0..104.0).contains(&block), "{block} {coolant}");
    assert!((0.2..0.6).contains(&pressure), "the coolant's swelling presses the header's air: {pressure}");
    assert!((b.cooling.given(&b.net) / 68e3 - 1.0).abs() < 0.04, "{}", b.cooling.given(&b.net));
    assert!(b.cooling.boiled() == (0.0, 0.0));
}

/// At 50 °C outside it still holds full load under 100 °C, its fan engaged; at −20 °C the thermostat keeps it within two
/// degrees of where it stood in summer.
#[test]
fn it_holds_its_temperature_from_winter_to_desert() {
    let steady = |outside: f64| {
        let mut b = Bench::new(85.0, 70e3, outside);
        b.run(120, |_| ());
        (b.now()[1], b.cooling.fan(b.inputs.omega).0)
    };
    let ((winter, slow), (desert, fast)) = (steady(-20.0), steady(50.0));
    assert!((81.0..85.0).contains(&winter) && (88.0..100.0).contains(&desert), "{winter} {desert}");
    assert!(fast > 2.0 * slow, "{slow} {fast} rad/s");
}

/// The belt goes at full load: no water moves and no air. In two to three minutes the coolant passes the 108 °C it would
/// boil at in the open and goes on under the cap's 1.1 bar to about 130 °C; then the steam drives it out past the cap,
/// and with the jacket dry the block goes up without a stop. Nothing is lost but what the cap let out.
#[test]
fn without_its_belt_it_boils_over_and_the_block_runs_away() {
    let mut b = Bench::new(88.0, 70e3, 25.0);
    b.cooling.faults.belt = false;
    let full = b.cooling.liquid(&b.net).value();
    let (mut seconds, mut over) = (0, None);
    b.run(240, |b| {
        seconds += 1;
        if over.is_none() && b.cooling.boiled().1 > 0.0 {
            over = Some((seconds, b.now()[1]));
        }
    });
    let (at, coolant) = over.unwrap();
    assert!((120..200).contains(&at) && (128.0..134.0).contains(&coolant), "boiled over at {at} s, {coolant} °C");
    let (steam, lost) = b.cooling.boiled();
    let left = b.cooling.liquid(&b.net).value();
    assert!(left < 0.6 * full && b.now()[0] > 170.0, "{left} of {full}, block {}", b.now()[0]);
    // The header's coolant swelled by what its warming gives; the rest is accounted for.
    let swelled = full * 6e-4 * (b.now()[1] - 88.0);
    assert!(((full + swelled - left) * 1040.0 - lost - steam).abs() < 0.03 * lost, "{lost} {steam}");
}

/// A thermostat stuck shut boils it like a lost belt, only its bypass left; one stuck open holds it far too cold at a
/// light load in winter; and a core three quarters covered with chaff runs hot in summer where a clean one does not.
#[test]
fn a_stuck_thermostat_and_a_covered_core() {
    let run = |heat: f64, outside: f64, change: fn(&mut super::CoolingFaults)| {
        let mut b = Bench::new(85.0, heat, outside);
        change(&mut b.cooling.faults);
        b.run(150, |_| ());
        b.now()[1]
    };
    assert!(run(70e3, 25.0, |f| f.thermostat = Some(0.0)) > 125.0);
    let (stuck, good) = (run(12e3, -10.0, |f| f.thermostat = Some(1.0)), run(12e3, -10.0, |_| ()));
    assert!(stuck < 50.0 && good > 75.0, "{stuck} {good}");
    let (covered, clean) = (run(70e3, 35.0, |f| f.covered = 0.85), run(70e3, 35.0, |_| ()));
    assert!(covered > clean + 10.0 && clean < 90.0, "{covered} {clean}");
}

/// With the engine stopped a hole in the top hose keeps what is below it, and one 0.3 m lower lets that much run out by its
/// own weight, 0.55 of the circuit; the first litres at Torricelli's rate.
#[test]
fn a_low_hole_drains_by_itself_to_its_own_height() {
    let run = |depth: f64, seconds: u32| {
        let mut b = Bench::new(60.0, 0.0, 25.0);
        b.inputs.omega = 0.0;
        let full = b.cooling.liquid(&b.net).value();
        (b.cooling.faults.hole, b.cooling.faults.depth) = (SquareMeters::new(50e-6), Meters::new(depth));
        b.run(seconds, |_| ());
        (full, b.cooling.liquid(&b.net).value())
    };
    let (full, top) = run(0.0, 120);
    assert!(top > 0.99 * full, "{top} of {full}");
    let (full, slow) = run(0.3, 10);
    let torricelli = 10.0 * 0.61 * 50e-6 * libm::sqrt(2.0 * 9.80665 * 0.3);
    assert!(((full - slow) / torricelli - 1.0).abs() < 0.02, "{} of {torricelli}", full - slow);
    let (_, low) = run(0.3, 900);
    let stands = 0.015 * (1.0 - 0.3 / 0.55);
    assert!((low / stands - 1.0).abs() < 0.02, "{low} of {full}, not {stands}");
}

/// A 6 mm² hole in the top hose lets the coolant out under the pump's head until there is too much air in its eye to throw
/// any, a quarter of it gone; the gauge still reads well, with the water standing, while the block heats up behind it. A jug
/// fills it again. A failed gasket's three and a half grams of gas a second blows it out past the cap instead.
#[test]
fn a_hole_and_a_blown_gasket_empty_it() {
    let mut b = Bench::new(85.0, 70e3, 25.0);
    let full = b.cooling.liquid(&b.net).value();
    b.cooling.faults.hole = SquareMeters::new(6e-6);
    b.run(200, |_| ());
    let left = b.cooling.liquid(&b.net).value();
    assert!(left < 0.8 * full && b.now()[0] > 115.0, "{left} of {full}, {:?}", b.now());
    b.cooling.faults.hole = SquareMeters::ZERO;
    let poured = b.cooling.top_up(&mut b.net, CubicMeters::new(1.0)).value();
    assert!((b.cooling.liquid(&b.net).value() - left - poured).abs() < 1e-12 && poured > 0.2 * full);

    let mut b = Bench::new(85.0, 70e3, 25.0);
    b.inputs.gas = 3.5e-3;
    b.run(60, |_| ());
    assert!(b.cooling.liquid(&b.net).value() < 0.8 * full, "{}", b.cooling.liquid(&b.net).value());
}

/// The intake tests' petrol four with the knock control every road car has; without it full load breaks its ring lands.
fn road_four() -> EngineSpec {
    let mut spec = petrol_four();
    spec.spark.knock_control = true;
    spec
}

/// The two joined: a 2 L petrol four at full load and near 5,500 rpm through the circuit its heat asks for. Left alone it holds.
/// Its belt cut, the block runs away, the aluminium deck goes past its 300 °C and the gasket on it opens, which costs
/// torque; then the pistons grip, and the engine brakes instead of driving.
#[test]
fn an_engine_that_loses_its_belt_boils_blows_its_gasket_and_seizes() {
    let omega = 5_470.0 * PI / 30.0;
    let run = |belt: bool, seconds: usize| {
        let mut e = Engine::new(road_four(), 0.0, 101_325.0, 298.15, 363.15).unwrap();
        let spec = CoolingSpec::diesel(Watts::new(38e3), RadiansPerSecond::new(omega)).unwrap();
        let mut net = Network::<f64>::new(Settings::default());
        let mut c = Cooling::lay(&mut net, &spec, celsius(88.0));
        c.faults.belt = belt;
        let mut i = Inputs::warm(0.0, omega, DT, 1.0);
        let air = (DVec3::ZERO, KilogramsPerCubicMeter::new(1.18), celsius(25.0));
        let (mut torque, mut opened) = (Vec::new(), None);
        for s in 0..seconds {
            let mut mean = 0.0;
            for _ in 0..240 {
                (i.t_coolant, i.t_oil) = (c.block(&net), c.block(&net) + 10.0);
                let out = e.step(&i);
                i.theta += omega * DT;
                mean += (out.torque - out.damping * omega) / 240.0;
                let inputs =
                    CoolingInputs { omega, heat: out.q_coolant, cooler: out.q_oil, gas: out.gas_to_coolant, air };
                c.drive(&mut net, &inputs, Seconds::new(DT));
                assert!(net.step(Seconds::new(DT)).unwrap().converged);
            }
            torque.push(mean);
            if opened.is_none() && e.condition(0).unwrap().gasket > 0.0 {
                opened = Some(s);
            }
        }
        (torque, opened)
    };
    let ((good, sound), (torque, opened)) = (run(true, 200), run(false, 900));
    assert!(sound.is_none() && (good[199] / good[80] - 1.0).abs() < 0.02, "{:?}", (good[80], good[199]));
    assert!(opened.is_some() && torque[899] < 0.0, "{opened:?} {:?}", torque.iter().step_by(25).collect::<Vec<_>>());
}

/// With its water at 90 °C a sound petrol four at full load keeps its gasket shut and its pistons free at every speed up to
/// its rated one; the faster it runs, the hotter they are.
#[test]
fn a_sound_engine_with_warm_water_stands_any_speed() {
    let mut last = 0.0;
    for rpm in [2_000.0, 4_000.0, 6_000.0] {
        let omega = rpm * PI / 30.0;
        let mut e = Engine::new(road_four(), 0.0, 101_325.0, 298.15, 363.15).unwrap();
        let mut i = Inputs::warm(0.0, omega, DT, 1.0);
        for _ in 0..15_000 {
            let _ = e.step(&i);
            i.theta += omega * DT;
        }
        let wall = e.walls().next().unwrap() - 273.15;
        assert!(e.grip < 1e-9 && e.condition(0).unwrap().gasket <= 0.0, "{rpm}: {wall} °C, grip {}", e.grip);
        assert!((120.0..270.0).contains(&wall) && wall > last, "{rpm}: {wall} °C");
        last = wall;
    }
}

/// A diesel at 2,200 rpm and full load in 35 °C drives into a river, its radiator going under at 0.25 m/s to half its fan. The fan slows on its
/// viscous clutch to under a twentieth of its pulley's speed, the cooled bimetal letting it go, and nothing breaks: the water takes the
/// heat and the thermostat holds the coolant within its band. Bolted straight to its pulley, it bends its blades past their gap and
/// cuts the core, whose coolant runs out.
#[test]
fn a_viscous_fan_fords_a_river_and_a_fixed_one_cuts_its_core() {
    for solid in [false, true] {
        let mut b = Bench::new(88.0, 70e3, 35.0);
        if solid {
            b.cooling.spec.air.2.cold = NewtonMeterSecondsPerRadian::new(5.0);
        }
        b.run(60, |_| ());
        let (full, was) = (b.cooling.liquid(&b.net).value(), b.now()[1]);
        for k in 0..30 * 240_u32 {
            b.cooling.wade(Some(Ford {
                depth: Meters::new((0.25 * f64::from(k) * DT).min(0.3)),
                density: KilogramsPerCubicMeter::new(1_000.0),
                temperature: celsius(12.0),
                past: -DVec3::X * 1.6,
            }));
            b.cooling.drive(&mut b.net, &b.inputs, Seconds::new(DT));
            assert!(b.net.step(Seconds::new(DT)).unwrap().converged, "at {k}");
        }
        let (fan, pulley) = (b.cooling.fan(b.inputs.omega).0, 1.3 * b.inputs.omega);
        let (now, left, faults) = (b.now()[1], b.cooling.liquid(&b.net).value(), b.cooling.faults);
        let told = format!("{was} to {now} °C, {fan} of {pulley} rad/s, {left} of {full} m³, {faults:?}");
        if solid {
            assert!(!faults.fan && faults.hole.value() > 0.0 && left < 0.8 * full, "{told}");
        } else {
            assert!(faults.fan && faults.hole.value() <= 0.0 && fan < 0.05 * pulley, "{told}");
            assert!(now < was && now > 80.0, "{told}");
        }
    }
}

/// A boat's circuit has sea water in its core, no fan and no fan's drag on its crank; its block still stands in its engine room's air. Cold in
/// air 40 K warmer, with nothing flowing, 25 W/K of skin brings its 160 kJ/K up by `40 (1 − e^(−25 · 120 / 160e3))` = 0.74 K in two minutes,
/// less what its coolant takes of that.
#[test]
fn a_boats_engine_has_no_fan_and_stands_in_its_own_rooms_air() {
    let mut b = Bench::new(20.0, 0.0, 60.0);
    let omega = b.inputs.omega;
    b.cooling.sea(Some((KilogramsPerSecond::new(0.0), celsius(20.0))));
    b.inputs.omega = 0.0;
    b.run(120, |_| ());
    let [block, coolant, _] = b.now();
    assert!((0.4..0.75).contains(&(block - 20.0)) && coolant < block, "{block} {coolant}");
    assert_eq!(b.cooling.fan(omega), (0.0, 0.0));
}
