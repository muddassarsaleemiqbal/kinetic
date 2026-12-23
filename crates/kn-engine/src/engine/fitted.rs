//! What an engine can be run on and fitted with: other fuels, cylinders that rest, exhaust let back in, and what goes wrong with them.

use core::f64::consts::PI;

use super::knock::petrol;
use super::tests::four_five;
use super::*;
use crate::air::AirPath;
use crate::exhaust::{Emissions, Runner, ThreeWay};
use crate::spec::{Cycle, Fuel, Geometry, Layout, cylinders};

const DT: f64 = 1.0 / 240.0;

/// What a dynamometer reads over the last second: the brake's torque, N·m, and the fuel, the NOx and the smoke, kg/s.
#[derive(Clone, Copy, Debug, Default)]
struct Read {
    torque: f64,
    fuel: f64,
    nox: f64,
    black: f64,
    boost: f64,
}

/// An engine held at `rpm` for `seconds`.
fn held(e: &mut Engine, rpm: f64, seconds: u32, mut i: Inputs) -> Read {
    let omega = rpm * PI / 30.0;
    (i.omega, i.theta) = (omega, e.angle());
    let mut read = Read::default();
    let steps = 240 * seconds;
    let mut before = e.books.fuel;
    for k in 0..steps {
        if k == steps - 240 {
            before = e.books.fuel;
        }
        let out = e.step(&i);
        i.theta += omega * DT;
        if k >= steps - 240 {
            read.torque += (out.torque - out.damping * omega) / 240.0;
            read.nox += out.emissions.nox / 240.0;
            read.black += out.emissions.black / 240.0;
            read.boost += e.air.p_boost / 240.0;
        }
    }
    read.fuel = e.books.fuel - before;
    read
}

fn at(demand: f64) -> Inputs {
    Inputs::warm(0.0, 0.0, DT, demand)
}

fn built(spec: EngineSpec) -> Engine {
    Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap()
}

/// The 2.0 L four with no turbocharger, on `fuel`.
fn plain(fuel: Fuel) -> EngineSpec {
    let s = petrol(95.0, 24.0, true, 1.0e5);
    let air = AirPath { turbo: None, intercooler: 0.0, intercooler_loss: 0.0, tailpipe: 2e-3, ..s.air };
    EngineSpec { fuel, air, boost: None, ..s }
}

/// Fuels in the same engine, wide open. Natural gas cost a measured four 11.3 to 16.6 % of its brake power (Evans and Blaszczyk,
/// SAE 840234); LPG's vapour takes a smaller share of the air's room, and ethanol's cooling gives a little.
#[test]
fn each_fuel_gives_its_own_power() {
    let pulls = |fuel| held(&mut built(plain(fuel)), 3_000.0, 12, at(1.0));
    let petrol = pulls(Fuel::petrol(95.0));
    let over = |fuel| pulls(fuel).torque / petrol.torque - 1.0;
    let (gas, lpg) = (over(Fuel::methane()), over(Fuel::propane()));
    let (e85, neat) = (over(Fuel::ethanol(0.85, 95.0)), over(Fuel::ethanol(1.0, 95.0)));
    println!("petrol {petrol:?}; natural gas {gas:.3}, LPG {lpg:.3}, E85 {e85:.3}, ethanol {neat:.3}");
    assert!((-0.166..-0.105).contains(&gas), "{gas}");
    assert!((-0.08..-0.02).contains(&lpg), "{lpg}");
    assert!((0.0..0.07).contains(&e85) && (0.0..0.08).contains(&neat), "{e85} {neat}");
    // E85 needs some two fifths more fuel by mass.
    let more = pulls(Fuel::ethanol(0.85, 95.0)).fuel / petrol.fuel;
    assert!((1.35..1.6).contains(&more), "{more}");
}

/// Cranked cold, neat ethanol gives too little vapour to light under some 12 °C, which is why it is sold with petrol in it: E85 lights
/// well below freezing.
#[test]
fn neat_ethanol_will_not_start_in_the_cold() {
    let lights = |share: f64, celsius: f64| {
        let t = 273.15 + celsius;
        let mut e = Engine::new(plain(Fuel::ethanol(share, 95.0)), 0.0, 101_325.0, t, t).unwrap();
        let i = Inputs { t_ambient: t, t_coolant: t, t_oil: t, ..at(0.3) };
        held(&mut e, 200.0, 4, i);
        e.books.released > 0.1 * e.books.chemical
    };
    assert!(lights(1.0, 25.0) && !lights(1.0, 5.0) && !lights(1.0, -10.0));
    assert!(lights(0.85, 5.0) && lights(0.1, -20.0));
}

/// Where 87 octane knocks and its controller takes the spark back, natural gas and ethanol do not.
#[test]
fn gas_and_ethanol_stand_boost_that_petrol_does_not() {
    let retard = |fuel| {
        let mut e = built(EngineSpec { fuel, ..petrol(95.0, 22.0, true, 2.0e5) });
        held(&mut e, 3_000.0, 20, at(1.0));
        e.retard.to_degrees()
    };
    let (low, gas, ethanol) = (retard(Fuel::petrol(87.0)), retard(Fuel::methane()), retard(Fuel::ethanol(1.0, 95.0)));
    assert!(low > gas + 20.0 && low > ethanol + 15.0, "{low} {gas} {ethanol}");
}

/// A cross-plane V8 of 5.3 L.
fn eight() -> EngineSpec {
    use kn_units::Meters;
    let m = Meters::new;
    let geometry = Geometry::new(m(0.096), m(0.092), m(0.155), 10.5, 8, Cycle::FourStroke).unwrap();
    let s = plain(Fuel::petrol(95.0));
    let air = AirPath { throttle: 5.0e-3, intake_volume: 6e-3, exhaust_volume: 4e-3, tailpipe: 5e-3, ..s.air };
    EngineSpec { geometry, layout: Layout::Vee(PI / 2.0), air, ..s }
}

/// The fuel a rested half saves at the same torque. EPA's measurements of an engine that can rest any of its eight give 25.8 % at 1 bar of
/// brake mean pressure and 13.0 % at 2 (the fit in SAE 2018-01-0864); one that can only rest four saves less, and the usual figure for
/// those is a tenth of the fuel on the road. This one saves 14 % at 2 bar, a little more than it should.
#[test]
fn half_a_v8_rests_at_a_light_load() {
    let swept = eight().geometry.displacement().value();
    let to = |bar: f64, rests: bool| {
        // The throttle that gives it, by halving.
        let wants = bar * 1e5 * swept / (4.0 * PI);
        let (mut low, mut high, mut e, mut r) = (0.0, 0.5, built(eight()), Read::default());
        if rests {
            e.fit_resting();
        }
        for _ in 0..11 {
            let mid = 0.5 * (low + high);
            r = held(&mut e, 1_800.0, 5, at(mid));
            *(if r.torque > wants { &mut high } else { &mut low }) = mid;
        }
        (r.fuel / r.torque, e.working(), e.air.p_intake)
    };
    for (bar, saved) in [(1.0, 0.10..0.258), (2.0, 0.05..0.14)] {
        let (all, half) = (to(bar, false), to(bar, true));
        let less = 1.0 - half.0 / all.0;
        println!("{bar} bar: {all:?} {half:?}: {less:.3} less");
        assert!(saved.contains(&less) && (half.1 - 0.5).abs() < 1e-9, "{bar} bar: {less} {all:?} {half:?}");
        assert!(half.2 > 1.5 * all.2, "the manifold is nearer the air's pressure: {all:?} {half:?}");
    }
    // Asked for all it has, they are all back at once.
    let mut e = built(eight());
    e.fit_resting();
    held(&mut e, 1_800.0, 5, at(0.01));
    let rested = e.working();
    let full = held(&mut e, 1_800.0, 5, at(1.0)).torque;
    println!("{rested} {} {full}", e.working());
    assert!(rested < 0.6 && e.working() > 0.99 && full > 0.97 * held(&mut built(eight()), 1_800.0, 5, at(1.0)).torque);
}

/// A blown manifold gasket loses the turbine its gas and the engine its boost. A plain petrol engine draws air in there between its pulses,
/// which its sensor takes for a lean mixture, and it runs rich.
#[test]
fn an_exhaust_leak_costs_boost_and_fools_the_sensor() {
    let turbo = |leak: f64| held(&mut built(four_five()), 1_600.0, 30, Inputs { exhaust_leak: leak, ..at(1.0) });
    let (sound, blown) = (turbo(0.0), turbo(1.0e-4));
    println!("{sound:?} {blown:?}");
    assert!(blown.boost < sound.boost - 0.15e5 && blown.torque < sound.torque);
    let lambda = |leak: f64| {
        let mut e = built(plain(Fuel::petrol(95.0)));
        held(&mut e, 1_500.0, 6, Inputs { exhaust_leak: leak, ..at(0.05) });
        (e.lambda, e.air.flow_lost)
    };
    let (sound, blown) = (lambda(0.0), lambda(2.0e-5));
    assert!((sound.0 - 1.0).abs() < 1e-9 && blown.0 < 0.97 && blown.1 > 0.0, "{sound:?} {blown:?}");
}

/// Exhaust let back in takes most of a part load's NOx away. Its valve stuck open, the engine is slow to pull when it
/// is asked to: what it breathes is part exhaust, and its smoke limit holds its fuel back. The hours stick it, and the cold sooner.
#[test]
fn recirculated_exhaust_saves_nox_until_its_valve_soots_up() {
    let fitted = || {
        let mut e = built(four_five());
        e.fit_recirculation(6.0e-4, 0.8);
        e
    };
    let part = held(&mut built(four_five()), 1_500.0, 20, at(0.3));
    let mut e = fitted();
    let less = held(&mut e, 1_500.0, 20, at(0.3));
    println!("{part:?}, with it {less:?}, {:.3} of the charge", e.air.x_egr);
    assert!(less.nox < 0.7 * part.nox && (0.08..0.45).contains(&e.air.x_egr), "{less:?} {part:?} {}", e.air.x_egr);
    let full = |e: &mut Engine| held(e, 1_500.0, 20, at(1.0));
    // What it gives in the first second after its pedal is put down.
    let picks_up = |e: &mut Engine| {
        held(e, 1_500.0, 20, at(0.1));
        held(e, 1_500.0, 1, at(1.0))
    };
    let prompt = picks_up(&mut built(four_five()));
    let (sound, clean) = (full(&mut built(four_five())), full(&mut fitted()));
    assert!((clean.torque / sound.torque - 1.0).abs() < 0.02, "shut at full load: {sound:?} {clean:?}");
    if let Some(r) = &mut e.recirculator {
        r.stick();
    }
    let open = picks_up(&mut e);
    println!("the first second {prompt:?}, stuck open {open:?}");
    assert!(open.torque < 0.93 * prompt.torque, "{open:?} {prompt:?}");
    let fouls = |t: f64| {
        let mut e = fitted();
        held(&mut e, 1_500.0, 20, Inputs { t_coolant: t, ..at(0.3) });
        e.recirculator.map_or(0.0, |r| r.fouled)
    };
    let (cold, warm) = (fouls(315.0), fouls(363.0));
    let hours = |per: f64| 250.0 / (per / 20.0) / 3_600.0;
    println!("stuck after {:.0} h cold, {:.0} h warm", hours(cold), hours(warm));
    assert!(cold > 2.0 * warm && (150.0..5_000.0).contains(&hours(warm)), "{cold} {warm}");
}

/// Blades that dust has blunted give less boost; the dust that does it is of the order that wears an engine's rings out.
#[test]
fn dust_past_a_torn_filter_eats_the_compressor() {
    let mut e = built(four_five());
    let sound = held(&mut e, 1_600.0, 30, at(1.0));
    // A kilogram a cubic metre an hour's worth in a minute: 60 g.
    held(&mut e, 2_000.0, 60, Inputs { intake_dust: 1e-3, ..at(1.0) });
    let eaten = e.shaft.blades;
    let worn = held(&mut e, 1_600.0, 30, at(1.0));
    println!("{eaten:.2}: {sound:?} {worn:?}");
    assert!((0.1..0.8).contains(&eaten) && worn.boost < sound.boost, "{eaten} {sound:?} {worn:?}");
}

/// A petrol engine's catalyst warms, lights within a minute or so, and takes nearly all of both; with one plug dead it burns what that cylinder
/// sends it, which at full load ages it out within hours; two melt it.
#[test]
fn a_dead_plug_kills_the_catalyst() {
    let behind = |demand: f64, rpm: f64, dead: usize, seconds: u32| {
        let mut e = built(plain(Fuel::petrol(95.0)));
        for k in 0..dead {
            e.condition_mut(k).unwrap().spark = false;
        }
        let mut pipes = [Runner::manifold(2.0, 600.0, 293.15), Runner::pipe(0.05, 0.6, 0.0015, 293.15)];
        let mut cat = ThreeWay::sized(2.0, 0.1, 293.15);
        let mut i = at(demand);
        i.omega = rpm * PI / 30.0;
        let mut lit = None;
        for k in 0..240 * seconds {
            let out = e.step(&i);
            i.theta += i.omega * DT;
            let e = out.emissions;
            let t = pipes.iter_mut().fold(e.temperature, |t, p| p.step(e.flow, t, (293.15, 5.0), DT));
            let _ = cat.step(&Emissions { temperature: t, ..e }, DT);
            if lit.is_none() && cat.takes[0] > 0.5 {
                lit = Some(f64::from(k) * DT);
            }
        }
        (cat, lit)
    };
    let (good, lit) = behind(0.1, 2_000.0, 0, 120);
    println!("{good:?} lit after {lit:?}, dead plug {:?}", behind(0.1, 2_000.0, 1, 120).0);
    assert!(
        good.takes[0] > 0.8 && good.takes[1] > 0.9 && good.aged < 1e-3 && lit.is_some_and(|t| t < 90.0),
        "{good:?}"
    );
    let (dying, _) = behind(0.1, 2_000.0, 1, 120);
    assert!(dying.t > good.t + 350.0 && dying.aged > 20.0 * good.aged, "{dying:?} {good:?}");
    let (hot, _) = behind(1.0, 4_000.0, 1, 120);
    let hours = 120.0 / 3_600.0 / hot.aged;
    println!("aged out in {hours:.1} h at full load");
    assert!((0.5..6.0).contains(&hours) && !hot.melted, "{hot:?}");
    let (gone, _) = behind(1.0, 4_000.0, 2, 120);
    assert!(gone.melted && gone.takes == [0.0; 2] && gone.drop > 20e3, "{gone:?}");
}

/// A nine-cylinder radial fires every 80°, `1-3-5-7-9-2-4-6-8`, and two rows of seven every 51.4°; with counterweights neither shakes.
#[test]
fn a_radial_fires_every_other_cylinder() {
    let nine = cylinders(Layout::Radial(1), 9, Cycle::FourStroke).unwrap();
    let order = |c: &[crate::spec::Cylinder]| {
        let mut o: Vec<usize> = (0..c.len()).collect();
        o.sort_by(|a, b| c[*a].fire.total_cmp(&c[*b].fire));
        o.into_iter().map(|k| k + 1).collect::<Vec<_>>()
    };
    assert_eq!(order(&nine), [1, 3, 5, 7, 9, 2, 4, 6, 8]);
    for (rows, n) in [(1, 5), (1, 9), (2, 14), (2, 18)] {
        let c = cylinders(Layout::Radial(rows), n, Cycle::FourStroke).unwrap();
        let mut fires: Vec<f64> = c.iter().map(|c| c.fire).collect();
        fires.sort_by(f64::total_cmp);
        let beat = 4.0 * PI / f64::from(u32::try_from(n).unwrap());
        for (a, b) in fires.iter().zip(fires.iter().skip(1)) {
            assert!((b - a - beat).abs() < 1e-9, "{rows} rows of {n}: {fires:?}");
        }
        // Each is at its top when it fires.
        assert!(c.iter().all(|c| { (c.fire + c.throw - c.bank).cos() > 1.0 - 1e-9 }));
        let still = crate::crank::Balance::new(&c, 1.0, [0.05, 0.2, 0.2], false).shaking(0.7, 200.0);
        assert!(still.0.hypot(still.1) < 1e-6 * 0.05 * 200.0 * 200.0, "{rows} rows of {n}: {still:?}");
    }
    assert!(cylinders(Layout::Radial(1), 8, Cycle::FourStroke).is_err());
}

/// A governed diesel that turns with no load has its valve shut, so its turbocharger turns as fast as it did, and a load put on it at once
/// finds its air.
#[test]
fn recirculation_does_not_stall_a_load() {
    use super::rig::Shaft;
    use crate::governor::Governor;
    let dips = |fitted: bool| {
        let set = 1_800.0 * PI / 30.0;
        let spec = EngineSpec { governor: Some(Governor::placed(set, 0.0, 1.6, 600.0, 6.0)), ..four_five() };
        let mut e = built(spec);
        if fitted {
            e.fit_recirculation(3.0e-4, 0.8);
        }
        let mut shaft = Shaft { theta: 0.0, omega: set, inertia: 1.6 };
        let (mut share, mut lowest) = (0.0, set);
        for k in 0..240 * 30 {
            let load = if k < 240 * 20 { 0.0 } else { -400.0 };
            let out = e.step(&Inputs { theta: shaft.theta, omega: shaft.omega, back_pressure: 2e3, ..at(0.0) });
            shaft.step(&out, load, 0.0, DT);
            if k == 240 * 20 {
                share = e.air.x_egr;
            }
            lowest = lowest.min(shaft.omega);
        }
        (share, lowest * 30.0 / PI, shaft.omega * 30.0 / PI)
    };
    let (none, fitted) = (dips(false), dips(true));
    println!("without {none:.2?}, with it {fitted:.2?}");
    assert!(fitted.0 < 0.03 && fitted.1 > none.1 - 40.0 && (fitted.2 - 1_800.0).abs() < 20.0, "{none:?} {fitted:?}");
}

/// Turned backwards by hand with its valve all but shut, a whiff goes back through it, and what is in the exhaust stays as warm as it was:
/// nothing runs away.
#[test]
fn a_whiff_back_through_its_valve_is_only_a_whiff() {
    let mut e = built(four_five());
    e.fit_recirculation(3.0e-4, 0.8);
    e.air.p_intake = 103_000.0;
    let mut theta = 0.0;
    for _ in 0..2_400 {
        theta -= 1.8 * DT;
        e.step(&Inputs { theta, omega: -1.8, fuel_on: false, ..at(0.0) });
        assert!((0.8e5..1.3e5).contains(&e.air.p_exhaust) && e.air.flow_out.abs() < 0.1, "{:?}", e.air);
    }
}
