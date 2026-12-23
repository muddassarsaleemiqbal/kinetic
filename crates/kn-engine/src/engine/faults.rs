//! What a cylinder's faults do to the engine, on the dynamometer.

use core::f64::consts::PI;

use super::knock::petrol;
use super::rig::Shaft;
use super::tests::four_five;
use super::*;

const DT: f64 = 1.0 / 240.0;

/// What a steady run gave, means over its last second.
#[derive(Clone, Copy, Debug, Default)]
struct Mean {
    /// Brake torque, N·m.
    torque: f64,
    /// The torque's root-mean-square swing about the mean, N·m.
    swing: f64,
    /// Fuel, kg/s.
    fuel: f64,
    /// Smoke: black, white and blue, kg/s, and unburnt fuel.
    smoke: [f64; 4],
    /// Gas to the coolant and to the crankcase, kg/s.
    leaked: [f64; 2],
    /// The hottest wall, K.
    wall: f64,
}

/// `spec` held at `rpm` for a minute at `demand` after `change` is made to it and its inputs.
fn held(spec: EngineSpec, rpm: f64, demand: f64, change: impl Fn(&mut Engine, &mut Inputs)) -> (Mean, Engine) {
    let omega = rpm * PI / 30.0;
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut i = Inputs::warm(0.0, omega, DT, demand);
    change(&mut e, &mut i);
    let (mut m, mut squares, mut before) = (Mean::default(), 0.0, 0.0);
    for k in 0..14_400 {
        let out = e.step(&i);
        i.theta += omega * DT;
        if k == 14_160 {
            before = e.books.fuel;
        }
        if k >= 14_160 {
            let brake = out.torque - out.damping * omega;
            m.torque += brake / 240.0;
            squares += brake * brake / 240.0;
            let x = out.emissions;
            for (sum, x) in m.smoke.iter_mut().zip([x.black, x.white, x.blue, x.unburnt]) {
                *sum += x / 240.0;
            }
            for (sum, x) in m.leaked.iter_mut().zip([out.gas_to_coolant, out.blowby]) {
                *sum += x / 240.0;
            }
        }
    }
    m.fuel = e.books.fuel - before;
    m.swing = (squares - m.torque * m.torque).sqrt();
    m.wall = e.walls().fold(0.0, f64::max);
    (m, e)
}

/// The 4.5 L four at 1,800 rpm and four fifths rack with `change` made to its second cylinder.
fn on(change: impl Fn(&mut Condition)) -> Mean {
    held(four_five(), 1800.0, 0.8, |e, _| change(e.condition_mut(1).unwrap())).0
}

/// A shut injector takes a quarter of the fuel and near a third of the brake torque with it, for that cylinder's friction
/// and pumping stay; one that dribbles gives the same fuel, seven per cent less torque and over twice the soot.
#[test]
fn a_dead_injector_costs_its_cylinder_and_a_worn_one_smokes() {
    let (good, dead, worn) = (on(|_| ()), on(|c| c.injector = 0.0), on(|c| c.spray = 0.0));
    assert!((dead.fuel / good.fuel - 0.75).abs() < 0.01, "{dead:?}");
    assert!((0.66..0.72).contains(&(dead.torque / good.torque)), "{dead:?} {good:?}");
    assert!(
        (worn.fuel / good.fuel - 1.0).abs() < 0.01 && (0.90..0.95).contains(&(worn.torque / good.torque)),
        "{worn:?}"
    );
    assert!((2.0..3.0).contains(&(worn.smoke[0] / good.smoke[0])), "{worn:?} {good:?}");
}

/// Rings with ten times their gap treble the engine's oil smoke and cost it two per cent; a valve a tenth of a millimetre
/// off its seat costs more than the cylinder's fuel is worth, most of it going out unburnt; three square millimetres of
/// failed gasket blow three and a half grams a second into the water.
#[test]
fn lost_compression_costs_torque_and_the_gas_goes_where_the_hole_leads() {
    let (good, rings) = (on(|_| ()), on(|c| c.rings = 10.0));
    assert!((2.5..4.0).contains(&(rings.smoke[2] / good.smoke[2])), "{rings:?} {good:?}");
    assert!((0.96..0.99).contains(&(rings.torque / good.torque)), "{rings:?}");
    let (valve, dead) = (on(|c| c.valves = 1e-4), on(|c| c.injector = 0.0));
    assert!(valve.torque < dead.torque && valve.smoke[3] > 5.0 * good.smoke[3], "{valve:?}");
    assert!((valve.leaked[1] / good.leaked[1]) < 1.0, "past the rings goes no more: {valve:?}");
    let gasket = on(|c| c.gasket = 3e-6);
    assert!((3e-3..4e-3).contains(&gasket.leaked[0]) && good.leaked[0].abs() < f64::MIN_POSITIVE, "{gasket:?}");
}

/// A petrol four with one dead plug loses over a quarter of its torque and sends that cylinder's petrol out unburnt.
#[test]
fn a_dead_plug_sends_its_fuel_out_unburnt() {
    let run = |spark: bool| {
        held(petrol(95.0, 25.0, true, 1.6e5), 3000.0, 1.0, move |e, _| e.condition_mut(1).unwrap().spark = spark).0
    };
    let (good, dead) = (run(true), run(false));
    assert!((0.68..0.76).contains(&(dead.torque / good.torque)), "{dead:?} {good:?}");
    assert!((dead.smoke[3] / (0.25 * dead.fuel) - 1.0).abs() < 0.1, "{dead:?}");
}

/// An air filter with five times its drag costs a turbocharged engine one per cent of its torque and some of its spare
/// air, and never sets the compressor surging; one with forty times, a tenth more; half the fuel it asks for, over half
/// its torque; and a gram a second of oil through a failed turbo seal runs it with the rack shut.
#[test]
fn a_clogged_filter_a_starved_rail_and_oil_in_the_air() {
    let run = |demand: f64, change: fn(&mut Inputs)| held(four_five(), 1800.0, demand, move |_, i| change(i));
    let ((good, clean), (clogged, e)) = (run(0.8, |_| ()), run(0.8, |i| i.filter = 5.0));
    assert!((0.98..1.0).contains(&(clogged.torque / good.torque)), "{clogged:?}");
    assert!(e.lambda < clean.lambda - 0.1 && !e.air.surging, "{} {}", e.lambda, clean.lambda);
    let (blocked, _) = run(0.8, |i| i.filter = 40.0);
    assert!((0.5..0.95).contains(&(blocked.torque / good.torque)), "{blocked:?}");
    let (starved, _) = run(0.8, |i| i.fuel_supply = 0.5);
    assert!((0.3..0.5).contains(&(starved.torque / good.torque)), "{starved:?}");
    let ((shut, _), (oiled, _)) = (run(0.0, |_| ()), run(0.0, |i| i.oil_mist = 1e-3));
    assert!(shut.torque < 0.0 && oiled.torque > 20.0, "{shut:?} {oiled:?}");
}

/// The four's valves float from 3,660 rpm. A tenth past it the engine has lost charge and harmed nothing; a third past
/// it the pistons have bent every valve, and back at 1,800 rpm it can no longer carry itself.
#[test]
fn over_revved_valves_float_and_then_bend() {
    assert!((four_five().float_speed() * 30.0 / PI - 3658.5).abs() < 0.1);
    let (_, floating) = held(four_five(), 4000.0, 0.8, |_, _| ());
    assert_eq!(floating.condition(0).unwrap().valves, 0.0);
    let (_, bent) = held(four_five(), 4800.0, 0.8, |_, _| ());
    let state = *bent.condition(0).unwrap();
    assert!((state.valves - 1e-4).abs() < 1e-9, "{state:?}");
    let after = held(four_five(), 1800.0, 0.8, |e, _| (0..4).for_each(|k| *e.condition_mut(k).unwrap() = state)).0;
    assert!(after.torque < 0.0, "{after:?}");
}

/// At full load the walls stay under their limits. With its metal at 540 K, its water gone, a petrol four's aluminium head opens its gasket
/// within the minute; a diesel's iron one holds there, for its deck stands a hundred kelvin more, and opens with 660 K.
#[test]
fn an_overheated_head_opens_its_gasket() {
    let opened = |spec: EngineSpec, water: f64| {
        let e = held(spec, 2200.0, 1.0, move |_, i| (i.t_coolant, i.t_oil) = (water, water)).1;
        e.condition(2).unwrap().gasket
    };
    let four = || petrol(95.0, 25.0, true, 1.6e5);
    assert_eq!((opened(four(), 363.15), opened(four_five(), 363.15), opened(four_five(), 540.0)), (0.0, 0.0, 0.0));
    let (petrol, diesel) = (opened(four(), 540.0), opened(four_five(), 660.0));
    assert!(petrol > 5e-8 && diesel > 5e-8, "{petrol} {diesel}");
}

/// Without its knock control and on 87 octane, 32° of advance breaks the ring lands within the minute and the rings with
/// them; with the control the same spark is held back and nothing breaks.
#[test]
fn heavy_knock_breaks_the_ring_lands() {
    let run = |control: bool| held(petrol(87.0, 32.0, control, 1.6e5), 3000.0, 1.0, |_, _| ()).1;
    let (left, held) = (run(false), run(true));
    let (l, h) = (left.condition(0).unwrap(), held.condition(0).unwrap());
    assert!(l.lands >= 1.0 && l.rings > 10.0 && h.lands < 0.01, "{l:?} {h:?}");
}

/// A diesel's turbocharger with its shaft worn out: it stands, the engine loses its boost and a tenth of its torque with more to
/// burn, and smokes black and blue. Its rack shut, the oil through the open seals still carries it to where its valves float, two thirds past
/// its rated speed, until the flap in the intake is shut, which stands it still.
#[test]
fn a_worn_out_turbocharger_lets_a_diesel_run_away() {
    let run = |worn: f64| held(four_five(), 1800.0, 0.8, move |e, _| e.shaft.worn = worn);
    let ((good, sound), (bad, e)) = (run(0.0), run(1.0));
    assert!(sound.air.p_boost > 1.5e5 && e.air.p_boost < 1.05e5 && e.air.omega_tc <= 0.0);
    assert!(
        (0.80..0.95).contains(&(bad.torque / good.torque)) && bad.smoke[0].min(bad.smoke[2]) > 20.0 * good.smoke[2],
        "{bad:?} {good:?}"
    );

    let mut e = Engine::new(four_five(), 0.0, 101_325.0, 293.15, 363.15).unwrap();
    e.governor = None;
    e.shaft.worn = 1.0;
    let mut i = Inputs::warm(0.0, 900.0 * PI / 30.0, DT, 0.0);
    let mut shaft = Shaft { theta: 0.0, omega: i.omega, inertia: 0.9 };
    let (mut fastest, mut lost) = (0.0_f64, 0.0);
    for k in 0..9_600 {
        i.shut = k > 7_200;
        let out = e.step(&i);
        shaft.step(&out, 0.0, 0.0, DT);
        (i.theta, i.omega) = (shaft.theta, shaft.omega);
        fastest = fastest.max(shaft.omega * 30.0 / PI);
        lost += out.oil_lost * DT;
    }
    assert!(fastest > 3_400.0 && shaft.omega < 1.0, "{fastest} rpm, then {}, {lost} kg", shaft.omega);
}

/// With its oil cut the shaft is worn out within half a minute at load. A stop straight from full load bakes the oil left in it: ten
/// minutes later its housing has been hotter than it ever ran, and a hundredth of its life is gone; two minutes at idle
/// first, and none is.
#[test]
fn a_turbocharger_lives_by_its_oil() {
    let dry = held(four_five(), 1800.0, 0.8, |_, i| i.oil_pressure = Some(0.0)).1;
    assert!(dry.shaft.worn >= 1.0, "{:?}", dry.shaft);
    let stop = |idle: bool| {
        let (_, mut e) = held(four_five(), 1800.0, 1.0, |_, _| ());
        let mut i = Inputs::warm(0.0, 1800.0 * PI / 30.0, DT, 1.0);
        for k in 0..if idle { 60_000 } else { 28_800 } {
            if k == 28_800 {
                (i.omega, i.demand) = (850.0 * PI / 30.0, 0.05);
            }
            let _ = e.step(&i);
            i.theta += i.omega * DT;
        }
        let ran = e.shaft.metal[1];
        i.omega = 0.0;
        let mut hottest = 0.0_f64;
        for _ in 0..72_000 {
            let _ = e.step(&i);
            hottest = hottest.max(e.shaft.metal[1]);
        }
        (ran, hottest, e.shaft.worn)
    };
    let ((ran, hottest, worn), (_, cooler, spared)) = (stop(false), stop(true));
    assert!(hottest > ran + 100.0 && (0.003..0.03).contains(&worn), "{ran} {hottest} {worn}");
    assert!(cooler < hottest - 50.0 && spared < 0.2 * worn, "{cooler} {spared}");
}

/// Air that comes in behind the throttle gets no fuel. At idle, where the throttle lets by a tenth of a square centimetre, a hole of
/// 3 mm² is a quarter of it: an ECU makes that up, and a carburettor's mixture goes from 0.87 to 1.13; with the more air
/// either idles faster. One of 20 mm² is past both, and nothing lights. At full throttle neither is felt.
#[test]
fn a_leak_behind_the_throttle_leans_the_idle_out() {
    let on = |control: bool, demand: f64, leak: f64| {
        let mut spec = petrol(95.0, 22.0, control, 1.6e5);
        spec.spark.lambda = if control { 1.0 } else { 0.87 };
        let (m, e) = held(spec, if demand > 0.5 { 3_000.0 } else { 900.0 }, demand, move |_, i| i.intake_leak = leak);
        println!(
            "control {control}, {demand}, {:.0} mm²: λ {:.2}, {:.1} N·m, {:.2e} kg/s",
            leak * 1e6,
            e.lambda,
            m.torque,
            m.fuel
        );
        (e.lambda, m.torque)
    };
    let sound = on(false, 0.0, 0.0);
    let (lean, less) = on(false, 0.0, 3e-6);
    assert!((sound.0 - 0.87).abs() < 0.01 && (lean / 0.87 - 1.3).abs() < 0.01, "{lean}");
    let (trimmed, _) = on(true, 0.0, 3e-6);
    assert!((trimmed - 1.04).abs() < 0.01, "{trimmed}");
    let (ecu, dead) = on(true, 0.0, 2e-5);
    assert!((ecu - 2.4).abs() < 0.05 && dead < less && dead < on(true, 0.0, 0.0).1 - 5.0, "{ecu} {dead}");
    let (full, holed) = (on(false, 1.0, 0.0), on(false, 1.0, 2e-5));
    assert!((holed.1 / full.1 - 1.0).abs() < 0.03, "{holed:?} {full:?}");
}

/// Soft seats beaten at 3,000 rpm in an engine that floats at 7,670: each landing takes `4.5 × 10⁻¹⁰ × 0.153` = 69 pm, so 16,000 km of it, 14.4 million landings, a millimetre. Their 0.3 mm
/// of clearance is gone after 4,800, and from there that cylinder leaks and costs its engine torque; hard seats stand two hundred times as long.
#[test]
fn soft_seats_without_lead_go_back_into_the_head() {
    let gone = |soft: bool, cycles: f64| {
        let mut c = Condition { soft, ..Condition::default() };
        c.land(3_000.0 * PI / 30.0, 7_670.0 * PI / 30.0, cycles);
        c
    };
    let whole = gone(true, 14.4e6);
    assert!((whole.seats / 1e-3 - 1.0).abs() < 0.02, "{whole:?}");
    assert!((gone(false, 14.4e6).seats / whole.seats - 2.3e-12 / 4.5e-10).abs() < 1e-9);
    assert!(gone(true, 4.2e6).stands_off() <= 0.0 && gone(true, 4.6e6).stands_off() > 0.0);
    let run = |seats: f64| {
        held(petrol(95.0, 25.0, true, 1.6e5), 3000.0, 1.0, move |e, _| e.condition_mut(1).unwrap().seats = seats).0
    };
    let (good, worn) = (run(0.29e-3), run(1.0e-3));
    assert!(worn.torque < 0.95 * good.torque, "{worn:?} {good:?}");
}
