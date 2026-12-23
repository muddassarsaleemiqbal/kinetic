//! DT-04's group step under load with MECH-05's engine on the dyno.

use super::*;

/// The engine ploughing at about 380 N·m in group 3, range 2 (1,376 N·m at the output) steps up to group 4 under
/// load at 4 s: the box's output torque, over a 0.1 s window, never falls below 70 % of what it was (Renius ch. 6),
/// the engine, pulled down to the new ratio's speed, stays above 80 % of rated, and the box ends in group 4, range 2.
///
/// The window is the drawbar's view: on this stiff stand each firing (110 Hz at rated) swings the output torque from
/// about half to one and a half times its mean, which tyres and hitch filter out (§310); one step's sample says nothing
/// of the pull.
#[test]
fn dt04_the_powershift_steps_under_load_behind_the_real_engine() {
    let mut t = Tractor::new(380.0 * 1.51 * 2.4).unwrap();
    t.run(3.9);
    let mut window = [0.0; 24];
    let (mut ripple_low, mut ripple_high) = (f64::INFINITY, 0.0_f64);
    for slot in &mut window {
        t.step();
        *slot = t.reading().output_torque;
        ripple_low = ripple_low.min(*slot);
        ripple_high = ripple_high.max(*slot);
    }
    let before = window.iter().sum::<f64>() / 24.0;
    let settled = t.reading();
    t.shift(1);
    let (mut least, mut engine, mut locked) = (f64::INFINITY, f64::INFINITY, None);
    let mut k = 0;
    while t.reading().time < 8.0 {
        t.step();
        let r = t.reading();
        window[k % 24] = r.output_torque;
        k += 1;
        engine = engine.min(r.engine_rpm);
        if locked.is_none_or(|at| r.time < at + 0.2) {
            least = least.min(window.iter().sum::<f64>() / 24.0);
        }
        if locked.is_none() && !r.shifting {
            locked = Some(r.time);
        }
    }
    println!("firing ripple before the shift: {ripple_low:.0} to {ripple_high:.0} N·m");
    let r = t.reading();
    println!(
        "before: {:.0} rpm, {:.0} N·m engine, {before:.0} N·m out; least {least:.0} N·m ({:.3}); engine least {engine:.0} \
         rpm; locked at {locked:?}; after: group {} range {}, {:.0} rpm, {:.0} N·m",
        settled.engine_rpm,
        settled.engine_torque,
        least / before,
        r.group,
        r.range,
        r.engine_rpm,
        r.engine_torque
    );
    assert!(least >= 0.7 * before, "the pull fell to {}", least / before);
    assert!(engine > 0.8 * 2200.0, "the engine sagged to {engine} rpm");
    assert_eq!((r.group, r.range), (4, 2));
    assert!((r.ratio / (1.31 * 2.4) - 1.0).abs() < 1e-9);
}

/// The output torque that stalls the loader's converter with a bucket full of bank, N·m, and an easy carry.
const BANK: f64 = 8000.0;
const CARRY: f64 = 1500.0;

/// A loader carrying its load along: past the coupling point its converter's lock-up clutch shuts and holds, the slip's
/// heat is gone and the same engine turns the wheels faster than with the clutch switched off.
#[test]
fn a_loader_carries_with_its_converter_locked_up() {
    let mut t = Tractor::loader(CARRY).unwrap();
    t.run(6.0);
    let locked = t.reading();
    assert_eq!(t.switch_lock(), Some(false));
    t.run(6.0);
    let open = t.reading();
    println!("locked: {locked:?}\nopen: {open:?}");
    let (l, o) = (locked.transmission.unwrap(), open.transmission.unwrap());
    assert!(l.holding && (l.ratio - 1.0).abs() < 1e-3, "locked at {}", l.ratio);
    assert!(!o.shut && o.ratio < 0.97, "open at {}", o.ratio);
    assert!(l.heat < o.heat - 2500.0, "{} W against {} W: what is left is the box's own", l.heat, o.heat);
    assert!(locked.output_rpm > 1.02 * open.output_rpm, "{} against {} rpm", locked.output_rpm, open.output_rpm);
}

/// The bucket driven into the bank stalls the output, not the engine: the clutch lets go, the converter multiplies, and
/// all of the engine's power goes into the oil. Its cooler carries a third of that, so the oil passes its warning light
/// inside three minutes, sooner with the cooler blocked; eased off, it cools again.
#[test]
fn a_stalled_loader_cooks_its_transmission_oil() {
    let light = |blocked: bool| {
        let mut t = Tractor::loader(CARRY).unwrap();
        if blocked {
            assert_eq!(t.block_cooler(), Some(true));
        }
        t.run(3.0);
        t.set_load(BANK);
        t.run(5.0);
        let r = t.reading();
        let g = r.transmission.unwrap();
        println!("stalled: {r:?}");
        assert!(r.output_rpm.abs() < 1.0 && r.engine_rpm > 1200.0, "{} rpm out, {} in", r.output_rpm, r.engine_rpm);
        assert!(g.ratio < 0.02, "the turbine stalls with it: {}", g.ratio);
        assert!(!g.shut && g.heat > 40e3, "{} W", g.heat);
        while !t.reading().transmission.unwrap().hot && t.reading().time < 240.0 {
            t.step();
        }
        (t.reading().time, t)
    };
    let (clear, mut t) = light(false);
    let (blocked, _) = light(true);
    println!("the light comes on at {clear:.0} s, with the cooler blocked at {blocked:.0} s");
    assert!(clear < 180.0 && blocked < 0.95 * clear);
    t.set_load(CARRY);
    let was = t.reading().transmission.unwrap().celsius;
    t.run(60.0);
    assert!(t.reading().transmission.unwrap().celsius < was - 5.0);
}

/// Oil cooked to 200 °C is too thin for its pump: under a hard pull the lock-up clutch it feeds slips, where on oil at
/// 80 °C it holds.
#[test]
fn oil_cooked_thin_lets_the_lock_up_clutch_slip() {
    let pull = |celsius: f64| {
        let mut t = Tractor::loader(CARRY).unwrap();
        t.run(4.0);
        assert!(t.reading().transmission.unwrap().holding);
        t.warm(celsius);
        t.set_load(3000.0);
        t.run(1.5);
        t.reading().transmission.unwrap()
    };
    let (warm, cooked) = (pull(80.0), pull(230.0));
    println!("80 °C: {warm:?}\n230 °C: {cooked:?}");
    assert!(warm.holding && warm.bar > 13.9);
    assert!(!cooked.holding && cooked.bar < 8.0);
}

/// The box's packs live on the same oil. Cold at −10 °C it drags on every open pack, so the loader carries slower and its
/// engine works harder than at 80 °C, and the drag warms it; cooked to 230 °C, its packs cannot hold a stall's torque and
/// the turbine turns on behind a stopped output.
#[test]
fn cold_oil_drags_and_cooked_oil_lets_the_packs_slip() {
    let carry = |celsius: f64, load: f64| {
        let mut t = Tractor::loader(load).unwrap();
        t.warm(celsius);
        t.run(4.0);
        (t.reading(), t.reading().transmission.unwrap())
    };
    let ((warm, w), (cold, c)) = (carry(80.0, CARRY), carry(-10.0, CARRY));
    println!(
        "80 °C: {:.0} N·m, {:.0} W; −10 °C: {:.0} N·m, {:.0} W",
        warm.engine_torque, w.heat, cold.engine_torque, c.heat
    );
    assert!(cold.engine_torque > warm.engine_torque + 20.0 && c.heat > 1.5 * w.heat && c.celsius > -10.0);
    let ((_, w), (_, c)) = (carry(80.0, BANK), carry(230.0, BANK));
    println!(
        "stalled: the turbine at {:.3} of the pump at 80 °C, {:.3} at 230 °C on {:.1} bar",
        w.ratio, c.ratio, c.bar
    );
    assert!(w.ratio < 0.02 && c.ratio > 0.1);
}

/// Its driver presses the inching pedal so that it creeps at 0.2 km/h against its plough's 1,376 N·m, its engine at its rated speed for the
/// pumps. The box is in 3.62:1, so the shuttle pack passes `T = 1376 / 3.624 = 380 N·m` on at a fraction of the engine's speed, and what slips,
/// `T (ω_e − 3.624 ω_out)` = 88 kW, is heat. The oil and its iron (173 kJ/K) get all of that less what the cooler gives the air. Let up, the pack
/// takes the load up over two seconds and holds, and the engine never sags to its rated speed's four fifths.
#[test]
fn an_inching_pedal_holds_a_creep_and_heats_the_sump() {
    let mut t = Tractor::new(380.0 * 1.51 * 2.4).unwrap();
    t.creep(Some(CREEP));
    t.run(6.0);
    let mean = |t: &mut Tractor, seconds: f64| {
        let (mut sum, mut n) = ([0.0; 3], 0.0);
        let until = t.reading().time + seconds;
        while t.reading().time < until {
            t.step();
            let r = t.reading();
            for (s, x) in sum.iter_mut().zip([r.engine_rpm, r.output_rpm, r.transmission.unwrap().heat]) {
                *s += x;
            }
            n += 1.0;
        }
        sum.map(|s| s / n)
    };
    let was = t.reading().transmission.unwrap().celsius;
    let [engine, output, heat] = mean(&mut t, 10.0);
    let r = t.reading();
    let rise = r.transmission.unwrap().celsius - was;
    let slips = 380.0 * (engine - 1.51 * 2.4 * output) * PI / 30.0;
    let warms = 10.0 * (heat - 430.0 * (was + 0.5 * rise - 25.0)) / (52.0 * 2000.0 + 150.0 * 460.0);
    println!(
        "{engine:.0} rpm in, {output:.2} out, pack at {:.3}; {heat:.0} W of {slips:.0}; {rise:.2} K up, {warms:.2}",
        r.taken
    );
    assert!((output / (CREEP * GEARED * 30.0 / PI) - 1.0).abs() < 0.03 && engine > 0.98 * 2200.0);
    assert!((heat / slips - 1.0).abs() < 0.1, "{heat} W of {slips}");
    assert!((rise / warms - 1.0).abs() < 0.1, "{rise} K of {warms}");
    t.creep(None);
    let mut least = f64::INFINITY;
    let let_up = t.reading().time;
    while t.reading().transmission.unwrap().ratio < 0.99 && t.reading().time < let_up + 5.0 {
        t.step();
        least = least.min(t.reading().engine_rpm);
    }
    println!("away after {:.2} s, the engine down to {least:.0} rpm", t.reading().time - let_up);
    // Its final drive's gears and hub come up to speed with the box's output too.
    assert!(t.reading().time - let_up < 2.5 && least > 0.78 * 2200.0);
}

/// The left final drive of a tractor that ploughs at 88 kW. With its axle's seal torn its oil runs down to the seal, 50 mm under the axle's middle of the 234 mm it stands high, a share of 0.786, and
/// no further, its planets still go through it, and nothing is hurt. With its drain plug out it is empty in a minute or so; then the sun's teeth lose six times what they did, scuff, and
/// a planet welds within some twenty minutes, while its case is hardly warm: NASA's gears took 2 to 10 without oil, at many times the speed. That holds the wheel, and the engine with it.
#[test]
fn a_final_drive_outlives_a_torn_seal_and_not_a_lost_plug() {
    let mut t = Tractor::new(380.0 * 1.51 * 2.4).unwrap();
    t.run(30.0);
    assert!(t.tear_seal());
    t.run(1_500.0);
    let torn = t.reading();
    println!("torn: {:.0} rpm out, {:?}", torn.output_rpm, torn.finals);
    let left = 1.0 - 0.050 / (1.3 * 0.180);
    assert!((torn.finals.oil.1 - left).abs() < 0.02 && torn.finals.scuffed <= 0.0 && !torn.finals.seized);
    assert!(torn.finals.gears.0 - torn.finals.oil.0 < 15.0);
    assert!(t.unplug());
    let (from, mut scuffs) = (t.reading().time, None);
    while !t.reading().finals.seized && t.reading().time < from + 1_500.0 {
        t.run(1.0);
        if t.reading().finals.scuffed >= 1.0 {
            scuffs.get_or_insert(t.reading().time - from);
        }
    }
    let dry = t.reading();
    println!("dry: scuffed by {scuffs:?} s, seized at {:.0} s, {:?}", dry.time - from, dry.finals);
    assert!(scuffs.is_some() && (600.0..1_500.0).contains(&(dry.time - from)) && dry.finals.oil.0 < 100.0);
    t.run(5.0);
    let held = t.reading();
    println!("then {:.0} rpm out", held.output_rpm);
    assert!(held.output_rpm.abs() < 1.0);
    assert!(!t.unplug() && t.reading().finals.seized);
    t.step();
    assert!(!t.reading().finals.seized && t.reading().finals.oil.1 > 0.99);
}
