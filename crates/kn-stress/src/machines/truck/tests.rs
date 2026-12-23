//! The truck driven well, and badly.

use super::*;

fn moving(gear: usize, foot: f64, hill: f64) -> TruckRig {
    let mut t = TruckRig::new().unwrap();
    t.run(1.0);
    t.slope(hill);
    t.accelerate(foot);
    t.change(Some(gear));
    t.run(1.0);
    t.brake(false);
    t
}

/// Up through its gears on the flat, the truck reaches some 60 km/h in half a minute, its clutch barely warm and its box whole.
#[test]
fn a_truck_driven_well_goes_up_through_its_gears() {
    let mut t = moving(0, 0.6, 0.0);
    t.run(3.0);
    for gear in 1..5 {
        let r = t.reading();
        eprintln!(
            "{:.1} s: {:?} {:.0} rpm {:.1} km/h slip {:.0} rpm, {:.0} °C",
            r.time, r.gear, r.engine_rpm, r.road, r.slip, r.face
        );
        t.accelerate(1.0);
        t.change(Some(gear));
        t.run([5.0, 6.0, 8.0, 8.0][gear - 1]);
    }
    let r = t.reading();
    eprintln!("{r:?}");
    assert_eq!(r.gear, Synchro::Engaged(4));
    assert!(r.road > 55.0 && r.slip.abs() < 5.0 && !r.stalled);
    assert!((0.17..0.58).contains(&r.hub.abs()), "the hub drives on its main springs: {} rad", r.hub);
    assert_eq!(r.state, ClutchState::Sound);
    assert!(r.face < 150.0 && !r.broken && r.clash <= 0.0);
}

/// Riding the clutch at full throttle in fifth against the brakes, the driver burns it: the face passes 250 °C, its hold on the
/// engine falls, and cooled down it is glazed and holds 70 % of what it did.
#[test]
fn a_clutch_ridden_on_a_hill_burns() {
    let mut t = TruckRig::new().unwrap();
    t.run(1.0);
    let new = t.reading().holds;
    t.slope(0.12);
    t.accelerate(1.0);
    t.ride();
    t.change(Some(4));
    let mut faded = None;
    for k in 0..60 {
        t.run(0.5);
        let r = t.reading();
        if k % 6 == 0 {
            eprintln!(
                "{:.1} s: {:.0} rpm, {:.0} N·m of {:.0}, {:.0} °C {:?}",
                r.time, r.engine_rpm, r.torque, r.holds, r.face, r.state
            );
        }
        if r.state == ClutchState::Fading {
            faded.get_or_insert(r.time);
        }
    }
    let hot = t.reading();
    let faded = faded.expect("it never faded");
    assert!((4.0..30.0).contains(&faded), "{faded}");
    assert!(t.dry().facing().glazed() && hot.holds < 0.6 * new, "{} of {new} N·m", hot.holds);
}

/// Second rammed home at 55 km/h: `ω_in` some 80 rad/s against 3.8 × 157, so over 500 rad/s apart: its teeth go, and the truck coasts
/// with the engine free. Through the ring, the same change only winds the engine up.
#[test]
fn a_gear_rammed_in_at_speed_strips() {
    let fast = || {
        let mut t = moving(3, 1.0, -0.12);
        t.run(14.0);
        t.change(Some(4));
        t.run(3.0);
        t.slope(0.0);
        t
    };
    let mut t = fast();
    let before = t.reading();
    t.ram(1);
    t.run(3.0);
    let r = t.reading();
    eprintln!("{:.0} km/h: clash {:.0} N·m of {:?}, {:?}", before.road, r.clash, t.gearbox().unwrap().holds(1), r.gear);
    assert!(before.road > 45.0, "{before:?}");
    assert!(r.broken && r.slip.abs() < 50.0 && r.road > 0.8 * before.road, "{r:?}");
    let mut t = fast();
    t.change(Some(1));
    t.run(3.0);
    let r = t.reading();
    eprintln!("through the ring: {:.0} rpm at {:.0} km/h, {:?}", r.engine_rpm, r.road, r.gear);
    assert!(!r.broken && r.clash <= 0.0);
}

/// Oil on the facings and a clutch worn near its rivets each cost it hold.
#[test]
fn oil_and_wear_weaken_the_clutch() {
    let mut t = TruckRig::new().unwrap();
    t.step();
    let new = t.reading().holds;
    assert!((800.0..1000.0).contains(&new), "{new}");
    // Its crank's rear seal torn, a closed clutch stays dry; opened for gear after gear, its faces are wet through at last and it holds two fifths.
    assert!(t.oil());
    t.run(5.0);
    assert!(
        (t.reading().holds / new - 1.0).abs() < 1e-6 && t.reading().crank_seal.1 > 0.002,
        "{:?}",
        t.reading().crank_seal
    );
    let mut shifts = 0;
    while t.reading().crank_seal.2 < 1.0 && shifts < 80 {
        t.change(if shifts % 2 == 0 { Some(0) } else { None });
        t.run(1.5);
        shifts += 1;
    }
    t.change(None);
    t.run(3.0);
    let wet = t.reading();
    println!("wet through in {shifts} shifts, {:?}", wet.crank_seal);
    assert!((wet.holds / new - 0.4).abs() < 0.02, "{} of {new}, {:?}", wet.holds, wet.crank_seal);
    assert!(!t.oil());
    while t.dry().state() != ClutchState::Spent {
        t.wear(2000.0);
    }
    t.step();
    assert!(t.reading().holds < 0.7 * new, "{}", t.reading().holds);
    t.mend();
    t.step();
    let mended = t.reading().holds;
    assert!((mended / new - 1.0).abs() < 1e-6, "{mended} of {new}");
}

/// Down a hill in fifth past 90 km/h the prop shaft on its bearing stays straight; with the bearing torn out the same run
/// shakes it, and tears it off near its critical speed, 82 km/h: the engine then turns nothing, and the truck still has
/// its brakes.
#[test]
fn a_prop_shaft_without_its_bearing_tears_itself_off() {
    let run = |held: bool| {
        let mut t = moving(3, 1.0, -0.12);
        if !held {
            assert!(!t.unhang());
        }
        t.change(Some(4));
        let (mut shook, end) = (None, t.reading().time + 60.0);
        while t.reading().time < end && t.reading().road < 95.0 && t.reading().prop != Whirling::Gone {
            t.step();
            let r = t.reading();
            if shook.is_none() && r.prop == Whirling::Shaking {
                shook = Some(r.road);
            }
        }
        (t, shook)
    };
    let (sound, shook) = run(true);
    println!("held: {:.0} km/h, {:?}", sound.reading().road, sound.reading().prop);
    assert!(sound.reading().road >= 95.0 && shook.is_none());
    let (mut torn, shook) = run(false);
    let r = torn.reading();
    println!("loose: shook from {shook:?} km/h and went at {:.0} km/h, {:.0} rpm", r.road, r.output_rpm);
    assert!(r.prop == Whirling::Gone && (70.0..90.0).contains(&r.road) && shook.is_some_and(|v| v < r.road));
    torn.slope(0.0);
    torn.brake(true);
    torn.run(10.0);
    let r = torn.reading();
    assert!(r.road.abs() < 0.1 && r.engine_rpm > 2000.0, "{r:?}");
    torn.mend();
    assert_eq!(torn.reading().prop, Whirling::Straight);
}

/// Down 8 % at 60 km/h in top, the engine holds back little of the 75 kW and the brakes take the rest: the discs pass their
/// fade in some minutes, then the old fluid boils, the pedal goes to the floor and the truck runs away. In second at 22 km/h the
/// engine holds most of it, and with the retarder on nearly none is left for the pads: it stays at its speed.
#[test]
fn a_long_hill_down_boils_old_fluid_and_a_retarder_saves_it() {
    let down = |gear: usize, kmh: f64, seconds: u32, ready: fn(&mut TruckRig)| {
        let mut t = moving(gear, 0.0, 0.0);
        t.slope(-0.08);
        t.hold_to(Some(kmh));
        ready(&mut t);
        let mut lost = None;
        for _ in 0..seconds / 10 {
            t.run(10.0);
            let r = t.reading();
            if r.road > 1.3 * kmh {
                lost = Some((r.time, r));
                break;
            }
        }
        (lost, t)
    };
    let (lost, t) = down(4, 60.0, 600, |_| {});
    let (at, r) = lost.expect("it keeps its brakes");
    eprintln!("top gear: away after {at:.0} s at {:.0} km/h, {:.0?} °C", r.road, r.brakes);
    assert!((120.0..600.0).contains(&at) && r.boiled && r.brakes[0] > 320.0, "{r:?}");
    drop(t);
    let plain: fn(&mut TruckRig) = |_| {};
    for (name, gear, kmh, ready) in [
        ("second gear", 1, 22.0, plain),
        ("retarder", 4, 60.0, |t: &mut TruckRig| assert_eq!(t.retard(), Some(Slower::Eddies))),
    ] {
        let (lost, t) = down(gear, kmh, 200, ready);
        let r = t.reading();
        eprintln!("{name}: {:.0} km/h, {:.0?} °C, retarder {:.0} N·m", r.road, r.brakes, r.retarded);
        assert!(lost.is_none() && (r.road - kmh).abs() < 3.0 && !r.boiled, "{name}: {r:?}");
    }
}

/// The retarder lives on the batteries: down 14 % at 60 km/h its coils take more than the alternator gives in top, so the batteries run down; and as their copper warms the bus drives less
/// through them, whatever is asked, so the pads get their share back.
#[test]
fn a_retarder_runs_its_batteries_down() {
    let mut t = moving(4, 0.0, 0.0);
    t.slope(-0.14);
    t.hold_to(Some(60.0));
    assert_eq!(t.retard(), Some(Slower::Eddies));
    let mut seen = Vec::new();
    for _ in 0..6 {
        t.run(50.0);
        let r = t.reading();
        eprintln!(
            "{:.0} s: {:.0} km/h, {:.3?}, retarder {:.0} N·m, {:.0?} °C",
            r.time, r.road, r.wiring, r.retarded, r.brakes
        );
        seen.push(r);
    }
    let (first, last) = (seen[0], seen[5]);
    let (a, z) = (first.wiring, last.wiring);
    assert!(a.given < a.coils && z.left < a.left && z.hot > a.hot + 30.0 && z.coils < 0.95 * a.coils);
    let ohms = 0.22 * (1.0 + 0.003_93 * (z.hot - 20.0));
    assert!((z.coils / (z.bus / ohms) - 1.0).abs() < 0.02, "{z:?}");
    // With the batteries flat the bus is lower, and so is the field.
    assert!(t.flatten());
    t.run(2.0);
    let flat = t.reading().wiring;
    eprintln!("flat: {flat:.1?}");
    assert!(flat.coils < z.coils && flat.bus < z.bus);
}

/// Down 8 % in fourth at 50 km/h, 2 000 rpm, what the engine's own brakes hold back is off the pads: with its exhaust shut or its
/// valves letting its charges out the discs stay near 100 °C where they otherwise reach 240, and in third at 35 the engine alone
/// holds the truck.
#[test]
fn an_engine_that_holds_back_saves_the_pads() {
    let down = |gear: usize, kmh: f64, which: Option<Slower>| {
        let mut t = moving(gear, 0.0, 0.0);
        t.slope(-0.08);
        t.hold_to(Some(kmh));
        while t.reading().slower != which {
            t.retard();
        }
        t.run(300.0);
        let r = t.reading();
        eprintln!(
            "{which:?} {gear} {:.0} rpm: {:.0} km/h, {:.0} N·m, exhaust {:.2} bar, {:.0?} °C, foot {:.2}",
            r.engine_rpm,
            r.road,
            r.engine_torque,
            r.exhaust / 1e5,
            r.brakes,
            r.foot
        );
        assert!((r.road - kmh).abs() < 3.0, "{r:?}");
        r
    };
    let [alone, flap, valves] = [None, Some(Slower::Flap), Some(Slower::Valves)].map(|which| down(3, 50.0, which));
    let third = down(2, 35.0, Some(Slower::Valves));
    assert!(alone.brakes[0] > flap.brakes[0] + 50.0 && flap.brakes[0] > valves.brakes[0]);
    assert!(flap.exhaust > 4e5 && valves.engine_torque < alone.engine_torque - 100.0);
    assert!(third.brakes[0] < 60.0, "{third:?}");
}

/// Down 12 % at 60 km/h the oil retarder holds the truck with its pads cold, and its 110 kW go into the engine's water, which runs hotter in top than
/// in fourth, where the fan and the pump turn half as fast again. Down 14 % it gives all it has, and the pads work again.
#[test]
fn an_oil_retarder_heats_the_engines_water() {
    let down = |gear: usize, slope: f64| {
        let mut t = moving(gear, 0.0, 0.0);
        t.slope(-slope);
        t.hold_to(Some(60.0));
        t.retard();
        t.retard();
        t.run(400.0);
        let r = t.reading();
        eprintln!(
            "{slope} {gear} {:.0} rpm: {:.0} km/h, water {:.0} °C, {:.0} N·m, {:.0?}",
            r.engine_rpm, r.road, r.water, r.retarded, r.brakes
        );
        assert_eq!(r.slower, Some(Slower::Oil));
        assert!((r.road - 60.0).abs() < 3.0);
        r
    };
    let (top, fourth, steep) = (down(4, 0.12), down(3, 0.12), down(4, 0.14));
    assert!(top.water > fourth.water + 3.0 && fourth.water > 86.0 && top.brakes[0].max(fourth.brakes[0]) < 40.0);
    assert!(steep.retarded > 690.0 && steep.brakes[0] > 60.0 && steep.water > top.water + 2.0);
}

/// A plain clutch asks a leg for some hundred newtons. One of twice the clamp asks hardly more with its servo's air; with that bled away the leg cannot get its pedal to the floor, so the
/// truck stays in its gear, and with the air back the change goes through.
#[test]
fn a_heavy_clutch_needs_its_air() {
    let push = |r: &mut TruckRig, to: usize| {
        r.change(Some(to));
        let mut most = 0.0_f64;
        for _ in 0..720 {
            r.step();
            most = most.max(r.reading().leg.0);
        }
        println!(
            "{:?}, {most:.0} N at most, {:.2} bar, pedal {:.2}, holds {:.0} N·m",
            r.reading().gear,
            r.reading().leg.1,
            r.reading().pedal,
            r.reading().holds
        );
        most
    };
    let mut r = TruckRig::new().unwrap();
    r.run(0.5);
    let plain = push(&mut r, 0);
    assert_eq!(r.reading().gear, Synchro::Engaged(0));
    let held = r.reading().holds;
    let mut r = TruckRig::new().unwrap();
    assert!(r.stiffen());
    r.run(0.5);
    let helped = push(&mut r, 0);
    assert!(r.reading().gear == Synchro::Engaged(0) && r.reading().holds > 1.8 * held);
    assert!((100.0..300.0).contains(&plain) && helped < 1.3 * plain, "{plain} N, {helped} N");
    assert!(!r.bleed());
    push(&mut r, 1);
    assert!(r.reading().gear == Synchro::Engaged(0) && r.reading().pedal < 0.8);
    assert!(r.bleed());
    r.run(2.0);
    assert_eq!(r.reading().gear, Synchro::Engaged(1));
}

/// After a night at −25 °C its box and its axle turn in oil a thousand times as thick. They drag some ten times as hard, which its engine gives on
/// top, and let go as they warm. With the box's oil let out on a hill, its shafts heat several times as fast as the oil did,
/// and its case, whose thermometer the driver sees, hardly at all.
#[test]
fn frosty_gear_oil_drags_until_it_has_warmed() {
    let go = |ready: fn(&mut TruckRig), hill: f64| {
        let mut t = moving(1, 1.0, hill);
        t.run(20.0);
        ready(&mut t);
        [1.0, 90.0].map(|s| {
            t.run(s);
            let r = t.reading();
            eprintln!("{:.0} s: {:.1} km/h {:.1} N·m, {:.2?}", r.time, r.road, r.engine_torque, r.oils);
            r
        })
    };
    let ([_, warm], frosty) = (go(|_| {}, 0.0), go(|t| assert!(t.freeze()), 0.0));
    let ([at, wet], [from, dry]) = (go(|_| {}, 0.06), go(|t| assert!(t.drain()), 0.06));
    let drag = |r: &TruckReading| r.oils.1.iter().sum::<f64>();
    assert!(drag(&frosty[0]) > 8.0 * drag(&warm) && drag(&frosty[1]) < 0.95 * drag(&frosty[0]));
    assert!(frosty[1].engine_torque > warm.engine_torque + 5.0);
    let warmed = wet.oils.0[0] - at.oils.0[0];
    assert!(dry.inside.shafts - from.inside.shafts > 5.0 * warmed && dry.oils.0[0] - from.oils.0[0] < 2.0 * warmed);
}

/// A torn lip on its gearbox's output seal loses its oil by the litre on a warm road (by hand `π d h³ g H / (12 ν L)`), some hundreds of times slower on a morning
/// of hard frost, and not a drop where it stands; and what is lost leaves the box as empty as an open plug does.
#[test]
fn a_torn_seal_empties_its_gearbox_on_the_road() {
    let run = |frosty: bool| {
        let mut t = moving(2, 1.0, 0.0);
        assert!(!frosty || t.freeze());
        assert!(t.tear_seal() && !t.sealed());
        t.run(1.0);
        let start = t.reading();
        t.run(60.0);
        let r = t.reading();
        eprintln!(
            "{:.0} km/h, {:.1?} °C, {:.4} to {:.4} L/min, {:.3} full",
            r.road, r.oils.0, start.seeps, r.seeps, r.oils.2
        );
        (start, r, t)
    };
    let ((warm, gone, mut t), (_, frost, _)) = (run(false), run(true));
    let gap = 1.3e-3 - 0.5e-3_f64;
    let nu = |cst: f64| kn_units::SquareMetersPerSecond::new(cst * 1e-6);
    let grade = kn_wear::Oil::gear(nu(145.0), nu(14.5));
    let nu = grade.viscosity(kn_units::Kelvin::from_celsius(gone.oils.0[0]).unwrap()).value();
    let by_hand = 6e4 * std::f64::consts::PI * 0.060 * gap.powi(3) * 9.81 * 0.010 / (12.0 * nu * 3e-3);
    assert!((gone.seeps / by_hand - 1.0).abs() < 0.02, "{} against {by_hand}", gone.seeps);
    assert!(gone.seeps > 100.0 * frost.seeps && frost.seeps > 0.0 && gone.oils.2 < warm.oils.2 - 0.01);
    t.accelerate(0.0);
    t.brake(true);
    t.run(25.0);
    let stood = t.reading();
    t.run(5.0);
    assert!(stood.road < 0.1 && stood.seeps <= 0.0 && t.reading().oils.2 >= stood.oils.2);
}

/// Up through 65 km/h in top on the flat its mirror blurs, and clears again; with its clamps loose it does so nearer 45.
#[test]
fn its_mirror_blurs_at_one_speed() {
    let run = |loose: bool| {
        let mut t = moving(3, 1.0, -0.06);
        if loose {
            assert!(t.loosen_mirror());
        }
        t.change(Some(4));
        let (mut most, mut at) = (0.0, 0.0);
        let end = t.reading().time + 60.0;
        while t.reading().time < end && t.reading().road < 80.0 {
            t.step();
            let r = t.reading();
            if r.road > 40.0 && r.mirror.0 > most {
                (most, at) = (r.mirror.0, r.road);
            }
        }
        println!(
            "loose {loose}: {most:.2} mrad at {at:.0} km/h, {:.2} at {:.0}",
            t.reading().mirror.0,
            t.reading().road
        );
        assert!(most > 1.0 && t.reading().mirror.0 < 0.6 * most);
        at
    };
    assert!((60.0..72.0).contains(&run(false)) && (41.0..55.0).contains(&run(true)));
}

/// Up a long hill without oil its gearbox scuffs its teeth and, some minutes on, welds a bearing: the countershaft stops,
/// and with a gear in so does the truck. Its case's thermometer never warned. Filled up in time it goes on, with rough teeth that lose more.
#[test]
fn a_gearbox_without_oil_scuffs_and_seizes() {
    let run = |seconds: f64| {
        let mut t = moving(1, 1.0, 0.08);
        t.run(20.0);
        assert!(t.drain());
        let (mut scuffed, start) = (None, t.reading().time);
        while t.reading().time < start + seconds && !t.reading().inside.seized {
            t.run(5.0);
            let r = t.reading();
            if r.inside.scuffed >= 1.0 && scuffed.is_none() {
                scuffed = Some(r.time - start);
            }
            eprintln!("{:.0} s: {:.1} km/h, {:.0?}, case {:.0} °C", r.time - start, r.road, r.inside, r.oils.0[0]);
        }
        (scuffed, t.reading().time - start, t)
    };
    let (scuffed, lasted, mut t) = run(900.0);
    assert!(scuffed.unwrap() < lasted && (120.0..900.0).contains(&lasted), "{scuffed:?} {lasted}");
    assert!(t.reading().oils.0[0] < 110.0);
    let before = t.reading().road;
    t.run(6.0);
    let r = t.reading();
    eprintln!("{before:.1} km/h, then {:.1}, engine {:.0} rpm", r.road, r.engine_rpm);
    assert!(r.road < 1.0);
    // A new box, and off again.
    assert!(!t.drain() && !t.reading().inside.seized);
}

/// Hauled up a hill of 36 % hour after hour, first gear's faces pit long before a tooth lets go: by the standard's own measure the pinion of 14 teeth has had its life when 4 % of the
/// face is gone, after the hours that `σ_H` gives by hand. The pits then spread ever faster, and in the end what is left of a tooth snaps. The same
/// hours on the flat in fourth leave its faces sound.
#[test]
fn a_gear_worked_too_hard_pits_and_then_snaps() {
    let mut t = moving(0, 1.0, 0.05);
    t.run(5.0);
    t.slope(0.36);
    t.run(7.0);
    let r = t.reading();
    // The pinion turns at the input's speed over the constant mesh's 1.8.
    let (pull, turns) = (1.8 * r.torque, r.engine_rpm / 1.8 * 60.0);
    let d: f64 = 0.049;
    let presses = 437.0 * (2.0 * pull / d / (36.0 * 1e3 * d)).sqrt();
    let hours = 5e7 * (presses / 1_500.0).powf(-13.222) / turns;
    println!("{:.0} km/h, {pull:.0} N·m on the pinion, {presses:.0} MPa, {hours:.0} h by hand: {r:?}", r.road);
    let mut log = Vec::new();
    for n in 1..=200 {
        t.haul(hours / 10.0);
        t.run(0.1);
        let r = t.reading();
        log.push((f64::from(n) / 10.0, r.pitted, r.broken));
        if r.broken {
            break;
        }
    }
    for l in log.iter().step_by(3) {
        println!("{l:?}");
    }
    let end = log.last().unwrap();
    println!("broken {end:?}");
    let at = |lives: f64| log.iter().find(|l| l.0 >= lives - 1e-9).unwrap().1;
    assert!((at(1.0) / 0.04 - 1.0).abs() < 0.25, "{}", at(1.0));
    assert!(end.2 && end.0 > 2.0);
    let mut t = moving(3, 0.5, 0.0);
    t.run(10.0);
    t.haul(2.0 * hours);
    assert!(t.reading().pitted <= 0.0 && !t.reading().broken);
}

/// Its alternator's brushes wear by the road between its launches: `0.08 h` each at 648 rad/s of its shaft. After some seventy thousand they float and are off, its field dies, and its
/// batteries feed the lamps alone, at under 26 V where it held 28.
#[test]
fn worn_brushes_leave_the_batteries_alone() {
    let mut t = moving(3, 0.5, 0.0);
    t.run(20.0);
    let charged = t.reading().wiring;
    assert!(charged.bus > 27.5 && charged.given > 5.0, "{charged:?}");
    t.wear(10_000.0);
    let first = t.reading().wiring.brushes;
    let turning = 0.08 * 1e4 * 3_600.0 * 3.6 * 180.0 / 1.5e10;
    assert!(first > turning && first < 1.4 * turning, "{first} of {turning}");
    while t.reading().wiring.brushes < 1.0 {
        t.wear(10_000.0);
    }
    t.run(20.0);
    let dead = t.reading().wiring;
    println!("{charged:?}\n{dead:?}");
    assert!(dead.bus < 26.0 && dead.given < 0.5, "{dead:?}");
}
