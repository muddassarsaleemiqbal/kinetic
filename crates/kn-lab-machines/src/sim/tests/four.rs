//! Bench 4's stations by their keys.

use kn_stress::machines::farm::Sharing;

use super::{Act, Lab, Rig, on, text};

#[test]
fn bench_four_steps_a_group_under_load() {
    let mut lab = on(4);
    // The box engages its first gear as the dyno starts; a step asked then is refused and said so.
    lab.frame();
    lab.act(Act::ShiftUp);
    assert_eq!(lab.note, "the box is still shifting");
    for _ in 0..240 {
        lab.frame();
    }
    lab.act(Act::ShiftUp);
    assert!(lab.note.is_empty(), "{}", lab.note);
    for _ in 0..60 {
        lab.frame();
    }
    let Rig::Tractor(t) = &lab.rig else { unreachable!() };
    assert_eq!((t.reading().group, t.reading().range), (4, 2));
    assert_eq!(lab.angles.len(), 2);
}

#[test]
fn bench_four_turns_the_split_axle_round_its_differentials_and_runs_the_pto() {
    let mut lab = on(4);
    assert!(lab.act(Act::NextStation));
    lab.build();
    let Rig::Split(_) = &lab.rig else { panic!("the second station is the split-μ axle") };
    // The carrier's torque reaches the open differential's breakaway (about 370 N·m) in under 2 s, 120 frames, then
    // falls to none, rests and rises to it again: two breakaways in 5 s.
    let (mut breakaways, mut was) = (0, false);
    for _ in 0..300 {
        lab.frame();
        let Rig::Split(a) = &lab.rig else { unreachable!() };
        let spun = a.reading().spins.iter().any(|w| w.abs() > kn_stress::machines::split::SPUN);
        if spun && !was {
            breakaways += 1;
        }
        was = spun;
    }
    assert_eq!(breakaways, 2);
    assert_eq!(lab.angles.len(), 2);
    assert!(lab.act(Act::ShiftDown), "down from the first is the last");
    assert_eq!(lab.diff, 3);
    lab.build();
    assert!(lab.act(Act::ShiftUp));
    assert_eq!(lab.diff, 0);
    // The PTO: engaged, its rotor is up in 8 s (480 frames); jammed, the bolt shears.
    assert!(lab.act(Act::NextStation));
    lab.build();
    let Rig::Pto(_) = &lab.rig else { panic!("the third station is the PTO") };
    assert!(!lab.act(Act::Start));
    for _ in 0..480 {
        lab.frame();
    }
    let Rig::Pto(p) = &lab.rig else { unreachable!() };
    let r = p.reading();
    assert!(r.locked && r.rotor_rpm > 540.0 && !r.sheared, "{r:?}");
    assert!(!lab.act(Act::Jam));
    for _ in 0..30 {
        lab.frame();
    }
    let Rig::Pto(p) = &lab.rig else { unreachable!() };
    assert!(p.reading().sheared, "{:?}", p.reading());
}

/// The truck pulls away in first by its keys, and second rammed home at speed strips.
#[test]
fn bench_fours_truck_goes_by_its_keys() {
    let mut lab = on(4);
    for _ in 0..3 {
        assert!(lab.act(Act::NextStation));
    }
    lab.build();
    assert!(matches!(lab.rig, Rig::Truck(_)), "the fourth station is the truck");
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    run(&mut lab, 30);
    for _ in 0..5 {
        assert!(!lab.act(Act::LoadUp));
    }
    lab.act(Act::ShiftUp);
    lab.act(Act::Jam);
    run(&mut lab, 300);
    lab.act(Act::ShiftUp);
    run(&mut lab, 400);
    lab.act(Act::ShiftUp);
    run(&mut lab, 500);
    lab.act(Act::ShiftUp);
    run(&mut lab, 700);
    let Rig::Truck(t) = &lab.rig else { unreachable!() };
    let r = t.reading();
    assert!(r.road > 45.0 && !r.broken && !r.stalled, "{r:?}");
    // From fourth, two below: second.
    lab.act(Act::Force);
    lab.act(Act::Force);
    assert!(lab.note.contains("rammed"), "{}", lab.note);
    run(&mut lab, 120);
    let Rig::Truck(t) = &lab.rig else { unreachable!() };
    assert!(t.reading().broken, "{:?}", t.reading());
    assert_eq!(lab.angles.len(), 3);
    lab.act(Act::Reset);
    let Rig::Truck(t) = &lab.rig else { unreachable!() };
    assert!(!t.reading().broken);
    assert!(lab.act(Act::NextStation));
    lab.build();
    let Rig::Artic(_) = &lab.rig else { panic!("the fifth station is the articulated truck") };
    (0..5).for_each(|_| assert!(!lab.act(Act::LoadUp)));
    run(&mut lab, 600);
    lab.act(Act::Open);
    assert!(lab.note.contains("air line leaks"), "{}", lab.note);
    let text: String = crate::panel::lines(&lab).into_iter().map(|(l, _)| l + "\n").collect();
    assert!(text.contains("BOX AIR 4.0"), "{text}");
    let Rig::Artic(a) = &lab.rig else { unreachable!() };
    assert!(a.reading().road > 15.0 && a.reading().changes > 1, "{:?}", a.reading());
    assert!(lab.act(Act::NextStation));
    lab.build();
    for name in ["automatic", "twin clutch", "belt"] {
        let Rig::Car(c) = &lab.rig else { panic!("the sixth station is the car") };
        assert!(c.gearing().name().contains(name), "{}", c.gearing().name());
        assert!(!lab.act(Act::Start) && lab.note == "in drive");
        (0..5).for_each(|_| assert!(!lab.act(Act::LoadUp)));
        run(&mut lab, 240);
        let Rig::Car(c) = &lab.rig else { unreachable!() };
        assert!(c.reading().road > 20.0, "{:?}", c.reading());
        assert!(lab.act(Act::ShiftUp));
        lab.build();
    }
    assert!(lab.act(Act::NextStation));
    lab.build();
    assert!(!lab.act(Act::Start));
    run(&mut lab, 600);
    (0..8).for_each(|_| assert!(!lab.act(Act::LoadUp)));
    lab.act(Act::Pump);
    assert!(lab.note.contains("does the wheel nut up"), "{}", lab.note);
    run(&mut lab, 1_200);
    let Rig::Air(s) = &lab.rig else { panic!("the seventh station is the compressor") };
    let r = s.reading();
    assert!(r.engine.0 > 1_800.0 && r.breakers.0 == 8 && r.line < 6.5 && r.nut.holds[0] > 500.0, "{r:?}");
    let text: String = crate::panel::lines(&lab).into_iter().map(|(l, _)| l + "\n").collect();
    assert!(text.contains("8 breakers at"), "{text}");
    hydraulics(&mut lab);
    offroad(&mut lab);
    tail_lift(&mut lab);
    elevator(&mut lab);
    scooter(&mut lab);
    mowing(&mut lab);
    night(&mut lab);
    helped(&mut lab);
    stepless(&mut lab);
    assert!(lab.act(Act::NextStation));
    assert_eq!(lab.drive_station, 0, "round to the dyno");
}

/// Bench 4's cab on a winter night: its heater keeps it warm, and a coat over its outlet stops it.
fn night(lab: &mut Lab) {
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(lab.act(Act::NextStation));
    lab.build();
    lab.act(Act::Start);
    assert!(lab.note.contains("heater is on"), "{}", lab.note);
    run(lab, 900);
    assert!(text(lab).contains("it burns"), "{}", text(lab));
    lab.act(Act::Jam);
    run(lab, 900);
    assert!(text(lab).contains("STOPPED: its casting grew too hot"), "{}", text(lab));
    lab.act(Act::Reset);
    lab.act(Act::Jam);
}

/// Bench 4's power steering: light with its pump, and heavy with the engine off.
fn helped(lab: &mut Lab) {
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(lab.act(Act::NextStation));
    lab.build();
    run(lab, 600);
    let light = text(lab);
    assert!(light.contains("power steering"), "{light}");
    lab.act(Act::Start);
    assert!(lab.note.contains("engine is off"), "{}", lab.note);
    run(lab, 900);
    let Rig::Helped(h) = &lab.rig else { panic!("the sixteenth station is the steering") };
    assert!(h.reading().lap.1 > 15.0, "{:.1?}", h.reading());
}

/// Bench 4's stepless box: it stands on its oil, and one lever takes it through both ranges.
fn stepless(lab: &mut Lab) {
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(lab.act(Act::NextStation));
    lab.build();
    run(lab, 120);
    assert!(text(lab).contains("range 1") && text(lab).contains("0.0 km/h"), "{}", text(lab));
    lab.act(Act::Start);
    lab.act(Act::ShiftUp);
    assert!(lab.note.contains("1.75"), "{}", lab.note);
    lab.act(Act::LoadDown);
    run(lab, 900);
    let Rig::Stepless(s) = &lab.rig else { panic!("the seventeenth station is the stepless box") };
    let r = s.reading();
    assert!((r.ratio - 1.75).abs() < 0.02 && r.range == (2, false) && r.holds, "{r:?}");
}

/// Bench 4's log splitter splits a log, and its backhoe loader lifts, bursts its hose and breaks concrete, by their keys.
fn hydraulics(lab: &mut Lab) {
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(lab.act(Act::NextStation));
    lab.build();
    assert!(!lab.act(Act::Start) && lab.note.contains("on"));
    run(lab, 60);
    lab.act(Act::ShiftUp);
    assert!(lab.note.contains("spruce"), "{}", lab.note);
    lab.act(Act::LoadUp);
    run(lab, 300);
    assert!(text(lab).contains("IN TWO"), "{}", text(lab));
    lab.act(Act::Nail);
    lab.act(Act::Unplug);
    run(lab, 60);
    assert!(text(lab).contains("RATTLES") && lab.note.contains("bubbles"), "{}", text(lab));
    lab.act(Act::Reset);
    assert!(lab.note.contains("new pump"));
    assert!(lab.act(Act::NextStation));
    lab.build();
    lab.act(Act::LoadUp);
    run(lab, 180);
    lab.act(Act::LoadDown);
    lab.act(Act::Nail);
    assert!(lab.note.contains("HAS BURST"));
    run(lab, 60);
    assert!(text(lab).contains("ITS BURST VALVE SHUT"), "{}", text(lab));
    lab.act(Act::Sharing);
    assert!(lab.note.contains("a step down"));
    lab.act(Act::Warmer);
    assert!(lab.note.contains("turned hard"));
    lab.act(Act::Warmer);
    lab.act(Act::Pump);
    run(lab, 600);
    let Rig::Backhoe(b) = &lab.rig else { panic!("the ninth station is the backhoe") };
    assert!(b.reading().slab.1 > 10.0, "{:?}", b.reading());
    let press = |lab: &mut Lab, act: Act, says: &str| {
        lab.act(act);
        run(lab, 120);
        assert!(lab.note.contains(says), "{}", lab.note);
    };
    press(lab, Act::Reset, "pulled apart");
    press(lab, Act::Pump, "let go");
    press(lab, Act::Reset, "WILL NOT GO TOGETHER");
    press(lab, Act::Pump, "lets down");
    press(lab, Act::Pump, "let go");
    press(lab, Act::Reset, "coupled on again");
    // Its fuel: a new filter clogs in three steps, the lift pump dies and is renewed, the tank is drained and filled,
    // and a cold morning comes and goes. Each shows on the panel.
    press(lab, Act::Force, "nine tenths clogged");
    press(lab, Act::Force, "nineteen twentieths");
    press(lab, Act::Force, "all but shut");
    assert!(text(lab).contains("% clogged"), "{}", text(lab));
    press(lab, Act::Force, "a new fuel filter");
    press(lab, Act::Open, "lift pump has died");
    assert!(text(lab).contains("LIFT PUMP DEAD"), "{}", text(lab));
    press(lab, Act::Open, "a new lift pump");
    press(lab, Act::Batteries, "drained dry");
    assert!(text(lab).contains("TANK DRY"), "{}", text(lab));
    press(lab, Act::Batteries, "but dirt has blocked its cap");
    assert!(text(lab).contains("CAP BLOCKED"), "{}", text(lab));
    press(lab, Act::Batteries, "two litres of water are under the fuel");
    assert!(text(lab).contains("mL of water under the fuel"), "{}", text(lab));
    press(lab, Act::Batteries, "full again");
    press(lab, Act::Charge, "a cold morning");
    assert!(text(lab).contains("a cold morning"), "{}", text(lab));
    press(lab, Act::Charge, "an ordinary day");
    // Its cooling goes wrong a step at a time, and each shows on the panel.
    press(lab, Act::Glow, "fan belt has gone");
    assert!(text(lab).contains("FAN BELT GONE"), "{}", text(lab));
    press(lab, Act::Glow, "thermostat is stuck shut");
    assert!(text(lab).contains("thermostat stuck"), "{}", text(lab));
    press(lab, Act::Glow, "packed with chaff");
    assert!(text(lab).contains("core 95 % covered"), "{}", text(lab));
    press(lab, Act::Glow, "cleaned out");
    // Its oil: the filter shuts, the line is cut, and both are put right.
    press(lab, Act::Soak, "oil filter is all but shut");
    assert!(text(lab).contains("oil filter 98 % clogged"), "{}", text(lab));
    press(lab, Act::Soak, "oil filter, and its oil line mended");
    // Its electrics: the battery goes flat, a diode opens, and the rectifier is renewed.
    press(lab, Act::Gates, "a twelfth of its charge");
    press(lab, Act::Gates, "one of the alternator's diodes is open");
    assert!(text(lab).contains("RIPPLE"), "{}", text(lab));
    press(lab, Act::Gates, "a new rectifier");
    assert!(text(lab).contains("oil: gallery"), "{}", text(lab));
    // A nozzle in its filler: a full tank backs the neck up and the nozzle clicks off by itself.
    press(lab, Act::Fill, "filling it from the pump's nozzle");
    assert!(text(lab).contains("clicked off"), "{}", text(lab));
    press(lab, Act::Fill, "the nozzle is back on the pump");
}

/// Bench 4's tail lift lifts its load, holds it, is locked up by a night's silt, and is pumped up by hand on a flat battery, by its keys.
fn tail_lift(lab: &mut Lab) {
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(lab.act(Act::NextStation));
    lab.build();
    lab.act(Act::LoadUp);
    run(lab, 480);
    assert!(text(lab).contains("a truck's tail lift, 850 kg"), "{}", text(lab));
    lab.act(Act::LoadDown);
    assert!(lab.note.contains("let go"));
    let up = |lab: &Lab| {
        let Rig::TailLift(t) = &lab.rig else { panic!("the eleventh station is the tail lift") };
        t.reading().platform.0
    };
    let held = up(lab);
    assert!(held > 0.9, "{held}");
    (0..5).for_each(|_| assert!(!lab.act(Act::Nail)));
    lab.act(Act::Sharing);
    lab.act(Act::LoadDown);
    run(lab, 240);
    assert!(text(lab).contains("STUCK") && (up(lab) - held).abs() < 0.03, "{}", text(lab));
    lab.act(Act::ShiftDown);
    lab.act(Act::Start);
    assert!(lab.note.contains("FLAT"));
    lab.act(Act::LoadUp);
    run(lab, 240);
    let flat = up(lab);
    lab.act(Act::Pump);
    run(lab, 600);
    assert!(up(lab) > flat, "{flat} {}", text(lab));
}

/// Bench 4's elevator lifts its grain, stops itself on a stick, and snaps a cracked link as it starts full, by its keys.
fn elevator(lab: &mut Lab) {
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(lab.act(Act::NextStation));
    lab.build();
    lab.act(Act::Start);
    run(lab, 180);
    (0..5).for_each(|_| assert!(!lab.act(Act::LoadUp)));
    assert!(lab.note.contains("50 t/h"));
    run(lab, 1_500);
    let over = match &lab.rig {
        Rig::Elevator(e) => e.reading().grain.0,
        _ => panic!("the twelfth station is the elevator"),
    };
    assert!(over > 45.0, "{over} t/h, {}", text(lab));
    lab.act(Act::Jam);
    run(lab, 120);
    assert!(text(lab).contains("STOPPED by its motion switch"), "{}", text(lab));
    lab.act(Act::Jam);
    lab.act(Act::Nail);
    lab.act(Act::Weaken);
    lab.act(Act::Start);
    run(lab, 120);
    assert!(text(lab).contains("HAS SNAPPED") && text(lab).contains("backstop OFF"), "{}", text(lab));
    let Rig::Elevator(e) = &lab.rig else { panic!("the twelfth station is the elevator") };
    assert!(e.reading().belt.1 < -0.5, "{:?}", e.reading());
    lab.act(Act::Reset);
    lab.act(Act::Sharing);
    assert!(lab.note.contains("% longer"), "{}", lab.note);
}

/// Bench 4's scooter pulls away, shifts itself up, and parts a belt worn through, by its keys.
fn scooter(lab: &mut Lab) {
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(lab.act(Act::NextStation));
    lab.build();
    lab.act(Act::Start);
    run(lab, 240);
    assert!(text(lab).contains("belt 2.51 : 1") && text(lab).contains("0 m gone"), "{}", text(lab));
    (0..4).for_each(|_| assert!(!lab.act(Act::LoadUp)));
    assert!(lab.note.contains("100 %"));
    run(lab, 900);
    let Rig::Scooter(s) = &lab.rig else { panic!("the thirteenth station is the scooter") };
    let r = s.reading();
    assert!(r.road.0 > 15.0 && r.belt.0 < 1.0, "{r:?}");
    lab.act(Act::Pump);
    run(lab, 2);
    assert!(text(lab).contains("WET"), "{}", text(lab));
    (0..6).for_each(|_| assert!(!lab.act(Act::Nail)));
    assert!(text(lab).contains("HAS PARTED"), "{}", text(lab));
    lab.act(Act::Reset);
    lab.act(Act::Sharing);
    assert!(lab.note.contains("15.0 g") && !text(lab).contains("PARTED"), "{}", lab.note);
}

/// Bench 4's four-wheel drive spins its rear wheels on snow, and climbs with all four, by its keys.
fn offroad(lab: &mut Lab) {
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(lab.act(Act::NextStation));
    lab.build();
    run(lab, 30);
    (0..3).for_each(|_| assert!(!lab.act(Act::LoadUp)));
    run(lab, 420);
    let Rig::Offroad(o) = &lab.rig else { panic!("the tenth station is the four-wheel drive") };
    let stuck = o.reading();
    assert!(stuck.spins[2] > 1.0, "{stuck:?}");
    lab.act(Act::Nail);
    assert!(lab.note.contains("humps") && text(lab).contains("humps"), "{}", text(lab));
    lab.act(Act::Sharing);
    lab.act(Act::Pump);
    run(lab, 30);
    assert!(text(lab).contains("low range, front locked"), "{}", text(lab));
    lab.act(Act::Unplug);
    lab.act(Act::Sharing);
    assert!(lab.note.contains("no low range"), "{}", lab.note);
}
