//! What the keys do to the bench, and that a frame steps it.

use kn_stress::machines::cells::Duty;
use kn_stress::machines::crank::{Load, RATES};
use kn_stress::machines::farm::Sharing;
use kn_stress::machines::mounted::Build;
use kn_stress::machines::scenes::MachineKind;
use kn_stress::machines::starter::{Model, Run};
use kn_stress::machines::trouble::Trouble;

use super::stations::{HELD, MOTOR_STATIONS};
use super::{Act, Lab, Rig};

/// A lab on bench `n`, built.
fn on(n: u8) -> Lab {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(n)));
    lab.build();
    lab
}

#[test]
fn the_lab_opens_on_the_cold_start_and_a_frame_is_four_steps() {
    let mut lab = Lab::new();
    assert_eq!(lab.bench, 1);
    assert!(matches!(lab.rig, Rig::Cold(_)));
    lab.frame();
    lab.frame();
    let Rig::Cold(c) = &lab.rig else { unreachable!() };
    assert!((c.reading().time - 8.0 / 240.0).abs() < 1e-12, "{}", c.reading().time);
    assert_eq!(lab.frames.len(), 2);
    assert_eq!(lab.angles.len(), 1);
}

#[test]
fn bench_ones_engine_stands_on_its_mounts() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::NextStation));
    lab.build();
    assert!(!lab.act(Act::Start) && !lab.act(Act::LoadUp) && !lab.act(Act::Throttle));
    for _ in 0..180 {
        lab.frame();
    }
    let Rig::Mounted(m) = &lab.rig else { panic!("the second station is the engine on its mounts") };
    assert!(m.open() && m.reading().running && m.reading().rpm > 500.0, "{:?}", m.reading());
    assert!((m.load() - HELD).abs() < 1e-9);
    // Stiffer mounts and another engine each build it again, as far as there are any.
    assert!(lab.act(Act::Warmer) && lab.act(Act::Warmer) && !lab.act(Act::Warmer));
    assert!(lab.act(Act::ShiftDown));
    assert_eq!(lab.mounted, Build::Six);
    // The third is the engine with its circuits: started, its belt off, run faster than time.
    assert!(lab.act(Act::NextStation));
    lab.build();
    for act in [Act::Start, Act::LoadUp, Act::Jam, Act::ShiftDown, Act::Throttle, Act::Barrier, Act::Barrier] {
        assert!(!lab.act(act));
    }
    assert_eq!(lab.trouble, Trouble::None);
    for _ in 0..60 {
        lab.frame();
    }
    let Rig::Troubled(e) = &lab.rig else { panic!("the third station is the engine with its troubles") };
    let r = e.reading();
    assert!((r.time - 8.0).abs() < 1e-6 && r.rpm > 1_000.0 && e.trouble() == Trouble::Belt, "{r:?}");
    // The fourth is the mower: pulled into life, through half the thickest grass, faster than time as the third was.
    assert!(lab.act(Act::NextStation));
    lab.build();
    for act in [Act::Start, Act::LoadUp, Act::LoadUp, Act::Jam, Act::Strap, Act::Strap] {
        assert!(!lab.act(act));
    }
    for _ in 0..60 {
        lab.frame();
    }
    let Rig::Mower(m) = &lab.rig else { panic!("the fourth station is the mower") };
    let r = m.reading();
    assert!((r.time - 8.0).abs() < 1e-6 && r.blade.0 > 2_000.0 && r.matted > 0.9 && m.is_shrouded(), "{r:?}");
    assert!((m.grass() - 0.5).abs() < 1e-9);
    // The fifth is the gas turbine, the sixth a petrol engine; after it comes the cold start again.
    assert!(lab.act(Act::NextStation));
    lab.build();
    assert!(matches!(lab.rig, Rig::Turbine(_)));
    assert!(lab.act(Act::NextStation));
    lab.build();
    assert!(matches!(lab.rig, Rig::Petrol(_)));
    assert!(lab.act(Act::NextStation));
    lab.build();
    assert!(matches!(lab.rig, Rig::Cold(_)));
}

/// Bench 3's hoist lifts, trips as it lowers with its braking resistor burnt out, and is reset, by its keys.
#[test]
fn bench_threes_hoist_lifts_and_trips() {
    let mut lab = on(3);
    for _ in 1..MOTOR_STATIONS - 2 {
        assert!(lab.act(Act::NextStation));
        lab.build();
    }
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(!lab.act(Act::LoadUp));
    run(&mut lab, 480);
    lab.act(Act::Jam);
    assert!(lab.note.contains("burnt out"));
    lab.act(Act::LoadDown);
    assert!(lab.note.contains("let go"));
    run(&mut lab, 180);
    lab.act(Act::LoadDown);
    run(&mut lab, 180);
    assert!(text(&lab).contains("TRIPPED"), "{}", text(&lab));
    lab.act(Act::Jam);
    lab.act(Act::Start);
    run(&mut lab, 120);
    assert!(text(&lab).contains("running"), "{}", text(&lab));
}

#[test]
fn bench_three_starts_the_motor_four_ways_then_drives_the_axle() {
    let mut lab = on(3);
    let mut names = Vec::new();
    for _ in 0..MOTOR_STATIONS {
        match &lab.rig {
            Rig::Motor(m) => names.push(m.method().name()),
            Rig::Workshop(_) => names.push("workshop motor"),
            Rig::Axle(_) => names.push("e-axle"),
            Rig::Hoist(_) => names.push("hoist"),
            Rig::Saw(_) => names.push("chainsaw"),
            Rig::Main(_) => names.push("water main"),
            _ => panic!("bench 3 holds a motor or the axle"),
        }
        assert!(lab.act(Act::NextStation));
        lab.build();
    }
    assert_eq!(names.len(), 9);
    assert_eq!(names.last(), Some(&"water main"));
    assert!(matches!(lab.rig, Rig::Motor(_)), "round to the first start");
    // Started direct on line, the motor is up in well under a second (120 frames, 2 s).
    assert!(!lab.act(Act::Start));
    for _ in 0..120 {
        lab.frame();
    }
    let Rig::Motor(m) = &lab.rig else { unreachable!() };
    assert_eq!(m.reading().run, Run::Running);
    assert!(!lab.act(Act::LosePhase));
    assert!(lab.note.is_empty(), "{}", lab.note);
    // Another motor in its place starts too.
    assert!(lab.act(Act::Nail));
    lab.build();
    lab.act(Act::Start);
    for _ in 0..120 {
        lab.frame();
    }
    let Rig::Motor(m) = &lab.rig else { unreachable!() };
    assert!(m.model() == Model::Catalogue && m.reading().run == Run::Running);
    // The axle at the default full accelerator; down two steps, and unplugged.
    for _ in 0..5 {
        lab.act(Act::NextStation);
    }
    lab.build();
    let Rig::Axle(_) = &lab.rig else { panic!("the sixth station is the axle") };
    for _ in 0..60 {
        lab.frame();
    }
    assert!(!lab.act(Act::LoadDown) && !lab.act(Act::LoadDown));
    assert_eq!(lab.demand, 6);
    lab.act(Act::Unplug);
    lab.frame();
    let Rig::Axle(a) = &lab.rig else { unreachable!() };
    assert!((a.demand() - 0.6).abs() < 1e-12 && !a.reading().connected);
}

#[test]
fn bench_five_runs_the_cells_the_crank_and_the_wagons() {
    let mut lab = on(5);
    let Rig::Cells(_) = &lab.rig else { panic!("bench 5 opens on the cell lab") };
    lab.act(Act::Start);
    lab.act(Act::Weaken);
    lab.act(Act::Barrier);
    lab.act(Act::Pump);
    lab.act(Act::Warp);
    assert!((lab.warp() - 60.0).abs() < 1e-12);
    for _ in 0..4 {
        lab.frame();
    }
    let Rig::Cells(c) = &lab.rig else { unreachable!() };
    let setup = c.setup();
    assert!(setup.weak && setup.barrier && !setup.pump && !setup.nailed);
    assert_eq!(c.duty(), Duty::Discharge);
    // Four frames of four steps, each 60 times the bench's 240 Hz step: 4 s.
    assert!((c.reading().time - 16.0 * 60.0 / 240.0).abs() < 1e-9, "{}", c.reading().time);
    assert!(lab.act(Act::NextStation));
    lab.build();
    let Rig::Crank(r) = &lab.rig else { panic!("the second station is the crank rig") };
    assert!((r.celsius() + 18.0).abs() < 1e-12);
    assert!(!lab.act(Act::Warmer), "the same battery in another bath");
    lab.act(Act::LoadUp);
    lab.act(Act::LoadUp);
    let Rig::Crank(r) = &lab.rig else { unreachable!() };
    assert!((r.celsius() - 25.0).abs() < 1e-12);
    assert_eq!(r.load(), Load::Draw(RATES[1]));
    lab.act(Act::Start);
    let Rig::Crank(r) = &lab.rig else { unreachable!() };
    assert_eq!(r.load(), Load::Crank);
    assert!(lab.act(Act::NextStation));
    lab.build();
    assert!(lab.act(Act::LoadUp));
    lab.build();
    for _ in 0..60 {
        lab.frame();
    }
    let Rig::Wagons(p) = &lab.rig else { panic!("the third station is the wagons") };
    assert!((p.braking() - 1.25).abs() < 1e-12);
    assert_eq!(lab.angles.len(), 2);
    assert!(lab.act(Act::NextStation));
    assert_eq!(lab.storage_station, 0);
}

#[test]
fn bench_one_keys_set_the_day_the_batteries_and_the_plugs() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Colder));
    assert!((lab.cold.celsius + 24.0).abs() < 1e-9);
    for _ in 0..10 {
        lab.act(Act::Colder);
    }
    assert!((lab.cold.celsius + 36.0).abs() < 1e-9, "the day stops at −36 °C");
    assert!(lab.act(Act::Batteries));
    assert_eq!(lab.cold.batteries, 1);
    let charges: Vec<f64> = (0..4)
        .map(|_| {
            lab.act(Act::Charge);
            lab.cold.charge
        })
        .collect();
    assert_eq!(charges, [0.75, 0.5, 0.3, 1.0]);
    assert!(lab.act(Act::Glow));
    assert!(!lab.cold.glow);
    lab.build();
    let Rig::Cold(c) = &lab.rig else { unreachable!() };
    assert_eq!(c.settings().batteries, 1);
    assert!(!lab.act(Act::ShiftUp), "a tractor's key does nothing on the cold start");
}

#[test]
fn bench_two_keys_load_synchronise_and_share() {
    let mut lab = on(2);
    assert!(!lab.act(Act::LoadUp));
    assert!(!lab.act(Act::LoadUp));
    lab.frame();
    let Rig::Farm(f) = &lab.rig else { unreachable!() };
    assert!((f.reading().load - 0.2).abs() < 1e-9, "{}", f.reading().load);
    lab.act(Act::Synchronise);
    let Rig::Farm(f) = &lab.rig else { unreachable!() };
    assert_eq!(f.synchronising(), Some(1));
    lab.act(Act::Sharing);
    assert_eq!(lab.sharing, Sharing::Line);
}

/// The next station's mains go: its set takes the board and its rack stays on, by its keys.
#[test]
fn bench_twos_site_rides_a_mains_failure() {
    let mut lab = on(2);
    assert!(lab.act(Act::NextStation));
    lab.build();
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    run(&mut lab, 120);
    assert!(text(&lab).contains("on the mains"), "{}", text(&lab));
    lab.act(Act::Synchronise);
    run(&mut lab, 120);
    assert!(text(&lab).contains("DARK") && text(&lab).contains("ON ITS BATTERY"), "{}", text(&lab));
    run(&mut lab, 780);
    assert!(text(&lab).contains("on the set"), "{}", text(&lab));
    assert!(lab.act(Act::NextStation) && lab.power_station == 2);
    switchyard(&mut lab);
    assert!(lab.act(Act::NextStation) && lab.power_station == 3);
    searchlight(&mut lab);
    assert!(lab.act(Act::NextStation) && lab.power_station == 4);
    express(&mut lab);
    assert!(lab.act(Act::NextStation) && lab.power_station == 0);
}

/// The searchlight's jack goes, and its light goes out with its plug on a bad road, by its keys.
fn searchlight(lab: &mut Lab) {
    lab.build();
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    lab.act(Act::LoadUp);
    lab.act(Act::ShiftUp);
    run(lab, 240);
    let Rig::Searchlight(s) = &lab.rig else { panic!("the fourth station is the searchlight") };
    assert!(s.reading().rod.0 > 20.0 && s.reading().table.1 > 0.0, "{:?}", s.reading());
    lab.act(Act::Nail);
    assert!(text(lab).contains("30 % dirty"), "{}", text(lab));
    lab.act(Act::Unplug);
    lab.act(Act::Sharing);
    run(lab, 1_800);
    assert!(text(lab).contains("NOT LATCHED") && text(lab).contains(" 0 W"), "{}", text(lab));
    lab.act(Act::Excite);
    run(lab, 120);
    assert!(text(lab).contains("latched, 0.1 mm") || text(lab).contains("latched, 0.0 mm"), "{}", text(lab));
}

/// The express pulls away, and rolls on without power when its pantograph is let down, by its keys.
fn express(lab: &mut Lab) {
    lab.build();
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    run(lab, 60);
    (0..3).for_each(|_| assert!(!lab.act(Act::LoadUp)));
    assert!(lab.note.contains("120 km/h"));
    run(lab, 600);
    let Rig::Express(e) = &lab.rig else { panic!("the fifth station is the express") };
    assert!(e.reading().road.0 > 15.0 && e.reading().closed == (true, true), "{:?}", e.reading());
    lab.act(Act::Synchronise);
    run(lab, 240);
    assert!(text(lab).contains("OFF THE WIRE") && text(lab).contains("breaker OPEN"), "{}", text(lab));
    lab.act(Act::Sharing);
    assert!(text(lab).contains("OLD slack"), "{}", text(lab));
}

/// The yard's transformer is switched on, a spanner falls on the board with its maintenance switch on, and its bank is changed, by its keys.
fn switchyard(lab: &mut Lab) {
    lab.build();
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    run(lab, 120);
    lab.act(Act::Synchronise);
    assert!(lab.note.contains("open"));
    run(lab, 60);
    lab.act(Act::Jam);
    lab.act(Act::Jam);
    assert!(lab.note.contains("inrush"));
    lab.act(Act::Synchronise);
    run(lab, 6);
    assert!(text(lab).contains("held by an inrush"), "{}", text(lab));
    run(lab, 300);
    lab.act(Act::Sharing);
    lab.act(Act::Nail);
    run(lab, 30);
    assert!(text(lab).contains("the board's OPEN") && text(lab).contains("the arc burnt 0.0"), "{}", text(lab));
    lab.act(Act::Open);
    lab.act(Act::LoadUp);
    assert!(lab.note.contains("180 kW"), "{}", lab.note);
    lab.act(Act::Excite);
    lab.act(Act::Unplug);
    assert!(lab.note.contains("reactor"));
}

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

/// The panel's text.
fn text(lab: &Lab) -> String {
    crate::panel::lines(lab).into_iter().map(|(l, _)| l + "\n").collect()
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

#[test]
fn bench_six_steps_round_its_scenes_and_scales() {
    let mut lab = on(6);
    assert_eq!(lab.scene, (MachineKind::Gensets, 1));
    assert!(!lab.act(Act::Smaller), "1× is the smallest");
    assert!(lab.act(Act::Larger));
    assert_eq!(lab.scene.1, 2);
    let mut seen = Vec::new();
    for _ in 0..4 {
        lab.act(Act::NextScene);
        seen.push(lab.scene.0);
    }
    assert_eq!(seen, [MachineKind::Machines, MachineKind::Yard, MachineKind::Engines, MachineKind::Gensets]);
}

/// The starter's keys on bench 1: brushes worn out in four presses, renewed by a fifth.
#[test]
fn bench_one_wears_out_a_starter() {
    let mut lab = Lab::new();
    lab.act(Act::Unplug);
    lab.act(Act::Weaken);
    let brushes = |lab: &mut Lab, presses: usize| {
        (0..presses).for_each(|_| assert!(!lab.act(Act::Nail)));
        lab.frame();
        let Rig::Cold(c) = &lab.rig else { unreachable!() };
        assert!(c.held() && !c.fuelled());
        c.reading().brushes
    };
    assert!((brushes(&mut lab, 4) - 1.0).abs() < 1e-12);
    assert!(brushes(&mut lab, 1) < 0.01);
}

#[test]
fn bench_four_swaps_the_tractor_for_a_loader_and_locks_its_converter_up() {
    let mut lab = on(4);
    lab.act(Act::Weaken);
    assert!(lab.note.contains("inching pedal holds"), "{}", lab.note);
    assert!(lab.act(Act::Start));
    lab.build();
    for _ in 0..240 {
        lab.frame();
    }
    let seen = |lab: &Lab| {
        let Rig::Tractor(t) = &lab.rig else { unreachable!() };
        t.reading().transmission.unwrap()
    };
    assert!(seen(&lab).holding);
    assert!(!lab.act(Act::Weaken) && !lab.act(Act::Pump));
    for _ in 0..60 {
        lab.frame();
    }
    assert!(!seen(&lab).shut && seen(&lab).blocked);
    let text: String = crate::panel::lines(&lab).into_iter().map(|(l, _)| l + "\n").collect();
    assert!(text.contains("switched off") && text.contains("cooler blocked"), "{text}");
}

#[test]
fn bench_twos_control_wires_break_and_mend() {
    let mut lab = on(2);
    assert!(!lab.act(Act::Nail) && lab.note.contains("lead is broken"), "{}", lab.note);
    assert!(!lab.act(Act::Nail) && lab.note.contains("senses its volts"), "{}", lab.note);
    lab.act(Act::Unplug);
    assert!(lab.note.contains("on droop"), "{}", lab.note);
    lab.act(Act::Sharing);
    let text: String = crate::panel::lines(&lab).into_iter().map(|(l, _)| l + "\n").collect();
    assert!(text.contains("line CUT"), "{text}");
}

/// Bench 4's disc mower mows clean at 12 km/h and loses a knife to a stone, by its keys.
fn mowing(lab: &mut Lab) {
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    assert!(lab.act(Act::NextStation));
    lab.build();
    lab.act(Act::Start);
    run(lab, 600);
    (0..3).for_each(|_| assert!(!lab.act(Act::ShiftUp)));
    assert!(lab.note.contains("12 km/h"), "{}", lab.note);
    run(lab, 240);
    assert!(text(lab).contains("leaves 0 % standing"), "{}", text(lab));
    lab.act(Act::Jam);
    run(lab, 90);
    assert!(text(lab).contains("HAS BROKEN a knife off disc 4"), "{}", text(lab));
}

/// `n` frames.
fn frames(lab: &mut Lab, n: usize) {
    for _ in 0..n {
        lab.frame();
    }
}

/// The gas turbine on bench 1: started, it idles; a bird surges it; on a battery with next to nothing in it it turns and never lights.
#[test]
fn the_gas_turbine_says_how_it_starts_and_surges() {
    let mut lab = on(1);
    for _ in 0..4 {
        assert!(lab.act(Act::NextStation));
        lab.build();
    }
    assert!(!lab.act(Act::Start));
    frames(&mut lab, 600);
    assert!(text(&lab).contains("running: gas generator"), "{}", text(&lab));
    assert!(!lab.act(Act::Jam) && !lab.act(Act::LoadUp));
    frames(&mut lab, 240);
    assert!(text(&lab).contains("SURGED") && text(&lab).contains("bent compressor blades"), "{}", text(&lab));
    assert!(lab.act(Act::Charge) && lab.act(Act::Charge));
    lab.build();
    assert!(!lab.act(Act::Start));
    frames(&mut lab, 600);
    assert!(text(&lab).contains("not lit yet"), "{}", text(&lab));
}

/// Bench 3's chainsaw cuts a log by its keys, and its chain brake stops the chain.
#[test]
fn bench_threes_chainsaw_cuts_and_its_brake_stops_the_chain() {
    let mut lab = on(3);
    for _ in 1..MOTOR_STATIONS - 1 {
        assert!(lab.act(Act::NextStation));
        lab.build();
    }
    let Rig::Saw(_) = &lab.rig else { panic!("the saw comes before the water main") };
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    run(&mut lab, 120);
    let Rig::Saw(s) = &lab.rig else { unreachable!() };
    assert!(s.reading().chain < 0.5, "its chain runs at idle: {:.2} m/s", s.reading().chain);
    lab.act(Act::Start);
    run(&mut lab, 240);
    lab.act(Act::Jam);
    run(&mut lab, 480 * 4);
    let Rig::Saw(s) = &lab.rig else { unreachable!() };
    let r = s.reading();
    assert!(r.cut.0 >= r.cut.1 - 1e-9, "it cut {:.0} mm of {:.0}", 1e3 * r.cut.0, 1e3 * r.cut.1);
    lab.act(Act::Unplug);
    run(&mut lab, 60);
    let Rig::Saw(s) = &lab.rig else { unreachable!() };
    assert!(s.reading().braked && s.reading().chain < 0.1, "{:?}", s.reading());
}

/// Bench 3's water main: slammed shut it bursts, and the air vessel saves it.
#[test]
fn bench_threes_water_main_bursts_when_its_valve_is_slammed() {
    let mut lab = on(3);
    for _ in 1..MOTOR_STATIONS {
        assert!(lab.act(Act::NextStation));
        lab.build();
    }
    let Rig::Main(_) = &lab.rig else { panic!("the last station is the water main") };
    let run = |lab: &mut Lab, frames: usize| (0..frames).for_each(|_| lab.frame());
    run(&mut lab, 30);
    lab.act(Act::Start);
    run(&mut lab, 180);
    assert!(text(&lab).contains("BURST"), "{}", text(&lab));
    // With the air vessel on the line it holds.
    lab.act(Act::Weaken);
    run(&mut lab, 30);
    lab.act(Act::Start);
    run(&mut lab, 180);
    let Rig::Main(m) = &lab.rig else { unreachable!() };
    assert!(m.reading().vessel && !m.reading().line.burst, "{:?}", m.reading());
}

/// Bench 1's petrol engine by its keys: started, on to E85, half of it resting; the radial in its place, which has none of that; and neat
/// ethanol on a cold morning, which will not light.
#[test]
fn bench_ones_petrol_engine_runs_on_what_it_is_given() {
    let mut lab = on(1);
    for _ in 0..5 {
        assert!(lab.act(Act::NextStation));
        lab.build();
    }
    assert!(!lab.act(Act::Start) && !lab.act(Act::Charge));
    for _ in 0..3 {
        assert!(!lab.act(Act::LoadDown));
    }
    frames(&mut lab, 480);
    assert!(text(&lab).contains("on E85") && text(&lab).contains("running"), "{}", text(&lab));
    assert!(text(&lab).contains("50 % of its cylinders at work") && text(&lab).contains("catalyst"), "{}", text(&lab));
    assert!(!lab.act(Act::Colder) && !lab.act(Act::Charge) && !lab.act(Act::Start));
    frames(&mut lab, 240);
    assert!(text(&lab).contains("on neat ethanol") && text(&lab).contains("nothing lights"), "{}", text(&lab));
    assert!(lab.act(Act::Unplug));
    lab.build();
    assert!(!lab.act(Act::Start) && !lab.act(Act::Weaken));
    assert!(lab.note.contains("nothing to rest"), "{}", lab.note);
    frames(&mut lab, 300);
    assert!(text(&lab).contains("radial") && text(&lab).contains("running"), "{}", text(&lab));
}
