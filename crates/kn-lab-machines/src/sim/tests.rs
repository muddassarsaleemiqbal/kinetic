//! What the keys do to the bench, and that a frame steps it.

use kn_stress::machines::cells::Duty;
use kn_stress::machines::crank::{Load, RATES};
use kn_stress::machines::farm::Sharing;
use kn_stress::machines::mounted::Build;
use kn_stress::machines::scenes::MachineKind;
use kn_stress::machines::starter::{Model, Run};
use kn_stress::machines::trouble::Trouble;

use super::stations::{HELD, MOTOR_STATIONS};
use super::{Act, KeyCode, Lab, Rig, asks};

mod four;

/// A lab on bench `n`, built.
fn on(n: u8) -> Lab {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(n)));
    lab.build();
    lab
}

/// The panel's text.
fn text(lab: &Lab) -> String {
    crate::panel::lines(lab).into_iter().map(|(l, _)| l + "\n").collect()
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
    for act in [Act::Start, Act::LoadUp, Act::Jam, Act::ShiftDown, Act::Throttle, Act::Strap, Act::Strap] {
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

/// The water main keeps the lab's time: eased over three seconds, its valve is half shut after one and a half.
#[test]
fn bench_threes_water_main_keeps_time() {
    let mut lab = on(3);
    for _ in 1..MOTOR_STATIONS {
        assert!(lab.act(Act::NextStation));
        lab.build();
    }
    lab.act(Act::Jam);
    (0..90).for_each(|_| lab.frame());
    let Rig::Main(m) = &lab.rig else { panic!("the last station is the water main") };
    let open = m.reading().line.open;
    assert!((0.45..0.55).contains(&open), "its valve stands {open:.2} open");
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

/// The keys that the panel names for the engine with its troubles and for the mower do what it says of them: `F` shuts the one's intake flap and
/// takes the other's shroud off.
#[test]
fn a_key_does_what_the_panel_says() {
    let key = |key: KeyCode| asks(1).into_iter().find(|(k, _)| *k == key).unwrap().1;
    let mut lab = on(1);
    for _ in 0..2 {
        assert!(lab.act(Act::NextStation));
        lab.build();
    }
    let _ = lab.act(key(KeyCode::KeyF));
    let Rig::Troubled(e) = &lab.rig else { panic!("the third station is the engine with its troubles") };
    assert!(e.is_shut());
    assert!(lab.act(Act::NextStation));
    lab.build();
    let _ = lab.act(key(KeyCode::KeyF));
    let Rig::Mower(m) = &lab.rig else { panic!("the fourth station is the mower") };
    assert!(!m.is_shrouded());
}
