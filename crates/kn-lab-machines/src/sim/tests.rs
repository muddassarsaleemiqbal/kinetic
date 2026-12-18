//! What the keys do to the bench, and that a frame steps it.

use kn_stress::machines::farm::Sharing;
use kn_stress::machines::scenes::MachineKind;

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
fn benches_three_and_five_are_not_built_and_say_so() {
    let mut lab = Lab::new();
    for n in [3, 5] {
        assert!(!lab.act(Act::Bench(n)));
        assert!(lab.note.contains("not built yet"), "{}", lab.note);
        assert_eq!(lab.bench, 1);
    }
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
