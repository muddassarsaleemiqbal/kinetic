//! The barrel against its shell's own formula and its gas's.

use super::*;

/// Pumped out by a thousand litres a minute, an open vent keeps it within some pascals of the air outside. With a bag over it the air in 3 m³ thins as the room grows, `p V`, and the round barrel folds at some 45 kPa, after
/// some 2.4 m³ of milk; dented by 12 mm it does at half of that, and the pump goes on. With a vacuum valve it stands at that valve's 3 kPa.
#[test]
fn a_bag_over_its_vent_sucks_it_flat() {
    let pumped = |open: bool, valve: bool, knock: bool| {
        let mut b = Barrel::new(ROOM - 3.0).unwrap();
        (b.open, b.valve, b.pumps) = (open, valve, true);
        if knock {
            b.knock();
        }
        let folds = b.reading().folds;
        let mut before = b.reading();
        while b.reading().time < 300.0 && b.reading().lost <= 0.0 {
            before = b.reading();
            b.frame();
        }
        println!("open {open} valve {valve} knock {knock}: folds at {folds:.0} Pa, {before:.4?}");
        let left = (b.reading().time, before);
        b.run(1.0);
        println!("   a second on {:.4?}", b.reading());
        (folds, left, b.reading())
    };
    let (_, _, open) = pumped(true, false, false);
    assert!(open.lost <= 0.0 && open.over.1 < 60.0 && open.milk < ROOM - 3.0 - 4.9, "{open:?}");
    let (_, _, valve) = pumped(false, true, false);
    assert!(valve.lost <= 0.0 && (2_800.0..3_600.0).contains(&valve.over.1), "{valve:?}");
    let (folds, (_, at), flat) = pumped(false, false, false);
    assert!((4.0e4..5.6e4).contains(&folds) && (at.over.0 / folds - 1.0).abs() < 0.02, "{at:?}");
    // By Boyle's law.
    let room = 3.0 / (1.0 - folds / 101_325.0);
    assert!(((ROOM - at.milk) / room - 1.0).abs() < 0.02, "{} {room}", ROOM - at.milk);
    assert!(flat.lost > 0.05 && flat.over.0.abs() < 5_000.0, "{flat:?}");
    let (soft, (sooner, _), _) = pumped(false, false, true);
    assert!((0.4..0.65).contains(&(soft / folds)) && sooner < 90.0, "{soft} {folds} {sooner}");
}

/// Steamed out and shut, it stands for minutes in still air; under a hose the steam in it is water within half a minute, at some 80 °C the pressure in it is half an atmosphere, and it is gone.
#[test]
fn steamed_shut_and_hosed_down_it_falls_in() {
    let mut b = Barrel::new(0.0).unwrap();
    b.steam();
    b.open = false;
    b.run(120.0);
    let still = b.reading();
    println!("{still:.4?}");
    assert!(still.lost <= 0.0 && still.over.0 < 0.5 * still.folds, "{still:?}");
    b.hosed = true;
    let mut before = b.reading();
    while b.reading().time < 240.0 && b.reading().lost <= 0.0 {
        before = b.reading();
        b.frame();
    }
    b.run(0.15);
    println!("{before:.4?}\n{:.4?}", b.reading());
    assert!(before.time - still.time < 30.0 && (70.0..90.0).contains(&before.celsius));
    assert!(b.reading().lost > 0.4 && b.reading().over.0.abs() < 1e4, "{:?}", b.reading());
}
