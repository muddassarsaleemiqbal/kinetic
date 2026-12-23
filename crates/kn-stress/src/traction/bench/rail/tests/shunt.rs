//! The shunter against hand figures: what its sliding stop takes, what its creep control is worth on leaves, and its points.

use super::super::{SHUNTER, Shunt};
use super::RATE;
use crate::traction::train::profile::RADIUS;
use crate::traction::train::vehicle::{Design, WAGON, Y25};

/// Drives it to the stop, asking for 4 m/s, and until it stands. The stop slides by what the train brings over its shoes' 200 kN:
/// the 170 t's, and the turning of 8 wheelsets and 4 motors, `J / r²` some 6 t more. Its two buffers take 1 kJ of 1,400.
#[test]
fn a_shunter_pushes_its_stop_along_by_its_energy() {
    let mut s = Shunt::new().unwrap();
    let (mut struck, mut most) = (0.0, 0.0_f64);
    loop {
        let before = s.reading();
        let over = s.step();
        let now = s.reading();
        if before.pushed <= 0.0 && now.pushed > 0.0 && struck <= 0.0 {
            struck = before.speed;
        }
        most = most.max(now.pushed);
        if over {
            break;
        }
    }
    let r = s.reading();
    // A wheelset's `½ m r²`, and a motor's 4 kg m² behind its gear of 4.
    let turning = 8.0 * 0.5 * 1_300.0 + 4.0 * 4.0 * 16.0 / (RADIUS * RADIUS);
    let energy = 0.5 * (SHUNTER.mass() + WAGON.mass() + turning) * struck * struck;
    let hand = energy / 200e3;
    println!("struck at {struck:.2} m/s, pushed {:.2} m against {hand:.2}, at {:.0} kN", r.slid, most / 1e3);
    assert_eq!(r.derailed, 0);
    assert!(most < 200e3 * (1.0 + 1e-6));
    assert!((r.slid / hand - 1.0).abs() < 0.02);
}

/// On leaves its motors ask for more than the rail gives. With its creep control the wheels stay by the creep where the rail
/// gives the most and it draws away faster; without, they race.
#[test]
fn creep_control_draws_the_shunter_off_the_leaves() {
    let run = |controlled: bool| {
        let mut s = Shunt::new().unwrap();
        if !controlled {
            s.heed();
        }
        let mut wild = 0.0_f64;
        for _ in 0..8 * RATE {
            assert!(!s.step());
            wild = wild.max(s.reading().slip);
        }
        (s.reading().speed, wild)
    };
    let (free, held) = (run(false), run(true));
    println!("free {free:?}, held {held:?}");
    assert!(free.1 > 3.0 && held.1 < 1.5, "{free:?} {held:?}");
    assert!(held.0 > 1.2 * free.0, "{free:?} {held:?}");
}

/// Its machine takes the blades over in about 5 s: ordered as the shunter draws away they are proved well before it comes, and
/// it goes to the siding and its fast stop; ordered as its first wheelset is nearly there, they derail it.
#[test]
fn points_thrown_too_late_derail_the_shunter() {
    let mut s = Shunt::new().unwrap();
    s.throw();
    let mut took = 0;
    while s.reading().proved != Some(true) {
        assert!(!s.step());
        took += 1;
    }
    let took = f64::from(took) / f64::from(RATE);
    assert!((took - 5.0).abs() < 0.75, "{took} s");
    let mut hard = 0.0_f64;
    while !s.step() {
        hard = hard.max(s.reading().pushed);
    }
    let r = s.reading();
    println!("over in {took:.2} s; the fast stop took it with {:.0} kN, {r:?}", hard / 1e3);
    assert!(r.derailed == 0 && r.slid <= 0.0 && hard > 1.0e6);
    let mut late = Shunt::new().unwrap();
    while late.front().x < 88.0 {
        assert!(!late.step());
    }
    late.throw();
    while !late.step() {}
    println!("late: {:?}", late.reading());
    assert!(late.reading().derailed > 0);
}

/// Stopped at the stop it is asked back down the track: its reverser goes over once it stands, and it draws off.
#[test]
fn it_backs_off_its_stop() {
    let mut s = Shunt::new().unwrap();
    while s.reading().slid <= 0.0 || s.reading().speed > 0.0 {
        assert!(!s.step());
    }
    s.ask(false);
    for _ in 0..10 * RATE {
        assert!(!s.step());
    }
    let r = s.reading();
    println!("{r:?}");
    assert!((r.speed + 1.0).abs() < 0.2 && r.pushed <= 0.0);
}

/// On Y25 springs its axles turn in loose boxes: its motors' noses hang on the bogies' frames, and it draws away as it does without
/// springs, its frames taking the torque back.
#[test]
fn motors_on_sprung_bogies_hang_their_noses_on_the_frames() {
    let run = |design: Design| {
        let mut s = Shunt::with(design).unwrap();
        for _ in 0..5 * RATE {
            assert!(!s.step());
        }
        s.reading().speed
    };
    let (stiff, sprung) = (run(SHUNTER), run(Design { springs: Y25.springs, ..SHUNTER }));
    println!("{stiff} m/s, sprung {sprung}");
    assert!((sprung / stiff - 1.0).abs() < 0.05, "{sprung} against {stiff}");
}
