//! The soak's own reading of its stretches (`roadmap/phase-1-gate.md` row S3).

use super::{Soak, Soaked, Stretch, soak};

#[test]
fn it_cuts_the_run_into_whole_stretches() {
    assert_eq!(Soak::hours(4.0).stretches(), 4);
    assert_eq!(Soak::hours(1.0).stretches(), 1);
    assert_eq!(Soak::hours(0.5).stretches(), 1);
    assert_eq!(Soak { seconds: 10.0, stretch: 3.0 }.stretches(), 3);
    assert_eq!(Soak { seconds: 10.0, stretch: 0.0 }.stretches(), 1);
    assert_eq!(Soak { seconds: -1.0, stretch: 1.0 }.stretches(), 1);
}

#[test]
fn it_steps_until_its_stretches_are_spent_and_keeps_what_the_gate_asks() {
    let mut frames = 0u32;
    let out = soak(&Soak { seconds: 0.09, stretch: 0.03 }, || {
        frames += 1;
        std::thread::sleep(std::time::Duration::from_micros(300));
        1.0
    });
    assert_eq!(out.stretches.len(), 3, "{out:?}");
    assert!(out.seconds >= 0.09, "{out:?}");
    assert!(out.stretches.iter().all(|s| s.frames > 0), "{out:?}");
    assert!(u64::from(frames) == out.stretches.iter().map(|s| s.frames).sum::<u64>(), "{out:?}");
    assert!(out.stretches.iter().all(|s| (s.average - 1.0).abs() < 1e-12), "{out:?}");
}

#[test]
fn the_drifts_are_the_last_stretch_against_the_first() {
    let stretch = |frames, average, mb| Stretch { frames, average, worst: average, resident_mb: Some(mb) };
    let out = Soaked {
        stretches: vec![stretch(10, 4.0, 100.0), stretch(10, 5.0, 101.0), stretch(10, 4.4, 102.0)],
        seconds: 3.0,
        peak_mb: Some(102.0),
    };
    assert!((out.memory_drift().expect("two stretches with a reading") - 0.02).abs() < 1e-12);
    assert!((out.frame_drift().expect("two stretches with frames") - 0.1).abs() < 1e-12);
    let one = Soaked { stretches: vec![stretch(10, 4.0, 100.0)], seconds: 1.0, peak_mb: None };
    assert_eq!(one.memory_drift(), None);
    assert_eq!(one.frame_drift(), None);
    let blind = Soaked {
        stretches: vec![Stretch { frames: 10, average: 4.0, worst: 4.0, resident_mb: None }, stretch(10, 4.0, 1.0)],
        seconds: 2.0,
        peak_mb: None,
    };
    assert_eq!(blind.memory_drift(), None);
}
