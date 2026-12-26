//! The soak's own reading of its stretches (`roadmap/phase-1-gate.md` row S3).

use super::{Frame, Soak, Soaked, Stretch, log_line, soak};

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
        Frame::plain(1.0)
    });
    assert_eq!(out.stretches.len(), 3, "{out:?}");
    assert!(out.seconds >= 0.09, "{out:?}");
    assert!(out.stretches.iter().all(|s| s.frames > 0), "{out:?}");
    assert!(u64::from(frames) == out.stretches.iter().map(|s| s.frames).sum::<u64>(), "{out:?}");
    assert!(out.stretches.iter().all(|s| (s.average - 1.0).abs() < 1e-12), "{out:?}");
    assert_eq!(out.checked(), 0, "a scene that keeps no books has none checked: {out:?}");
    assert_eq!(out.unbalanced(), 0, "{out:?}");
}

/// Row R5 asks that nothing be made from nothing over a long run, so a scene that keeps books has every frame's
/// counted and the ones that did not balance named.
#[test]
fn it_counts_the_frames_whose_books_did_not_balance() {
    let mut frames = 0u32;
    let out = soak(&Soak { seconds: 0.06, stretch: 0.03 }, || {
        frames += 1;
        std::thread::sleep(std::time::Duration::from_micros(300));
        Frame::checked(1.0, !frames.is_multiple_of(3))
    });
    let stepped = u64::from(frames);
    assert_eq!(out.checked(), stepped, "{out:?}");
    assert_eq!(out.unbalanced(), stepped / 3, "{out:?}");
    assert_eq!(out.stretches.iter().map(|s| s.checked).sum::<u64>(), stepped, "{out:?}");
    assert_eq!(out.energy_drift(), None, "no frame kept an energy account: {out:?}");
}

/// The energy no account explains is the worst of the whole run, since one bad frame is a fault.
#[test]
fn the_energy_drift_is_the_worst_frame_of_the_run() {
    let mut frames = 0u32;
    let out = soak(&Soak { seconds: 0.06, stretch: 0.03 }, || {
        frames += 1;
        std::thread::sleep(std::time::Duration::from_micros(300));
        Frame::accounted(1.0, true, if frames == 2 { 0.004 } else { 0.000_1 })
    });
    assert_eq!(out.unbalanced(), 0, "{out:?}");
    let worst = out.energy_drift().expect("an energy account was kept");
    assert!((worst - 0.004).abs() < 1e-12, "{out:?}");
    assert!(out.stretches.iter().all(|s| s.energy_drift.is_some()), "{out:?}");
}

#[test]
fn the_drifts_are_the_last_stretch_against_the_first() {
    let stretch = |frames, average, mb| Stretch {
        frames,
        average,
        worst: average,
        resident_mb: Some(mb),
        resident_low: Some(mb),
        resident_high: Some(mb),
        ..Stretch::default()
    };
    let out = Soaked {
        stretches: vec![stretch(10, 4.0, 100.0), stretch(10, 5.0, 101.0), stretch(10, 4.4, 102.0)],
        seconds: 3.0,
        peak_mb: Some(102.0),
    };
    assert!((out.memory_drift().expect("two stretches with a reading") - 0.02).abs() < 1e-12);
    // Three stretches, so the floor is read from the second, the one the run settled in: 101 to 102 MB.
    assert!((out.floor_drift().expect("a settled stretch and a last one") - 1.0 / 101.0).abs() < 1e-12);
    assert!((out.frame_drift().expect("two stretches with frames") - 0.1).abs() < 1e-12);
    let one = Soaked { stretches: vec![stretch(10, 4.0, 100.0)], seconds: 1.0, peak_mb: None };
    assert_eq!(one.memory_drift(), None);
    assert_eq!(one.floor_drift(), None);
    assert_eq!(one.frame_drift(), None);
    let blind = Soaked {
        stretches: vec![Stretch { frames: 10, average: 4.0, worst: 4.0, ..Stretch::default() }, stretch(10, 4.0, 1.0)],
        seconds: 2.0,
        peak_mb: None,
    };
    assert_eq!(blind.memory_drift(), None);
    assert_eq!(blind.floor_drift(), None, "a stretch with no reading leaves the floor unknown: {blind:?}");
}

/// A leak lifts the floor the allocator falls back to, which the end readings can hide: these two stretches end at
/// the same memory and their lowest readings are 10 % apart (row S3, 2026-12-25).
#[test]
fn the_floor_is_read_even_where_the_ends_match() {
    let swung = |low, end| Stretch {
        frames: 10,
        average: 4.0,
        worst: 4.0,
        resident_mb: Some(end),
        resident_low: Some(low),
        resident_high: Some(end),
        ..Stretch::default()
    };
    let out = Soaked { stretches: vec![swung(100.0, 120.0), swung(110.0, 120.0)], seconds: 2.0, peak_mb: Some(120.0) };
    assert_eq!(out.memory_drift(), Some(0.0));
    assert!((out.floor_drift().expect("both floors read") - 0.1).abs() < 1e-12, "{out:?}");
}

/// A run the machine cuts short still leaves every stretch it finished, so four hours are not lost for want of a
/// line written as each hour ends (row S3, 2026-12-25). The line says the same as the report's own.
#[test]
fn a_finished_stretch_reads_as_the_report_does() {
    let at = Stretch {
        frames: 38_243,
        checked: 38_243,
        unbalanced: 2,
        energy_drift: Some(0.0004),
        average: 94.067,
        worst: 247.894,
        resident_mb: Some(72.3),
        resident_low: Some(65.1),
        resident_high: Some(90.4),
    };
    let line = log_line(3, &at);
    assert!(line.starts_with("stretch 3: 38243 frames, 94.067 ms a frame, worst 247.894 ms, "), "{line}");
    assert!(line.contains("memory 65.1 to 90.4 MB, 72.3 at its end"), "{line}");
    assert!(line.ends_with("2 of 38243 frames did not balance\n"), "{line}");
    let blind = log_line(1, &Stretch { frames: 4, ..Stretch::default() });
    assert!(blind.contains("memory NaN to NaN MB"), "a machine that does not say still gets a line: {blind}");
}

/// A scene fills its world in its first stretch, so the floor of that stretch is not the floor of a settled run:
/// row S3 asks for the memory after the first hour, and M4's run of 2026-12-25 read 60.1 MB in its first hour
/// against 75.2 and 75.5 in its second and third.
#[test]
fn the_settling_stretch_is_not_the_floor_a_leak_is_read_against() {
    let low = |low: f64| Stretch {
        frames: 10,
        average: 4.0,
        worst: 4.0,
        resident_mb: Some(low),
        resident_low: Some(low),
        resident_high: Some(low),
        ..Stretch::default()
    };
    let settled = Soaked { stretches: vec![low(60.1), low(75.2), low(75.5)], seconds: 3.0, peak_mb: Some(99.9) };
    let drift = settled.floor_drift().expect("three stretches with a lowest reading each");
    assert!((drift - (75.5 - 75.2) / 75.2).abs() < 1e-12, "{drift}");
    assert!(drift.abs() < 0.01, "the settled stretches are flat: {drift}");
    let two = Soaked { stretches: vec![low(60.1), low(75.2)], seconds: 2.0, peak_mb: None };
    let both = two.floor_drift().expect("two stretches");
    assert!((both - (75.2 - 60.1) / 60.1).abs() < 1e-12, "with only two, both are read: {both}");
}
