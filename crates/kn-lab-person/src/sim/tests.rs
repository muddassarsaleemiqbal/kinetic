//! What the keys do to the lab, and that a frame steps it.

use kn_stress::person::PersonKind;

use super::{Act, Lab, Overlay};

#[test]
fn the_lab_opens_on_bench_one_and_a_frame_is_four_steps() {
    let mut lab = Lab::new();
    assert_eq!(lab.bench, 1);
    assert_eq!(lab.site.walkers().count(), 8);
    lab.frame();
    lab.frame();
    assert_eq!(lab.site.steps(), 8);
    assert_eq!(lab.frames.len(), 2);
}

#[test]
fn the_keys_pick_benches_scenes_and_scales() {
    let mut lab = Lab::new();
    assert!(!lab.act(Act::Bench(1)), "the bench already up is not built again");
    assert!(lab.act(Act::Bench(6)));
    lab.build();
    assert_eq!(lab.kind, PersonKind::Platforms);
    assert_eq!(lab.site.riders().count(), 20);
    assert!(lab.act(Act::Next));
    assert_eq!(lab.kind, PersonKind::Crowd);
    assert!(!lab.act(Act::Smaller), "×1 is the smallest");
    for _ in 0..5 {
        lab.act(Act::Larger);
    }
    assert_eq!(lab.scale, 8);
    assert!(!lab.act(Act::Steer(1.0)), "the wheel is bench 3's");
    lab.act(Act::Overlay);
    assert_eq!(lab.overlay, Overlay::Reach);
}

#[test]
fn bench_three_turns_the_wheel_once_seated() {
    let mut lab = Lab::new();
    lab.act(Act::Bench(3));
    lab.build();
    lab.act(Act::Steer(Lab::STEER));
    let asked = lab.site.drivers().next().map(|d| d.steer);
    assert_eq!(asked, Some(Lab::STEER));
    assert!(lab.act(Act::Bench(4)) && !lab.wet);
    lab.build();
    assert!(lab.act(Act::Wet) && lab.wet);
}
