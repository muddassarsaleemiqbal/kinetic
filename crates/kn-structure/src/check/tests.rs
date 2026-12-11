use kn_units::Newtons;

use super::{SIXTY_HERTZ, Watch};

/// Under a steady load a group is checked on its first step and every fourth after; a load that jumps past a
/// quarter above the last check's is checked on the step it comes, the next check four steps after it, and a smaller
/// rise waits for the next check.
#[test]
fn a_group_is_checked_every_fourth_step_and_at_once_on_a_jump() {
    let s = SIXTY_HERTZ;
    let mut w = Watch::default();
    let mut checked = Vec::new();
    for step in 0..12 {
        let peak = Newtons::new(match step {
            5 => 1_240.0, // 24 % up: waits
            6 => 9_000.0, // an impact: at once
            _ => 1_000.0,
        });
        if s.due(&w, step, peak) {
            w.checked(step, peak);
            checked.push(step);
        }
    }
    assert_eq!(checked, [0, 4, 6, 10]);
}
