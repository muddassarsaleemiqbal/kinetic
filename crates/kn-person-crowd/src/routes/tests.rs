//! Routes by arc length, and schedules in closed form against a stepped walk.

use kn_math::DVec3;

use super::{Route, Schedule};

fn ell() -> Route {
    Route::new(&[DVec3::ZERO, DVec3::new(30.0, 5.0, 0.0), DVec3::new(30.0, 0.0, 40.0)])
        .unwrap_or_else(|| unreachable!())
}

/// An L of 30 m then 40 m: 70 m long; at 45 m the point is 15 m up the second leg, heading +z.
#[test]
fn arc_length() {
    let r = ell();
    assert!((r.length() - 70.0).abs() < 1e-12);
    let (p, t) = r.at(45.0);
    assert!((p - DVec3::new(30.0, 0.0, 15.0)).length() < 1e-12 && (t - DVec3::Z).length() < 1e-12);
    assert!(
        (r.at(-5.0).0 - DVec3::ZERO).length() < 1e-12 && (r.at(99.0).0 - DVec3::new(30.0, 0.0, 40.0)).length() < 1e-12
    );
    assert!(Route::new(&[DVec3::ZERO, DVec3::ZERO]).is_none());
}

/// The closed-form arc length matches the route walked in 0.01 s steps at the schedule's rate, and the closed-form
/// walking time matches the steps' count of moving time, over three days of cycles.
#[test]
fn schedule_closed_form() {
    let s = Schedule { speed: 1.25, away: 40.0, period: 200.0, offset: 33.0 };
    let length = 70.0;
    let h = 0.01;
    let mut walked = 0.0;
    let mut pos = s.at(0.0, length).s;
    for i in 0..60_000_u32 {
        let t = f64::from(i) * h;
        let m = s.at(t, length);
        assert!((pos - m.s).abs() < 1e-6, "{t}: {pos} {}", m.s);
        if m.rate != 0.0 {
            walked += h;
        }
        pos += m.rate * h;
        // A dwell resets the stepped walk onto the end it waits at.
        let next = s.at(t + h, length);
        if next.rate == 0.0 || (next.rate != m.rate) {
            pos = next.s;
        }
    }
    let closed = s.walking_between(0.0, 600.0, length);
    assert!((closed - walked).abs() < 0.05, "{closed} {walked}");
    assert!((s.walking_between(0.0, 200.0, length) - 2.0 * 56.0).abs() < 1e-9);
}
