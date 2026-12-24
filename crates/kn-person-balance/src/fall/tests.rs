use super::*;

const RATE: u32 = 240;

fn standing() -> Sense {
    Sense { touching: true, height: 1.0, captured: true, ..Sense::default() }
}

/// Runs `n` steps of `sense`, returning the last mode.
fn run(f: &mut Fall, sense: &Sense, n: u32) -> Mode {
    let mut last = f.step(sense);
    for _ in 1..n {
        last = f.step(sense);
    }
    last
}

/// §4.1: the capture point's escape fells only once it has lasted past 80 ms (20 steps at 240 Hz); a shorter one
/// does not.
#[test]
fn escape_needs_80_ms() {
    let mut f = Fall::new(RATE);
    let out = Sense { escape: 0.8, ..standing() };
    assert_eq!(run(&mut f, &out, 20).state, State::Standing);
    assert_eq!(run(&mut f, &standing(), 1).state, State::Standing);
    assert_eq!(run(&mut f, &out, 20).state, State::Standing);
    let m = run(&mut f, &out, 1);
    assert_eq!(m.state, State::Falling);
    // §4.2: braced, not limp.
    assert!((0.10..=0.20).contains(&m.stiffness) && (m.damping_ratio - 0.7).abs() < 1e-12);
}

/// §4.1: a knock past 2.2 m/s or a spin past 5 rad/s fells at once; below them nothing happens.
#[test]
fn knocks() {
    for (knock, spin, fells) in [(2.1, 0.0, false), (2.3, 0.0, true), (0.0, 4.9, false), (0.0, 5.1, true)] {
        let mut f = Fall::new(RATE);
        let m = f.step(&Sense { knock, spin, ..standing() });
        assert_eq!(m.state == State::Falling, fells, "{knock} {spin}");
    }
}

/// §4.1: a drop goes airborne; the legs absorb up to 3.8 m/s stiff and 6.5 m/s with a crouch roll, then stand after
/// the landing; faster falls.
#[test]
fn drops_and_landings() {
    for (speed, crouched, want) in [
        (3.7, false, State::Landing),
        (3.9, false, State::Falling),
        (6.4, true, State::Landing),
        (6.6, true, State::Falling),
    ] {
        let mut f = Fall::new(RATE);
        let air = Sense { touching: false, drop: 1.3, down_speed: 5.0, ..standing() };
        assert_eq!(f.step(&air).state, State::Airborne);
        assert_eq!(run(&mut f, &air, 10).state, State::Airborne);
        let land = Sense { impact_speed: speed, crouched, ..standing() };
        assert_eq!(f.step(&land).state, want, "{speed}");
        if want == State::Landing {
            // 300 ms of knee bend (72 steps), then standing.
            assert_eq!(run(&mut f, &land, 71).state, State::Landing);
            assert_eq!(f.step(&land).state, State::Standing);
        }
    }
}

/// §4.2 and §4.4: a fall settles once still for 0.35 s (84 steps); face up, the person rolls, pushes up and rises in
/// stages no shorter than §4.4's, and stands again at 85 % height with the capture point held.
#[test]
fn settle_and_get_up() {
    let mut f = Fall::new(RATE);
    f.step(&Sense { knock: 3.0, ..standing() });
    let moving = Sense { kinetic: 1.0, facing_up: 0.9, height: 0.15, ..Sense::default() };
    let still = Sense { kinetic: 0.1, ..moving };
    run(&mut f, &moving, 50);
    assert_eq!(run(&mut f, &still, 83).state, State::Falling);
    assert_eq!(f.step(&moving).state, State::Falling, "a twitch restarts the count");
    assert_eq!(run(&mut f, &still, 84).state, State::Lying { supine: true });
    assert_eq!(f.step(&still).state, State::GettingUp(Stage::Roll));
    // The roll ends no sooner than 0.4 s (96 steps), once face down.
    let prone = Sense { facing_up: -0.9, ..still };
    assert_eq!(run(&mut f, &prone, 95).state, State::GettingUp(Stage::Roll));
    assert_eq!(f.step(&prone).state, State::GettingUp(Stage::PushUp));
    // A load on the back keeps them down until it is off.
    let mut under = f.clone();
    let held = Sense { held_down: true, ..prone };
    assert_eq!(run(&mut under, &held, 2_400).state, State::Lying { supine: false });
    assert_eq!(under.step(&prone).state, State::GettingUp(Stage::PushUp));
    let fours = Sense { height: 0.45, ..prone };
    assert_eq!(run(&mut f, &fours, 119).state, State::GettingUp(Stage::PushUp));
    assert_eq!(f.step(&fours).state, State::GettingUp(Stage::Rise));
    let up = Sense { height: 0.9, captured: true, ..fours };
    assert_eq!(run(&mut f, &up, 143).state, State::GettingUp(Stage::Rise));
    let m = f.step(&up);
    assert_eq!((m.state, m.stiffness), (State::Standing, 1.0));
}

/// A body that falls but comes to rest still at its standing height on its feet, the capture point held (a stiff
/// landing, `docs/decisions.md` §404), stands again rather than lying; one still lower down lies.
#[test]
fn still_but_standing_is_not_lying() {
    let mut f = Fall::new(RATE);
    f.step(&Sense { knock: 3.0, ..standing() });
    let up = Sense { kinetic: 0.1, ..standing() };
    assert_eq!(run(&mut f, &up, 83).state, State::Falling);
    assert_eq!(f.step(&up).state, State::Standing);
    let mut f = Fall::new(RATE);
    f.step(&Sense { knock: 3.0, ..standing() });
    let low = Sense { height: 0.8, ..up };
    assert_eq!(run(&mut f, &low, 84).state, State::Lying { supine: false });
}

/// Face down, the roll is skipped; a stage that runs its longest without its goal starts again.
#[test]
fn prone_and_retries() {
    let mut f = Fall::new(RATE);
    f.step(&Sense { knock: 3.0, ..standing() });
    let prone = Sense { kinetic: 0.0, facing_up: -0.9, height: 0.15, ..Sense::default() };
    run(&mut f, &prone, 84);
    assert_eq!(f.step(&prone).state, State::GettingUp(Stage::PushUp));
    // 0.7 s (168 steps) with no rise: the push-up starts over.
    let m = run(&mut f, &prone, 168);
    assert_eq!(m.state, State::GettingUp(Stage::PushUp));
    assert!(!m.stuck);
}

/// §4.4: pinned, with no upward progress for 3 s (720 steps), the person asks to be helped clear; a rise clears it.
#[test]
fn stuck_guard() {
    let mut f = Fall::new(RATE);
    f.step(&Sense { knock: 3.0, ..standing() });
    let pinned = Sense { kinetic: 0.0, facing_up: -0.9, height: 0.15, ..Sense::default() };
    run(&mut f, &pinned, 85);
    assert!(!run(&mut f, &pinned, 719).stuck);
    assert!(run(&mut f, &pinned, 1).stuck);
    assert!(!f.step(&Sense { height: 0.3, ..pinned }).stuck);
}

/// Wedged part of the way up a rise, they let themselves down after 3 s; one who stands and only sways does not (§1309).
#[test]
fn a_wedged_rise_is_begun_anew() {
    for (height, state) in [(0.45, State::Falling), (0.9, State::GettingUp(Stage::Rise))] {
        let mut f = Fall::new(RATE);
        f.step(&Sense { knock: 3.0, ..standing() });
        run(&mut f, &Sense { kinetic: 0.0, facing_up: -0.9, height: 0.15, ..Sense::default() }, 85);
        let halfway = Sense { height, captured: false, ..standing() };
        assert_eq!(run(&mut f, &halfway, 600).state, State::GettingUp(Stage::Rise));
        assert_eq!(run(&mut f, &halfway, 130).state, state);
    }
}

/// The same inputs give the same states at any step: durations are whole steps.
#[test]
fn durations_in_steps() {
    let mut a = Fall::new(960);
    let out = Sense { escape: 0.8, ..standing() };
    // 80 ms at 960 Hz is 77 steps: the fall comes on the 78th.
    assert_eq!(run(&mut a, &out, 77).state, State::Standing);
    assert_eq!(a.step(&out).state, State::Falling);
}

/// Out for a second, a person standing goes limp at once, lies as long as it lasts and then gets up; out for good they
/// lie until they are brought round.
#[test]
fn out_is_limp_until_it_is_over() {
    let mut f = Fall::new(RATE);
    f.fell(1_000);
    let lies = Sense { touching: true, height: 0.1, facing_up: 1.0, ..Sense::default() };
    let m = run(&mut f, &lies, 1);
    assert!(m.limp && m.state == State::Falling && m.stiffness < 0.05, "{m:?}");
    let m = run(&mut f, &lies, 238);
    assert!(m.limp && m.state == State::Lying { supine: true }, "{m:?}");
    let m = run(&mut f, &lies, 2);
    assert!(!m.limp && m.state == State::GettingUp(Stage::Roll), "{m:?}");
    f.fell(GOOD);
    assert!(run(&mut f, &lies, 100_000).limp);
    f.fell(0);
    assert_eq!(run(&mut f, &lies, 1).state, State::GettingUp(Stage::Roll));
}
