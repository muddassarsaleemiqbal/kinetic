use super::*;

/// Runs `s` and hands each hundredth of a second after it has settled.
fn read(s: Setting) -> (Corner, Vec<(Reading, Stand)>) {
    let mut c = Corner::new(s).unwrap();
    let mut out = Vec::new();
    let mut n = 0;
    while !c.step() {
        n += 1;
        if n % 24 == 0 && c.reading().time > SETTLES {
            out.push((c.reading(), c.by_links().unwrap()));
        }
    }
    assert_eq!(c.world().faults(), 0);
    (c, out)
}

/// The reading at the end of the first quarter, where the push is greatest one way, and at the middle of the test, where a brake's is.
fn at(out: &[(Reading, Stand)], share: f64) -> Reading {
    out.iter().map(|(r, _)| *r).find(|r| r.time > SETTLES + share * TAKES).unwrap()
}

/// The arms' lines in front view meet 1.225 m past the vehicle's middle and 0.4235 m over the ground: the wheel swings on 2.025 m, so it
/// leans 0.494 rad/m, and its foot goes out 0.2092 m a metre. Level axes carry it neither ahead nor back.
#[test]
fn its_bodies_go_where_its_links_say() {
    let plain = Setting::default();
    let [ahead, aside] = plain.links().slopes().unwrap();
    assert!(ahead.abs() < 1e-3 && (aside / 0.2092 - 1.0).abs() < 1e-3, "{ahead} {aside}");
    let lean = |up: f64| plain.links().at(up, 0.0).unwrap().camber;
    assert!(((lean(-1e-3) - lean(1e-3)) / 2e-3 * 2.025 - 1.0).abs() < 1e-3);
    for (push, raised, tilt, steers) in [
        (Push::Bounce, 0.0, 0.0, 0.0..0.05),
        (Push::Bounce, 0.03, 0.14, 1.5..2.2),
        (Push::Steer, 0.0, 0.0, 19.0..22.0),
        (Push::Side, 0.0, 0.14, 0.0..0.1),
    ] {
        let (_, out) = read(Setting { push, raised, tilt, ..plain });
        for (r, l) in &out {
            let off = [r.stand.camber - l.camber, r.stand.toe - l.toe].map(|a| a.to_degrees().abs());
            assert!(off[0].max(off[1]) < 0.01, "{push:?} {r:?} {l:?}");
            assert!((0..2).all(|k| (r.stand.foot[k] - l.foot[k]).abs() < 1e-4), "{push:?} {r:?} {l:?}");
        }
        let most = out.iter().map(|(r, _)| r.stand.toe.to_degrees()).fold(0.0, f64::max);
        assert!(steers.contains(&most), "{push:?}: {most}");
    }
}

/// A brake's 5 kN with 0.117 of it off the spring lift the wheel's side of the frame by what 585 N do to a wheel rate of 34.7 kN/m, 17 mm; with level axes, by nothing.
#[test]
fn a_tilted_arm_holds_the_nose_up() {
    let up = |tilt: f64| {
        let (c, out) = read(Setting { push: Push::Brake, tilt, ..Setting::default() });
        (c.links().slopes().unwrap()[0], at(&out, 0.5).stand.up)
    };
    let ((_, level), (share, tilted)) = (up(0.0), up(0.14));
    println!("{share:.4}: {:.2} mm, level {:.3}", 1e3 * tilted, 1e3 * level);
    assert!(level.abs() < 1e-4 && (-tilted / (BACK * share / 34.7e3) - 1.0).abs() < 0.08);
}

/// 4 kN aside at the foot pull the lower ball out with 7.6 kN and push the upper in with 3.6, on two bushes of 12 kN/mm each: 0.246 mm out at the rod's
/// height, 0.14 m ahead of it, 0.10° out. A torn bush lets the arm swing back under a brake, and the wheel darts in by over a degree.
#[test]
fn soft_and_torn_bushes_steer_the_wheel() {
    let toe = |push: Push, bushes: Bushes| {
        let (c, out) = read(Setting { push, bushes, ..Setting::default() });
        let share = if push == Push::Side { 0.25 } else { 0.5 };
        let (now, was) = (at(&out, share), out.first().unwrap().0);
        let links = c.links().at(now.stand.up, now.rack).unwrap();
        (now.stand.toe - was.stand.toe - links.toe).to_degrees()
    };
    let (rubber, torn) = (toe(Push::Side, Bushes::Rubber), toe(Push::Brake, Bushes::Torn));
    println!("rubber {rubber:.3}°, torn {torn:.3}°");
    assert!((rubber / -0.10 - 1.0).abs() < 0.15 && torn > 1.0, "{rubber} {torn}");
    assert!(toe(Push::Brake, Bushes::Rubber).abs() < 0.1);
}
