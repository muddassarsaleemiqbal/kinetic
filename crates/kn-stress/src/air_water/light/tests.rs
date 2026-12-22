//! The light helicopter against published figures: hover power in and out of ground effect, the vortex ring entered and
//! left, and AERO-08.

use kn_math::DVec3;

use super::{LightHelicopter, NOMINAL, Phase, Reading, SPEED};

/// Flies `craft` for `seconds` and returns the mean of what `read` takes from the last `mean` of them.
fn fly(craft: &mut LightHelicopter, seconds: u32, mean: u32, read: impl Fn(&Reading) -> f64) -> f64 {
    let (steps, tail) = (seconds * 240, mean * 240);
    let mut sum = 0.0;
    for step in 0..steps {
        let now = craft.step().unwrap();
        if step >= steps - tail {
            sum += read(&now);
        }
    }
    sum / f64::from(tail)
}

/// A hover out of ground effect takes 66–78 kW at the main rotor (AERO-04's band), and one with the hub 0.94 `R` up
/// takes less: the induced power falls by Cheeseman and Bennett's `1 − (R / 4z)²` = 0.93, so the whole by 3–8 % with
/// about two thirds of it induced.
#[test]
fn a_hover_near_the_ground_takes_less_power() {
    let hover = |height: f64| {
        let mut craft = LightHelicopter::new(height, 0.0).unwrap();
        let power = fly(&mut craft, 30, 5, |r| r.power);
        let now = craft.reading().unwrap();
        assert!((now.height - height).abs() < 0.2 && now.speed.abs() < 0.5, "drifts: {now:?}");
        power
    };
    let (high, low) = (hover(60.0), hover(1.0));
    assert!((66e3..78e3).contains(&high), "{high} W out of ground effect");
    let saved = 1.0 - low / high;
    assert!((0.03..0.08).contains(&saved), "saves {saved}");
}

/// The vortex ring state entered and left (plan 1.22): sinking straight down at 7 m/s, about the rotor's hover inflow
/// (7.3 m/s), it sits deep in its own wake; flying ahead at a third of the cruise speed blows the ring clear, and the helicopter climbs again.
#[test]
fn it_sinks_into_its_own_wake_and_flies_out() {
    let mut craft = LightHelicopter::new(300.0, 0.0).unwrap();
    let _ = fly(&mut craft, 10, 1, |r| r.power);
    craft.pilot.sink(7.0);
    let ring = fly(&mut craft, 15, 3, |r| r.ring);
    let now = craft.reading().unwrap();
    assert!(ring > 0.5 && now.climb < -5.0, "ring {ring}, {now:?}");
    craft.pilot.hold(now.height, 12.0);
    let ring = fly(&mut craft, 12, 3, |r| r.ring);
    let after = craft.reading().unwrap();
    assert!(ring < 0.01 && after.speed > 10.0 && after.climb > 0.0, "ring {ring}, {after:?}");
}

/// AERO-08: 20 s of cruise to settle, then the engine cut at 150 m. The freewheel lets the engine fall behind the rotor;
/// from 6 s after the cut to the flare the glide is steady at 60–65 kt, sinking at 7.5–10.5 m/s with the rotor at
/// 90–110 % of nominal; and the flare at 15 m and the collective put the skids down at under 2 m/s.
#[test]
fn aero_08_an_engine_failure_glides_and_flares() {
    let mut craft = LightHelicopter::new(150.0, SPEED).unwrap();
    let height = fly(&mut craft, 20, 1, |r| r.height);
    let cruise = craft.reading().unwrap();
    assert!((height - 150.0).abs() < 2.0 && (cruise.engine - cruise.rotor).abs() < 1e-3, "cruise {cruise:?}");
    craft.pilot.cut();
    let (mut sinks, mut last, mut most) = (Vec::new(), cruise, 0);
    for step in 0..60 * 240 {
        let now = craft.step().unwrap();
        most = most.max(craft.world.substeps_last());
        if step > 6 * 240 && craft.pilot.phase() == Phase::Glide {
            assert!(now.engine < 0.9 * now.rotor, "the freewheel holds the engine: {now:?}");
            assert!((0.9..1.1).contains(&now.rotor), "rotor at {} rad/s", now.rotor * NOMINAL);
            assert!((30.9..33.4).contains(&now.speed), "{} m/s", now.speed);
            sinks.push(-now.climb);
        }
        assert!(now.rotor < 1.2, "the rotor overspeeds: {now:?}");
        last = now;
        if now.height <= 0.0 {
            break;
        }
    }
    let mean = sinks.iter().sum::<f64>() / f64::from(u32::try_from(sinks.len()).unwrap());
    assert!((7.5..10.5).contains(&mean), "sinks at {mean} m/s");
    assert!(last.height <= 0.0 && last.climb > -2.0, "touchdown {last:?}");
    assert_eq!(most, 1, "split to {most} substeps");
}

/// Hovering with its skids 2 m up, its wash (7.3 m/s through the disc, 10.6 m/s at most along the ground, §5.1) slides a
/// 1 kg box of 0.5 m that stands 4.6 m out straight away from it, and leaves a 40 kg one there. Clear of the ground its
/// fuselage hangs in its own slipstream, 9 m/s over its 2.9 m² roof: the rotor lifts the weight and 1 to 2 % more, the low
/// end of the few per cent a fuselage costs (Leishman 2006, §5.7), as a small rounded cabin's should be.
#[test]
fn its_wash_drives_what_is_loose_away_and_presses_on_its_own_fuselage() {
    let mut craft = LightHelicopter::new(2.0, 0.0).unwrap();
    let light = craft.stand(DVec3::splat(0.5), 1.0, (0.0, 4.6)).unwrap();
    let heavy = craft.stand(DVec3::splat(0.5), 40.0, (0.0, -4.6)).unwrap();
    let _ = fly(&mut craft, 6, 1, |r| r.power);
    let at = |id| craft.world.pose(id).unwrap().position;
    println!("light {:.2}, heavy {:.3}", at(light), at(heavy));
    assert!(at(light).z > 6.0 && (at(heavy) - DVec3::new(0.0, at(heavy).y, -4.6)).length() < 0.01);
    let mut craft = LightHelicopter::new(40.0, 0.0).unwrap();
    let mut thrust = 0.0;
    for i in 0..240 * 20 {
        craft.step().unwrap();
        if i >= 240 * 15 {
            thrust += craft.main.last().force.z / (240.0 * 5.0);
        }
    }
    let download = thrust / (620.0 * 9.806_65) - 1.0;
    println!("download {download:.4}");
    assert!((0.01..0.02).contains(&download), "{download}");
}

/// Ice on the blades (`air-water-aero.md` §2.6): in cruise through a cloud at −15 °C the iced sections' drag takes at least
/// a tenth more power within 50 s, a blade then throws ice before the other and the hub is pulled sideways by the
/// uneven rest (`m r Ω²`: 0.05 kg left 2 m out on one blade pulls 310 N at 55.5 rad/s), and with the heaters on the
/// blades come clean and the power is what it was.
#[test]
fn ice_costs_power_and_shakes_until_the_heaters_clear_it() {
    let mut craft = LightHelicopter::new(150.0, SPEED).unwrap();
    craft.enter_cloud();
    let clean = fly(&mut craft, 5, 1, |r| r.power);
    let iced = fly(&mut craft, 50, 5, |r| r.power);
    assert!(iced > 1.10 * clean, "{clean} W clean, {iced} W iced");
    let mut shaken = 0.0;
    for _ in 0..10 * 240 {
        craft.step().unwrap();
        shaken = f64::max(shaken, craft.main.last().force.truncate().length());
    }
    assert!(shaken > 300.0 && craft.cloud.as_ref().is_some_and(|c| c.thrown > 0.1), "{shaken} N");
    if let Some(cloud) = &mut craft.cloud {
        cloud.heated = true;
    }
    let after = fly(&mut craft, 25, 5, |r| r.power);
    let left = craft.main.state.ice(&craft.main.rotor).value();
    assert!(left == 0.0 && (after / clean - 1.0).abs() < 0.03, "{left} kg left, {after} W of {clean} W");
}

/// With no boost, the pilot of a light helicopter holds the blades flat against their flattening: two blades of
/// `3 · 35 / 3.85² = 7.1` kg, `I_θ = 7.1 · 0.18² / 12 = 0.0191` kg·m², at 55.5 rad/s and the hover's 9° or so of
/// collective ask for `2 I_θ Ω² sin θ cos θ` = 19 N·m, 21 N in a hand that moves 0.9 m a radian.
#[test]
fn its_pilot_holds_the_blades_against_their_flattening() {
    let mut craft = LightHelicopter::new(30.0, 0.0).unwrap();
    let mut hand = 0.0;
    for step in 0..20 * 240 {
        craft.step().unwrap();
        if step >= 15 * 240 {
            hand += craft.run.hands()[0].value() / (5.0 * 240.0);
        }
    }
    let pitch = craft.run.controls().collective.value();
    println!("{hand:.1} N at {:.1} degrees, stick {:.1} N", pitch.to_degrees(), craft.run.hands()[1].value());
    assert!((15.0..30.0).contains(&hand), "{hand} N at {pitch} rad");
}
