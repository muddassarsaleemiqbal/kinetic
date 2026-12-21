//! The light helicopter against published figures: hover power in and out of ground effect, the vortex ring entered and
//! left, and AERO-08.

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
