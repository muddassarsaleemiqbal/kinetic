//! AERO-08's Gate.

use super::{Autorotation, NOMINAL, Phase};

/// The height the engine stops at, m, of the skids above the ground.
const HEIGHT: f64 = 150.0;

/// AERO-08: 20 s of cruise to settle, then the engine cut at 150 m. The freewheel lets the engine fall behind the rotor;
/// from 6 s after the cut to the flare the glide is steady at 60–65 kt, sinking at 7.5–10.5 m/s with the rotor at
/// 90–110 % of nominal; and the flare at 15 m and the collective put the skids down at under 2 m/s.
#[test]
fn aero_08_an_engine_failure_glides_and_flares() {
    let mut craft = Autorotation::new(HEIGHT).unwrap();
    for _ in 0..20 * 240 {
        craft.step().unwrap();
    }
    let cruise = craft.reading().unwrap();
    assert!((cruise.height - HEIGHT).abs() < 2.0 && (cruise.engine - cruise.rotor).abs() < 1e-3, "cruise {cruise:?}");
    craft.pilot.cut();
    let (mut sinks, mut last, mut most) = (Vec::new(), cruise, 0);
    for step in 0..60 * 240 {
        let now = craft.step().unwrap();
        most = most.max(craft.world.substeps_last());
        if step > 6 * 240 && craft.pilot.phase == Phase::Glide {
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
