//! AW5's landing, alone in the air.

use kn_math::DVec3;

use super::super::pilot::STANDS;
use super::super::ridge::{Ridge, WIND};
use super::super::rounds::Rounds;
use super::{Airfield, Scene};

/// It comes down its 3° approach into the wind, flares, touches its mains first and gently, and stops on its brakes on its wheels.
#[test]
fn it_flares_touches_down_and_stops() {
    let mut scene = Scene::new(None);
    let ridge = Ridge { origin: DVec3::ZERO, wind: DVec3::X * WIND };
    let mut at = DVec3::ZERO;
    let craft = Airfield::put(scene.world_mut(), 3, &mut at, &ridge).unwrap();
    let body = craft.body();
    scene.add(Box::new(Airfield { craft: vec![craft], ridge, near: Vec::new(), rounds: Rounds::new(1) }));
    let (mut touched, mut bounced) = (None, 0.0_f64);
    let mut before = 0.0;
    for step in 0..30 * 240 {
        let _ = scene.step();
        let (pose, (v, _)) = (scene.world().pose(body).unwrap(), scene.world().velocity(body).unwrap());
        let wheels = pose.position.y - ridge.ground(pose.position.x) - STANDS;
        let nose = (pose.rotation * DVec3::X).y;
        if wheels < 0.0 && touched.is_none() {
            touched = Some((f64::from(step) / 240.0, before, nose, v.x));
        }
        if touched.is_some() {
            bounced = bounced.max(wheels);
        }
        if step % 120 == 0 {
            println!(
                "{:.1} s: {:.1} m, wheels {wheels:.2} m, v {v:.2}, nose {nose:.3}",
                f64::from(step) / 240.0,
                pose.position.x
            );
        }
        before = v.y;
    }
    let (pose, (v, _)) = (scene.world().pose(body).unwrap(), scene.world().velocity(body).unwrap());
    let (at, sink, nose, _) = touched.unwrap();
    println!(
        "touched at {at:.2} s, sinking {sink:.2} m/s, nose {nose:.3}, bounced {bounced:.2} m, stopped at {:.0} m",
        pose.position.x
    );
    assert!(sink > -1.5 && nose > 0.0 && bounced < 0.5, "sinking {sink} m/s, nose {nose}, bounced {bounced} m");
    assert!(v.length() < 0.1 && (pose.rotation * DVec3::Y).y > 0.99, "{v}");
}
