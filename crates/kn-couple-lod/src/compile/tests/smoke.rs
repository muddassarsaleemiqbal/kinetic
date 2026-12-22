//! A far diesel's smoke against its own cylinders' (`lod-systems.md` §4.1's channel, LOD-17's soot).

use kn_engine::engine::{Engine, Inputs};
use kn_lod_systems::Puff;
use kn_units::{KilogramsPerSecond, NewtonMeters, RadiansPerSecond, Seconds};

use super::{DT, four_five, rpm};
use crate::{EngineSweep, engine_map, engine_smoke};

/// MECH-05's engine with its pump turned up, so that nothing holds its fuel back for smoke, at 1,500 rpm: idling along at a
/// fifth of its rack for six seconds and then thrown open. Settled, the far one's soot is the near one's to 15 %, light and
/// loaded; thrown open, both puff while the turbocharger comes up, the far one's puff as much soot as the near one's to a third.
#[test]
fn a_far_diesel_puffs_as_its_own_engine_does() {
    let mut spec = four_five();
    spec.injection.smoke_lambda = 0.9;
    let sweep = EngineSweep {
        speeds: (RadiansPerSecond::new(rpm(800.0)), RadiansPerSecond::new(rpm(2_400.0))),
        at: 6,
        racks: 11,
        loads: 11,
        hold: (3.0, 1.0),
    };
    let map = engine_map(&spec, &sweep).unwrap();
    let smoke = engine_smoke(&spec, &sweep, &map).unwrap();
    let w = rpm(1_500.0);
    let mut near = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut far = Puff::default();
    let mut angle = 0.0;
    // The near engine's settled torque at each rack, and the soot of each: light, over the puff and settled again.
    let mut run = |rack: f64, seconds: f64, torque: Option<f64>| {
        let (mut t, mut soot, mut mean, mut most) = (0.0, [0.0; 2], 0.0, [0.0_f64; 2]);
        let (mut smooth, mut fuel) = (0.0, near.books.fuel);
        while t < seconds {
            let out = near.step(&Inputs::warm(angle, w, DT, rack));
            angle += w * DT;
            mean += (out.torque - out.damping * w) * DT / seconds;
            smooth += (out.emissions.soot - smooth) * DT / 0.16;
            soot[0] += out.emissions.soot * DT;
            if let Some(torque) = torque {
                let (at, torque) = (RadiansPerSecond::new(w), NewtonMeters::new(torque));
                far = far.after(&smoke, &map, (at, torque), (map.fuel(at, torque), Seconds::new(DT)));
                soot[1] += far.soot.value() * DT;
            }
            most = [most[0].max(smooth), most[1].max(far.soot.value())];
            t += DT;
        }
        fuel = (near.books.fuel - fuel) / seconds;
        (mean, soot, most, fuel)
    };
    run(0.2, 5.0, None);
    let (light, ..) = run(0.2, 1.0, None);
    let (_, idle, ..) = run(0.2, 4.0, Some(light));
    // What it settles at with its rack open, on a twin's word: its map's most.
    let full = map.most(RadiansPerSecond::new(w)).value();
    let (_, puff, most, _) = run(1.0, 3.0, Some(full));
    run(1.0, 3.0, Some(full));
    let (gave, settled, _, fuel) = run(1.0, 2.0, Some(full));
    let mg = |s: [f64; 2]| s.map(|s| s * 1e6);
    println!(
        "{light:.0} then {gave:.0} N·m ({full:.0} mapped, {:.2} g/s of fuel); soot near and far: light {:?} mg in 4 s, thrown \
         open {:?} in 3 s ({:?} mg/s at most), settled {:?} in 2 s",
        fuel * 1e3,
        mg(idle),
        mg(puff),
        mg(most),
        mg(settled)
    );
    assert!((idle[1] / idle[0] - 1.0).abs() < 0.15 && (settled[1] / settled[0] - 1.0).abs() < 0.15);
    assert!((puff[1] / puff[0] - 1.0).abs() < 0.33);
    assert!(most[0] > 3.0 * settled[0] / 2.0 && most[1] > 3.0 * settled[1] / 2.0);
    // Nothing for a petrol engine to smoke with.
    assert!(
        far.after(
            &smoke,
            &map,
            (RadiansPerSecond::new(w), NewtonMeters::new(0.0)),
            (KilogramsPerSecond::new(0.0), Seconds::new(DT))
        )
        .soot
        .value()
            == 0.0
    );
}
