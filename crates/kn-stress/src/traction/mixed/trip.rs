//! A pickup slid sideways into a kerb: it trips over it where its speed is past what its weight can take back, and slides on
//! upright where there is no kerb (`tyres.md` §5.1, `docs/decisions.md` §747).

use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_world::{CellPos, GRAVITY, MacroMap, Strata};
use kn_units::Seconds;

use super::vehicle::{BODY, MAKE, TRACK};
use crate::traction::rolling::{Rolling, standing};

/// Between the tyres' sides and the kerb as it is let go, m, and the kerb's height, 40 µm units: 15 cm.
const GAP: f64 = 0.1;
const KERB: i32 = 3_750;

/// Paving with a kerb's upstand from `kerb` on toward +z.
fn paving(kerb: Option<f64>) -> Terrain {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
    let mut commits = Vec::new();
    for x in -40_i32..40 {
        for z in -24_i32..80 {
            let up = kerb.is_some_and(|k| (f64::from(z) + 0.5) * 0.125 > k);
            let cell = CellPos::new(i64::from(x), i64::from(z));
            let sub = u32::try_from(commits.len()).unwrap();
            commits.push(Commit { body: 0, sub, edit: Edit::Bank { cell, units: if up { KERB } else { 0 } } });
        }
    }
    let _ = terrain.step(commits, &Weather::default(), Seconds::new(1.0 / 240.0));
    terrain
}

/// The furthest the pickup leans, degrees, thrown sideways at `speed`, and how high its middle stood as it was.
fn thrown(speed: f64, kerbed: bool) -> (f64, f64) {
    let side = TRACK + 0.5 * MAKE.tyre().unwrap().width.value();
    // On a cell's border.
    let kerb = libm::ceil((side + GAP) / 0.125) * 0.125;
    let mut terrain = paving(kerbed.then_some(kerb));
    let mut world = World::new(Settings::default());
    let dt = world.settings().step.value();
    let pose = standing((0.0, kerb - side - GAP), MAKE.height().unwrap(), 0.0);
    let mut rig = Rolling::new(&mut world, 1, &MAKE, (pose, 0.0)).unwrap();
    rig.brake(MAKE.mass, 10.0);
    let mut step = |world: &mut World, rig: &mut Rolling| {
        rig.steer(world, &MAKE, 0.0).unwrap();
        rig.prepare(world, terrain.world());
        world.step();
        let mut out = Vec::new();
        rig.commits(world, terrain.world(), &mut out);
        let _ = terrain.step(out, &Weather::default(), Seconds::new(dt));
    };
    for _ in 0..480 {
        step(&mut world, &mut rig);
    }
    let at = world.pose(rig.body).unwrap();
    world.launch(rig.body, at, (DVec3::Z * speed, DVec3::ZERO), &[]).unwrap();
    let mut most = 0.0_f64;
    for _ in 0..480 {
        step(&mut world, &mut rig);
        let up = world.pose(rig.body).unwrap().rotation * DVec3::Y;
        most = most.max(up.y.clamp(-1.0, 1.0).acos().to_degrees());
        if most > 80.0 {
            break;
        }
    }
    (most, at.position.y)
}

#[test]
fn a_kerb_trips_a_pickup_sliding_into_it() {
    let (free, height) = thrown(7.0, false);
    // By hand, a block turning about its tyres' edge: `½ I ω² = m g (R − h)` with `I ω = m v h` as it is caught.
    let half = TRACK + 0.5 * MAKE.tyre().unwrap().width.value();
    let reach = libm::hypot(half, height);
    let inertia = (BODY.y * BODY.y + BODY.z * BODY.z) / 12.0 + reach * reach;
    let least = libm::sqrt(2.0 * GRAVITY * inertia * (reach - height)) / height;
    // Its springs and tyres take some of the catch and lean it out, which move the least speed little either way.
    let (under, over) = (thrown(0.8 * least, true).0, thrown(1.2 * least, true).0);
    println!(
        "7 m/s with no kerb leans {free:.1} deg; hand's least {least:.2} m/s; {under:.1} deg under, {over:.1} over"
    );
    assert!(free < 20.0, "with no kerb it leans {free}");
    assert!(under < 40.0, "at 0.8 of the hand's least speed it leans {under}");
    assert!(over > 80.0, "at 1.2 of the hand's least speed it leans only {over}");
}
