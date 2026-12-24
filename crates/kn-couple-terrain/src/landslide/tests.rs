use kn_physics::{BodyDesc, Material, Pose, Settings};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata};
use kn_units::{Pascals, PascalsPerMeter, Radians};

use super::*;

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// A hillside of loam that falls 30° along x from 20 m up at 2 m to the flat at 36 m, and the piece of it 12 m wide that slides.
fn hillside() -> (Terrain, Landslide) {
    let strata = Strata::new(&[(SoilKind::Loam, 100_000)]);
    let mut map = MacroMap::flat(0, strata);
    let mut tile = MacroTile::filled(MacroCell::default());
    for i in 0..128 {
        for j in 0..128 {
            let high =
                ((36.0 - 2.0 * f64::from(i32::try_from(i).unwrap())) * 30.0_f64.to_radians().tan()).clamp(0.0, 19.6);
            tile.cell_mut(i, j).unwrap().elevation_mm = format!("{:.0}", high * 1e3).parse().unwrap();
        }
    }
    map.set_tile(0, 0, tile);
    let hill = Hillside {
        slope: Radians::new(30.0_f64.to_radians()),
        deep: Meters::new(1.2),
        long: Meters::new(40.0),
        cohesion: Pascals::new(2_000.0),
        roots: Pascals::new(0.0),
        friction: Radians::new(33.0_f64.to_radians()),
        weight: PascalsPerMeter::new(18_000.0),
        lets: MetersPerSecond::new(5e-5),
        pores: 0.2,
        water: Meters::new(0.0),
    };
    let slides = |x: f64, z: f64| (8.0..26.0).contains(&x) && (14.0..26.0).contains(&z);
    (Terrain::new(map), Landslide::new(9, (Meters::new(2.0), Meters::new(2.0)), [180, 76], hill, slides))
}

/// Rain for days brings it down: 259 m³ leave a hollow, run out over the flat and lie there, every tick of it; and a hut in its way is carried along.
#[test]
fn it_comes_down_lies_on_the_flat_and_carries_a_hut() {
    let (mut terrain, mut slide) = hillside();
    let mut world = World::new(Settings::default());
    let hut = Shape::cuboid(DVec3::new(2.4, 2.4, 4.0));
    let floor = Shape::cuboid(DVec3::new(120.0, 1.0, 80.0));
    let _ = world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::new(100.0, -0.5, 20.0))));
    let light = Material { density: KilogramsPerCubicMeter::new(120.0), ..Material::WOOD };
    let hut = world.add_body(&BodyDesc::dynamic(hut, light, Pose::at(DVec3::new(44.0, 1.21, 20.0)))).unwrap();
    let calm = Weather::default();
    let mut hours = 0;
    while slide.hill.unwrap().holds() >= 1.0 {
        assert!(slide.commits(terrain.world()).is_empty() && hours < 400);
        slide.rains(MetersPerSecond::new(0.05 / 86_400.0), Seconds::new(3_600.0));
        hours += 1;
    }
    let (mut time, mut reached, mut most) = (0.0, 0.0_f64, 0.0_f64);
    while slide.going() != Going::Lies && time < 90.0 {
        slide.step(DT);
        most = most.max(slide.push(&mut world, hut).x);
        world.step();
        let commits = slide.commits(terrain.world());
        let _ = terrain.step(commits, &calm, DT);
        for (id, mut soil) in terrain.take_cut() {
            assert!(slide.fill(id, &mut soil));
        }
        if let Some(flow) = slide.flow() {
            let far = (0..180).rfind(|i| flow.depth(*i, 36).value() > 0.05).unwrap_or(0);
            reached = reached.max(slide.middle(far, 36)[0]);
        }
        time += DT.value();
    }
    let on = world.pose(hut).unwrap().position;
    let (dug, lies) = (terrain.world().dug().unwrap(), terrain.world().total());
    let deep = |x: f64| terrain.world().loose_deep(CellPos::under(Meters::new(x), Meters::new(20.0))).value();
    println!(
        "down after {hours} h, still after {time:.1} s, out to {reached:.1} m; {:.0} t dug; {:.0} kN on the hut, now at {on:.1}; {:.2} m deep at 40, {:.2} at 48",
        dug.mass().value() / 1e3,
        most / 1e3,
        deep(40.0),
        deep(48.0)
    );
    assert!(slide.going() == Going::Lies && slide.carried().total() == 0);
    assert_eq!(dug.all(), lies.all());
    assert!((300e3..600e3).contains(&dug.mass().value()));
    assert!(reached > 44.0 && deep(40.0) > 0.2 && on.x > 46.0, "{reached} {on}");
}

/// What is drawn of it neither jumps nor comes and goes in sight: from one picture to the next a slab's top moves no further than the flow could take it, and one that is
/// new or gone was under the ground's face.
#[test]
fn its_slabs_come_out_of_the_ground_and_go_back_into_it() {
    let (mut terrain, mut slide) = hillside();
    slide.release();
    let calm = Weather::default();
    let mut last: std::collections::BTreeMap<usize, DVec3> = std::collections::BTreeMap::new();
    let (mut most, mut seen) = (0.0_f64, 0);
    for frame in 0..60 * 12 {
        for _ in 0..4 {
            slide.step(DT);
            let commits = slide.commits(terrain.world());
            let _ = terrain.step(commits, &calm, DT);
            for (id, mut soil) in terrain.take_cut() {
                assert!(slide.fill(id, &mut soil));
            }
        }
        let tops: std::collections::BTreeMap<usize, DVec3> =
            slide.slabs().into_iter().map(|(n, at, size)| (n, at.transform_point(DVec3::Y * (0.5 * size.y)))).collect();
        let face = |p: DVec3| {
            let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
            f64_of(terrain.world().solid_units(cell)) * UNIT.value()
        };
        for (n, top) in &tops {
            match last.get(n) {
                Some(was) => most = most.max((*top - *was).length()),
                None if frame > 20 => assert!(top.y < face(*top) + 0.03, "frame {frame}: slab {n} came at {top:.2}"),
                None => {}
            }
        }
        for (n, was) in last.iter().filter(|(n, _)| !tops.contains_key(n)) {
            assert!(was.y < face(*was) + 0.03, "frame {frame}: slab {n} went at {was:.2}");
        }
        seen = seen.max(tops.len());
        last = tops;
    }
    println!("{seen} slabs at the most, one moved {most:.3} m in a frame");
    assert!(seen > 200 && most < 0.25);
}
