use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain_soil::SoilKind;
use kn_terrain_tool::RootWood;
use kn_terrain_world::{MacroMap, Strata, World as Ground};
use kn_units::{Meters, Radians};

use super::{Root, Rooted};
use crate::Bucket;

/// A lip 1 m wide, 0.3 m under clay, driven at 0.5 m/s with no more than `cap`, N.
struct Rig {
    ground: Ground,
    world: World,
    body: BodyId,
    bucket: Bucket,
    drive: ExternalRowId,
}

fn rig(cap: f64) -> Rig {
    let ground = Ground::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 50_000)])));
    let mut world = World::new(Settings::default());
    let start = DVec3::new(-0.25, -0.3, 0.5);
    let shape = Shape::cuboid(DVec3::new(0.5, 0.5, 1.0));
    let body = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).unwrap();
    let ends = [DVec3::new(0.25, 0.0, -0.5), DVec3::new(0.25, 0.0, 0.5)];
    let floor = (DVec3::new(0.0, -0.25, 0.0), Meters::new(0.5), Meters::new(1.0));
    let bucket = Bucket::new(&mut world, (body, 9), ends, Radians::new(60f64.to_radians()), floor).unwrap();
    let mut row = |force: DVec3, moment: DVec3, cap: f64, rate: f64| {
        let side = [RowSide::Body { body, force, point: start, moment }];
        world.add_external_row(&side, ExternalKind::Bounded { cap, slope: 0.0, rate }).unwrap()
    };
    let drive = row(DVec3::X, DVec3::ZERO, cap, 0.5);
    let _ = [DVec3::Y, DVec3::Z].map(|a| row(a, DVec3::ZERO, 1e9, 0.0));
    let _ = [DVec3::X, DVec3::Y, DVec3::Z].map(|a| row(DVec3::ZERO, a, 1e9, 0.0));
    Rig { ground, world, body, bucket, drive }
}

impl Rig {
    /// Drives it `steps` on through `roots`: where its lip was and what it was held with, each step.
    fn drive(&mut self, roots: &mut Rooted, steps: usize) -> Vec<[f64; 2]> {
        (0..steps)
            .map(|_| {
                roots.hold(&self.world, &self.ground, &mut self.bucket);
                assert!(self.bucket.prepare(&mut self.world, &self.ground));
                self.world.step();
                let lip = self.world.pose(self.body).unwrap().position.x + 0.25;
                [lip, self.bucket.cutter().draft(&self.world).value()]
            })
            .collect()
    }
}

/// An oak's root `width` across, 0.2 m down, over the way of the lip at `x`, turned by `turn` from square, ends 2 m either side.
fn over(x: f64, width: f64, turn: f64) -> Root {
    let way = DQuat::from_rotation_y(turn) * DVec3::Z * 2.0;
    let at = DVec3::new(x, -0.2, 0.5);
    Root { ends: [at - way, at + way], widths: [Meters::new(width); 2], wood: RootWood::BROADLEAF, cut: [false; 2] }
}

/// The clay's own draft is the same all the way (no cell is cut here). A root across it adds to it evenly from where the lip meets it to what the cable law gives, and
/// is gone: over the bucket's width, with a piece left either side.
#[test]
fn a_root_holds_the_lip_until_it_parts() {
    let mut roots = Rooted::new(vec![over(0.5, 0.03, 0.0)]);
    let way = rig(1e9).drive(&mut roots, 720);
    let bare = rig(1e9).drive(&mut Rooted::default(), 720);
    let more: Vec<[f64; 2]> = way.iter().zip(&bare).map(|(a, b)| [a[0], a[1] - b[1]]).collect();
    let (count, most) = roots.parted();
    let peak = more.iter().max_by(|a, b| a[1].total_cmp(&b[1])).unwrap();
    println!("held with {most:.0} N; {:.0} N more at {:.3} m; {:?}", peak[1], peak[0], roots.roots());
    assert!(count == 1 && (9e3..14e3).contains(&most), "{count} {most}");
    assert!((peak[1] / most - 1.0).abs() < 0.03, "{peak:?} of {most}");
    assert!(more.iter().filter(|m| m[0] < 0.49 || m[0] > peak[0] + 0.01).all(|m| m[1].abs() < 1.0));
    assert_eq!(roots.roots().len(), 2);
    assert!(roots.roots().iter().all(|r| ((r.ends[1] - r.ends[0]).length() - 1.5).abs() < 1e-6));
    // The work it took is a triangle's under the law's force.
    let work: f64 = more.windows(2).map(|w| 0.5 * (w[0][1] + w[1][1]) * (w[1][0] - w[0][0])).sum();
    assert!((work / (0.5 * most * (peak[0] - 0.5)) - 1.0).abs() < 0.03, "{work} J");
}

/// One at a slant is met where it is nearest, by the end of the lip there, and one the lip passes under or that lies wide of it is not.
#[test]
fn a_root_is_met_where_it_lies() {
    let mut deep = over(0.5, 0.03, 0.0);
    deep.ends.iter_mut().for_each(|e| e.y = -0.5);
    let mut wide = over(0.5, 0.03, 0.0);
    wide.ends.iter_mut().for_each(|e| e.z += 4.0);
    let mut roots = Rooted::new(vec![deep, wide, over(0.5, 0.03, 0.4)]);
    let mut rig = rig(1e9);
    let way = rig.drive(&mut roots, 720);
    assert_eq!((roots.parted().0, roots.roots().len()), (1, 4));
    assert!(way.last().unwrap()[0] > 1.4 && roots.roots()[0] == deep && roots.roots()[1] == wide);
}

/// Drives too weak for it stall on a thick root, still, and go on once they push harder.
#[test]
fn a_thick_root_stalls_a_weak_bucket() {
    let mut roots = Rooted::new(vec![over(0.3, 0.08, 0.0)]);
    let bare = rig(1e9).drive(&mut Rooted::default(), 240).last().unwrap()[1];
    let mut rig = rig(bare + 20e3);
    let way = rig.drive(&mut roots, 960);
    let ([a, _], [b, held]) = (way[900], way[959]);
    println!("bare {bare:.0} N; stalled at {b:.3} m under {held:.0} N");
    assert!((b - a).abs() < 1e-4 && b > 0.31 && roots.parted().0 == 0, "{a} {b}");
    let harder = ExternalKind::Bounded { cap: bare + 200e3, slope: 0.0, rate: 0.5 };
    assert!(rig.world.set_external_row(rig.drive, harder));
    let _ = rig.drive(&mut roots, 960);
    assert_eq!(roots.parted().0, 1);
}
