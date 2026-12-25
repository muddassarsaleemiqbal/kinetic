use kn_body::{BodyEntry, Material, Place, Pose};
use kn_geom::{Part, Parts, Shape, Skin, collider};
use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use crate::{ContactSet, Now, narrow_phase};

fn body(shape: Shape) -> BodyEntry {
    BodyEntry {
        skin: None,
        parts: None,
        film: kn_body::Film::DRY,
        push_out: None,
        collider: collider(&shape),
        shape,
        material: Material::STEEL,
        place: Place::Removed,
        rider: None,
    }
}

fn now(pose: Pose, shape: &Shape) -> Now {
    Now { pose: Some(pose), reach: shape.local_half_extents().length(), tree: Some(0), awake: true, ..Now::default() }
}

/// The world friction impulse of each point: its two kept impulses along the solvers' tangents.
fn friction(set: &ContactSet) -> Vec<DVec3> {
    set.points().iter().map(crate::ContactPoint::friction).collect()
}

/// A kept point's friction impulse keeps its direction in the world when its normal crosses the tangent basis's
/// seam. The tangents are a function of the normal (Duff et al., "Building an orthonormal basis, revisited", 2017,
/// as glam's `any_orthonormal_vector`), which jumps where the normal's z changes sign: a normal tilted 30° in the
/// x-y plane, as on a member of scene G's arms bent down about z, turns its tangents 60° there. Kept as two numbers
/// along the old tangents, the impulse warm-started the next step 60° off, a kick to a body at rest.
#[test]
fn a_kept_points_friction_keeps_its_direction_across_the_tangent_seam() {
    let slab = Shape::cuboid(DVec3::new(2.0, 0.2, 2.0));
    let block = Shape::cuboid(DVec3::splat(0.2));
    let bodies = [body(slab), body(block)];
    let tilt = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_6);
    // The whole rig, turned by `e` about x: the block rests on the slab's top face.
    let poses = |e: f64| {
        let turn = DQuat::from_rotation_x(e) * tilt;
        let up = turn * DVec3::Y;
        [Pose::new(DVec3::ZERO, turn), Pose::new(up * 0.1999, turn)]
    };
    let (mut contacts, mut spare) = (ContactSet::default(), ContactSet::default());
    let step = |contacts: &mut ContactSet, spare: &mut ContactSet, e: f64| {
        let [pa, pb] = poses(e);
        let now = [now(pa, &slab), now(pb, &block)];
        narrow_phase(contacts, spare, &[(0, 1)], &now, &bodies, 1.0 / 60.0);
    };
    step(&mut contacts, &mut spare, 1e-9);
    assert!(contacts.points().len() >= 3, "{:?}", contacts.points());
    assert!(contacts.points().iter().all(|p| p.normal.z > 0.0));
    for (k, p) in contacts.points_mut().iter_mut().enumerate() {
        p.lambda_n = 1.0;
        p.lambda_t = [0.3, 0.1 * f64::from(u32::try_from(k).unwrap())];
    }
    let before = friction(&contacts);
    step(&mut contacts, &mut spare, -1e-9);
    assert!(contacts.points().iter().all(|p| p.normal.z < 0.0));
    let after = friction(&contacts);
    assert_eq!(before.len(), after.len());
    for (b, a) in before.iter().zip(&after) {
        assert!((*a - *b).length() < 1e-6, "friction {b} became {a}");
    }
}

/// Whether `p` is inside the convex polygon of `kept` points (in the plane z = 0, any order), to `1e-12`.
fn inside(kept: &[DVec3], p: DVec3) -> bool {
    // A point is in the hull of a set iff it is on the inner side of every line through two of them with all the
    // others on one side.
    let n = kept.len();
    for i in 0..n {
        for j in 0..n {
            if i == j {
                continue;
            }
            let (a, b) = (kept[i], kept[j]);
            let side = |q: DVec3| (b - a).cross(q - a).z;
            if kept.iter().all(|&q| side(q) >= -1e-12) && side(p) < -1e-12 {
                return false;
            }
        }
    }
    true
}

/// The round 15 review's risk 7: a square face [−1, 1]² clipped by a support edge x − y ≤ 1 rests on the pentagon
/// (−1, −1), (1, 1), (−1, 1), (1, 0), (0, −1), all at one depth. A load through (0.45, −0.45) is inside it, but outside
/// every four of its corners: kept to four, the contact could not balance it without tipping. The kept points' hull
/// must hold every point of the candidates' hull.
#[test]
fn pruning_keeps_the_whole_support() {
    let points = [
        DVec3::new(-1.0, -1.0, 0.0),
        DVec3::new(1.0, 1.0, 0.0),
        DVec3::new(-1.0, 1.0, 0.0),
        DVec3::new(1.0, 0.0, 0.0),
        DVec3::new(0.0, -1.0, 0.0),
    ];
    let candidates: Vec<usize> = (0..points.len()).collect();
    let kept = super::pruned(&candidates, |i| points.get(i).map(|&p| (p, 0.0, true)), DVec3::Z);
    let at: Vec<DVec3> = kept.iter().map(|&i| points[i]).collect();
    assert!(inside(&at, DVec3::new(0.45, -0.45, 0.0)), "kept {kept:?}: the load at (0.45, −0.45) is outside them");
}

/// An unknown-feature point (parry's distance witness) is kept where it stands outside the clipped points' hull, deeper
/// or not, and dropped where it lies on it, as on a wheel's rim edge (#82): a unit square's four clipped corners with a
/// witness 0.2 outside one side, and again with it on that side.
#[test]
fn a_witness_is_kept_only_outside_the_clipped_hull() {
    let square = [
        DVec3::new(-1.0, -1.0, 0.0),
        DVec3::new(1.0, -1.0, 0.0),
        DVec3::new(1.0, 1.0, 0.0),
        DVec3::new(-1.0, 1.0, 0.0),
    ];
    for (witness, kept_it) in [(DVec3::new(1.2, 0.3, 0.0), true), (DVec3::new(1.0, 0.3, 0.0), false)] {
        let at = |i: usize| match i {
            4 => Some((witness, -0.01, false)),
            _ => square.get(i).map(|&p| (p, 0.0, true)),
        };
        let kept = super::pruned(&[0, 1, 2, 3, 4], at, DVec3::Z);
        assert_eq!(kept.contains(&4), kept_it, "witness at {witness}: kept {kept:?}");
        assert!(kept.starts_with(&[0, 1, 2, 3]), "witness at {witness}: kept {kept:?}");
    }
}

/// A 16-gon of support (a cylinder's end face) keeps eight points, every other vertex, holding 90 % of its area.
#[test]
fn a_polygon_past_eight_corners_keeps_eight() {
    let corners: Vec<DVec3> = (0..16)
        .map(|k| {
            let a = core::f64::consts::TAU * f64::from(k) / 16.0;
            DVec3::new(a.cos(), a.sin(), 0.0)
        })
        .collect();
    let candidates: Vec<usize> = (0..16).collect();
    let kept = super::pruned(&candidates, |i| corners.get(i).map(|&p| (p, 0.0, true)), DVec3::Z);
    assert_eq!(kept.len(), 8, "kept {kept:?}");
    let area = |idx: &[usize]| {
        let k = idx.len();
        (0..k).map(|j| corners[idx[j]].cross(corners[idx[(j + 1) % k]]).z).sum::<f64>() * 0.5
    };
    assert!(area(&kept) / area(&candidates) > 0.9, "kept {kept:?}: {} of the area", area(&kept) / area(&candidates));
}

/// A wheel lying on the ground touches it along a line, the ground's top face: every point's normal is that face's,
/// `+y`, at any height within a micron of touching and wherever the wheel stands. Scene I's train stood its 288
/// wheels at exactly zero distance, where parry's search normal is degenerate; the face nearest that normal was taken,
/// and at wagon 70's wheel it was the ground's −x side: a 14 MN push along the train, which flung its last wagons
/// (44.7 kJ in the first step; spike `train`).
#[test]
fn a_wheel_on_the_ground_takes_the_grounds_top_face_normal() {
    let ground = Shape::cuboid(DVec3::new(2000.0, 1.0, 2000.0));
    let wheel = Shape::Cylinder { half_length: kn_units::Meters::new(0.15), radius: kn_units::Meters::new(0.5) };
    let bodies = [body(ground), body(wheel)];
    let axle = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let mut worst = (0.0_f64, DVec3::ZERO, 0.0, 0.0, 0);
    for x in [2.8, -2.8, -522.2, -527.8, -292.5 + 2.8, -397.5 - 2.8] {
        for z in [-8.9, -11.1] {
            for lift in [-1e-6, -1e-9, -1e-12, 0.0, 1e-12, 1e-9, 1e-6] {
                let pa = Pose::at(DVec3::new(0.0, -0.5, 0.0));
                let pb = Pose::new(DVec3::new(x, 0.5 + lift, z), axle);
                let now = [now(pa, &ground), now(pb, &wheel)];
                let (mut contacts, mut spare) = (ContactSet::default(), ContactSet::default());
                narrow_phase(&mut contacts, &mut spare, &[(0, 1)], &now, &bodies, 1.0 / 240.0);
                assert!(!contacts.points().is_empty(), "no contact at x {x}, z {z}, lift {lift}");
                for p in contacts.points() {
                    let off = (p.normal - DVec3::Y).length();
                    if off > worst.0 {
                        worst = (off, p.normal, x, lift, contacts.points().len());
                    }
                }
            }
        }
    }
    let (off, normal, x, lift, n) = worst;
    assert!(off < 1e-9, "a normal {normal:?} at x {x}, lift {lift} ({n} points)");
}

/// The round 18 review, finding 3: a wheel at rest with its axle across the ground's edge (a kerb, a loading dock),
/// its tread from 0.1 m inside the edge to 0.2 m past it, touches along a line clipped at the edge, its end on two
/// faces of the ground, the top and the side. Every point's normal is still the top face's, `+y`, at every lift within
/// a micron of touching: the face every point lies on. Taken only where every point lay inside one face, the edge
/// point sent it back to the face nearest parry's degenerate search direction, #59's.
#[test]
fn a_wheel_across_the_grounds_edge_takes_its_top_face_normal() {
    let ground = Shape::cuboid(DVec3::new(2000.0, 1.0, 2000.0));
    let wheel = Shape::Cylinder { half_length: kn_units::Meters::new(0.15), radius: kn_units::Meters::new(0.5) };
    let bodies = [body(ground), body(wheel)];
    let axle = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let mut worst = (0.0_f64, DVec3::ZERO, 0.0, 0.0, 0);
    for x in [2.8, -2.8, -522.2, -527.8, -292.5 + 2.8, -397.5 - 2.8] {
        for lift in [-1e-6, -1e-9, -1e-12, 0.0, 1e-12, 1e-9, 1e-6] {
            let pa = Pose::at(DVec3::new(0.0, -0.5, 0.0));
            let pb = Pose::new(DVec3::new(x, 0.5 + lift, 1000.05), axle);
            let now = [now(pa, &ground), now(pb, &wheel)];
            let (mut contacts, mut spare) = (ContactSet::default(), ContactSet::default());
            narrow_phase(&mut contacts, &mut spare, &[(0, 1)], &now, &bodies, 1.0 / 240.0);
            assert!(!contacts.points().is_empty(), "no contact at x {x}, lift {lift}");
            for p in contacts.points() {
                let off = (p.normal - DVec3::Y).length();
                if off > worst.0 {
                    worst = (off, p.normal, x, lift, contacts.points().len());
                }
            }
        }
    }
    let (off, normal, x, lift, n) = worst;
    assert!(off < 1e-9, "a normal {normal:?} at x {x}, lift {lift} ({n} points)");
}

/// The round 18 review, finding 3: two planks crossed, the upper resting on the lower at zero distance, touch over a
/// square whose every corner is on an edge of each: on the lower plank's top face and its sides, on the upper's
/// bottom face and its ends. The face both share at every point, the lower's top, gives every normal, `+y`.
#[test]
fn crossed_planks_take_the_face_their_points_share() {
    let lower = Shape::cuboid(DVec3::new(4.0, 0.1, 0.2));
    let upper = Shape::cuboid(DVec3::new(0.2, 0.1, 4.0));
    let bodies = [body(lower), body(upper)];
    let mut worst = (0.0_f64, DVec3::ZERO, 0.0, 0);
    for (x, z) in [(0.0, 0.0), (0.7, -1.3), (-1.9, 0.6)] {
        for lift in [-1e-9, 0.0, 1e-9] {
            let pa = Pose::at(DVec3::new(x, 0.0, z));
            let pb = Pose::at(DVec3::new(x, 0.1 + lift, z));
            let now = [now(pa, &lower), now(pb, &upper)];
            let (mut contacts, mut spare) = (ContactSet::default(), ContactSet::default());
            narrow_phase(&mut contacts, &mut spare, &[(0, 1)], &now, &bodies, 1.0 / 240.0);
            assert!(!contacts.points().is_empty(), "no contact at ({x}, {z}), lift {lift}");
            for p in contacts.points() {
                let off = (p.normal - DVec3::Y).length();
                if off > worst.0 {
                    worst = (off, p.normal, lift, contacts.points().len());
                }
            }
        }
    }
    let (off, normal, lift, n) = worst;
    assert!(off < 1e-9, "a normal {normal:?} at lift {lift} ({n} points)");
}

/// [`super::box_face`] takes the face every point lies on: points on the ground's top face, the line's end on its edge
/// with the side (traced from the wheel across the ground's edge), and a square on a plank's top whose every corner
/// is on a side too (the crossed planks), each give `+y`. It once gave none where any point lay on two faces, and the
/// normal went back to the face nearest parry's search direction, degenerate at zero distance (#59). A lone point on an
/// edge stays undecided.
#[test]
fn a_box_face_is_the_one_every_point_shares() {
    let ground = Shape::cuboid(DVec3::new(2000.0, 1.0, 2000.0));
    let line = [
        DVec3::new(2.8, 0.5, 999.8999999999995),
        DVec3::new(2.8, 0.5, 1000.0),
        DVec3::new(2.8, 0.5, 999.9000149977498),
    ];
    assert_eq!(super::box_face(&ground, line.into_iter()), Some(DVec3::Y));
    let plank = Shape::cuboid(DVec3::new(4.0, 0.1, 0.2));
    let square = [(-0.1, 0.1), (-0.1, -0.1), (0.1, 0.1), (0.1, -0.1)].map(|(x, z)| DVec3::new(x, 0.05, z));
    assert_eq!(super::box_face(&plank, square.into_iter()), Some(DVec3::Y));
    assert_eq!(super::box_face(&ground, [DVec3::new(2.8, 0.5, 1000.0)].into_iter()), None);
}

/// A capsule of zero length is a ball, and its contacts are finite. parry's capsule on a degenerate segment met a
/// rod's end with its points on the rod not a number (the fuzzer's chain seed 300008, issue #43): the rows built on
/// them gave the whole chain's solve no finite answer, and the tree faulted on its first step.
#[test]
fn a_capsule_of_zero_length_meets_a_rods_end_at_finite_points() {
    let ball = Shape::Capsule { half_length: Meters::new(0.0), radius: Meters::new(0.030_423_475_315_673_097) };
    let rod = Shape::Cylinder {
        half_length: Meters::new(0.491_652_591_905_065_2),
        radius: Meters::new(0.021_259_622_495_853_555),
    };
    let pa = Pose::new(
        DVec3::new(1.466_027_628_311_299_2, 2.118_898_293_121_641, -0.715_805_448_002_107_2),
        DQuat::from_xyzw(0.0, -0.001_652_952_056_840_572, -0.695_021_847_158_159_5, 0.718_986_717_347_657_2),
    );
    let pb = Pose::new(
        DVec3::new(1.146_934_534_544_188_6, 2.403_831_171_424_125, -0.882_562_105_589_945_5),
        DQuat::from_xyzw(0.0, 0.503_362_130_864_124_7, 0.764_890_921_743_498_5, 0.401_955_772_500_297_9),
    );
    let bodies = [body(ball), body(rod)];
    let (mut contacts, mut spare) = (ContactSet::default(), ContactSet::default());
    let now = [now(pa, &ball), now(pb, &rod)];
    narrow_phase(&mut contacts, &mut spare, &[(0, 1)], &now, &bodies, 1.0 / 240.0);
    assert!(!contacts.points().is_empty());
    for p in contacts.points() {
        assert!(p.local_a.is_finite() && p.local_b.is_finite() && p.centre_b.is_finite(), "{p:?}");
    }
}

/// A wheel lying on the ground touches it along its tread's lowest line, so every point stands on that line, at the
/// ground's height, and the points span the tread's width (#107). At scene I's wheel under wagon 38, at exactly zero
/// distance, parry's search found a degenerate direction, (−0.541, 0.644, 0.541) in the ground's axes, and took the
/// wheel's end face as its feature: points on the end's circle, 0.5 and 1 m above the ground, which the face normal
/// put right (`face_normal`) but whose points were read as the tread's at that end. The wheel stood on one edge of its
/// tread, its load 42 kN against nothing at the other.
#[test]
fn a_wheel_on_the_ground_touches_along_its_treads_lowest_line() {
    let ground = Shape::cuboid(DVec3::new(2000.0, 1.0, 2000.0));
    let (half, radius) = (0.15, 0.5);
    let wheel = Shape::Cylinder { half_length: kn_units::Meters::new(half), radius: kn_units::Meters::new(radius) };
    let bodies = [body(ground), body(wheel)];
    // The wheel's turn as the train builds it, its axis across the track, and as the arc from x to z rounds it.
    let s = core::f64::consts::FRAC_1_SQRT_2;
    for axle in [DQuat::from_xyzw(0.0, -s, 0.0, s), DQuat::from_rotation_arc(DVec3::X, DVec3::Z)] {
        for (x, z) in [(-222.2, -11.1), (-197.8, -11.1), (2.8, -8.9), (-522.2, -11.1)] {
            for lift in [-1e-9, 0.0, 1e-9] {
                let pa = Pose::at(DVec3::new(0.0, -0.5, 0.0));
                let pb = Pose::new(DVec3::new(x, radius + lift, z), axle);
                let now = [now(pa, &ground), now(pb, &wheel)];
                let (mut contacts, mut spare) = (ContactSet::default(), ContactSet::default());
                narrow_phase(&mut contacts, &mut spare, &[(0, 1)], &now, &bodies, 1.0 / 240.0);
                let points = contacts.points();
                assert!(points.len() >= 2, "{} points at x {x}, z {z}, lift {lift}", points.len());
                let at: Vec<DVec3> = points.iter().map(|p| pb.transform_point(p.local_b)).collect();
                for p in &at {
                    assert!(p.y.abs() < 1e-6, "a point {p:?} off the ground at x {x}, z {z}, lift {lift}");
                }
                let (lo, hi) = at.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p.z), h.max(p.z)));
                assert!(
                    (lo - (z - half)).abs() < 1e-6 && (hi - (z + half)).abs() < 1e-6,
                    "points span z {lo}..{hi}, not the tread's {}..{} at x {x}, lift {lift}",
                    z - half,
                    z + half
                );
            }
        }
    }
}

/// A 2 × 1 × 2 m block, its top (+y) a skin of a `cells` × `cells` net, each vertex `dent` in at its place across it.
fn dented(cells: u32, dent: impl Fn(f64, f64) -> f64) -> BodyEntry {
    let mut body = body(Shape::cuboid(DVec3::new(2.0, 1.0, 2.0)));
    let across = |i: u32| 2.0 * f64::from(i) / f64::from(cells) - 1.0;
    let row = 0..=cells;
    let at: Vec<DVec3> = row
        .clone()
        .flat_map(|j| row.clone().map(move |i| (across(i), across(j))))
        .map(|(x, z)| DVec3::new(x, 0.5 - dent(x, z), z))
        .collect();
    let id = |i: u32, j: u32| usize::try_from(j * (cells + 1) + i).unwrap();
    let triangles: Vec<[usize; 3]> = (0..cells)
        .flat_map(|j| (0..cells).map(move |i| (i, j)))
        .flat_map(|(i, j)| [[id(i, j), id(i + 1, j), id(i + 1, j + 1)], [id(i, j), id(i + 1, j + 1), id(i, j + 1)]])
        .collect();
    assert!(body.set_skin(Skin::over(&at, &triangles, DVec3::Y, -0.5)));
    body
}

/// The points of `b` at `pose` on `a`.
fn on(a: &BodyEntry, b: &BodyEntry, pose: Pose) -> Vec<crate::ContactPoint> {
    let mut contacts = ContactSet::default();
    let bodies = [a.clone(), b.clone()];
    let now = [now(Pose::at(DVec3::ZERO), &a.shape), now(pose, &b.shape)];
    narrow_phase(&mut contacts, &mut ContactSet::default(), &[(0, 1)], &now, &bodies, 1.0 / 60.0);
    contacts.points().to_vec()
}

/// A block standing on a whole skin, across its seams and corners, turned, a hair over it or sunk a hair into it, or
/// over its edge, stands on the same corners with the same normal as on a plain box: 1.27's collider changes nothing
/// until something is dented.
#[test]
fn a_whole_skin_is_a_box() {
    let (plain, skinned) = (body(Shape::cuboid(DVec3::new(2.0, 1.0, 2.0))), dented(5, |_, _| 0.0));
    let block = body(Shape::cuboid(DVec3::new(0.7, 0.4, 0.5)));
    for (k, (x, z)) in [(0.0, 0.0), (0.21, -0.13), (-0.55, 0.4), (0.95, 0.1), (0.4, 0.2)].into_iter().enumerate() {
        for gap in [-2e-3, -1e-5, 0.0, 1e-3] {
            let turn = DQuat::from_rotation_y(0.37 * f64::from(u32::try_from(k).unwrap()));
            let pose = Pose::new(DVec3::new(x, 0.7 + gap, z), turn);
            let (want, got) = (on(&plain, &block, pose), on(&skinned, &block, pose));
            assert_eq!(want.len(), got.len(), "at {x}, {z}, {gap}: {want:#?} {got:#?}");
            for p in &want {
                let same = got.iter().find(|q| (q.local_b - p.local_b).length() < 1e-6);
                let q = same.unwrap_or_else(|| panic!("no point at {} for {x}, {z}, {gap}", p.local_b));
                assert!((q.normal - p.normal).length() < 1e-9 && (q.local_a - p.local_a).length() < 1e-6);
            }
        }
    }
}

/// A ball in a pit pressed into the middle of the skin, 0.2 m deep with walls at 45°, is held by the walls round it,
/// each along its own normal, and nothing at the level the face had.
#[test]
fn a_ball_in_a_dent_touches_its_walls() {
    let pit = |x: f64, z: f64| if x.abs() + z.abs() < 0.1 { 0.2 } else { 0.0 };
    // Ten cells of 0.2 m: only the middle vertex goes in.
    let skinned = dented(10, pit);
    let ball = body(Shape::Sphere { radius: Meters::new(0.05) });
    let points = on(&skinned, &ball, Pose::at(DVec3::new(0.0, 0.3 + 0.05 * core::f64::consts::SQRT_2 + 0.001, 0.0)));
    assert!(points.len() >= 4, "{points:?}");
    for p in &points {
        // The walls fall 0.2 m in 0.2 m: at 45°, along the net's own lines.
        assert!((0.55..0.9).contains(&p.normal.y), "{p:?}");
        assert!(p.local_a.y < 0.5, "{p:?}");
    }
    let sum: DVec3 = points.iter().map(|p| p.normal).sum();
    assert!(sum.x.abs() + sum.z.abs() < 1e-6, "{sum}");
}

/// `size` cut into `cells` × `cells` boxes across x and z.
fn cut(size: DVec3, cells: u32) -> BodyEntry {
    let n = f64::from(cells);
    let cell = DVec3::new(size.x / n, size.y, size.z / n);
    let place = |i: u32, along: f64| (f64::from(i) + 0.5) / n * along - along / 2.0;
    let across = (0..cells).flat_map(|i| (0..cells).map(move |j| (i, j)));
    let list = across.map(|(i, j)| Part::new(Shape::cuboid(cell), DVec3::new(place(i, size.x), 0.0, place(j, size.z))));
    let mut body = body(Shape::cuboid(size));
    body.set_parts(Parts::new(list.collect()).unwrap());
    body
}

/// A block standing on a floor of 25 boxes, across their seams, turned, a hair over it or sunk a hair into it, or over
/// its edge, stands on the same corners with the same normal as on a plain box; so does a block of nine boxes on
/// either floor.
#[test]
fn a_body_of_parts_filling_a_box_is_that_box() {
    let (floor, size) = (DVec3::new(2.0, 1.0, 2.0), DVec3::new(0.7, 0.4, 0.5));
    let floors = [body(Shape::cuboid(floor)), cut(floor, 5)];
    let blocks = [body(Shape::cuboid(size)), cut(size, 3)];
    for (k, (x, z)) in [(0.0, 0.0), (0.21, -0.13), (-0.55, 0.4), (0.95, 0.1), (0.4, 0.2)].into_iter().enumerate() {
        for gap in [-2e-3, -1e-5, 0.0, 1e-3] {
            let turn = DQuat::from_rotation_y(0.37 * f64::from(u32::try_from(k).unwrap()));
            let pose = Pose::new(DVec3::new(x, 0.7 + gap, z), turn);
            let want = on(&floors[0], &blocks[0], pose);
            for (f, b) in [(1, 0), (0, 1), (1, 1)] {
                let got = on(&floors[f], &blocks[b], pose);
                assert_eq!(want.len(), got.len(), "{f}{b} at {x}, {z}, {gap}: {want:#?} {got:#?}");
                for p in &want {
                    let same = got.iter().find(|q| (q.local_b - p.local_b).length() < 1e-6);
                    let q = same.unwrap_or_else(|| panic!("no point at {} for {x}, {z}, {gap}", p.local_b));
                    assert!((q.normal - p.normal).length() < 1e-9 && (q.local_a - p.local_a).length() < 1e-6);
                }
            }
        }
    }
}

/// A round part keeps its roundness and the centre it turns about, wherever it sits in its body.
#[test]
fn a_round_part_is_round_about_its_own_centre() {
    let floor = body(Shape::cuboid(DVec3::new(4.0, 1.0, 4.0)));
    let r = Meters::new(0.3);
    let along_z = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    let wheel = |x: f64| {
        Part::new(Shape::Cylinder { half_length: Meters::new(0.1), radius: r }, DVec3::new(x, -0.2, 0.0))
            .turned(along_z)
    };
    let mut cart = body(Shape::cuboid(DVec3::ONE));
    let tray = Part::new(Shape::cuboid(DVec3::new(1.6, 0.2, 0.4)), DVec3::Y * 0.3);
    cart.set_parts(Parts::new(vec![tray, wheel(-0.6), wheel(0.6)]).unwrap());
    let points = on(&floor, &cart, Pose::at(DVec3::Y * 0.9999));
    assert_eq!(points.len(), 4, "{points:#?}");
    for p in &points {
        assert!((p.round[1] - 0.3).abs() < 1e-9 && p.round[0] == 0.0, "{p:?}");
        let off = p.centre_b.abs() - DVec3::new(0.6, 0.2, p.centre_b.z.abs());
        assert!(off.length() < 1e-9, "{p:?}");
        assert!((p.normal - DVec3::Y).length() < 1e-12);
    }
}

/// A round box lying on a floor stands on its inner box's corners and is flat there; tipped onto an edge it is round
/// about that edge's axis, wherever it has tipped to.
#[test]
fn a_round_box_is_flat_on_its_face_and_round_on_its_edge() {
    let floor = body(Shape::cuboid(DVec3::new(4.0, 1.0, 4.0)));
    let (h, r) = (DVec3::new(0.4, 0.1, 0.3), 0.03);
    let sole = body(Shape::RoundBox { half_extents: h, radius: Meters::new(r) });
    let flat = on(&floor, &sole, Pose::at(DVec3::Y * 0.5999));
    assert_eq!(flat.len(), 4, "{flat:#?}");
    for p in &flat {
        assert!((p.local_b.abs() - DVec3::new(h.x - r, h.y, h.z - r)).length() < 1e-9, "{p:?}");
        assert!(p.round == [0.0; 2] && (p.normal - DVec3::Y).length() < 1e-12);
    }
    for tip in [0.1, 0.4, 0.7] {
        let turn = DQuat::from_rotation_z(-tip);
        // The toe's edge: its axis a radius over the floor.
        let axis = DVec3::new(h.x - r, -(h.y - r), 0.0);
        let pose = Pose::new(DVec3::Y * (0.5 + r - 1e-4 - (turn * axis).y), turn);
        // The heel's points, higher up, are its own.
        let tipped: Vec<_> = on(&floor, &sole, pose).into_iter().filter(|p| p.local_b.x > 0.0).collect();
        assert_eq!(tipped.len(), 2, "{tip}: {tipped:#?}");
        for p in &tipped {
            assert!((p.round[1] - r).abs() < 1e-12 && (p.normal - DVec3::Y).length() < 1e-12, "{tip}: {p:?}");
            let centre = p.centre_b - DVec3::Z * p.centre_b.z;
            assert!((centre - axis).length() < 1e-9 && (p.centre_b.z.abs() - (h.z - r)).abs() < 1e-9, "{tip}: {p:?}");
        }
    }
}

/// The points of `b` found against `a`, each at its pose, over one step of a sixtieth of a second.
fn met(a: (Shape, Pose), b: (Shape, Pose)) -> ContactSet {
    let (mut contacts, mut spare) = (ContactSet::default(), ContactSet::default());
    let now = [now(a.1, &a.0), now(b.1, &b.0)];
    narrow_phase(&mut contacts, &mut spare, &[(0, 1)], &now, &[body(a.0), body(b.0)], 1.0 / 60.0);
    contacts
}

/// Two shapes laid face to face at no distance at all touch along that face, by its corners, whichever way they are turned. The
/// stones of an arch did not: five joints of twenty-one were found by one corner and along the arch's depth.
#[test]
fn faces_laid_together_at_no_distance_meet_along_themselves() {
    let laid = |a: (Shape, Pose), b: (Shape, Pose), n: DVec3, what: &str| {
        let set = met(a, b);
        assert!(set.points().len() >= 3, "{what}: {} points", set.points().len());
        for p in set.points() {
            assert!((p.normal - n).length() < 1e-6, "{what}: found along {} where it is {n}", p.normal);
        }
    };
    // An arch of twenty stones, 1 m in radius, between two springers.
    let (span, thick) = (core::f64::consts::PI / 20.0, 0.12);
    let slant = (span / 2.0).tan();
    let half = DVec3::new((1.0 + thick / 2.0) * slant, thick / 2.0, 0.3);
    let stone = Shape::Wedge { half_extents: half, taper: Meters::new(thick * slant) };
    let at = |k: u32| {
        let (sin, cos) = ((f64::from(k) - 0.5) * span).sin_cos();
        let turn = kn_math::DMat3::from_cols(DVec3::new(-sin, cos, 0.0), DVec3::new(-cos, -sin, 0.0), DVec3::Z);
        (stone, Pose::new(DVec3::new(cos, sin, 0.0) * (1.0 - stone.centroid_rise()), DQuat::from_mat3(&turn)))
    };
    for k in 0..21 {
        let (sin, cos) = (f64::from(k) * span).sin_cos();
        laid(at(k), at(k + 1), DVec3::new(-sin, cos, 0.0), &format!("joint {k}"));
    }
    // Two bricks, end to end and side by side, turned every way.
    let brick = Shape::cuboid(DVec3::new(0.2, 0.1, 0.06));
    for k in 0..600_u32 {
        let f = f64::from(k);
        let turn =
            DQuat::from_rotation_x(0.37 * f) * DQuat::from_rotation_y(0.91 * f) * DQuat::from_rotation_z(1.7 * f);
        let (way, far) = match k % 3 {
            0 => (DVec3::X, 0.2),
            1 => (DVec3::Y, 0.1),
            _ => (DVec3::Z, 0.06),
        };
        let n = turn * way;
        let beside = turn * DVec3::new(0.01, 0.02, 0.005) * f64::from(k % 2);
        let off = beside - n * beside.dot(n);
        let place = DVec3::new(3.0, 1.0, -2.0);
        laid(
            (brick, Pose::new(place, turn)),
            (brick, Pose::new(place + n * far + off, turn)),
            n,
            &format!("bricks {k}"),
        );
    }
}

/// Two equal crates, two with rounded edges or two equal wedges, one square on the other, a third of a millimetre into each other, laid just so or a
/// millimetre apart, touch by all four corners however they are turned: their outlines lie on one another, and by the last bit of a rounding
/// one pair in ten was found by three corners or two, or by one of them twice.
#[test]
fn equal_crates_square_on_one_another_meet_by_all_four_corners() {
    let crate_ = Shape::cuboid(DVec3::new(0.2, 0.1, 0.06));
    let wedge = Shape::Wedge { half_extents: DVec3::new(0.1, 0.05, 0.03), taper: Meters::new(0.02) };
    let rounded = Shape::RoundBox { half_extents: DVec3::new(0.1, 0.05, 0.03), radius: Meters::new(0.005) };
    for shape in [crate_, wedge, rounded] {
        for gap in [0.0, -3e-4, 1e-3] {
            for k in 0..500_u32 {
                let f = f64::from(k);
                let turn = DQuat::from_rotation_x(0.37 * f)
                    * DQuat::from_rotation_y(0.91 * f)
                    * DQuat::from_rotation_z(1.7 * f);
                let (n, place) = (turn * DVec3::Z, DVec3::new(3.0, 1.0, -2.0));
                let set = met((shape, Pose::new(place, turn)), (shape, Pose::new(place + n * (0.06 + gap), turn)));
                let middle = set.points().iter().map(|p| p.local_a).sum::<DVec3>() / 4.0;
                assert_eq!(set.points().len(), 4, "{shape:?} {gap} {k}");
                assert!((middle - DVec3::new(0.0, middle.y, 0.03)).length() < 1e-9, "{shape:?} {gap} {k}: {middle}");
                assert!(set.points().iter().all(|p| (p.normal - n).length() < 1e-9));
            }
        }
    }
}

/// The patch that two faces share is what they share: a small crate across a corner of a large one's top, turned on it, by hand.
#[test]
fn a_crate_half_over_an_edge_is_held_by_the_part_that_is_not() {
    let table = Shape::cuboid(DVec3::new(2.0, 0.1, 2.0));
    let small = Shape::cuboid(DVec3::splat(0.4));
    // Its middle on the table's edge: half of it is held, from the edge inward.
    let set = met((table, Pose::IDENTITY), (small, Pose::at(DVec3::new(1.0, 0.25, 0.0))));
    let mut held: Vec<[f64; 2]> = set.points().iter().map(|p| [p.local_a.x, p.local_a.z]).collect();
    held.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let want = [[0.8, -0.2], [0.8, 0.2], [1.0, -0.2], [1.0, 0.2]];
    assert!(
        held.len() == 4 && held.iter().zip(want).all(|(a, b)| (a[0] - b[0]).abs() + (a[1] - b[1]).abs() < 1e-9),
        "{held:?}"
    );
}

/// Any way of turning a whole rig, by its number.
fn turned(k: u32) -> DQuat {
    let f = f64::from(k);
    DQuat::from_rotation_x(0.37 * f) * DQuat::from_rotation_y(0.91 * f) * DQuat::from_rotation_z(1.7 * f)
}

/// A card lying flat across the top edge of one that leans, their sides flush, lies on both ends of that edge, whichever way the two are turned: by the
/// last bit of a rounding it was held by one end, and a flat card on two leaning ones by a corner of each, on the diagonal.
#[test]
fn a_card_across_the_edge_of_one_that_leans_lies_on_both_its_ends() {
    let (long, thick, deep) = (0.088, 0.005, 0.063);
    let (stands, lies) = (Shape::cuboid(DVec3::new(thick, long, deep)), Shape::cuboid(DVec3::new(long, thick, deep)));
    for lean in [3.0_f64, 10.0, 15.0, 40.0] {
        let tilt = lean.to_radians();
        let own = DQuat::from_rotation_z(tilt);
        let edge = own * DVec3::new(0.5 * thick, 0.5 * long, 0.0);
        for gap in [0.0, -1e-4, 5e-4] {
            for k in 0..300 {
                let turn = turned(k);
                let on = Pose::new(turn * (edge + DVec3::Y * (0.5 * thick + gap)), turn);
                let set = met((stands, Pose::new(DVec3::ZERO, turn * own)), (lies, on));
                let n = turn * DVec3::Y;
                let ends = [-0.5, 0.5].map(|side| own.conjugate() * (edge + DVec3::Z * (side * deep)));
                for end in ends {
                    let held = set.points().iter().filter(|p| p.local_a.distance(end) < 1e-6).count();
                    assert_eq!(held, 1, "{lean}° {gap} {k}: {:?}", set.points());
                }
                assert!(set.points().iter().all(|p| (p.normal - n).length() < 1e-9), "{lean}° {gap} {k}");
            }
        }
    }
}

/// Two cards leaning on one another by their top edges press on one another level, neither along the other's face, and along a face
/// once one edge has slid past the other by more than an edge's rounding.
#[test]
fn two_edges_along_one_another_press_between_their_faces() {
    let (long, thick, deep) = (0.088, 0.005, 0.063);
    let card = Shape::cuboid(DVec3::new(thick, long, deep));
    let lean = 15.0_f64.to_radians();
    // Each stands so that its inner top edge is at the middle, the right one's `drop` lower.
    let at = |side: f64, drop: f64| {
        let own = DQuat::from_rotation_z(side * lean);
        Pose::new(DVec3::new(0.0, -drop, 0.0) - own * DVec3::new(-0.5 * side * thick, 0.5 * long, 0.0), own)
    };
    let face = DQuat::from_rotation_z(-lean) * DVec3::X;
    for (drop, want) in [(0.0, DVec3::X), (2e-4, face), (-2e-4, DVec3::new(face.x, -face.y, 0.0))] {
        for k in 0..300 {
            let turn = turned(k);
            let whole = |p: Pose| Pose::new(turn * p.position, turn * p.rotation);
            let set = met((card, whole(at(-1.0, 0.0))), (card, whole(at(1.0, drop))));
            let touching: Vec<_> = set.points().iter().filter(|p| p.local_a.y > 0.4 * long).collect();
            assert!(touching.len() >= 2, "{drop} {k}: {:?}", set.points());
            for p in touching {
                assert!((p.normal - turn * want).length() < 1e-6, "{drop} {k}: {} for {}", p.normal, turn * want);
            }
        }
    }
}
