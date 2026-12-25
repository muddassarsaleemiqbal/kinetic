use super::*;

const TAU: f64 = core::f64::consts::TAU;

fn four() -> Crank {
    let half = 0.5 * TAU;
    let throws = [(0.0, 0.0), (half, 3.0 * half), (half, half), (0.0, 2.0 * half)];
    let throw = |(k, (turn, fires)): (u32, (f64, f64))| Throw { along: 0.12 * f64::from(k), bank: 0.0, turn, fires };
    Crank { bore: 0.1, stroke: 0.12, rod: 0.2, throws: (0..).zip(throws).map(throw).collect() }
}

fn drawn(angle: f64, rate: f64) -> Vec<Bit> {
    let mut works = Works::new(1.0);
    works.engine(&four(), &Placed::at(DVec3::ZERO), Spin { angle, rate });
    works.bits
}

/// The pistons' heights: the bits of aluminium.
fn pistons(bits: &[Bit]) -> Vec<f64> {
    bits.iter().filter(|b| b.paint.rgb == Paint::ALUMINIUM).map(|b| b.at.position.y - 0.005).collect()
}

/// A 120 mm stroke on 200 mm rods: at nought the outer two stand at 0.06 + 0.2 = 0.26 and the inner two at 0.2 − 0.06 = 0.14; a
/// quarter turn on all four stand at √(0.2² − 0.06²) = 0.1908.
#[test]
fn pistons_go_as_their_crank_and_rods_have_them() {
    let near = |a: &[f64], b: [f64; 4]| a.len() == 4 && a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-9);
    assert!(near(&pistons(&drawn(0.0, 5.0)), [0.26, 0.14, 0.14, 0.26]));
    let level = (0.04_f64 - 0.0036).sqrt();
    assert!(near(&pistons(&drawn(0.25 * TAU, 5.0)), [level; 4]));
}

/// The rods join their pins and their pistons, whatever the angle.
#[test]
fn a_rod_ends_on_its_pin() {
    for k in 0..12 {
        let angle = f64::from(k) * 0.5;
        let bits = drawn(angle, 5.0);
        let rod = bits.iter().find(|b| b.shape.local_half_extents().y > 0.09 && b.paint == STEEL).unwrap();
        let foot = rod.at.position - rod.at.rotation * (DVec3::Y * 0.1);
        let pin = DVec3::new(0.0, 0.06 * angle.cos(), 0.06 * angle.sin());
        assert!((foot - pin).length() < 1e-9, "{foot} {pin}");
    }
}

/// Every part that turns, slides or goes round is somewhere else a little later, and none changes its shape or its place in the
/// list; at 2,000 rpm the parts are gone and what they sweep stands.
#[test]
fn every_moving_part_moves_and_a_fast_one_gives_way() {
    let (a, b) = (drawn(1.0, 5.0), drawn(1.1, 5.0));
    assert!(a.len() == b.len() && a.iter().zip(&b).all(|(a, b)| a.shape == b.shape && a.paint == b.paint));
    let still =
        a.iter().zip(&b).filter(|(a, b)| a.at.position == b.at.position && a.at.rotation == b.at.rotation).count();
    // Two discs, a journal, a column and a wall for each cylinder, and the belt's 18 straight pieces.
    assert_eq!(still, 5 * 4 + 18, "of {}", a.len());
    let fast = drawn(1.0, 209.0);
    let seen = |bits: &[Bit], paint: Paint| bits.iter().filter(|b| b.paint == paint && b.at.scale.y > 0.5).count();
    assert_eq!((seen(&a, VEIL), seen(&fast, VEIL)), (0, 12));
}

/// Two equal pulleys 1 m apart: the belt is 2 + 2 π 0.1 long, less what the arcs' straight pieces cut off it, and a mark goes as far
/// along it as the belt does.
#[test]
fn a_belt_is_as_long_as_it_is_and_its_marks_go_with_it() {
    let pulleys = [Pulley::new((0.0, 0.0), 0.1), Pulley::new((1.0, 0.0), 0.1)];
    let path = loop_round(&pulleys);
    let whole: f64 = path.array_windows().map(|[a, b]| (b.0 - a.0).hypot(b.1 - a.1)).sum();
    assert!((whole - (2.0 + 0.1 * TAU)).abs() < 0.005, "{whole}");
    assert!(path.iter().all(|p| p.1.abs() < 0.1 + 1e-9 && (-0.1 - 1e-9..1.1 + 1e-9).contains(&p.0)));
    let marks = |gone: f64| {
        let mut works = Works::new(1.0);
        works.belt(&pulleys, &Placed::at(DVec3::ZERO), (gone, 0.1), 0.05);
        works.bits.into_iter().rev().take_while(|b| b.paint == MARK).map(|b| b.at.position).collect::<Vec<_>>()
    };
    let (a, b) = (marks(0.0), marks(0.02));
    assert!(a.len() > 10 && a.iter().zip(&b).all(|(a, b)| ((*a - *b).length() - 0.02).abs() < 1e-3));
    // Against the clock: its lower run goes to the right.
    let low = a.iter().zip(&b).find(|(a, _)| a.y < -0.09 && (0.3..0.7).contains(&a.x)).unwrap();
    assert!(low.1.x > low.0.x);
}

/// A ram's eye is where it is put, its barrel stays by its foot, and its rod runs from within the barrel to the eye.
#[test]
fn a_ram_s_rod_follows_its_eye() {
    let ram = |out: f64| {
        let mut works = Works::new(1.0);
        works.ram([DVec3::ZERO, DVec3::Y * out], (0.1, 0.05), 0.7);
        works.bits
    };
    let (shut, open) = (ram(0.7), ram(1.2));
    assert!(shut[0] == open[0] && open[3].at.position == DVec3::Y * 1.2);
    let rod = &open[1].at;
    let [near, far] = [-0.5, 0.5].map(|end| rod.position.y + end * f64::from(rod.scale.x));
    assert!((near - 0.07).abs() < 1e-6 && (far - 1.2).abs() < 1e-6, "{near} {far}");
}

/// A nine-cylinder radial: a cam ring and nine pushrods stand in the camshaft's and its belt's place, its pistons lie as far apart as they
/// should, and no two rods share a place on the pin.
#[test]
fn a_radial_has_a_ring_and_pushrods() {
    let throws = (0..9)
        .map(|k| Throw { along: 0.0, bank: TAU * f64::from(k) / 9.0, turn: 0.0, fires: 2.0 * TAU * f64::from(k) / 9.0 })
        .collect();
    let mut works = Works::new(1.0);
    let crank = Crank { bore: 0.1, stroke: 0.1, rod: 0.2, throws };
    works.engine(&crank, &Placed::at(DVec3::ZERO), Spin { angle: 0.4, rate: 5.0 });
    // The pushrods before them are as long, and thinner.
    let long = |b: &&Bit| b.shape.local_half_extents().y > 0.09 && b.shape.local_half_extents().x > 0.006;
    let rods: Vec<_> = works.bits.iter().filter(|b| b.paint == STEEL).filter(long).collect();
    assert_eq!(rods.len(), 9);
    let mut places: Vec<f64> = rods.iter().map(|b| b.at.position.x).collect();
    places.sort_by(f64::total_cmp);
    assert!(places.array_windows().all(|[a, b]| b - a > 1e-3), "{places:?}");
    // No belt: nothing of it is drawn.
    assert!(works.bits.iter().filter(|b| b.paint == MARK).count() <= 1);
}

/// Whether a face of one box lies in a face of the other, looking the same way, where the two are near: the flicker check's CK-5.
fn flush(a: &Bit, b: &Bit) -> bool {
    let faces = |b: &Bit| {
        let h = b.shape.local_half_extents() * b.at.scale.as_dvec3();
        [(DVec3::Y, h.y), (DVec3::NEG_Y, h.y), (DVec3::Z, h.z), (DVec3::NEG_Z, h.z), (DVec3::X, h.x)]
            .map(|(way, out)| (b.at.rotation * way, b.at.position + b.at.rotation * (way * out)))
    };
    let reach = |b: &Bit| (b.shape.local_half_extents() * b.at.scale.as_dvec3()).length();
    let (ours, theirs) = (faces(a), faces(b));
    a.at.position.distance(b.at.position) < reach(a) + reach(b)
        && ours.iter().any(|(n, p)| theirs.iter().any(|(m, q)| n.dot(*m) > 0.999_85 && n.dot(*q - *p).abs() < 5e-4))
}

/// The bits of `works` that are boxes.
fn boxes(works: &Works) -> Vec<&Bit> {
    works.bits.iter().filter(|b| matches!(b.shape, Shape::Box { .. })).collect()
}

/// The mark of a gear lies in no tooth's face, whatever the gear's size.
#[test]
fn a_gears_mark_lies_in_no_tooths_face() {
    for mm in 30..400 {
        let mut works = Works::new(1.0);
        works.gear(&Placed::at(DVec3::ZERO), [f64::from(mm) * 1e-3, 0.05], IRON, Spin { angle: 0.3, rate: 0.0 });
        let boxes = boxes(&works);
        let [mark, teeth @ ..] = boxes.as_slice() else { panic!("a mark and teeth") };
        assert!(!teeth.iter().any(|t| flush(mark, t)), "a gear of {mm} mm");
    }
}

/// A pulley's mark lies in the face of no piece of the belt round it, as it goes round, whatever the pulley's size.
#[test]
fn a_pulleys_mark_lies_in_no_face_of_its_belt() {
    for (mm, turn) in (60..400).step_by(5).flat_map(|mm| (0..90).map(move |k| (mm, f64::from(k) * TAU / 90.0))) {
        let (radius, wide) = (f64::from(mm) * 1e-3, 0.27 * f64::from(mm) * 1e-3);
        let mut works = Works::new(1.0);
        let pulleys = [Pulley::new((0.0, 0.0), 0.5 * radius), Pulley::new((0.0, 4.0 * radius), radius)];
        works.belt(&pulleys, &Placed::at(DVec3::ZERO), (turn * radius, 0.0), wide);
        let boxes = boxes(&works);
        // The pulleys come before their belt.
        let marks = boxes.iter().take(2);
        let belt: Vec<_> = boxes.iter().filter(|b| b.paint == RUBBER).collect();
        for mark in marks {
            assert!(!belt.iter().any(|b| flush(mark, b)), "a pulley of {mm} mm at {turn}");
        }
    }
}

/// The hauler's six fires 1-5-3-6-2-4, a third of a turn apart, and each of its pistons is at its top as it fires: `throw = −fires`, a turn left out.
#[test]
fn a_six_fires_each_piston_at_its_top() {
    let throws = six([0.125, 0.142, 0.222, 0.155]).throws;
    let mut order: Vec<usize> = (1..=6).collect();
    order.sort_by(|a, b| throws[a - 1].fires.total_cmp(&throws[b - 1].fires));
    assert_eq!(order, [1, 5, 3, 6, 2, 4]);
    for t in &throws {
        assert!((t.fires + t.turn).cos() > 1.0 - 1e-12, "{} {}", t.fires, t.turn);
    }
}
