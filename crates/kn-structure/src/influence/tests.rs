use kn_body::Material;
use kn_math::DVec3;
use kn_units::{KilogramMetersSquared, Kilograms, Meters};

use super::{Check, Common, CutError, Influence, InfluenceError, PointLoad, Verdict};
use crate::{Beam, Frame, JointLoad, Load, Member, Node, Scratch, Section};

const MASS: f64 = 7.85;
const PITCH: f64 = 0.1;
const COLUMNS: usize = 24;
const ROWS: usize = 7;

/// `n` as a float.
fn real(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap())
}

/// A deterministic generator (a 64-bit linear congruential one, Knuth's MMIX constants), uniform in [−1, 1).
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        f64::from(u32::try_from(self.0 >> 32).unwrap()) / 2_147_483_648.0 - 1.0
    }
    fn vec(&mut self) -> DVec3 {
        DVec3::new(self.next(), self.next(), self.next())
    }
}

fn weld(a: usize, b: usize, side: f64) -> Beam {
    let s = Meters::new(side);
    Beam { a, b, member: Member { section: Section::Rectangle { y: s, z: s }, material: Material::STEEL } }
}

/// A chassis plate of `COLUMNS × ROWS` welded 0.1 m steel cubes (scene I's, smaller), every neighbour welded.
fn plate() -> (Vec<Node>, Vec<Beam>) {
    let i = KilogramMetersSquared::new(MASS * PITCH * PITCH / 6.0);
    let mut nodes = Vec::new();
    let mut beams = Vec::new();
    for c in 0..COLUMNS {
        for r in 0..ROWS {
            let at = DVec3::new((real(c) - real(COLUMNS - 1) / 2.0) * PITCH, 0.0, (real(r) - 3.0) * PITCH);
            nodes.push(Node { at, mass: Kilograms::new(MASS), inertia: [i; 3] });
            let me = c * ROWS + r;
            if c > 0 {
                beams.push(weld(me - ROWS, me, 0.06));
            }
            if r > 0 {
                beams.push(weld(me - 1, me, 0.06));
            }
        }
    }
    (nodes, beams)
}

/// The plate's ports: four axles below its corners and two hitches beyond its ends, as scene I's chassis has.
fn ports() -> Vec<DVec3> {
    let x = (real(COLUMNS) / 2.0 - 3.0) * PITCH;
    vec![
        DVec3::new(x, -0.5, 0.45),
        DVec3::new(x, -0.5, -0.45),
        DVec3::new(-x, -0.5, 0.45),
        DVec3::new(-x, -0.5, -0.45),
        DVec3::new(real(COLUMNS) * PITCH / 2.0 + 0.25, 0.0, 0.0),
        DVec3::new(-(real(COLUMNS) * PITCH / 2.0 + 0.25), 0.0, 0.0),
    ]
}

/// The axles share the weight: their vertical forces' common mode.
fn common() -> Vec<Common> {
    vec![Common::same(1, vec![0, 1, 2, 3])]
}

fn weight() -> Vec<PointLoad> {
    let w = MASS * 9.806_65 * real(COLUMNS * ROWS) / 4.0;
    ports().into_iter().take(4).map(|at| PointLoad { at, force: DVec3::Y * w, moment: DVec3::ZERO }).collect()
}

/// A case: the weight on the axles with random sideways, fore-and-aft and twisting loads of up to `scale` of it,
/// pulls at the hitches, each load a little off its port, and a random turning rate.
fn case(rng: &mut Rng, scale: f64) -> (Vec<PointLoad>, DVec3) {
    let w = MASS * 9.806_65 * real(COLUMNS * ROWS) / 4.0;
    let loads = ports()
        .into_iter()
        .map(|at| PointLoad {
            at: at + rng.vec() * 1e-9,
            force: (DVec3::Y + rng.vec() * scale) * w,
            moment: rng.vec() * scale * w * 0.1,
        })
        .collect();
    (loads, rng.vec() * 3.0)
}

/// The direct answer: each load spread where it acts, and the frame solved.
fn direct(frame: &Frame, loads: &[PointLoad], omega: DVec3) -> Vec<JointLoad> {
    let mut at_nodes: Vec<Load> = Vec::new();
    for l in loads {
        frame.spread(l.at, l.force, l.moment, &mut at_nodes);
    }
    frame.member_loads(&at_nodes, (omega, DVec3::NEG_Y * 9.806_65), &mut Scratch::default()).0
}

/// The largest difference over the largest load, forces and moments apart.
fn relative(a: &[JointLoad], b: &[JointLoad]) -> (f64, f64) {
    let big = |f: fn(&JointLoad) -> DVec3| b.iter().map(|l| f(l).length()).fold(0.0, f64::max);
    let diff = |f: fn(&JointLoad) -> DVec3| a.iter().zip(b).map(|(x, y)| (f(x) - f(y)).length()).fold(0.0, f64::max);
    (diff(|l| l.force) / big(|l| l.force), diff(|l| l.moment) / big(|l| l.moment))
}

fn utilisations(frame: &Frame, loads: &[JointLoad]) -> Vec<f64> {
    loads
        .iter()
        .enumerate()
        .map(|(i, l)| {
            let m = frame.beam(i).unwrap().member;
            m.section.stress(l, &m.material).utilisation
        })
        .collect()
}

/// The answer a check must give, from every beam's load.
fn expected(us: &[f64]) -> (f64, Vec<usize>) {
    (us.iter().copied().fold(0.0, f64::max), (0..us.len()).filter(|&i| us[i] >= 1.0).collect())
}

fn table(frame: &Frame) -> Influence {
    Influence::new(frame, &ports(), common(), &weight()).unwrap()
}

/// Every beam's load from the table is the direct solve's to rounding, loads a nanometre off their ports included.
#[test]
fn the_table_gives_the_direct_loads() {
    let (nodes, beams) = plate();
    let frame = Frame::new(nodes, &beams).unwrap();
    let t = table(&frame);
    let mut rng = Rng(7);
    for _ in 0..40 {
        let (loads, omega) = case(&mut rng, 0.5);
        let c = t.coefficients(&loads, omega).unwrap();
        let (f, m) = relative(&t.loads(&c), &direct(&frame, &t.at_ports(&loads), omega));
        assert!(f < 1e-9 && m < 1e-9, "force {f:.2e}, moment {m:.2e}");
    }
}

/// The screen finds the largest utilisation and every beam past ultimate, whatever it skips, and skips most beams.
#[test]
fn the_screen_misses_no_overload_and_finds_the_peak() {
    let (nodes, beams) = plate();
    let frame = Frame::new(nodes, &beams).unwrap();
    let t = table(&frame);
    let mut rng = Rng(11);
    let (mut found, mut all, mut overloads) = (0, 0, 0);
    for k in 0..60 {
        // Loads scaled so the peak lands from well below ultimate to well past it.
        let (mut loads, omega) = case(&mut rng, 0.3);
        let first = expected(&utilisations(&frame, &direct(&frame, &t.at_ports(&loads), DVec3::ZERO))).0;
        let scale = (0.2 + 0.05 * real(k)) / first;
        for l in &mut loads {
            l.force *= scale;
            l.moment *= scale;
        }
        let truth = utilisations(&frame, &direct(&frame, &t.at_ports(&loads), omega));
        let (peak, past) = expected(&truth);
        let Verdict::Screened(Check { peak: p, past: q, found: n }) = t.check(&t.coefficients(&loads, omega).unwrap())
        else {
            continue;
        };
        assert!((p - peak).abs() <= 1e-9 * peak, "case {k}: peak {p} against {peak}");
        assert_eq!(q, past, "case {k}");
        overloads += past.len();
        // The skips are counted below ultimate: past it, every beam whose bound passes 1 must be found.
        if peak < 1.0 {
            found += n;
            all += truth.len();
        }
    }
    assert!(overloads > 0, "no case passed ultimate");
    assert!(all > 0 && found * 2 < all, "the screen found {found} of {all} beams below ultimate");
}

/// A utilisation within the guard of ultimate is left to the direct solve, either side of it.
#[test]
fn a_utilisation_at_ultimate_goes_to_the_direct_solve() {
    let (nodes, beams) = plate();
    let frame = Frame::new(nodes, &beams).unwrap();
    let t = table(&frame);
    let (loads, _) = case(&mut Rng(3), 0.3);
    let c = t.coefficients(&loads, DVec3::ZERO).unwrap();
    let Verdict::Screened(check) = t.check(&c) else { panic!("ambiguous at its own scale") };
    for side in [1.0 - 2e-10, 1.0 + 2e-10] {
        // Loads scaled so the largest utilisation is `side`: utilisation is homogeneous in the load, the turning rate
        // left out (it is quadratic).
        let k = side / check.peak;
        let scaled: Vec<PointLoad> =
            loads.iter().map(|l| PointLoad { at: l.at, force: l.force * k, moment: l.moment * k }).collect();
        assert_eq!(t.check(&t.coefficients(&scaled, DVec3::ZERO).unwrap()), Verdict::Ambiguous, "at {side}");
    }
}

/// The round 18 review, finding 5: a weld near ultimate in a frame whose peak is far past it. Cases scaled so one
/// beam sits from 1e-9 to 1e-7 either side of ultimate while the peak is about ten: the check leaves it to the direct
/// solve, or finds the direct solve's overloads and peak. The table's error is relative to the largest load, so a band
/// fixed in utilisation could decide such a beam otherwise than the direct solve; it is padded by the beam's bound.
#[test]
fn a_beam_near_ultimate_beside_a_far_peak_is_decided_as_the_direct_solve_does() {
    let (nodes, beams) = plate();
    let frame = Frame::new(nodes, &beams).unwrap();
    let t = table(&frame);
    let (loads, _) = case(&mut Rng(5), 0.3);
    let us = utilisations(&frame, &direct(&frame, &t.at_ports(&loads), DVec3::ZERO));
    let peak = expected(&us).0;
    // The beam nearest a tenth of the peak.
    let b = (0..us.len()).min_by(|&i, &j| (us[i] / peak - 0.1).abs().total_cmp(&(us[j] / peak - 0.1).abs())).unwrap();
    let (mut screened, mut ambiguous) = (0, 0);
    for off in [-1e-7, -3e-8, -1e-8, -1e-9, 1e-9, 1e-8, 3e-8, 1e-7] {
        let k = (1.0 + off) / us[b];
        let scaled: Vec<PointLoad> =
            loads.iter().map(|l| PointLoad { at: l.at, force: l.force * k, moment: l.moment * k }).collect();
        let truth = expected(&utilisations(&frame, &direct(&frame, &t.at_ports(&scaled), DVec3::ZERO)));
        match t.check(&t.coefficients(&scaled, DVec3::ZERO).unwrap()) {
            Verdict::Ambiguous => ambiguous += 1,
            Verdict::Screened(c) => {
                screened += 1;
                assert_eq!(c.past, truth.1, "beam {b} at 1 {off:+e}: peak {}", truth.0);
                assert!(
                    (c.peak - truth.0).abs() <= 1e-9 * truth.0,
                    "at 1 {off:+e}: peak {} against {}",
                    c.peak,
                    truth.0
                );
            }
        }
    }
    assert!(ambiguous > 0 && screened + ambiguous == 8, "{screened} screened, {ambiguous} left to the direct solve");
}

/// A load away from every port has no coefficients, and is left where it acts for the direct solve; a port on a
/// node, or a group naming a port twice, is refused.
#[test]
fn a_load_off_every_port_is_solved_directly() {
    let (nodes, beams) = plate();
    let frame = Frame::new(nodes, &beams).unwrap();
    let t = table(&frame);
    let off = PointLoad { at: DVec3::new(0.0, -0.5, 0.0), force: DVec3::Y, moment: DVec3::ZERO };
    assert!(t.coefficients(&[off], DVec3::ZERO).is_none());
    assert_eq!(t.at_ports(&[off]), vec![off]);
    let on = frame.node_at(5);
    assert_eq!(Influence::new(&frame, &[on], Vec::new(), &[]).err(), Some(InfluenceError::Port(0)));
    let twice = vec![Common::same(1, vec![0, 0])];
    assert_eq!(Influence::new(&frame, &ports(), twice, &[]).err(), Some(InfluenceError::Common(0)));
}

/// A load a little off its port is the port's load with the moment its force makes about the port: the frame's
/// answer for it, spread at the port, is the same as for the load moved by hand.
#[test]
fn a_load_near_a_port_acts_at_it() {
    let (nodes, beams) = plate();
    let frame = Frame::new(nodes, &beams).unwrap();
    let t = table(&frame);
    let port = ports()[4];
    let near =
        PointLoad { at: port + DVec3::new(1e-6, -2e-6, 3e-6), force: DVec3::new(1e4, 2e3, -5e2), moment: DVec3::Y };
    let moved = t.at_ports(&[near]);
    assert_eq!(moved[0].at, port);
    assert_eq!(moved[0].moment, near.moment + (near.at - port).cross(near.force));
    let c = t.coefficients(&[near], DVec3::ZERO).unwrap();
    let (f, m) = relative(&t.loads(&c), &direct(&frame, &moved, DVec3::ZERO));
    assert!(f < 1e-9 && m < 1e-9, "force {f:.2e}, moment {m:.2e}");
}

/// Three welds broken one after another, the plate still whole: the table and the intact factors with the
/// releases agree with a frame built afresh without them, and the screen with its loads.
#[test]
fn connected_breaks_match_a_fresh_frame() {
    let (nodes, beams) = plate();
    let frame = Frame::new(nodes.clone(), &beams).unwrap();
    let mut t = table(&frame);
    let mut gone = Vec::new();
    let mut rng = Rng(19);
    for cut in [beams.len() / 2, beams.len() / 2 + 2, 40] {
        t.cut(&frame, cut).unwrap();
        gone.push(cut);
        let kept: Vec<usize> = (0..beams.len()).filter(|i| !gone.contains(i)).collect();
        let fresh = Frame::new(nodes.clone(), &kept.iter().map(|&i| beams[i]).collect::<Vec<_>>()).unwrap();
        for _ in 0..10 {
            let (loads, omega) = case(&mut rng, 0.5);
            let reference = direct(&fresh, &t.at_ports(&loads), omega);
            let c = t.coefficients(&loads, omega).unwrap();
            let all = t.loads(&c);
            assert!(gone.iter().all(|&g| all[g] == JointLoad::default()));
            let table: Vec<JointLoad> = kept.iter().map(|&i| all[i]).collect();
            let (f, m) = relative(&table, &reference);
            assert!(f < 5e-9 && m < 5e-9, "after {gone:?}: force {f:.2e}, moment {m:.2e}");
            let mut released = direct(&frame, &t.at_ports(&loads), omega);
            t.release(&mut released);
            let (f, m) = relative(&released, &all);
            assert!(f < 1e-9 && m < 1e-9, "released, after {gone:?}: force {f:.2e}, moment {m:.2e}");
            // The screen against the fresh frame's own answer.
            let us = utilisations(&fresh, &reference);
            let peak = us.iter().copied().fold(0.0, f64::max);
            if let Verdict::Screened(check) = t.check(&c) {
                assert!((check.peak - peak).abs() <= 5e-9 * peak, "{} against {peak}", check.peak);
            }
        }
    }
    assert_eq!(t.cut(&frame, 40), Err(CutError::Beam));
}

/// The round 18 review, nit 2: a break is refused against a frame other than the one the table was built on (a
/// node moved), and the table is left as it was.
#[test]
fn a_break_against_another_frame_is_refused() {
    let (nodes, beams) = plate();
    let frame = Frame::new(nodes.clone(), &beams).unwrap();
    let mut t = table(&frame);
    let mut moved = nodes;
    moved[3].at.x += 1e-6;
    let other = Frame::new(moved, &beams).unwrap();
    assert_eq!(t.cut(&other, 0), Err(super::CutError::Frame));
    assert!(t.cut(&frame, 0).is_ok());
}

/// The round 19 review, finding 9: a frame whose beam's section turned (20 × 40 mm to 40 × 20 mm, the same area,
/// one bending stiffness four times the other) or whose beam's material is stiffer, and nothing else, is another
/// frame: a break against it is refused, and the table is left as it was.
#[test]
fn a_break_against_a_frame_with_another_section_or_material_is_refused() {
    let (nodes, beams) = plate();
    let with = |section: Section, stiffen: f64| {
        let mut beams = beams.clone();
        beams[5].member.section = section;
        beams[5].member.material.youngs_modulus *= stiffen;
        Frame::new(nodes.clone(), &beams).unwrap()
    };
    let (tall, wide) = (Meters::new(0.02), Meters::new(0.04));
    let frame = with(Section::Rectangle { y: tall, z: wide }, 1.0);
    let mut t = table(&frame);
    let turned = with(Section::Rectangle { y: wide, z: tall }, 1.0);
    assert_eq!(t.cut(&turned, 0), Err(CutError::Frame), "a turned section");
    let stiffer = with(Section::Rectangle { y: tall, z: wide }, 1.5);
    assert_eq!(t.cut(&stiffer, 0), Err(CutError::Frame), "a stiffer material");
    assert!(t.cut(&frame, 0).is_ok());
}

/// A weld that alone joins two halves cannot be broken in the table: the frame must be rebuilt.
#[test]
fn a_break_that_parts_the_frame_is_refused() {
    let (mut nodes, mut beams) = plate();
    // A second plate beside the first along +x, joined to it by one weld at their middle rows.
    let n = nodes.len();
    let shift = DVec3::X * PITCH * real(COLUMNS);
    nodes.extend(plate().0.into_iter().map(|node| Node { at: node.at + shift, ..node }));
    beams.extend(plate().1.into_iter().map(|b| Beam { a: b.a + n, b: b.b + n, ..b }));
    let bridge = beams.len();
    beams.push(weld((COLUMNS - 1) * ROWS + 3, n + 3, 0.06));
    let frame = Frame::new(nodes, &beams).unwrap();
    // The hitch beyond the first plate's end stands on the second's node, and is left out.
    let mut places = ports();
    places.remove(4);
    let mut t = Influence::new(&frame, &places, common(), &weight()).unwrap();
    let before = t.loads(&t.coefficients(&weight(), DVec3::ZERO).unwrap());
    assert_eq!(t.cut(&frame, bridge), Err(CutError::Singular));
    assert_eq!(t.cuts(), 0);
    assert_eq!(t.loads(&t.coefficients(&weight(), DVec3::ZERO).unwrap()), before);
}

/// Utilisation is absolutely homogeneous and subadditive in the load, for every section: the screen's bound rests
/// on both.
#[test]
fn utilisation_is_homogeneous_and_subadditive() {
    let sections = [
        Section::Rectangle { y: Meters::new(0.06), z: Meters::new(0.03) },
        Section::Round { diameter: Meters::new(0.05) },
        Section::Tube { outer_diameter: Meters::new(0.08), wall: Meters::new(0.004) },
    ];
    let mut rng = Rng(23);
    let u = |s: &Section, l: &JointLoad| s.stress(l, &Material::STEEL).utilisation;
    for s in &sections {
        for _ in 0..2000 {
            let a = JointLoad { force: rng.vec() * 1e5, moment: rng.vec() * 1e3 };
            let b = JointLoad { force: rng.vec() * 1e5, moment: rng.vec() * 1e3 };
            let k = rng.next() * 7.0;
            let sum = JointLoad { force: a.force + b.force, moment: a.moment + b.moment };
            let scaled = JointLoad { force: a.force * k, moment: a.moment * k };
            assert!(u(s, &sum) <= (u(s, &a) + u(s, &b)) * (1.0 + 1e-14), "{s:?}");
            assert!((u(s, &scaled) - k.abs() * u(s, &a)).abs() <= 1e-14 * u(s, &scaled).max(1e-300), "{s:?}");
        }
    }
}

/// With the plate's three lowest elastic modes added, the table gives the direct loads plus each mode's motion times
/// its member loads, and the modes' forces follow from the coefficients; and after a break, a mode's column is the broken frame's static response to the mode's inertial
/// load `ω² M φ`, which its member loads are on the intact frame (`K φ = ω² M φ`).
#[test]
fn a_tables_elastic_modes_add_their_motion_and_take_breaks_as_loads() {
    let (nodes, beams) = plate();
    let frame = Frame::new(nodes.clone(), &beams).unwrap();
    let modes = frame.modes(3, &mut Scratch::default());
    assert_eq!(modes.len(), 3);
    let mut t = table(&frame);
    t.vibrate(&frame, &modes);
    let mut rng = Rng(23);
    for _ in 0..10 {
        let (loads, omega) = case(&mut rng, 0.5);
        let excess = [rng.next(), rng.next(), rng.next()].map(|x| x * 1e-3);
        let mut c = t.coefficients(&loads, omega).unwrap();
        t.excite(&mut c, &excess);
        let mut want = direct(&frame, &t.at_ports(&loads), omega);
        for (mode, x) in modes.iter().zip(excess) {
            for (w, m) in want.iter_mut().zip(mode.members()) {
                w.force += m.force * x;
                w.moment += m.moment * x;
            }
        }
        let (f, m) = relative(&t.loads(&c), &want);
        assert!(f < 1e-9 && m < 1e-9, "force {f:.2e}, moment {m:.2e}");
        // The modal forces from the coefficients are the spread loads' own.
        let mut spread = Vec::new();
        for l in t.at_ports(&loads) {
            frame.spread(l.at, l.force, l.moment, &mut spread);
        }
        for (mode, p) in modes.iter().zip(t.modal_forces(&c, &modes, omega)) {
            let want = mode.force(&spread, omega);
            assert!((p - want).abs() <= 1e-9 * want.abs().max(1.0), "{p} against {want}");
        }
    }
    let cut = beams.len() / 2;
    t.cut(&frame, cut).unwrap();
    let kept: Vec<Beam> = (0..beams.len()).filter(|&i| i != cut).map(|i| beams[i]).collect();
    let fresh = Frame::new(nodes.clone(), &kept).unwrap();
    for (k, mode) in modes.iter().enumerate() {
        let w2 = mode.omega().value().powi(2);
        let inertial: Vec<Load> = (0..nodes.len())
            .map(|i| {
                let (u, r) = mode.shape(i);
                let own =
                    DVec3::new(nodes[i].inertia[0].value(), nodes[i].inertia[1].value(), nodes[i].inertia[2].value());
                Load { node: i, force: u * MASS * w2, moment: own * r * w2 }
            })
            .collect();
        let reference = fresh.member_loads(&inertial, (DVec3::ZERO, DVec3::ZERO), &mut Scratch::default()).0;
        let mut excess = [0.0; 3];
        excess[k] = 1.0;
        let mut c = t.coefficients(&[], DVec3::ZERO).unwrap();
        t.excite(&mut c, &excess);
        let all = t.loads(&c);
        let column: Vec<JointLoad> = (0..beams.len()).filter(|&i| i != cut).map(|i| all[i]).collect();
        let (f, m) = relative(&column, &reference);
        assert!(f < 1e-7 && m < 1e-7, "mode {k}: force {f:.2e}, moment {m:.2e}");
    }
}
