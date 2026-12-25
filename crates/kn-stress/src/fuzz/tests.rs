//! Fuzzed failures kept as tests: each seed failed before its fix.

/// Issue #94: a random circuit whose Newton's method alternated between its cached linear stamp and a fresh one at its
/// first step, to the iteration limit (residual 3.5e-5).
#[test]
fn circuit_200082_converges() {
    let outcome = super::run(200_082, false);
    assert!(outcome.is_ok(), "{:?}", outcome.err());
}

/// The round 21 review, finding 7: #94's fallback holds circuit 200082 to its iterations a step (83, decisions §37);
/// a regression to more than 90 fails here, though the circuit would still converge within Newton's budget.
#[test]
fn circuit_200082_converges_within_its_iterations() {
    use super::Trial;
    let mut t = super::circuits::circuit(&mut crate::Rng::new(200_082));
    for step in 0..super::STEPS {
        assert!(t.step(step).is_ok(), "step {step} failed");
    }
    assert!(t.most <= 90, "{} Newton iterations in a step", t.most);
}

/// The round 20 review's finding 9 began #94's fresh stamps the second time a stamp within tolerance on cached flows had
/// not converged, not at 80 % of the budget: these two circuits then never converged (seed 300034 at step 115, 300058
/// at step 0, residual about 1.1e-4), and the change was reverted (decisions §37). Both must hold every invariant.
#[test]
fn circuits_300034_and_300058_converge() {
    for seed in [300_034, 300_058] {
        let outcome = super::run(seed, false);
        assert!(outcome.is_ok(), "seed {seed}: {:?}", outcome.err());
    }
}

/// Issue #70: the coupled trials that missed their networks' tolerance were rigs on a 60 Hz world coupled at the
/// networks' 1/240 s. The ports read each step's mean rate over a quarter of the world's step, four times too fast,
/// and a light rotor on a stiff motor rang between the motor's lines, doubling its swing each step to 1e8 rad/s
/// (hidden from the speed check: a rotor spinning on its own axis has no speed). Each seed must now hold every
/// invariant.
#[test]
fn the_coupled_seeds_of_issue_70_hold() {
    for seed in [300_039, 300_067, 300_083, 300_107, 300_119, 300_135] {
        let outcome = super::run(seed, false);
        assert!(outcome.is_ok(), "seed {seed}: {:?}", outcome.err());
    }
}

/// A pile's 1.6 g foam box asleep under a heavy body that met it slower than any wake: with no impulse yet, the pair
/// joined no island, and the heavy body was solved against the sleeping box as against a wall, 5.6 kN of friction
/// kept on one point. Woken the next step with that as its warm start, the box left at 1,838 m/s.
#[test]
fn a_box_woken_under_a_body_solved_against_it_is_not_flung() {
    let outcome = super::run(301_389, false);
    assert!(outcome.is_ok(), "{:?}", outcome.err());
}

/// Piles that went to 1e14 m/s once the packed solver's relaxing pass swept each constraint until it settled (round
/// 15), and the three still flung after the round's guard (#85). 301553 was traced to one constraint's coarse step (`kn-constraint`,
/// `lone/solve/coarse.rs`): it solved the patch's normal rows as equalities on its three rigid modes, then clamped
/// each point at zero, and two contact points a few microns apart made one mode cost nearly nothing, so the step put
/// tens of newton-seconds on one point and as much below zero on its twin, which the clamp kept (seed 301553: a 10 t
/// block landing on a 0.14 kg box left it at 30 km/s). The step is now monotone: shortened to keep every impulse at or
/// above zero, it never raises the energy. That alone made all six hold, with the guard and without it (measured
/// before the sticking patch's twist was corrected). Each seed must hold every invariant, on its own.
///
/// Each runs in a pool of four workers and again in a pool of one (the round 16 review, finding 11): a pile of 5 to 125
/// boxes is under the core's 128-tree threshold, and run from a test's own thread it took that thread alone both
/// times, so a fault that only many workers show could pass.
fn pile_holds(seed: u64) {
    let many = super::run_on(seed, 4);
    let one = super::run_on(seed, 1);
    match (many, one) {
        (Ok((a, 4)), Ok((b, 1))) => assert_eq!(a, b, "seed {seed}: four workers {a:016x}, one {b:016x}"),
        other => panic!("seed {seed}: {other:?}"),
    }
}

/// The same on a pile past that threshold, so the step's parallel paths run: 400 steel boxes of 0.3 to 0.6 m in a
/// 10 × 10 grid of columns four high, each set a little off its column, dropped and stepped 2 s. Four workers and one
/// end bit for bit the same, every body's state finite, with no fault.
#[test]
fn a_large_pile_is_the_same_on_four_workers_and_one() {
    use kn_math::{DQuat, DVec3};
    use kn_physics::{BodyDesc, Material, Pose, Shape, World};
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut w = World::default();
            let floor = Shape::cuboid(DVec3::new(60.0, 1.0, 60.0));
            w.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0)))).ok()?;
            let mut rng = crate::rng::Rng::new(17);
            for i in 0..400_u32 {
                let (col, level) = (i % 100, i / 100);
                let s = rng.range(0.3, 0.6);
                let x = f64::from(col % 10) * 1.0 + rng.range(-0.05, 0.05);
                let z = f64::from(col / 10) * 1.0 + rng.range(-0.05, 0.05);
                let at = DVec3::new(x, 0.35 + f64::from(level) * 0.7, z);
                let turn = DQuat::from_rotation_y(rng.range(-0.3, 0.3));
                let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(s)), Material::STEEL, Pose::new(at, turn));
                w.add_body(&desc).ok()?;
            }
            for _ in 0..480 {
                w.step();
            }
            let mut state = String::new();
            w.write_state(&mut state).ok()?;
            let finite = w.bodies().all(|b| w.velocity(b).is_some_and(|(v, om)| v.is_finite() && om.is_finite()));
            Some((state, finite, w.faults(), rayon::current_num_threads()))
        })
    };
    let (many, one) = (run(4), run(1));
    let (Some(many), Some(one)) = (many, one) else { panic!("a run could not be made") };
    assert_eq!((many.1, many.2, many.3), (true, 0, 4), "four workers: finite, faults, workers");
    assert_eq!((one.1, one.2, one.3), (true, 0, 1), "one worker: finite, faults, workers");
    assert!(many.0 == one.0, "four workers and one differ");
}

#[test]
fn pile_300173_holds() {
    pile_holds(300_173);
}

#[test]
fn pile_300417_holds() {
    pile_holds(300_417);
}

#[test]
fn pile_300449_holds() {
    pile_holds(300_449);
}

/// Thought in round 15 to be point-by-point sweeps pumping energy on a stack of very different masses (decisions §31).
#[test]
fn pile_300497_holds() {
    pile_holds(300_497);
}

/// Thought in round 15 to be the sticking patch's model of its spread (decisions §31; that fault is real, the round
/// 15 review's finding 2, fixed and tested on its own in `kn-constraint`).
#[test]
fn pile_300925_holds() {
    pile_holds(300_925);
}

#[test]
fn pile_301553_holds() {
    pile_holds(301_553);
}

/// Issue #43: chain 300720 hung its 0.4 g disc inside the 10 cm block it was anchored to. The drawing checked each link
/// against the links before it, not against the anchor; the contact then pushed the disc out against a hinge sprung at
/// 4.3e6 N·m/rad and its stops, and the bar beyond spun to 6,400 rad/s in a step (decisions §69). Every chain drawn,
/// anchored or free, must be built with no body inside another by more than the stress scenes' 1 mm, as a built
/// machine is checked (`World::overlaps_among`).
#[test]
fn no_chain_is_drawn_inside_its_anchor() {
    let mut drawn = 0;
    for seed in (300_000..300_400).filter(|&s| super::Case::of(s) == super::Case::Chain).chain([300_720]) {
        let Ok(mut t) = super::physics::chain(&mut crate::Rng::new(seed)) else { continue };
        let all: Vec<kn_physics::BodyId> = t.world.bodies().collect();
        let inside = t.world.overlaps_among(&all, kn_units::Meters::new(1e-3));
        assert!(inside.is_empty(), "seed {seed}: {inside:?}");
        drawn += 1;
    }
    assert!(drawn > 80, "only {drawn} chains drawn");
}

/// Issue #43: chains 100484, 100520, 100616 and 100756 closed a loop at one link's centre from a thin link far from it,
/// its anchor out in the air: 8.5 cm off the axis of 100756's 3 mm rod, whose spin about that axis (2.3e-10 kg·m²) the
/// loop then drove to 47,000 rad/s in a step (decision 163). Every loop a chain closes must be anchored on both its
/// links, within their bounds grown by the smallest real part (5 mm), and loops must still be drawn.
#[test]
fn every_loop_a_chain_closes_is_anchored_on_both_its_links() {
    let reach = kn_physics::limits::SMALLEST_PART.value();
    let mut loops = 0;
    let seeds = (100_000..100_800).filter(|&s| super::Case::of(s) == super::Case::Chain);
    for seed in seeds.chain([100_484, 100_520, 100_616, 100_756]) {
        let Ok(t) = super::physics::chain(&mut crate::Rng::new(seed)) else { continue };
        let w = &t.world;
        for j in w.joints().filter(|&j| w.is_loop(j)) {
            let (Some(at), Some((a, b))) = (w.joint_frame(j), w.joint_bodies(j)) else { continue };
            for body in [a, b] {
                let (Some(shape), Some(pose)) = (w.shape(body), w.pose(body)) else { continue };
                let local = pose.inverse().transform_point(at.position).abs();
                let bounds = shape.local_half_extents() + kn_math::DVec3::splat(reach);
                assert!(local.cmple(bounds).all(), "seed {seed}: loop {j:?} anchored {local} from {body:?}'s centre");
            }
            loops += 1;
        }
    }
    assert!(loops >= 5, "only {loops} loops drawn");
}

/// Issue #43's last seed (200976): a chain of 20 links from 1.3 mg to 91 kg lands on its foot, and a 58 mg rod in it that turned at 80 rad/s as the step
/// began went to 50,000 within it and threw a link of 1.6 kg at 30 m/s. What is left of such a step is split finer, at once as fine as the turn asks: split
/// in two a substep at a time, seed 100380's rod had two more substeps of over half a turn each. Seed 200180's blow in the last of 32 substeps went into the next step as a
/// steady force, eight times the impulse (decision §1100).
#[test]
fn a_part_spun_up_within_a_step_gains_no_energy() {
    for seed in [200_976, 100_380, 200_180] {
        let held = super::run(seed, false);
        assert!(held.is_ok(), "{seed}: {held:?}");
    }
}

/// Issue #43: the cube a chain grafts on mid-run was anchored 10 cm up in its link's own frame and 10 cm under the
/// cube, so on a turned link the two anchors began up to 20 cm apart, and the joint's pull closing them threw seed
/// 100692's 0.4 kg link and its 63 kg cube about with 42 J (decision 178). A graft onto any link of a chain must be
/// anchored on both, within their bounds grown by the smallest real part (5 mm).
#[test]
fn a_graft_is_anchored_on_both_its_parts() {
    let reach = kn_physics::limits::SMALLEST_PART.value();
    let mut grafts = 0;
    let seeds = (100_000..100_200).filter(|&s| super::Case::of(s) == super::Case::Chain);
    for seed in seeds.chain([100_692]) {
        let Ok(mut t) = super::physics::chain(&mut crate::Rng::new(seed)) else { continue };
        let links: Vec<kn_physics::BodyId> = t.world.bodies().collect();
        for onto in links {
            let Ok(Some(cube)) = super::physics::grafted(&mut t.world, onto) else { continue };
            let w = &t.world;
            let Some(j) = w.joints().find(|&j| w.joint_bodies(j) == Some((onto, cube))) else { continue };
            let Some(at) = w.joint_frame(j) else { continue };
            for body in [onto, cube] {
                let (Some(shape), Some(pose)) = (w.shape(body), w.pose(body)) else { continue };
                let local = pose.inverse().transform_point(at.position).abs();
                let bounds = shape.local_half_extents() + kn_math::DVec3::splat(reach);
                assert!(local.cmple(bounds).all(), "seed {seed}: graft anchored {local} from {body:?}'s centre");
            }
            grafts += 1;
        }
    }
    assert!(grafts >= 100, "only {grafts} grafts made");
}

/// Issue #43: a graft's cube was left out of the energy scale fixed at the start, so a 63 kg steel cube was weighed
/// against seed 100040's single 1 J link. Its joint refused (the link is past the largest mass ratio from it), the cube
/// stays loose where it was placed, touching the link, and its first step after the graft gained 0.94 J: 0.01 % of its
/// own 62.8 kg × 9.81 m/s² × 16 m = 9.86 kJ, but 19 times the 5 % of 1 J the check allowed (decision 178).
#[test]
fn chain_100040_weighs_its_graft_against_the_cube() {
    let outcome = super::run(100_040, false);
    assert!(outcome.is_ok(), "{:?}", outcome.err());
}

/// Chains an impact on their joints' stops used to throw apart: held at their last impulse through the next free motion,
/// the stops threw sub-gram sliders between heavy links at hundreds of metres a second (`kn_articulation`, `lean.rs`; #43).
/// 100104 failed at step 140, 100284 at 65, 100328 at 2 and 200704 at 168; and, cut to what the joint leaned with as the
/// free motion began, 100696 at 28 (a 171 kg load caught by a straightening chain) and 200008 at 34.
#[test]
fn chains_struck_on_their_stops_hold() {
    for seed in [100_104, 100_284, 100_328, 100_696, 200_008, 200_704] {
        let outcome = super::run(seed, false);
        assert!(outcome.is_ok(), "seed {seed}: {:?}", outcome.err());
    }
}

/// A chain whose second link is wedged against its anchor's corner, the contact's normal a hair from both its pins: the
/// normal row alone held it with 2e7 N and friction took that back, a pair the next weld's break let go of with 1.5 kJ
/// (`kn-constraint`, `Part::jammed`; #43). It failed at step 77.
#[test]
fn a_jammed_contact_stores_no_force() {
    let outcome = super::run(200_468, false);
    assert!(outcome.is_ok(), "{:?}", outcome.err());
}

/// A closed chain of 33 links from 3 mg to 100 kg whose light end whips round: the armatures lent to its light joints (`kn-articulation`, `stiff.rs`) had 1 MJ made from nothing, and
/// gave it to the links at 1 kJ a substep, until one went at 768 m/s (#43, decision §1108).
#[test]
fn a_chain_draws_no_energy_from_its_armatures() {
    assert_eq!(super::run(2_000_284, false), Ok(()));
}

/// Two chains closed into loops, whose loops' last forces, held through the next free motion, threw the gram bars between
/// them (`kn-constraint`, `held/cut.rs`; #43): 100380 ended in a fault at step 31, 100484 at 317 m/s at step 76.
#[test]
fn looped_chains_jerked_about_hold() {
    for seed in [100_380, 100_484] {
        let outcome = super::run(seed, false);
        assert!(outcome.is_ok(), "seed {seed}: {:?}", outcome.err());
    }
}

/// Two links of one chain folded onto each other over the short third between them, wedged by its hinges: the contact's
/// normal and friction held each other with 4 kN·s and more each substep, and gave the loose end 12 kJ (`kn-constraint`,
/// `solve/jammed.rs`; #43). It failed at step 131.
#[test]
fn links_folded_onto_each_other_store_no_force() {
    let outcome = super::run(200_328, false);
    assert!(outcome.is_ok(), "{:?}", outcome.err());
}

/// Hoists that were flung at 200 m/s and more (decisions §862): 62, 94 and 5436 by a rope sliding over bars, whose friction was taken a solve late and grew to 5e10 N; 180 by a sheave that spun under a rope
/// it hardly bent; 1033 by a light drum with 358 kg on its rope's very end; 322 by a light rope snatched while it whipped; 579 by a slack span that kept its rope from a short one; 26 by a sheave of 14 mm that turned more than half a turn a step; 2891 by a block fallen on its side that took back a rope 8 m beside it (§107). 4135's rope grew by 63 mm (§107).
#[test]
fn hoists_are_not_flung() {
    for seed in [62, 94, 180, 1033, 322, 5436, 579, 26, 2_891, 4_135] {
        let outcome = super::run(1_000_000_000 + seed, false);
        assert!(outcome.is_ok(), "{:?}", outcome.err());
    }
}

/// Vehicles that landed hard and shook their steering to pieces (decisions §863 and §864): 103, a car whose wheel wound past its stops in one step; 304, a truck standing on ice, whose rack its own friction's projection
/// set back under its valve's push. And two hydraulic machines at work, behind counterbalance valves.
#[test]
fn vehicles_land_and_machines_lower_their_loads() {
    for seed in [3_000_000_103, 3_000_000_304, 2_000_003_432, 2_000_004_763] {
        let outcome = super::run(seed, false);
        assert!(outcome.is_ok(), "{seed}: {:?}", outcome.err());
    }
}

/// Linkages whose stiff springs and stops gave energy (decisions §865): 649, a spring that a coupling's projection turned
/// on another branch; 999, a stop met beside a spring of 893 radians a substep; 1179, gears and such a spring; 350 and
/// 3668, springs that rang on and grew. Then a strong damper that pushed its row on, and a stop
/// that held one that had turned away from it (decisions §1301); friction that went by a rate its spring had turned round, and a
/// damper by one that a gear had taken away (§1303); and arms that a stiff spring's held force and a gear's flung (§1300).
/// Then two whose springs join members that swing past each other (§1223), and one with a stop damped 190 times over whose rate
/// its gear had taken up (§1224). The last twelve: springs solved before a stop's blow on a light branch, and not again (202,537
/// to 308,990, §1227); one through its arm's own hinge (208,067, §1228); a gear's held push that flung a light arm until its
/// motion was no number (413,945, §1229); a stop between a light arm and a hard spring, short by the solve's own softness
/// (216,620, §1227); members wedged between the ground and a hard stop (228,157 and 228,174, §1227); a rod on the ground whose
/// friction died away to no number (502,579, §1229); and a long arm on a short crank, its rows solved apart (525,371, §1350).
#[test]
fn linkages_gain_nothing() {
    let mended = [649, 999, 1179, 350, 2265, 6955, 54_216, 50_466, 8_605, 8_713, 110_465, 103_414, 129_630];
    let blows = [202_537, 210_756, 108_507, 151_558, 308_990];
    let others = [14_619, 62_730, 213_823, 208_067, 413_945, 216_620, 228_157, 228_174, 502_579, 525_371];
    for seed in mended.into_iter().chain(blows).chain(others) {
        let outcome = super::run(4_000_000_000 + seed, false);
        assert!(outcome.is_ok(), "{seed}: {:?}", outcome.err());
    }
}

/// One of them held as it was drawn, and gained for 18 of 121 ways to round its sizes: a light arm between two springs of 291 and 150
/// radians a step that a force held through one free motion had flung (decisions §1469).
#[test]
fn a_linkage_holds_however_its_sizes_are_rounded() {
    for last in -12..=12 {
        assert_eq!(super::hold_nudged(4_000_103_414, last), Ok(()), "{last}");
    }
}

/// Closed linkages that were flung, or gained: at rest on several stops at once, the solve's fallback working out what the
/// pins across their plane carry as one rounding over another; let go with a gear between two four-bars; and drawn
/// straight by their load (decisions §866). Of the last six, five were flung round within one free motion by what
/// was held on them, and one, drawn straight with its loop 5 mm open, was turned to shut it (decisions §1300). Four more
/// were pried open by a millimetre or a few by the held force of a spring as stiff as a closed valve's oil (§1224).
#[test]
fn closed_linkages_gain_nothing() {
    let mended = [8, 34, 21, 271, 583, 99, 126, 11_015, 10_812, 8_803_476, 8_805_680];
    let pried = [8_802_482, 1_000_006_139, 2_000_004_113, 2_000_005_461];
    for seed in mended.into_iter().chain(pried).map(|k| super::LOOPS + k) {
        assert_eq!(super::run(seed, false), Ok(()), "{seed}");
    }
}

/// People driven about at random, blown on, pushed, put out and struck stay in one piece and over the ground (§1306). The last
/// was flung by its held forces until its motion was no number (§1229).
#[test]
fn people_hold() {
    for seed in (super::PEOPLE..super::PEOPLE + 6).chain([super::PEOPLE + 127]) {
        assert_eq!(super::run(seed, false), Ok(()), "{seed}");
    }
}

/// Hulls of any size and weight, dropped, thrown, pushed and flooded, gain nothing from the water and are not flung (§1360). The
/// first kept lifting its own bow (§1361).
#[test]
fn hulls_hold() {
    for seed in [645, 0, 1, 2, 3, 4].map(|k| super::AFLOATS + k) {
        assert_eq!(super::run(seed, false), Ok(()), "{seed}");
    }
}

/// Buckets driven about at random in random ground make and lose no soil, to the tick (§1360).
#[test]
fn buckets_hold() {
    for seed in super::DIGGERS..super::DIGGERS + 6 {
        assert_eq!(super::run(seed, false), Ok(()), "{seed}");
    }
}
