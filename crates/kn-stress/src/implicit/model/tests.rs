//! A rope's rim leaving and taking it back in the machine solver (`kn-implicit`) against the world on the same rig.

use kn_implicit::{Settings, Solver};
use kn_math::DVec3;
use kn_physics::{Anchor, BodyDesc, BodyId, Grip, Material, Pose, RopeDesc, RopeId, Sense, Shape, Sheave, World};
use kn_units::{KilogramsPerMeter, Meters, Newtons, Seconds};

/// The hook's mass, kg.
const KG: f64 = 50.0;

/// The world's rig of `kn-physics`'s `rope_limits.rs` (#64): a 50 kg hook hung 3 m under a fixed 0.5 m sheave, from a
/// 40 mm wire rope made fast 10 m to the sheave's left level with its top, struck sideways at 11 m/s.
fn world() -> (World, BodyId, RopeId) {
    let mut w = World::default();
    let g = w.settings().g().value();
    let cube = |w: &mut World, at: DVec3| {
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at)))
    };
    let (Some(anchor), Some(wheel)) = (cube(&mut w, DVec3::new(-10.0, 0.5, 0.0)).ok(), cube(&mut w, DVec3::ZERO).ok())
    else {
        panic!("the rig's fixed bodies were not made");
    };
    let side = (KG / Material::STEEL.density.value()).cbrt();
    let mut desc =
        BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::at(DVec3::new(0.5, -3.0, 0.0)));
    desc.velocity = DVec3::new(11.0, 0.0, 0.0);
    let Ok(hook) = w.add_body(&desc) else { panic!("the hook was not made") };
    let rim = Sheave {
        centre: DVec3::ZERO,
        axis: DVec3::Z,
        radius: Meters::new(0.5),
        sense: Sense::Negative,
        grip: Grip::Turns,
        turns: 0,
    };
    let rope = RopeDesc {
        start: (anchor, Anchor::Point(DVec3::ZERO)),
        sheaves: vec![(wheel, rim)],
        end: (hook, DVec3::ZERO),
        diameter: Meters::new(0.04),
        mass: KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(7.3e7),
        retardation: Seconds::new(0.002),
        tension: Newtons::new(KG * g),
    };
    let Ok(id) = w.add_rope(&rope) else { panic!("the rope was not made") };
    (w, hook, id)
}

/// The machine solver built from the world as it stands, its hook moving at `velocity`.
fn solver(w: &World, hook: BodyId, velocity: DVec3) -> Solver {
    let (mut m, _) = super::model(&w.export());
    if let Some(b) = m.bodies.get_mut(hook.index()) {
        b.velocity = velocity;
    }
    Solver::new(&m, Settings::default())
}

/// The world and the solver stepped side by side (both at 1/240 s): the gap between their hooks at each tick, m, and
/// the ticks at which each had the sheave leave the rope's path or take it back.
struct Run {
    gaps: Vec<f64>,
    world: Vec<usize>,
    here: Vec<usize>,
}

fn side_by_side(w: &mut World, s: &mut Solver, hook: BodyId, id: RopeId, ticks: usize) -> Run {
    let mut run = Run { gaps: Vec::new(), world: Vec::new(), here: Vec::new() };
    let (mut was_world, mut was_here) = (w.rope_on_sheave(id, 1) == Some(true), s.rope_on(0, 1));
    for tick in 0..ticks {
        w.step();
        s.step();
        let at = w.pose(hook).map_or(DVec3::ZERO, |p| p.position);
        run.gaps.push((at - s.body_pose(hook.index()).0).length());
        let (on_world, on_here) = (w.rope_on_sheave(id, 1) == Some(true), s.rope_on(0, 1));
        if on_world != was_world {
            run.world.push(tick);
        }
        if on_here != was_here {
            run.here.push(tick);
        }
        (was_world, was_here) = (on_world, on_here);
    }
    run
}

/// Whether the solver's sheave left and came back at the world's ticks, to within one.
fn together(run: &Run) -> bool {
    run.world.len() == run.here.len() && run.world.iter().zip(&run.here).all(|(&a, &b)| a.abs_diff(b) <= 1)
}

/// The widest gap between the hooks over `ticks`, m.
fn widest(run: &Run, ticks: core::ops::Range<usize>) -> f64 {
    run.gaps.get(ticks).map_or(f64::MAX, |g| g.iter().copied().fold(0.0, f64::max))
}

/// #104, part 3: the world's #64 rig built in the machine solver from the world's export. Struck at 11 m/s, the hook
/// swings up past the sheave's tangent and back, and the solver's sheave leaves the rope's path and takes it back each
/// within a tick of the world's (it reads the rope after its move, the world before its next), the hooks within 1 mm of
/// each other through both and until the rope snatches taut under the sheave 0.15 s after, and within 2 cm over the
/// 2.5 s (the two solvers take a stiff rope's snatch apart: 16 mm at its worst, 3 mm after it).
#[test]
fn the_machine_solvers_sheave_leaves_and_takes_the_rope_back_with_the_worlds() {
    let (mut w, hook, id) = world();
    let mut s = solver(&w, hook, DVec3::new(11.0, 0.0, 0.0));
    let run = side_by_side(&mut w, &mut s, hook, id, 600);
    assert_eq!(run.world.len(), 2, "the world's sheave did not leave and come back: {:?}", run.world);
    assert!(together(&run), "the sheave left and came back at {:?}, in the world at {:?}", run.here, run.world);
    let back = run.world.get(1).copied().unwrap_or(0);
    let close = widest(&run, 0..back + 36);
    assert!(close < 1e-3, "the hooks were {close} m apart before the rope snatched");
    let all = widest(&run, 0..600);
    assert!(all < 0.02, "the hooks were {all} m apart");
}

/// The rig exported 0.75 s in, the sheave off the rope's path in the world: off it in the solver too, which takes it
/// back within a tick of the world as the hook falls, the hooks within 0.1 mm until then and 2 cm over the 1.75 s.
/// The world reports a tick's end velocity but moves by its mean (in free flight, `g h / 2` apart), so the solver's
/// hook is started at the world's move over its last tick, the motion both carry on.
#[test]
fn a_sheave_off_the_worlds_rope_is_off_the_machine_solvers_and_taken_back_with_it() {
    let (mut w, hook, id) = world();
    for _ in 0..179 {
        w.step();
    }
    let last = w.pose(hook).map_or(DVec3::ZERO, |p| p.position);
    w.step();
    assert_eq!(w.rope_on_sheave(id, 1), Some(false), "the world's sheave is on the rope's path 0.75 s in");
    let moved = w.pose(hook).map_or(DVec3::ZERO, |p| p.position) - last;
    let mut s = solver(&w, hook, moved / w.settings().step.value());
    assert!(!s.rope_on(0, 1), "the solver's sheave is on the rope's path");
    let run = side_by_side(&mut w, &mut s, hook, id, 420);
    assert_eq!(run.world.len(), 1, "the world's sheave did not take the rope back: {:?}", run.world);
    assert!(together(&run), "the sheave came back at {:?}, in the world at {:?}", run.here, run.world);
    let back = run.world.first().copied().unwrap_or(0);
    let close = widest(&run, 0..back);
    assert!(close < 1e-4, "the hooks were {close} m apart before the sheave came back");
    let all = widest(&run, 0..420);
    assert!(all < 0.02, "the hooks were {all} m apart");
}
