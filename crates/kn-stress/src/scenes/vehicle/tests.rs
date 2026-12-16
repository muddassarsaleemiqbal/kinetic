use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Section, Settings, Shape, World};
use kn_structure::{Frame, SIXTY_HERTZ, Schedule, Scratch, Watch};
use kn_units::{Meters, Newtons, Seconds};

use super::groups::{PartSpec, Weld, frame_parts, local_loads, mass_of, node_loads, split};
use super::impact::{before, impact_loads, world_touches};

/// A beam of five 0.1 m steel parts welded in a row (40 mm square welds) bridges two posts 0.4 m apart, and a 400 kg
/// steel ball falls 2 m onto its middle. (It was a 0.37 m cube: with its contact load spread over its face as the
/// packed solver now solves it, its corners stood over the posts, 0.3 m apart within, and the welds saw a fraction of
/// three-point bending; round 15.) By hand a weld takes about 4.3 kN·m in bending (400 MPa × 0.04³ / 6), which
/// three-point bending over 0.4 m reaches at about 43 kN; the ball's 6.3 m/s is read as its energy-equivalent load
/// (about 1 MN on the beam's stiffness between the posts' inner edges, decisions §105), and its weight at rest is
/// 3.9 kN. Every step on which a weld is past its ultimate strength, checking every step, must be a step
/// [`SIXTY_HERTZ`] checks, from each phase of its cadence, or one no worse than its last check found, where the 60 Hz
/// cadence alone checks it in one phase of four: the impact is found the step it comes, where a break would act.
#[test]
fn a_sharp_impact_is_checked_on_the_step_it_comes() {
    // Four substeps a step, as the test was written (decisions §28); the core's default one is the next test.
    impact_checked(Settings { step: Seconds::new(1.0 / 240.0), substeps: 4, ..Settings::default() });
}

/// [`a_sharp_impact_is_checked_on_the_step_it_comes`] at the core's default, 240 Hz with one substep. On one step's
/// impulse it failed, a weld past ultimate up to three steps before the cadence checked it (the round 12 review,
/// finding 10); on the energy-equivalent impact load the impact's step jumps (#59, decisions §105).
#[test]
fn a_sharp_impact_is_checked_on_the_step_it_comes_at_the_default_step() {
    impact_checked(Settings::default());
}

/// The same impact read the same however it is stepped (`STR-13`, `damage-wear-structure.md` §8.1): the worst weld's
/// utilisation within 5 % between 240, 480 and 960 Hz and one or four substeps. On one step's impulse it grew as the
/// step shrank (5.6, 11.2 and 22.4 times ultimate at 240, 480 and 960 Hz in `prevalidate-damage-wear.md` §3.1's
/// case). The impact load's own size is checked against hand calculations in `kn-structure` (`frame::tests`).
#[test]
fn an_impact_reads_the_same_load_at_any_step() {
    let runs: Vec<(u32, usize, f64)> = [(240, 1), (240, 4), (480, 1), (960, 1)]
        .into_iter()
        .map(|(hz, substeps)| {
            let step = Seconds::new(1.0 / f64::from(hz));
            (hz, substeps, impact_checked(Settings { step, substeps, ..Settings::default() }))
        })
        .collect();
    let low = runs.iter().map(|r| r.2).fold(f64::INFINITY, f64::min);
    let high = runs.iter().map(|r| r.2).fold(0.0, f64::max);
    assert!(high <= 1.05 * low, "{runs:?}");
}

/// The impact case of [`a_sharp_impact_is_checked_on_the_step_it_comes`], stepped with `settings` for a second: the
/// worst utilisation any weld reached.
fn impact_checked(settings: Settings) -> f64 {
    let pitch = 0.1;
    let specs: Vec<PartSpec> =
        (0..5).map(|i| PartSpec { at: DVec3::new(pitch * (f64::from(i) - 2.0), 0.0, 0.0), mass: 7.85 }).collect();
    let welds: Vec<Weld> = (0..4).map(|i| Weld { a: i, b: i + 1, side: 0.04, broken: false }).collect();
    let mut adjacent = vec![Vec::new(); 5];
    for (k, w) in welds.iter().enumerate() {
        adjacent[w.a].push(k);
        adjacent[w.b].push(k);
    }
    let group = split(&[0, 1, 2, 3, 4], &specs, &welds, &adjacent).remove(0);
    let (nodes, beams, _, _) =
        frame_parts(&group, (&specs, &welds, &adjacent), (group.centre, pitch), &mut [usize::MAX; 5]);
    let frame = Frame::new(nodes, &beams).unwrap();

    let mut world = World::new(settings);
    for x in [-0.2, 0.2] {
        let post = BodyDesc::fixed(
            Shape::cuboid(DVec3::new(0.1, 0.9, 0.3)),
            Material::STEEL,
            Pose::at(DVec3::new(x, 0.5, 0.0)),
        );
        world.add_body(&post).unwrap();
    }
    let shape = Shape::cuboid(DVec3::new(0.5, 0.1, 0.1));
    let desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, 1.0, 0.0)))
        .with_mass(mass_of(&group, &specs, pitch));
    let beam = world.add_body(&desc).unwrap();
    // A 400 kg steel ball, touching the beam at its middle alone: three-point bending.
    let radius = libm::cbrt(400.0 / 7850.0 * 3.0 / (4.0 * core::f64::consts::PI));
    let ball = Shape::Sphere { radius: Meters::new(radius) };
    world.add_body(&BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::new(0.0, 3.05 + radius, 0.0)))).unwrap();

    let weld = Section::Rectangle { y: Meters::new(0.04), z: Meters::new(0.04) };
    let cadence = Schedule { jump: f64::INFINITY, ..SIXTY_HERTZ };
    // Each schedule from each of the cadence's four phases (its first check at step 0 to 3), so the impact's own step
    // decides nothing.
    let (mut watches, mut steady) = ([Watch::default(); 4], [Watch::default(); 4]);
    // The worst weld each phase's last check saw.
    let mut seen = [0.0_f64; 4];
    let (mut read, mut raw, mut scratch) = (Vec::new(), Vec::new(), Scratch::default());
    let (mut past, mut missed, mut peak_worst) = (Vec::new(), 0, 0.0_f64);
    let mut t = 0.0;
    for step in 0_u64.. {
        if t >= 1.0 {
            break;
        }
        t += settings.step.value();
        let was = before(&world, world.bodies());
        world.step();
        world.body_loads(beam, &mut read);
        let touches = world_touches(&world, &was, beam, &mut raw);
        let (pose, (_, w)) = (world.pose(beam).unwrap(), world.velocity(beam).unwrap());
        let turn = pose.rotation.inverse();
        let point_loads =
            impact_loads(&frame, pose, (&[], &touches), &mut scratch).unwrap_or_else(|| local_loads(pose, &read));
        let peak = Newtons::new(point_loads.iter().map(|l| l.force.length()).fold(0.0, f64::max));
        let loads = node_loads(&frame, &point_loads);
        let (members, _) = frame.member_loads(&loads, (turn * w, turn * world.settings().gravity), &mut scratch);
        let worst = members.iter().map(|m| weld.stress(m, &Material::STEEL).utilisation).fold(0.0, f64::max);
        peak_worst = peak_worst.max(worst);
        for (phase, ((watch, alone), seen)) in (0_u64..).zip(watches.iter_mut().zip(&mut steady).zip(&mut seen)) {
            if step < phase {
                continue;
            }
            let due = SIXTY_HERTZ.due(watch, step, peak);
            if due {
                watch.checked(step, peak);
                *seen = worst;
            }
            let on_cadence = cadence.due(alone, step, peak);
            if on_cadence {
                alone.checked(step, peak);
            }
            if worst >= 1.0 {
                // Checked, or no worse than its last check found: the step after an impact, its body still closing on
                // the impactor while the solver stops it, reads a smaller impact of its own.
                assert!(
                    due || worst <= *seen,
                    "step {step}, phase {phase}: a weld at {worst:.2} of ultimate, not checked (last {seen:.2})"
                );
                missed += usize::from(!on_cadence);
            }
        }
        if worst >= 1.0 {
            past.push(step);
        }
    }
    assert!(!past.is_empty(), "the impact never passed ultimate");
    assert!(missed >= 3 * past.len(), "the cadence alone checked {past:?} in more than one phase of four");
    peak_worst
}
