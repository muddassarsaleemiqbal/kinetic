use kn_body::Material;
use kn_math::DVec3;
use kn_units::{KilogramMetersSquared, Kilograms, Meters, Seconds};

use super::{StressHistory, Toe};
use crate::frame::{Beam, DAMPING, Frame, Load, Mode, Node, Scratch};
use crate::{Member, Section};

/// The bar's depth, across its bending, and its width; its nodes' spacing, m, and how many.
const DEPTH: f64 = 0.06;
const WIDTH: f64 = 0.12;
const PITCH: f64 = 0.1;
const NODES: u32 = 41;
/// Each node's mass, kg.
const MASS: f64 = 7850.0 * DEPTH * WIDTH * PITCH;

/// A free steel bar 4 m long, 120 by 60 mm, as [`NODES`] nodes: it bends at 11, 30 and 59 Hz over its depth and at 22
/// over its width.
fn bar() -> Frame {
    let mass = MASS;
    let i = KilogramMetersSquared::new(mass * PITCH * PITCH / 6.0);
    let at = |k: u32| DVec3::X * PITCH * f64::from(k);
    let nodes = (0..NODES).map(|k| Node { at: at(k), mass: Kilograms::new(mass), inertia: [i; 3] }).collect();
    let section = Section::Rectangle { y: Meters::new(DEPTH), z: Meters::new(WIDTH) };
    let member = Member { section, material: Material::STEEL };
    let beams: Vec<Beam> = (1..usize::try_from(NODES).unwrap()).map(|k| Beam { a: k - 1, b: k, member }).collect();
    Frame::new(nodes, &beams).unwrap()
}

/// The bar's upper face where beam 20 starts, at its middle node.
fn middle() -> Toe {
    Toe { beam: 20, along: Meters::new(-PITCH / 2.0), fibre: [Meters::new(DEPTH / 2.0), Meters::new(0.0)] }
}

fn push(node: usize, y: f64) -> Load {
    Load { node, force: DVec3::Y * y, moment: DVec3::ZERO }
}

/// The toe's stress each step as `load` gives the force on the bar's middle for each, its ends pushed back with half
/// each, its modes damped by `zeta`.
fn run(zeta: f64, hz: f64, steps: u32, load: impl Fn(u32) -> f64) -> Vec<f64> {
    let frame = bar();
    let mut scratch = Scratch::default();
    let modes = frame.modes(4, &mut scratch);
    assert_eq!(modes.len(), 4);
    let mut history = StressHistory::new(&frame, &modes, &[middle()]);
    (0..steps)
        .map(|k| {
            let f = load(k);
            let loads = [push(20, f), push(0, -f / 2.0), push(40, -f / 2.0)];
            let forces: Vec<f64> = modes.iter().map(|m: &Mode| m.force(&loads, DVec3::ZERO)).collect();
            let (statics, _) = frame.member_loads(&loads, (DVec3::ZERO, DVec3::ZERO), &mut scratch);
            let at = |b: usize| statics.get(b).copied().unwrap_or_default();
            let out = history.step(&modes, (at, &forces), Seconds::new(1.0 / hz), zeta);
            out.first().unwrap().value()
        })
        .collect()
}

/// Three-point bending, held: `M = F L / 4` at the middle, `σ = 6 M / (b d²)` on its face, pressed on the side the push
/// comes to and stretched beyond it. The first step starts at rest, so it neither jumps nor rings.
#[test]
fn a_steady_load_gives_the_flexure_formulas_stress() {
    let by_hand = 1000.0 * 4.0 / 4.0 * 6.0 / (WIDTH * DEPTH * DEPTH);
    for s in run(DAMPING, 240.0, 50, |_| 1000.0) {
        assert!((s / by_hand - 1.0).abs() < 1e-6, "{s} Pa against {by_hand}");
    }
}

/// A blow of 20 N·s that lasts one step rings the bar as hard at 960 Hz as at 3840 Hz, within 5 %, and at 240 Hz, where
/// the step is a quarter of the stiffest mode's turn, within a third; its force read as it stands is 16 times as large
/// at the finest step as at the coarsest.
#[test]
fn a_blow_rings_the_same_whatever_the_step() {
    let peak = |hz: f64, steps: u32| {
        let of = run(DAMPING, hz, steps, |k| if k == 1 { 20.0 * hz } else { 0.0 });
        of.into_iter().map(f64::abs).fold(0.0, f64::max)
    };
    let (game, middling, fine) = (peak(240.0, 60), peak(960.0, 240), peak(3840.0, 960));
    let near = |a: f64, within: f64| (a / fine - 1.0).abs() < within;
    assert!(near(middling, 0.05) && near(game, 1.0 / 3.0), "{game}, {middling} and {fine} Pa");
}

/// The bar's middle bending moment under `load` at each of `steps` steps of `1 / hz`, by its own equation of motion: 41
/// masses on the finite-difference beam (`M = E I y''`, `m ÿ = −M'' p`; Clough and Penzien, *Dynamics of Structures*, 2nd
/// ed., 1993, §17-2), undamped, stepped by central differences finely enough to be exact here.
fn chain(hz: f64, steps: u32, load: impl Fn(u32) -> f64) -> Vec<f64> {
    let stiff = Material::STEEL.youngs_modulus.value() * WIDTH * DEPTH.powi(3) / 12.0;
    let n = usize::try_from(NODES).unwrap();
    let fine = 100_u32;
    let dt = 1.0 / (hz * f64::from(fine));
    let (mut y, mut v, mut m) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    (0..steps)
        .map(|k| {
            let f = load(k);
            for _ in 0..fine {
                for i in 1..n - 1 {
                    m[i] = stiff * (y[i - 1] - 2.0 * y[i] + y[i + 1]) / (PITCH * PITCH);
                }
                for i in 0..n {
                    let (left, right) = (if i > 0 { m[i - 1] } else { 0.0 }, if i + 1 < n { m[i + 1] } else { 0.0 });
                    let mut force = -(left - 2.0 * m[i] + right) / PITCH;
                    force += if i == n / 2 { f } else { 0.0 } - if i == 0 || i == n - 1 { f / 2.0 } else { 0.0 };
                    v[i] += force / MASS * dt;
                    y[i] += v[i] * dt;
                }
            }
            m[n / 2]
        })
        .collect()
}

/// Under a rough load, four modes give the stress the whole bar's own motion does, within 5 % of its size.
#[test]
fn a_few_modes_and_a_lag_do_for_the_whole_bar() {
    // Six sines from 2 to 47 Hz, none a multiple of another.
    let rough = |k: u32| {
        let t = f64::from(k) / 960.0;
        [2.0, 5.3, 13.9, 19.1, 31.7, 47.3].iter().map(|f| 100.0 * libm::sin(core::f64::consts::TAU * f * t)).sum()
    };
    let modulus = WIDTH * DEPTH * DEPTH / 6.0;
    // Pushed up in the middle the bar hogs there: its upper face stretches as `y''` falls.
    let whole: Vec<f64> = chain(960.0, 480, rough).iter().map(|m| -m / modulus).collect();
    let few = run(0.0, 960.0, 480, rough);
    let size = |of: &[f64]| of.iter().map(|s| s * s).sum::<f64>().sqrt();
    let apart: Vec<f64> = few.iter().zip(&whole).map(|(a, b)| a - b).collect();
    assert!(size(&apart) < 0.05 * size(&whole), "{} of {}", size(&apart), size(&whole));
}
