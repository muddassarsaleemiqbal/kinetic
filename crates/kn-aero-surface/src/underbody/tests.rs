use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, PascalSeconds};

use super::{Floor, Over, wave};
use crate::panel::{Flow, Panel, Shape};

/// The rig's body (Southampton's, for its diffusers with rake: 800 × 400 × 310 mm, its floor 536 mm and its diffuser 200 mm),
/// its floor's panels alone, the diffuser at `angle`.
fn rig(angle: f64) -> Shape {
    let (half, floor, ramp) = (0.2, 0.536, 0.2);
    let slope = DVec3::new(-det::cos(angle), det::sin(angle), 0.0) * (0.5 * ramp);
    let panel = |centroid: DVec3, back: DVec3| Panel {
        centroid,
        normal: DVec3::Z.cross(back).normalize() * -DVec3::Z.cross(back).y.signum(),
        half: [back, DVec3::Z * half],
        edge: Meters::new(0.0),
        porosity: 0.0,
    };
    let flat = panel(DVec3::NEG_X * (0.5 * floor), DVec3::NEG_X * (0.5 * floor));
    let ramp = panel(DVec3::NEG_X * floor + slope, slope);
    Shape { panels: vec![flat, ramp], ..Shape::default() }
}

/// Its downforce coefficient on its 0.124 m² of front, `height` m over the ground at its nose and pitched nose down by
/// `rake`.
fn downforce(angle: f64, height: f64, rake: f64, base: f64) -> f64 {
    let floor = Floor::of(&rig(angle), DVec3::X, DVec3::Y).unwrap();
    let gaps: Vec<f64> = floor.points().iter().map(|p| height + p.y - p.x * det::tan(rake)).collect();
    let (density, viscosity) = (KilogramsPerCubicMeter::new(1.225), PascalSeconds::new(1.8e-5));
    let flow = Flow { air: DVec3::NEG_X * 20.0, spin: DVec3::ZERO, density, viscosity };
    let w = Over { floor: &floor, gaps: &gaps }.loads(&flow, base);
    -w.force.y / (0.5 * 1.225 * 400.0 * 0.124)
}

/// One cosine against its closed form: a floor whose gap widens as `h = h₀ e^{ax}`, where `φ'' + a φ' − k² φ = −c a` has
/// constant coefficients, `φ = c a / k² + A e^{r₁ x} + B e^{r₂ x}`.
#[test]
fn a_wave_of_the_channel_is_the_closed_forms() {
    let (a, k, c, leaves) = (0.8_f64, 7.85_f64, 1.27, 0.09);
    let n = 200_u32;
    let dx = 0.7 / f64::from(n);
    let steps = vec![dx; 200];
    let gaps: Vec<f64> = (0..=n).map(|i| 0.04 * det::exp(a * dx * f64::from(i))).collect();
    let phi = wave(&steps, &gaps, (k, c)).into_iter().map(|[still, by]| still + leaves * by);
    let root = det::sqrt(a * a / 4.0 + k * k);
    let (r1, r2) = (-a / 2.0 + root, -a / 2.0 - root);
    let far = c * a / (k * k);
    // A + B = −far; A r₁ e^{r₁L} + B r₂ e^{r₂L} = c · leaves.
    let (e1, e2) = (r1 * det::exp(r1 * 0.7), r2 * det::exp(r2 * 0.7));
    let big = (c * leaves + far * e2) / (e1 - e2);
    let exact = |x: f64| far + big * det::exp(r1 * x) + (-far - big) * det::exp(r2 * x);
    for (i, p) in phi.enumerate().step_by(40) {
        let x = dx * f64::from(u32::try_from(i).unwrap());
        assert!((p - exact(x)).abs() < 1e-3 * far, "{p} against {} at {x} m", exact(x));
    }
}

/// Southampton's body with a 6.2° diffuser 40 mm over a moving ground pulls down by 0.360, measured on the whole of it. The
/// channel gives three quarters of that, the edges' vortices being left out, and more with the nose lower than the tail. A flat
/// floor makes only what the base draws. The 16.3° diffuser makes most at 37 mm, by Ruhrmann and Zhang's 0.65, and less
/// both over and under it.
#[test]
fn a_floor_pulls_down_as_the_measured_body_does() {
    let (gentle, steep) = (0.1082, 0.2845);
    let level = downforce(gentle, 0.040, 0.0, -0.2);
    let raked = downforce(gentle, 0.040, 0.0838, -0.2);
    let flat = [0.0, -0.2].map(|base| downforce(0.0, 0.040, 0.0, base));
    let heights = [0.01, 0.02, 0.03, 0.037, 0.045, 0.07, 0.09].map(|h| downforce(steep, h, 0.0, -0.2));
    println!("level {level:.3}, raked {raked:.3}; flat {flat:?}; 16.3° by height {heights:.3?}");
    assert!((level - 0.266).abs() < 0.005 && raked > level, "{level}, {raked}");
    assert!(flat[0].abs() < 1e-12 && flat[1] > 0.0 && flat[1] < 0.1, "{flat:?}");
    assert!(
        heights[..4].windows(2).all(|w| w[0] < w[1]) && heights[3..].windows(2).all(|w| w[0] > w[1]),
        "{heights:?}"
    );
}
