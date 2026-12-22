//! A chart's picture, drawn point by point into its pixels: hairlines at its ticks and the curves over them.

use bevy::color::ColorToPacked;
use bevy::prelude::*;
use kn_shell::draw::f32_of;

/// The picture's size, pixels.
pub(crate) const SIZE: [u16; 2] = [420, 150];
/// The surface, its hairlines and its axes.
const SURFACE: [u8; 3] = [0x19, 0x19, 0x19];
const HAIR: [u8; 3] = [0x30, 0x30, 0x30];
const AXIS: [u8; 3] = [0x47, 0x47, 0x47];
/// Of its height, what its highest point fills.
const FILLED: f64 = 0.94;

/// One curve: its points, its colour and half its line's width, pixels.
pub(crate) struct Curve<'a> {
    pub(crate) points: &'a [[f64; 2]],
    pub(crate) rgb: [u8; 3],
    pub(crate) half: f32,
}

/// A round step that parts `span` into at most five.
pub(crate) fn step(span: f64) -> f64 {
    if !(span > 0.0 && span.is_finite()) {
        return 1.0;
    }
    let tenth = libm::exp10(libm::floor(libm::log10(span / 5.0)));
    [1.0, 2.0, 5.0].map(|k| k * tenth).into_iter().find(|s| span / s <= 5.0 + 1e-9).unwrap_or(10.0 * tenth)
}

/// The ticks from 0 to `span` a round [`step`] apart.
pub(crate) fn ticks(span: f64) -> Vec<f64> {
    let by = step(span);
    (0u8..=5).map(|k| f64::from(k) * by).filter(|t| *t <= span * (1.0 + 1e-9)).collect()
}

/// How far the curves reach along each axis from 0, and never nothing.
pub(crate) fn reach(curves: &[&[[f64; 2]]]) -> [f64; 2] {
    let most = |i: usize| {
        let all = curves.iter().flat_map(|c| c.iter()).filter_map(|p| p.get(i).copied());
        all.fold(0.0, kn_math::det::max).max(1e-9)
    };
    [most(0), most(1) / FILLED]
}

/// Where `value` lies from the axes' corner, as a share of the picture.
pub(crate) fn share(value: f64, reach: f64) -> f64 {
    value / reach
}

/// The picture of `curves` up to `reach`, as rows of sRGB pixels with alpha, from its top.
pub(crate) fn picture(curves: &[Curve<'_>], reach: [f64; 2]) -> Vec<u8> {
    let [wide, high] = SIZE;
    let at = |[x, y]: [f64; 2]| {
        let across = share(x, reach[0]) * f64::from(wide - 1);
        [f32_of(across), f32_of((1.0 - share(y, reach[1])) * f64::from(high - 1))]
    };
    let [across, up] = reach.map(ticks);
    let columns: Vec<f32> = across.iter().map(|&t| at([t, 0.0])[0]).collect();
    let rows: Vec<f32> = up.iter().map(|&t| at([0.0, t])[1]).collect();
    let on = |lines: &[f32], p: u16| lines.iter().any(|l| (l - f32::from(p)).abs() <= 0.5);
    let mut out: Vec<[f32; 3]> = Vec::with_capacity(usize::from(wide) * usize::from(high));
    for (j, i) in (0..high).flat_map(|j| (0..wide).map(move |i| (j, i))) {
        let ground = if i == 0 || j + 1 == high {
            AXIS
        } else if on(&columns, i) || on(&rows, j) {
            HAIR
        } else {
            SURFACE
        };
        out.push(ground.map(f32::from));
    }
    for curve in curves {
        let points: Vec<[f32; 2]> = curve.points.iter().map(|&p| at(p)).collect();
        for (pixel, over) in out.iter_mut().zip(cover(&points, curve.half)) {
            for (c, to) in pixel.iter_mut().zip(curve.rgb.map(f32::from)) {
                *c += (to - *c) * over;
            }
        }
    }
    let byte = |c: f32| Srgba::rgb(c / 255.0, 0.0, 0.0).to_u8_array()[0];
    out.iter().flat_map(|&[r, g, b]| [byte(r), byte(g), byte(b), u8::MAX]).collect()
}

/// How much of each pixel the line through `points` covers, `half` its width: by the pixel's distance to it.
fn cover(points: &[[f32; 2]], half: f32) -> Vec<f32> {
    let [wide, high] = SIZE;
    let mut out = vec![0.0_f32; usize::from(wide) * usize::from(high)];
    for pair in points.windows(2) {
        let [a, b] = pair else { continue };
        let near = |k: usize, p: u16| {
            let ends = a.get(k).zip(b.get(k));
            ends.is_some_and(|(a, b)| (a.min(*b) - half - 1.0..=a.max(*b) + half + 1.0).contains(&f32::from(p)))
        };
        for y in (0..high).filter(|&y| near(1, y)) {
            for x in (0..wide).filter(|&x| near(0, x)) {
                let over = (half + 0.5 - distance([f32::from(x), f32::from(y)], *a, *b)).clamp(0.0, 1.0);
                if let Some(c) = out.get_mut(usize::from(y) * usize::from(wide) + usize::from(x)) {
                    *c = c.max(over);
                }
            }
        }
    }
    out
}

/// How far `p` is from the line from `a` to `b`.
fn distance(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let [p, a, b] = [p, a, b].map(Vec2::from);
    let along = b - a;
    let s = ((p - a).dot(along) / along.length_squared().max(1e-9)).clamp(0.0, 1.0);
    p.distance(a + along * s)
}
