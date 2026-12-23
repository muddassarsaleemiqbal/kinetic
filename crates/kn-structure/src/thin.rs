//! Open sections folded or rolled from flat plates, one after another: channels, angles and hats (`damage-wear-structure.md` §2.1; plan 1.25).
//!
//! Such a section is its plates' middle line, each as thick as it is. Everything it is worth comes off that line exactly, but for the corners, where two plates share a
//! square of the wall: its area and second moments, turned to its own two axes where it has no symmetry; and Vlasov's sectorial coordinate `ω`, twice the area a line from a pole sweeps along it
//! (*Thin-Walled Elastic Beams*, 1961; Timoshenko and Gere, *Theory of Elastic Stability*, 2nd ed. 1961, §5.3), which gives the point a load must pass through not to twist it, its shear centre, and how it warps:
//!
//! ```text
//! dω = y dz − z dy       ∫ω y dA = ∫ω z dA = ∫ω dA = 0 about the shear centre       I_w = ∫ω² dA
//! ```
//!
//! **Hung off its shear centre it twists.** A channel's lies outside its back and an angle's at its corner, so that the weight on a channel laid on its side twists it by its own shear.

use kn_math::det;

/// The most plates of one.
const PLATES: usize = 5;

/// A plate of the wall: its two ends on the middle line, along the section's `y` and `z`, m, and its thickness, m.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Plate {
    from: [f64; 2],
    to: [f64; 2],
    thick: f64,
}

impl Plate {
    fn long(&self) -> f64 {
        det::hypot(self.to[0] - self.from[0], self.to[1] - self.from[1])
    }

    fn area(&self) -> f64 {
        self.long() * self.thick
    }

    /// `∫ f g dA` of two quantities that run evenly along it, from their values at its ends.
    fn over(&self, [f0, f1]: [f64; 2], [g0, g1]: [f64; 2]) -> f64 {
        self.area() * (2.0 * (f0 * g0 + f1 * g1) + f0 * g1 + f1 * g0) / 6.0
    }

    /// `∫ |f| dA` of one.
    fn size(&self, [f0, f1]: [f64; 2]) -> f64 {
        let (a, b) = (f0.abs(), f1.abs());
        if f0 * f1 >= 0.0 { 0.5 * self.area() * (a + b) } else { 0.5 * self.area() * (a * a + b * b) / (a + b) }
    }
}

/// What an open section is worth, m and its powers. Its own axes are turned by `turned` from the frame's `y` towards `z`; about the first it is bent by loads along the second.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Open {
    pub area: f64,
    /// `∫ z² dA` and `∫ y² dA`: how it answers to moments about the frame's `y` and `z`.
    pub about: [f64; 2],
    /// Its own axes' turn, rad: the strong one's from `z`.
    pub turned: f64,
    /// About its strong axis and its weak one: second moment, elastic and plastic modulus.
    pub strong: [f64; 3],
    pub weak: [f64; 3],
    /// St Venant's constant and the warping one.
    pub torsion: f64,
    pub warping: f64,
    /// Its largest `ω`, and its largest first moment of it over the wall there, `max ∫ω dA / t`.
    pub sectorial: f64,
    pub first: f64,
    /// Its shear centre from its centroid, `y` and `z`.
    pub centre: [f64; 2],
    /// Its thickest plate; and the area of the plates that run along `y` and along `z`.
    pub thick: f64,
    pub sides: [f64; 2],
}

/// The section whose wall runs through `corners`, each plate as thick as `thick` gives it.
pub(crate) fn open(corners: &[[f64; 2]], thick: &[f64]) -> Open {
    let mut plates = [Plate::default(); PLATES];
    let mut count = 0;
    for ((slot, ends), &t) in plates.iter_mut().zip(corners.windows(2)).zip(thick) {
        if let [from, to] = *ends {
            *slot = Plate { from, to, thick: t };
            count += 1;
        }
    }
    let plates = plates.get_mut(..count).unwrap_or(&mut []);
    let area: f64 = plates.iter().map(Plate::area).sum();
    if area <= 0.0 {
        return Open::default();
    }
    // From its centroid.
    let middle = [0, 1].map(|n| {
        let at = |p: &Plate| 0.5 * (part(p.from, n) + part(p.to, n)) * p.area();
        plates.iter().map(at).sum::<f64>() / area
    });
    for p in plates.iter_mut() {
        p.from = [p.from[0] - middle[0], p.from[1] - middle[1]];
        p.to = [p.to[0] - middle[0], p.to[1] - middle[1]];
    }
    let ends = |p: &Plate, n: usize| [part(p.from, n), part(p.to, n)];
    let both = |a: usize, b: usize| plates.iter().map(|p| p.over(ends(p, a), ends(p, b)) + own(p, a, b)).sum::<f64>();
    let (yy, zz, yz) = (both(0, 0), both(1, 1), both(0, 1));
    // The direction its area is spread the most along, from `y`: bent about the axis across it, it is strong.
    let turned = if yz.abs() > 1e-9 * (yy + zz) || zz > yy { 0.5 * det::atan2(2.0 * yz, yy - zz) } else { 0.0 };
    let (sin, cos) = det::sin_cos(turned);
    let [strong, weak] = [[cos, sin], [-sin, cos]].map(|way| moduli(plates, way));
    let line = |a: usize, b: usize| plates.iter().map(|p| p.over(ends(p, a), ends(p, b))).sum::<f64>();
    let (centre, warping, sectorial, first) = warps(plates, [line(0, 0), line(1, 1), line(0, 1)], area);
    let side = |n: usize| plates.iter().map(|p| (part(p.to, n) - part(p.from, n)).abs() * p.thick).sum::<f64>();
    Open {
        area,
        about: [zz, yy],
        turned,
        strong,
        weak,
        torsion: plates.iter().map(|p| p.long() * p.thick * p.thick * p.thick / 3.0).sum(),
        warping,
        sectorial,
        first,
        centre,
        thick: plates.iter().map(|p| p.thick).fold(0.0, f64::max),
        sides: [side(0), side(1)],
    }
}

/// The `n`th of two.
fn part(p: [f64; 2], n: usize) -> f64 {
    if n == 0 { p[0] } else { p[1] }
}

/// What a plate's thickness adds to the second moment of its middle line, `a` and `b` of the frame's directions.
fn own(p: &Plate, a: usize, b: usize) -> f64 {
    let long = p.long().max(f64::MIN_POSITIVE);
    // Across it.
    let across = [-(p.to[1] - p.from[1]) / long, (p.to[0] - p.from[0]) / long];
    p.area() * p.thick * p.thick / 12.0 * part(across, a) * part(across, b)
}

/// The second moment, elastic and plastic modulus of `plates`, their centroid at the origin, for a bend that strains them along `way`.
fn moduli(plates: &[Plate], way: [f64; 2]) -> [f64; 3] {
    let along = |p: &Plate| [p.from, p.to].map(|e| e[0] * way[0] + e[1] * way[1]);
    let thick = |p: &Plate| {
        let long = p.long().max(f64::MIN_POSITIVE);
        0.5 * p.thick * ((p.to[0] - p.from[0]) * way[1] - (p.to[1] - p.from[1]) * way[0]).abs() / long
    };
    let own = |p: &Plate| p.area() * thick(p) * thick(p) / 3.0;
    let second: f64 = plates.iter().map(|p| p.over(along(p), along(p)) + own(p)).sum();
    let far = plates.iter().flat_map(|p| along(p).map(|d| d.abs() + thick(p))).fold(0.0, f64::max);
    // The line with as much of it on either side.
    let (mut low, mut high) = (-far, far);
    for _ in 0..60 {
        let c = 0.5 * (low + high);
        let past: f64 = plates.iter().map(|p| p.area() * share(along(p), thick(p), c)).sum();
        if past > 0.5 * plates.iter().map(Plate::area).sum::<f64>() { low = c } else { high = c }
    }
    let c = 0.5 * (low + high);
    let plastic = plates
        .iter()
        .map(|p| {
            // A plate that lies along the line is bent across its thickness.
            let (ends, t) = (along(p).map(|d| d - c), thick(p));
            if (ends[1] - ends[0]).abs() < 2.0 * t && ends[0] * ends[1] <= t * t {
                let off = 0.5 * (ends[0] + ends[1]);
                p.area() * if off.abs() < t { 0.5 * (t + off * off / t) } else { off.abs() }
            } else {
                p.size(ends)
            }
        })
        .sum();
    [second, if far > 0.0 { second / far } else { 0.0 }, plastic]
}

/// The share of a plate, its middle line running from `a` to `b` and half its thickness showing as `t`, that lies past `c`.
fn share([a, b]: [f64; 2], t: f64, c: f64) -> f64 {
    let (low, high) = (a.min(b) - t, a.max(b) + t);
    if high > low { ((high - c) / (high - low)).clamp(0.0, 1.0) } else { f64::from(u8::from(low > c)) }
}

/// The shear centre of `plates` from their centroid, their warping constant, their largest `ω` and their largest `∫ω dA / t`, `[∫y², ∫z², ∫yz]` of
/// the line given.
fn warps(plates: &[Plate], [yy, zz, yz]: [f64; 3], area: f64) -> ([f64; 2], f64, f64, f64) {
    // About the centroid first, from nothing at one end.
    let mut omega = [[0.0; 2]; PLATES];
    let mut at = 0.0;
    for (p, w) in plates.iter().zip(&mut omega) {
        let next = at + p.from[0] * p.to[1] - p.from[1] * p.to[0];
        *w = [at, next];
        at = next;
    }
    let ends = |p: &Plate, n: usize| [part(p.from, n), part(p.to, n)];
    let with = |n: usize| plates.iter().zip(&omega).map(|(p, w)| p.over(*w, ends(p, n))).sum::<f64>();
    let (sy, sz) = (with(0), with(1));
    let det = yy * zz - yz * yz;
    if det <= 1e-12 * (yy + zz) * (yy + zz) {
        return ([0.0; 2], 0.0, 0.0, 0.0);
    }
    // `sy − y_s ∫yz + z_s ∫y² = 0` and `sz − y_s ∫z² + z_s ∫yz = 0`.
    let (ys, zs) = ((sz * yy - sy * yz) / det, (sz * yz - sy * zz) / det);
    for (p, w) in plates.iter().zip(&mut omega) {
        *w = [w[0] - ys * p.from[1] + zs * p.from[0], w[1] - ys * p.to[1] + zs * p.to[0]];
    }
    let mean = plates.iter().zip(&omega).map(|(p, w)| 0.5 * p.area() * (w[0] + w[1])).sum::<f64>() / area;
    let (mut warping, mut largest, mut first, mut sum) = (0.0, 0.0_f64, 0.0_f64, 0.0);
    for (p, w) in plates.iter().zip(&omega) {
        let w = w.map(|x| x - mean);
        warping += p.over(w, w);
        largest = largest.max(w[0].abs()).max(w[1].abs());
        // It peaks where `ω` crosses nothing.
        let crosses = w[0] * w[1] < 0.0;
        if crosses {
            let to = w[0] / (w[0] - w[1]);
            first = first.max((sum + 0.5 * p.area() * to * w[0]).abs() / p.thick);
        }
        sum += 0.5 * p.area() * (w[0] + w[1]);
        first = first.max(sum.abs() / p.thick);
    }
    ([ys, zs], warping, largest, first)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64, by: f64) {
        assert!((a / b - 1.0).abs() < by, "{a} against {b}");
    }

    /// A channel 200 by 80 mm, 6 mm web and 11 mm flanges, against its own formulas on its middle line (Timoshenko and Gere, table A-3): `e = 3 b² t_f / (h t_w + 6 b t_f)` outside its web,
    /// `I_w = t_f b³ h² (3 b t_f + 2 h t_w) / (12 (6 b t_f + h t_w))`.
    #[test]
    fn a_channel_twists_about_a_point_behind_its_web() {
        let (h, b, tw, tf) = (0.189, 0.077, 0.006, 0.011);
        let c = open(&[[h / 2.0, b], [h / 2.0, 0.0], [-h / 2.0, 0.0], [-h / 2.0, b]], &[tf, tw, tf]);
        let e = 3.0 * b * b * tf / (h * tw + 6.0 * b * tf);
        let back = b * b * tf / c.area;
        near(-c.centre[1], e + back, 1e-9);
        assert!(c.centre[0].abs() < 1e-12 && c.turned == 0.0);
        let warping = tf * b * b * b * h * h * (3.0 * b * tf + 2.0 * h * tw) / (12.0 * (6.0 * b * tf + h * tw));
        near(c.warping, warping, 1e-9);
        near(c.sectorial, 0.5 * h * (b - e), 1e-9);
        // Its strong plastic modulus by its plates: `b t_f h + t_w h² / 4`; its weak one about the line that halves it.
        near(c.strong[2], b * tf * h + tw * h * h / 4.0, 1e-9);
        near(c.strong[0], 2.0 * b * tf * h * h / 4.0 + tw * h * h * h / 12.0 + 2.0 * b * tf * tf * tf / 12.0, 1e-9);
        assert!(c.weak[1] < c.strong[1] / 5.0 && c.weak[2] > c.weak[1]);
    }

    /// An even angle bends most easily across its corner's own line, turned 45°, and does not warp: its plates meet in its shear centre.
    #[test]
    fn an_angles_axes_are_turned() {
        let (a, t) = (0.095, 0.010);
        let l = open(&[[a, 0.0], [0.0, 0.0], [0.0, a]], &[t, t]);
        near(l.turned.abs(), core::f64::consts::FRAC_PI_4, 1e-9);
        // By hand about its strong axis: two plates along it at 45°, `2 a t (a² / 3) / 2`.
        near(l.strong[0], a * a * a * t / 3.0 + 2.0 * a * t * t * t / 24.0, 1e-6);
        near(l.about[0], l.about[1], 1e-9);
        assert!(l.warping.abs() < 1e-15 && l.weak[0] < 0.3 * l.strong[0]);
        near(-l.centre[0], a / 4.0, 1e-9);
        near(-l.centre[1], a / 4.0, 1e-9);
    }

    /// A flat strip is a strip: `b t³ / 12`, `b t² / 4`.
    #[test]
    fn a_strip_is_a_strip() {
        let s = open(&[[0.0, -0.05], [0.0, 0.05]], &[0.004]);
        near(s.about[1], 0.1 * 0.004_f64.powi(3) / 12.0, 1e-9);
        near(s.weak[2], 0.1 * 0.004 * 0.004 / 4.0, 1e-6);
        near(s.strong[2], 0.004 * 0.1 * 0.1 / 4.0, 1e-6);
        near(s.strong[1], 0.004 * 0.1 * 0.1 / 6.0, 1e-6);
    }
}
