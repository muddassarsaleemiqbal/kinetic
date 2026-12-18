//! A hull's submerged section at one station, cut from its closed shell.
//!
//! The plane `x = x_s` cuts each triangle that straddles it in a segment; on an outward-wound closed shell those
//! segments run round the section the same way. Each is clipped to the water, below the level, and the section's
//! area is the shoelace sum `½ |Σ (z₁ y₂ − z₂ y₁)|` with heights from the level: the waterline that closes the
//! section lies at height zero and adds nothing, so it is never built.

use kn_math::DVec3;

use crate::HydroMesh;

/// A submerged section: its waterline beam, its draft and its area (m, m, m²).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Section {
    /// The beam at the waterline, or the widest submerged breadth where the waterline crosses nothing.
    pub beam: f64,
    /// The draft, the deepest point below the level.
    pub draft: f64,
    /// The submerged area.
    pub area: f64,
}

impl Section {
    /// The section of `shell` at `x`, below the height `level`.
    #[must_use]
    pub fn cut(shell: &HydroMesh, x: f64, level: f64) -> Self {
        let mut twice = 0.0;
        let mut deepest = 0.0_f64;
        let (mut line, mut wide) = (Span::EMPTY, Span::EMPTY);
        for v in shell.triangles() {
            let Some((p, q)) = segment(v, x) else { continue };
            let (p, q) = ((p.0, p.1 - level), (q.0, q.1 - level));
            let Some((p, q)) = below(p, q, &mut line) else { continue };
            twice += p.0 * q.1 - q.0 * p.1;
            deepest = deepest.min(p.1).min(q.1);
            wide.take(p.0);
            wide.take(q.0);
        }
        let beam = if line.width() > 0.0 { line.width() } else { wide.width() };
        Self { beam, draft: -deepest, area: 0.5 * twice.abs() }
    }
}

/// A span of breadths.
#[derive(Clone, Copy, Debug)]
struct Span {
    low: f64,
    high: f64,
}

impl Span {
    const EMPTY: Self = Self { low: f64::INFINITY, high: f64::NEG_INFINITY };

    fn take(&mut self, z: f64) {
        self.low = self.low.min(z);
        self.high = self.high.max(z);
    }

    fn width(self) -> f64 {
        (self.high - self.low).max(0.0)
    }
}

/// Where a triangle crosses the plane `x`, as `(z, y)` points in the triangle's winding order, if it does.
fn segment([a, b, c]: [DVec3; 3], x: f64) -> Option<((f64, f64), (f64, f64))> {
    let mut cut = [None, None];
    for (from, to) in [(a, b), (b, c), (c, a)] {
        let (df, dt) = (from.x - x, to.x - x);
        if (df < 0.0) == (dt < 0.0) {
            continue;
        }
        let t = df / (df - dt);
        let p = from + (to - from) * t;
        let slot = usize::from(df >= 0.0);
        if let Some(s) = cut.get_mut(slot) {
            *s = Some((p.z, p.y));
        }
    }
    match cut {
        [Some(exit), Some(entry)] => Some((exit, entry)),
        _ => None,
    }
}

/// The part of the segment `p → q` at or below height zero, noting where it crosses the waterline.
fn below(p: (f64, f64), q: (f64, f64), line: &mut Span) -> Option<((f64, f64), (f64, f64))> {
    match (p.1 <= 0.0, q.1 <= 0.0) {
        (true, true) => Some((p, q)),
        (false, false) => None,
        (wet_p, _) => {
            let t = p.1 / (p.1 - q.1);
            let m = (p.0 + (q.0 - p.0) * t, 0.0);
            line.take(m.0);
            if wet_p { Some((p, m)) } else { Some((m, q)) }
        }
    }
}
