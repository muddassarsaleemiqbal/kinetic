//! The area of a convex polygon inside an axis-aligned square (Sutherland and Hodgman, "Reentrant polygon
//! clipping", *Comm. ACM* 17(1), 1974; the shoelace formula for the area).

/// The area of the convex polygon `poly` inside the square `[x0, x0 + side] × [z0, z0 + side]`.
pub(crate) fn area_in_square(poly: &[[f64; 2]], x0: f64, z0: f64, side: f64) -> f64 {
    let mut cur: Vec<[f64; 2]> = poly.to_vec();
    // Each edge as (axis, bound, keep the side above the bound).
    for (axis, bound, above) in [(0, x0, true), (0, x0 + side, false), (1, z0, true), (1, z0 + side, false)] {
        cur = clip_half(&cur, axis, bound, above);
        if cur.is_empty() {
            return 0.0;
        }
    }
    shoelace(&cur)
}

fn coord(p: [f64; 2], axis: usize) -> f64 {
    if axis == 0 { p[0] } else { p[1] }
}

fn clip_half(poly: &[[f64; 2]], axis: usize, bound: f64, above: bool) -> Vec<[f64; 2]> {
    let inside = |p: [f64; 2]| if above { coord(p, axis) >= bound } else { coord(p, axis) <= bound };
    let mut out = Vec::with_capacity(poly.len() + 4);
    let Some(&last) = poly.last() else { return out };
    let mut prev = last;
    for &p in poly {
        let (pi, qi) = (inside(prev), inside(p));
        if pi != qi {
            let (a, b) = (coord(prev, axis), coord(p, axis));
            let t = (bound - a) / (b - a);
            out.push([prev[0] + t * (p[0] - prev[0]), prev[1] + t * (p[1] - prev[1])]);
        }
        if qi {
            out.push(p);
        }
        prev = p;
    }
    out
}

fn shoelace(poly: &[[f64; 2]]) -> f64 {
    let mut twice = 0.0;
    let Some(&last) = poly.last() else { return 0.0 };
    let mut prev = last;
    for &p in poly {
        twice += prev[0] * p[1] - p[0] * prev[1];
        prev = p;
    }
    0.5 * twice.abs()
}
