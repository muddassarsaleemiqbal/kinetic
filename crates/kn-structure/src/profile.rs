//! Rolled and hollow steel profiles as their real shapes (`damage-wear-structure.md` §3; plan 1.25): an I with root
//! fillets, a rectangular hollow section with rounded corners, and a round tube, each giving its area, second moments,
//! elastic and plastic moduli about both axes, its torsion constant and its warping constant.
//!
//! The axes are Eurocode's: `y` the major axis (the I's flanges and a box's height lie across it), `z` the minor.
//! Sharp rectangles are exact; each rounded corner is a square less a quarter disc (a "spandrel"), taken away from or
//! added to the sharp shape, its area `(1 − π/4) r²`, first moment `(5/6 − π/4) r³` and second moment `(1 − 5π/16) r⁴`
//! about the corner's own edge (integrated by hand). The I's torsion constant follows El Darwish and Johnston's fit
//! with its root fillets (*Torsion of structural shapes*, J. Struct. Div. ASCE 91, 1965), as the steel makers' tables
//! use it; the box's is Bredt's thin-walled closed section with its corners (EN 10219-2:2006, annex B); the I's
//! warping constant is its flanges', `(h − t_f)² t_f b³ / 24` (Timoshenko and Gere, *Theory of Elastic Stability*,
//! 2nd ed. 1961, §5.2); a closed section's warping is neglected.

use core::f64::consts::PI;

use kn_units::{CubicMeters, Meters, MetersToFourth, MetersToSixth, NewtonMeters, Newtons, Pascals, SquareMeters};

/// A profile's shape.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Profile {
    /// A doubly symmetric I: its depth, flange width, web and flange thickness, and the root radius between them.
    I {
        /// Overall depth `h`.
        depth: Meters,
        /// Flange width `b`.
        width: Meters,
        /// Web thickness `t_w`.
        web: Meters,
        /// Flange thickness `t_f`.
        flange: Meters,
        /// Root radius `r`.
        root: Meters,
    },
    /// A rectangular (or square) hollow section: its height (across `y`), width, wall and outer corner radius; the
    /// inner radius is the outer less the wall, or none.
    Box {
        /// Overall height `H`.
        height: Meters,
        /// Overall width `B`.
        width: Meters,
        /// Wall thickness `t`.
        wall: Meters,
        /// Outer corner radius `r_o` (zero for a sharp box).
        corner: Meters,
    },
    /// A round tube.
    Tube {
        /// Outside diameter.
        diameter: Meters,
        /// Wall thickness.
        wall: Meters,
    },
}

/// A profile's bending properties about one axis.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bending {
    /// Second moment of area `I`.
    pub second_moment: MetersToFourth,
    /// Elastic section modulus `W_el = I / c`.
    pub elastic: CubicMeters,
    /// Plastic section modulus `W_pl`, twice the first moment of half the section about the axis.
    pub plastic: CubicMeters,
}

/// A profile's section properties.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Properties {
    /// Area `A`.
    pub area: SquareMeters,
    /// About the major axis `y`.
    pub major: Bending,
    /// About the minor axis `z`.
    pub minor: Bending,
    /// St Venant's torsion constant `I_t`.
    pub torsion: MetersToFourth,
    /// Warping constant `I_w` (zero for closed sections).
    pub warping: MetersToSixth,
}

/// A spandrel of radius `r`: its area, first moment and second moment about its corner's edge.
fn spandrel(r: f64) -> (f64, f64, f64) {
    ((1.0 - PI / 4.0) * r * r, (5.0 / 6.0 - PI / 4.0) * r * r * r, (1.0 - 5.0 * PI / 16.0) * r * r * r * r)
}

/// A spandrel of radius `r` with its corner `c` from the axis and its body toward the axis: its first and second
/// moments about the axis (`c A − Q`, `c² A − 2 c Q + I`).
fn inward(r: f64, c: f64) -> (f64, f64) {
    let (a, q, i) = spandrel(r);
    (c * a - q, c * c * a - 2.0 * c * q + i)
}

/// A spandrel of radius `r` with its corner `c` from the axis and its body away from it.
fn outward(r: f64, c: f64) -> (f64, f64) {
    let (a, q, i) = spandrel(r);
    (c * a + q, c * c * a + 2.0 * c * q + i)
}

impl Profile {
    /// Its section properties.
    #[must_use]
    pub fn properties(&self) -> Properties {
        match *self {
            Self::I { depth, width, web, flange, root } => {
                i_section(depth.value(), width.value(), web.value(), flange.value(), root.value())
            }
            Self::Box { height, width, wall, corner } => {
                hollow(height.value(), width.value(), wall.value(), corner.value())
            }
            Self::Tube { diameter, wall } => tube(diameter.value(), wall.value()),
        }
    }
}

impl Properties {
    /// The largest normal stress at the outer fibres under an axial force and moments about both axes, `|N|/A +
    /// |M_y|/W_el,y + |M_z|/W_el,z` (Gere and Goodno, *Mechanics of Materials*, 8th ed., §§1, 5 and 8.5): exact at a
    /// corner of a rectangle, on the safe side elsewhere.
    #[must_use]
    pub fn fibre_stress(&self, axial: Newtons, major: NewtonMeters, minor: NewtonMeters) -> Pascals {
        let part = |load: f64, over: f64| if over > 0.0 { load.abs() / over } else { 0.0 };
        Pascals::new(
            part(axial.value(), self.area.value())
                + part(major.value(), self.major.elastic.value())
                + part(minor.value(), self.minor.elastic.value()),
        )
    }
}

/// An I of depth `h`, width `b`, web `tw`, flange `tf` and root radius `r`.
fn i_section(h: f64, b: f64, tw: f64, tf: f64, r: f64) -> Properties {
    let (a_s, _, _) = spandrel(r);
    let clear = h - 2.0 * tf;
    let area = 2.0 * b * tf + clear * tw + 4.0 * a_s;
    // About y: the fillets sit under the flanges, their corners `h/2 − t_f` out, their bodies toward the axis.
    let (q_y, i_y) = inward(r, h / 2.0 - tf);
    let iy = (b * h * h * h - (b - tw) * clear * clear * clear) / 12.0 + 4.0 * i_y;
    let wply = b * tf * (h - tf) + tw * clear * clear / 4.0 + 4.0 * q_y;
    // About z: their corners `t_w/2` out, their bodies away from the axis.
    let (q_z, i_z) = outward(r, tw / 2.0);
    let iz = 2.0 * tf * b * b * b / 12.0 + clear * tw * tw * tw / 12.0 + 4.0 * i_z;
    let wplz = b * b * tf / 2.0 + clear * tw * tw / 4.0 + 4.0 * q_z;
    let alpha = ((r + tw / 2.0) * (r + tw / 2.0) + (r + tf) * (r + tf) - r * r) / (2.0 * r + tf);
    let torsion = 2.0 / 3.0 * (b - 0.63 * tf) * tf * tf * tf
        + clear * tw * tw * tw / 3.0
        + 2.0 * (tw / tf) * (0.145 + 0.1 * r / tf) * alpha * alpha * alpha * alpha;
    let arm = h - tf;
    Properties {
        area: SquareMeters::new(area),
        major: bending(iy, h / 2.0, wply),
        minor: bending(iz, b / 2.0, wplz),
        torsion: MetersToFourth::new(torsion),
        warping: MetersToSixth::new(arm * arm * tf * b * b * b / 24.0),
    }
}

/// A box `h` high and `b` wide, its wall `t` and outer corner radius `ro`.
fn hollow(h: f64, b: f64, t: f64, ro: f64) -> Properties {
    let ri = (ro - t).max(0.0);
    let (hi, bi) = (h - 2.0 * t, b - 2.0 * t);
    let (ao, ai) = (spandrel(ro).0, spandrel(ri).0);
    let area = b * h - bi * hi - 4.0 * ao + 4.0 * ai;
    // Each axis: the sharp box, less the outer spandrels, plus the inner ones (both toward the axis).
    let axis = |deep: f64, wide: f64, deep_in: f64, wide_in: f64| {
        let ((qo, io), (qi, ii)) = (inward(ro, deep / 2.0), inward(ri, deep_in / 2.0));
        let i = (wide * deep * deep * deep - wide_in * deep_in * deep_in * deep_in) / 12.0 - 4.0 * io + 4.0 * ii;
        let w = wide * deep * deep / 4.0 - wide_in * deep_in * deep_in / 4.0 - 4.0 * qo + 4.0 * qi;
        bending(i, deep / 2.0, w)
    };
    // Bredt's closed section on the wall's mid-line, with its corners (EN 10219-2, annex B).
    let rc = (ro + ri) / 2.0;
    let perimeter = 2.0 * ((b - t) + (h - t)) - 2.0 * rc * (4.0 - PI);
    let enclosed = (b - t) * (h - t) - rc * rc * (4.0 - PI);
    let k = if perimeter > 0.0 { 2.0 * enclosed * t / perimeter } else { 0.0 };
    Properties {
        area: SquareMeters::new(area),
        major: axis(h, b, hi, bi),
        minor: axis(b, h, bi, hi),
        torsion: MetersToFourth::new(t * t * t * perimeter / 3.0 + 2.0 * k * enclosed),
        warping: MetersToSixth::new(0.0),
    }
}

/// A tube of diameter `d` and wall `t`.
fn tube(d: f64, t: f64) -> Properties {
    let di = (d - 2.0 * t).max(0.0);
    let i = PI * (d * d * d * d - di * di * di * di) / 64.0;
    let w = (d * d * d - di * di * di) / 6.0;
    let b = bending(i, d / 2.0, w);
    Properties {
        area: SquareMeters::new(PI * (d * d - di * di) / 4.0),
        major: b,
        minor: b,
        torsion: MetersToFourth::new(2.0 * i),
        warping: MetersToSixth::new(0.0),
    }
}

/// Bending properties from `I`, the outer fibre's distance `c` and `W_pl`.
fn bending(i: f64, c: f64, plastic: f64) -> Bending {
    Bending {
        second_moment: MetersToFourth::new(i),
        elastic: CubicMeters::new(if c > 0.0 { i / c } else { 0.0 }),
        plastic: CubicMeters::new(plastic),
    }
}

#[cfg(test)]
mod tests;
