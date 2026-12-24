//! A built shape's drag from its own surfaces (§1.2): flat panels for its skin, analytic cylinders for its rods and
//! poles and square prisms for its square booms, each loaded by the air it meets, so a body's drag, side force and
//! moments come from what was built in every direction the air comes from.
//!
//! For a panel of area `A`, outward normal `n̂`, in air of relative velocity `v` (`q = ½ ρ V²`, `c_n = −v̂·n̂`):
//!
//! - **Windward** (`c_n > 0`): `F = q A C_wind c_n² (−n̂)`, the face-averaged stagnation pressure of a sharp-edged face
//!   `C_wind = 0.80`, falling with the edge radius over the body's frontal width `r/D` to 0.30 at `r/D = 0.10` and
//!   past (Hoerner, *Fluid-Dynamic Drag*, 1965, ch. 3: a cube's drag falls from 1.05 to about 0.55 when its edges are
//!   rounded to `r/D = 0.10`).
//! - **Leeward** (`c_n < 0`), in the wake: base suction `F = q A C_base (−n̂)`, `C_base` from the body's length along the
//!   flow over its frontal width `L/D`: −0.37 for a plate, −0.25 at `L/D = 1`, −0.20 from `L/D = 3` (Hoerner ch. 3:
//!   a square plate broadside 1.17, a cube 1.05, long bluff boxes about −0.2 at the base).
//! - **Leeward on a tail that slopes** ([`tail`]): the flow follows a face turned from it by up to 30°, faster the steeper it
//!   is, and pulls on it by `0.128 + 1.70 sin²`; past 35° it has let go and the face is in the wake. What slope a tail has
//!   been drawn in by raises the pressure on the base it leaves. Fitted to the measured slants and bases of Ahmed's body
//!   (Ahmed, Ramm & Faltin, "Some salient features of the time-averaged ground vehicle wake", SAE 840300, 1984).
//! - **Skin friction** along the panel's tangential flow, Prandtl–Schlichting's flat plate on the body's length,
//!   `C_f = max(1.328/√Re, 0.455/(log₁₀ Re)^2.58 − 1700/Re)` (Schlichting & Gersten, *Boundary-Layer Theory*, 9th ed.,
//!   2017, ch. 21, the transitional form from `Re = 5·10⁵`).
//!
//! The 0.80, the edge-radius line and the `L/D` line are fits to those few published values, not a pressure
//! measurement. Each panel's area is scaled by its solid fraction `1 − porosity` (an open hole carries nothing) and by
//! its exposure from the occlusion table ([`Occlusion`], `AERO-03`): a windward face as seen from upstream, a leeward
//! one from downstream; 1 when there is no table. The frontal width counts only what the air reaches.

mod bluff;
pub mod lattice;
mod prism;
mod slopes;

use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, PascalSeconds, SquareMeters};

use crate::occlusion::View;
use crate::{Occlusion, Over};

pub use bluff::Cylinder;
pub use lattice::Lattice;
pub use prism::Prism;
pub use slopes::Slopes;

/// The face-averaged windward pressure of a sharp-edged face.
const SHARP: f64 = 0.80;
/// The windward pressure of a face whose edges are rounded to `r/D = 0.10` or more.
const ROUNDED: f64 = 0.30;
/// The edge radius over frontal width at which rounding stops helping.
const ROUND_ENOUGH: f64 = 0.10;
/// Base pressure of a plate (`L/D = 0`), at `L/D = 1` and from `L/D = 3`.
const BASE: [f64; 3] = [-0.37, -0.25, -0.20];
/// A followed tail's suction: its least, the sine it is reached by (5°), and what grows as the sine's square. From Ahmed's
/// slants, −0.14, −0.22, −0.43 and −0.55 at 5°, 12.5°, 25° and 30°.
const FOLLOWS: [f64; 3] = [0.128, 0.087, 1.70];
/// The sines of 30° and 35°, over which the flow lets go of it.
const LETS_GO: [f64; 2] = [0.5, 0.573_576];
/// How much of the base's suction goes for each share of the outline a tail has drawn in: his bases, −0.18, −0.16, −0.15 and
/// −0.10 with none, 7, 17 and 33 % of it.
const RECOVERS: f64 = 1.15;
/// Below this squared speed nothing is loaded, (m/s)².
const STILL: f64 = 1e-12;

/// One flat piece of a built shape's skin, in body axes: a parallelogram `centroid ± half[0] ± half[1]`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Panel {
    /// Its centre, where its force acts.
    pub centroid: DVec3,
    /// Its outward unit normal.
    pub normal: DVec3,
    /// Its two half-edge vectors, in its plane.
    pub half: [DVec3; 2],
    /// The radius its edges are rounded to (zero for sharp).
    pub edge: Meters,
    /// The fraction of it that is open, for a grille or vent (0 for a solid panel); air passes it to what is behind.
    pub porosity: f64,
}

impl Panel {
    /// Its area, `4 |h₀ × h₁|`.
    #[must_use]
    pub fn area(&self) -> SquareMeters {
        let [a, b] = self.half;
        SquareMeters::new(4.0 * a.cross(b).length())
    }

    /// Whether a point in its plane lies on it (on its edge counts).
    pub(crate) fn contains(&self, at: DVec3) -> bool {
        let [a, b] = self.half;
        let r = at - self.centroid;
        let (aa, ab, bb) = (a.dot(a), a.dot(b), b.dot(b));
        let gram = aa * bb - ab * ab;
        if gram <= 0.0 {
            return false;
        }
        let (ra, rb) = (r.dot(a), r.dot(b));
        let (s, t) = ((ra * bb - rb * ab) / gram, (rb * aa - ra * ab) / gram);
        s.abs() <= 1.0 + 1e-12 && t.abs() <= 1.0 + 1e-12
    }
}

/// The air a shape moves through, in body axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flow {
    /// The air's velocity relative to the body's origin, m/s.
    pub air: DVec3,
    /// The body's angular velocity, rad/s (each panel's air is `air − ω × r`).
    pub spin: DVec3,
    /// Density.
    pub density: KilogramsPerCubicMeter,
    /// Dynamic viscosity.
    pub viscosity: PascalSeconds,
}

/// A force and its moment about the body's origin.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wrench {
    /// Force, N.
    pub force: DVec3,
    /// Moment about the body's origin, N·m.
    pub moment: DVec3,
}

impl core::ops::AddAssign for Wrench {
    fn add_assign(&mut self, other: Self) {
        self.force += other.force;
        self.moment += other.moment;
    }
}

/// A built shape's skin panels and rods.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shape {
    /// The skin.
    pub panels: Vec<Panel>,
    /// The rods, poles, round booms and slung pipes.
    pub cylinders: Vec<Cylinder>,
    /// The long square bars: booms, posts and masts that can gallop.
    pub prisms: Vec<Prism>,
    /// The lattice booms and masts, a length at a time.
    #[serde(default)]
    pub lattices: Vec<Lattice>,
    /// How rough the skin, the rods and the bars are: the sand grain that would be as rough. None is smooth paint; rust, frost and dried mud are a millimetre or so.
    #[serde(default)]
    pub rough: Meters,
}

impl Shape {
    /// A box of `size` centred on the origin, its six faces as panels with edges rounded to `edge`.
    #[must_use]
    pub fn cuboid(size: DVec3, edge: Meters) -> Self {
        let half = size / 2.0;
        Self { panels: box_panels(DVec3::ZERO, half, edge), ..Self::default() }
    }

    /// The air's force and moment on the shape, each panel's area scaled by its exposure in `occlusion` (all exposed
    /// without one).
    #[must_use]
    pub fn loads(&self, flow: &Flow, occlusion: Option<&Occlusion>) -> Wrench {
        self.loads_in(flow, occlusion, &|_| DVec3::ZERO, None)
    }

    /// [`Shape::loads`] in air that also moves from place to place: `field` gives what it adds at a point (both the body's
    /// axes), a rotor's wash or a wing's wake. Each panel, rod and bar feels it at its own middle; which faces are seen from
    /// upstream goes by the mean of it over the skin. With a road close under its floor (`over`), the pressure on the floor is the
    /// channel's between them.
    #[must_use]
    pub fn loads_in(
        &self,
        flow: &Flow,
        occlusion: Option<&Occlusion>,
        field: &dyn Fn(DVec3) -> DVec3,
        over: Option<&Over<'_>>,
    ) -> Wrench {
        let mut total = self.rod_loads(flow, field);
        let local: Vec<DVec3> = self.panels.iter().map(|p| field(p.centroid)).collect();
        let areas = self.areas();
        let area: f64 = areas.iter().sum();
        let mean: DVec3 = areas.iter().zip(&local).map(|(a, &v)| v * *a).sum();
        let flow = &Flow { air: flow.air + mean / area.max(1e-12), ..*flow };
        let Some(around) = Around::new(self, &areas, flow, occlusion) else { return total };
        let closed = over.map_or(0.0, Over::closed);
        if let Some(over) = over {
            total += over.loads(flow, around.base);
        }
        for (i, ((p, extra), area_own)) in self.panels.iter().zip(&local).zip(&areas).enumerate() {
            let v = flow.air + (*extra - mean / area) - flow.spin.cross(p.centroid);
            let v2 = v.length_squared();
            if v2 <= STILL {
                continue;
            }
            let cn = -v.dot(p.normal) / det::sqrt(v2);
            let q_area =
                0.5 * flow.density.value() * v2 * area_own * around.reaches(i, cn, occlusion) * (1.0 - p.porosity);
            let open = if over.is_some_and(|o| o.floor.has(i)) { 1.0 - closed } else { 1.0 };
            let tangential = v - p.normal * v.dot(p.normal);
            let force = -p.normal * (q_area * around.pressure(p, cn) * open)
                + tangential.normalize_or_zero() * (q_area * around.friction);
            total += Wrench { force, moment: p.centroid.cross(force) };
        }
        total
    }

    /// Each panel's area, m².
    fn areas(&self) -> Vec<f64> {
        self.panels.iter().map(|p| p.area().value()).collect()
    }

    /// The middles its air is read at: every panel's, rod's, bar's and lattice's.
    pub fn middles(&self) -> impl Iterator<Item = DVec3> + '_ {
        let bars = self.cylinders.iter().map(|c| c.centre).chain(self.prisms.iter().map(|p| p.centre));
        let bars = bars.chain(self.lattices.iter().map(|l| l.centre));
        self.panels.iter().map(|p| p.centroid).chain(bars)
    }

    /// What the shape is in a flow along `along`, its panels' `areas` known, seen from upstream and downstream.
    fn outline(
        &self,
        areas: &[f64],
        along: DVec3,
        (up, down): (&View, &View),
        occlusion: Option<&Occlusion>,
    ) -> Outline {
        let (mut lo, mut hi, mut frontal) = (f64::MAX, f64::MIN, 0.0);
        let (mut followed, mut all) = (0.0, 0.0);
        for (i, (p, area)) in self.panels.iter().zip(areas).enumerate() {
            let [a, b] = p.half;
            let (middle, reach) = (p.centroid.dot(along), a.dot(along).abs() + b.dot(along).abs());
            lo = det::min(lo, middle - reach);
            hi = det::max(hi, middle + reach);
            let sine = p.normal.dot(along);
            let reached = occlusion.map_or(1.0, |o| o.seen(i, if sine < 0.0 { up } else { down }));
            let seen = reached * (1.0 - p.porosity) * area * sine;
            if seen < 0.0 {
                frontal -= seen;
            } else {
                all += seen;
            }
            followed += seen * (1.0 - let_go(sine.abs()));
        }
        let (length, width) = if lo > hi { (0.0, 1.0) } else { (hi - lo, det::sqrt(frontal)) };
        Outline { length, width, drawn: det::clamp(followed / all.max(1e-12), 0.0, 1.0) }
    }

    /// The rods', square bars' and lattices' share.
    fn rod_loads(&self, flow: &Flow, field: &dyn Fn(DVec3) -> DVec3) -> Wrench {
        let at = |centre: DVec3| Flow { air: flow.air + field(centre), ..*flow };
        let rods = self.cylinders.iter().map(|c| c.loads(&at(c.centre), self.rough));
        rods.chain(self.prisms.iter().map(|p| p.loads(&at(p.centre), self.rough)))
            .chain(self.lattices.iter().map(|l| l.loads(&at(l.centre))))
            .fold(Wrench::default(), |mut sum, w| {
                sum += w;
                sum
            })
    }
}

/// A shape as a flow meets it.
struct Outline {
    /// Its length along the flow, corner to corner, m.
    length: f64,
    /// Its frontal width, the square root of the windward area the air reaches, m.
    width: f64,
    /// The share of its leeward outline that is a tail the flow follows, over what the flow is turned onto as gently elsewhere: a tail
    /// drawn in, and not a long side turned to the wind, whose other side faces it.
    drawn: f64,
}

/// What the whole shape makes of the air about it, which each of its panels then feels.
struct Around {
    /// What is seen from upstream and from downstream.
    up: View,
    down: View,
    /// Its frontal width, m.
    width: f64,
    /// The pressure in its wake and the friction on its skin, coefficients.
    base: f64,
    friction: f64,
}

impl Around {
    /// About `shape` in `flow`, whose panels have `areas`; `None` in still air.
    fn new(shape: &Shape, areas: &[f64], flow: &Flow, occlusion: Option<&Occlusion>) -> Option<Self> {
        let speed2 = flow.air.length_squared();
        if speed2 <= STILL {
            return None;
        }
        let along = flow.air / det::sqrt(speed2);
        let (up, down) = (View::along(along), View::along(-along));
        let Outline { length, width, drawn } = shape.outline(areas, along, (&up, &down), occlusion);
        let base = base_pressure(length / width.max(1e-9)) * (1.0 - RECOVERS * drawn);
        let reynolds = flow.density.value() * det::sqrt(speed2) * length / flow.viscosity.value().max(1e-12);
        let friction = rough_friction(reynolds, shape.rough.value() / length.max(1e-9));
        Some(Self { up, down, width, base, friction })
    }

    /// How much of panel `i` the air reaches that meets it at `cn`, the cosine from its inward normal: a windward face is seen from
    /// upstream; a leeward face from downstream, where its wake is.
    fn reaches(&self, i: usize, cn: f64, occlusion: Option<&Occlusion>) -> f64 {
        occlusion.map_or(1.0, |o| o.seen(i, if cn > 0.0 { &self.up } else { &self.down }))
    }

    /// The pressure on `p` there, a coefficient.
    fn pressure(&self, p: &Panel, cn: f64) -> f64 {
        if cn > 0.0 { windward(p.edge.value() / self.width.max(1e-9)) * cn * cn } else { tail(-cn, self.base) }
    }
}

/// The six faces of a box centred on `centre` with half-sizes `half`, outward, edges rounded to `edge`.
pub(crate) fn box_panels(centre: DVec3, half: DVec3, edge: Meters) -> Vec<Panel> {
    let faces = [
        (DVec3::X, half.x, [DVec3::Y * half.y, DVec3::Z * half.z]),
        (DVec3::NEG_X, half.x, [DVec3::Z * half.z, DVec3::Y * half.y]),
        (DVec3::Y, half.y, [DVec3::Z * half.z, DVec3::X * half.x]),
        (DVec3::NEG_Y, half.y, [DVec3::X * half.x, DVec3::Z * half.z]),
        (DVec3::Z, half.z, [DVec3::X * half.x, DVec3::Y * half.y]),
        (DVec3::NEG_Z, half.z, [DVec3::Y * half.y, DVec3::X * half.x]),
    ];
    faces
        .iter()
        .map(|&(normal, out, half)| Panel { centroid: centre + normal * out, normal, half, edge, porosity: 0.0 })
        .collect()
}

/// The windward face's pressure for edges rounded to `ratio` of the frontal width.
fn windward(ratio: f64) -> f64 {
    let t = det::clamp(ratio / ROUND_ENOUGH, 0.0, 1.0);
    SHARP + (ROUNDED - SHARP) * t
}

/// The pressure on a leeward face turned from the flow by an angle of this `sine`, a coefficient, on a body whose wake is at
/// `base`: what the flow does to it while it follows, and the wake's past where it lets go.
fn tail(sine: f64, base: f64) -> f64 {
    let [least, gentle, steep] = FOLLOWS;
    let followed = -(least * det::min(sine / gentle, 1.0) + steep * sine * sine);
    followed + (base - followed) * let_go(sine)
}

/// How far the flow has let go of a face turned from it by an angle of this `sine`: none by 30°, all by 35°.
fn let_go(sine: f64) -> f64 {
    let [holds, gone] = LETS_GO;
    let t = det::clamp((sine - holds) / (gone - holds), 0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The base pressure behind a body of length over width `ratio`.
fn base_pressure(ratio: f64) -> f64 {
    let [plate, cube, long] = BASE;
    if ratio <= 1.0 {
        plate + (cube - plate) * det::max(ratio, 0.0)
    } else {
        cube + (long - cube) * det::min((ratio - 1.0) / 2.0, 1.0)
    }
}

/// A flat plate's mean skin-friction coefficient at Reynolds number `re` (Prandtl–Schlichting).
pub(crate) fn skin_friction(re: f64) -> f64 {
    if re <= 1.0 {
        return 0.0;
    }
    let laminar = 1.328 / det::sqrt(re);
    let turbulent = 0.455 / det::pow(det::log10(re), 2.58) - 1700.0 / re;
    det::max(laminar, turbulent)
}

/// [`skin_friction`] of a plate whose roughness is `rough` of its length: never less than a wholly rough one's, `(1.89 + 1.62 lg(l/k))^−2.5` (Prandtl & Schlichting; Schlichting, *Boundary-Layer Theory*, 7th ed., eq. 21.41).
pub(crate) fn rough_friction(re: f64, rough: f64) -> f64 {
    let smooth = skin_friction(re);
    // Roughness that stays in the smooth plate's sublayer, `Re k / l` under 100, does nothing.
    if rough <= 0.0 || re * rough < 100.0 {
        return smooth;
    }
    det::max(smooth, det::pow(1.89 - 1.62 * det::log10(det::min(rough, 0.1)), -2.5))
}

#[cfg(test)]
mod tests;
