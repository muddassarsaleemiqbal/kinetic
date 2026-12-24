//! How the air's force and moment on a shape go with its motion, beside the loads themselves: the velocity Jacobian of §6.1 by hand, where
//! central differences asked for twelve more evaluations of the whole model.
//!
//! What a panel feels is `−n̂ q A E p(c_n) + t̂ q A E C_f` in the air at its own middle, whose derivative is written out. Four numbers are the
//! whole shape's, how much of each face the air reaches, its frontal width, the wake's pressure and the skin's friction, and go with
//! the way the air comes from alone. They are asked for again a little to either side of it, and each panel's force formed
//! from them where it stands: cheap, as the turning of the body changes none of them. The road's channel goes as the square of the speed and
//! with the wake's pressure. Rods, bars and lattices, few on any shape, keep their central differences.
//!
//! At a face the air passes along, the pressure's slope is one thing to windward and another to leeward; it is taken as the mean of the two there, as the
//! differences had it.

use kn_math::{DMat3, DVec3, det};

use super::{Around, FOLLOWS, Flow, LETS_GO, Panel, STILL, Shape, Wrench, let_go, windward};
use crate::{Occlusion, Over};

/// The step of what is still differenced, a fraction of the air's speed (or of 10 m/s where that is more).
const PROBE: f64 = 1e-4;
/// A face met at less than this cosine is met along it.
const ALONG: f64 = 1e-4;
/// Friction turns with the air's way over a face, the faster the less of the air goes over it, and without end where it is met head on. Under
/// this share of the air going over it, it turns no faster: what a face feels there is its pressure.
const HEAD_ON: f64 = 0.1;

/// How a wrench goes with the motion of the air past a body: by the air's velocity along each axis, for each m/s, and by the body's spin about each,
/// for each rad/s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Slopes {
    /// By the air's velocity.
    pub air: [Wrench; 3],
    /// By the body's spin.
    pub spin: [Wrench; 3],
}

/// A panel where it stands in the air.
struct Met {
    index: usize,
    cn: f64,
    /// `q A`, less what passes through it, N.
    pushes: f64,
    /// What the road's channel leaves of its pressure.
    open: f64,
    along: DVec3,
}

impl Shape {
    /// [`Shape::loads_in`] and how they go with the flow, for a body of `length` m. `None` in still air.
    #[must_use]
    pub fn slopes_in(
        &self,
        flow: &Flow,
        occlusion: Option<&Occlusion>,
        field: &dyn Fn(DVec3) -> DVec3,
        over: Option<&Over<'_>>,
        length: f64,
    ) -> Option<(Wrench, Slopes)> {
        let dv = PROBE * det::max(flow.air.length(), 10.0);
        let (mut total, mut slopes) = (self.rod_loads(flow, field), self.rod_slopes(flow, field, (dv, dv / length)));
        let local: Vec<DVec3> = self.panels.iter().map(|p| field(p.centroid)).collect();
        let areas = self.areas();
        let area: f64 = areas.iter().sum();
        let mean: DVec3 = areas.iter().zip(&local).map(|(a, &v)| v * *a).sum();
        let flow = &Flow { air: flow.air + mean / area.max(1e-12), ..*flow };
        let around = Around::new(self, &areas, flow, occlusion)?;
        let closed = over.map_or(0.0, Over::closed);
        let mut met = Vec::with_capacity(self.panels.len());
        let mut blocks = Blocks { force: [DMat3::ZERO; 2], moment: [DMat3::ZERO; 2] };
        for (i, ((p, extra), own)) in self.panels.iter().zip(&local).zip(&areas).enumerate() {
            let v = flow.air + (*extra - mean / area) - flow.spin.cross(p.centroid);
            let v2 = v.length_squared();
            if v2 <= STILL {
                continue;
            }
            let speed = det::sqrt(v2);
            let cn = -v.dot(p.normal) / speed;
            let along = (v - p.normal * v.dot(p.normal)).normalize_or_zero();
            let pushes = 0.5 * flow.density.value() * v2 * own * (1.0 - p.porosity);
            let open = if over.is_some_and(|o| o.floor.has(i)) { 1.0 - closed } else { 1.0 };
            let one = Met { index: i, cn, pushes, open, along };
            let reached = around.reaches(i, cn, occlusion);
            blocks.add(p.centroid, one.goes(p, &around, v / speed) * (reached / speed));
            met.push(one);
        }
        total += self.felt(&met, &around, occlusion);
        blocks.into_slopes(&mut slopes);
        let channel = over.map(|over| over.channel(flow));
        for (k, slope) in slopes.air.iter_mut().enumerate() {
            let step = DVec3::AXES.get(k).copied().unwrap_or(DVec3::ZERO) * dv;
            let [ahead, behind] = [step, -step].map(|d| {
                let there = Around::new(self, &areas, &Flow { air: flow.air + d, ..*flow }, occlusion)?;
                let mut feels = self.felt(&met, &there, occlusion);
                if let Some(channel) = &channel {
                    feels += channel.loads(&Flow { air: flow.air + d, ..*flow }, there.base);
                }
                Some(feels)
            });
            let (ahead, behind) = (ahead?, behind?);
            slope.force += (ahead.force - behind.force) / (2.0 * dv);
            slope.moment += (ahead.moment - behind.moment) / (2.0 * dv);
        }
        if let Some(channel) = channel {
            total += channel.loads(flow, around.base);
        }
        Some((total, slopes))
    }

    /// What the panels feel where they are `met`, the whole shape making `around` of the air.
    fn felt(&self, met: &[Met], around: &Around, occlusion: Option<&Occlusion>) -> Wrench {
        let mut total = Wrench::default();
        for m in met {
            let Some(p) = self.panels.get(m.index) else { continue };
            let pushes = m.pushes * around.reaches(m.index, m.cn, occlusion);
            let force = -p.normal * (pushes * around.pressure(p, m.cn) * m.open) + m.along * (pushes * around.friction);
            total += Wrench { force, moment: p.centroid.cross(force) };
        }
        total
    }

    /// The rods', bars' and lattices' slopes, by central differences of `dv` m/s and `dw` rad/s.
    fn rod_slopes(&self, flow: &Flow, field: &dyn Fn(DVec3) -> DVec3, (dv, dw): (f64, f64)) -> Slopes {
        let mut slopes = Slopes::default();
        if self.cylinders.is_empty() && self.prisms.is_empty() && self.lattices.is_empty() {
            return slopes;
        }
        let between = |a: Flow, b: Flow, h: f64| {
            let (a, b) = (self.rod_loads(&a, field), self.rod_loads(&b, field));
            Wrench { force: (a.force - b.force) / (2.0 * h), moment: (a.moment - b.moment) / (2.0 * h) }
        };
        for ((air, spin), e) in slopes.air.iter_mut().zip(&mut slopes.spin).zip(DVec3::AXES) {
            *air = between(Flow { air: flow.air + e * dv, ..*flow }, Flow { air: flow.air - e * dv, ..*flow }, dv);
            *spin = between(Flow { spin: flow.spin + e * dw, ..*flow }, Flow { spin: flow.spin - e * dw, ..*flow }, dw);
        }
        slopes
    }
}

impl Met {
    /// How its force goes with the air at it, whose way is `way`, times the air's speed over what of it the air reaches.
    fn goes(&self, p: &Panel, around: &Around, way: DVec3) -> DMat3 {
        // `d(v² p)` is `2 p v − |v| p′ (n + c_n v̂)`, and `d(v² t̂)` is `2 t̂ v + |v|² (1 − t̂ t̂ᵀ) dt / |t|`.
        let slope = if self.cn.abs() < ALONG {
            0.5 * around.steeper(p, 0.0, true) + 0.5 * around.steeper(p, 0.0, false)
        } else {
            around.steeper(p, self.cn, self.cn > 0.0)
        };
        let push = way * (2.0 * around.pressure(p, self.cn)) - (p.normal + way * self.cn) * slope;
        let mut goes = outer(p.normal, push) * (-self.pushes * self.open);
        let rubs = self.pushes * around.friction;
        let slides = det::sqrt(det::max(1.0 - self.cn * self.cn, 0.0));
        goes += outer(self.along, way) * (2.0 * rubs);
        let across = self.along.cross(p.normal);
        goes += outer(across, across) * (rubs / det::max(slides, HEAD_ON));
        goes
    }
}

impl Around {
    /// How the pressure on `p` goes with `cn`, to `windward` or to leeward.
    fn steeper(&self, p: &Panel, cn: f64, to_windward: bool) -> f64 {
        if to_windward {
            return 2.0 * windward(p.edge.value() / self.width.max(1e-9)) * cn;
        }
        let ([least, gentle, steep], [holds, gone]) = (FOLLOWS, LETS_GO);
        let sine = -cn;
        let followed = -(least * det::min(sine / gentle, 1.0) + steep * sine * sine);
        let steeper = -(if sine < gentle { least / gentle } else { 0.0 } + 2.0 * steep * sine);
        let gives = let_go(sine);
        let t = det::clamp((sine - holds) / (gone - holds), 0.0, 1.0);
        let giving = 6.0 * t * (1.0 - t) / (gone - holds);
        -(steeper * (1.0 - gives) + (self.base - followed) * giving)
    }
}

/// The sums of the panels' slopes `D` at arms `r`: `Σ D`, `Σ D [r]ₓ`, `Σ [r]ₓ D` and `Σ [r]ₓ D [r]ₓ`.
struct Blocks {
    force: [DMat3; 2],
    moment: [DMat3; 2],
}

impl Blocks {
    fn add(&mut self, arm: DVec3, goes: DMat3) {
        // `r ×` as a matrix.
        let cross = DMat3::from_cols(arm.cross(DVec3::X), arm.cross(DVec3::Y), arm.cross(DVec3::Z));
        let turned = goes * cross;
        for (sum, d) in self.force.iter_mut().zip([goes, turned]) {
            *sum += d;
        }
        for (sum, d) in self.moment.iter_mut().zip([goes, turned]) {
            *sum += cross * d;
        }
    }

    /// Adds them to `slopes`: the air at an arm is the air less `ω × r`, which is `r × ω`.
    fn into_slopes(self, slopes: &mut Slopes) {
        let ([by_air, by_spin], [turns_air, turns_spin]) = (self.force, self.moment);
        let each = |sums: &mut [Wrench; 3], force: DMat3, moment: DMat3| {
            for (sum, e) in sums.iter_mut().zip(DVec3::AXES) {
                *sum += Wrench { force: force * e, moment: moment * e };
            }
        };
        each(&mut slopes.air, by_air, turns_air);
        each(&mut slopes.spin, by_spin, turns_spin);
    }
}

/// `a bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

#[cfg(test)]
mod tests;
