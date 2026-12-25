//! A lifting surface as spanwise strips: the nonlinear lifting line (§2.1).
//!
//! Each strip is a horseshoe vortex: its bound segment on the quarter-chord line and two legs trailing downstream to
//! infinity. The circulation on every strip is solved each step so that it carries the lift its section gives at
//! the angle its air meets it, the wing's own induced velocity included (Prandtl's lifting line in the general,
//! nonlinear form of Phillips & Snyder, *Modern adaptation of Prandtl's classic lifting-line theory*, J. Aircraft
//! 37(4), 2000; Katz & Plotkin, *Low-Speed Aerodynamics*, 2nd ed., 2001, §8.1):
//!
//! ```text
//! V_i = v_i + Σ_j u_ij Γ_j,   α_i = atan2(V_i·n_i, V_i·c_i),   Γ_i = ½ |V_⊥,i| c_i c_l(α_i)
//! ```
//!
//! It is solved directly, by Newton steps on that system with its exact Jacobian (§2.1's correction: iterating the
//! downwash diverges on cosine-spaced strips); in the attached range one step solves it, and a gust is taken whole in
//! the step it arrives (AERO-13). Past the stall the section's falling slope is held at zero in the Jacobian, which
//! keeps the steps bounded. The control point of each strip is where its induced velocity is read; on cosine-spaced
//! strips it sits at the mid-angle (Phillips & Snyder), which brings a 12-strip wing's linearised solution to within
//! 0.2 % of the exact continuous one (at the midpoint in span it was 2.8 % off); AERO-01 checks it.
//!
//! Each strip's force is Kutta–Joukowski's `ρ Γ V × dl` with the profile drag along its local flow and its pitching
//! moment about the span, at its quarter-chord control point.

mod dense;
mod ground;
mod joined;
mod vortex;
mod wash;

pub use dense::Factors;
pub use ground::wieselsberger;
pub use joined::{Pull, Sway};

use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeters, PascalSeconds, Radians};

use crate::{Flap, Ice, Section, Tab};

/// At most this many Newton steps a solve.
const STEPS: usize = 12;
/// A solve stops when no circulation changes by more than this fraction of the largest.
const CONVERGED: f64 = 1e-13;
/// Newton's steps have not settled when the last still moved a strip by more than this fraction of the largest, and how many small steps are
/// taken instead ([`Wing::creep`]).
const ASTRAY: f64 = 1e-3;
const CREEPS: usize = 60;
/// The smallest squared speed a strip divides by, (m/s)².
const STILL: f64 = 1e-12;
/// The share of the stream along the chords, either way, under which a wake no longer trails wholly from one edge (10° from square on).
const BROADSIDE: f64 = 0.173_648;
/// The angle step for a section's lift slope, rad.
const SLOPE_STEP: f64 = 1e-6;

/// One spanwise strip of a lifting surface, in the wing's own axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Strip {
    /// The quarter-chord line's start (inboard end of the bound vortex on a right wing, the port end of a whole span).
    pub start: DVec3,
    /// The quarter-chord line's end. The lift side is `downstream × (end − start)`.
    pub end: DVec3,
    /// Where along the line the strip reads its air and applies its force, 0 at `start` to 1 at `end`.
    pub control: f64,
    /// Chord.
    pub chord: Meters,
    /// Twist, nose up positive, about the span.
    pub twist: Radians,
    /// Its airfoil section.
    pub section: Section,
    /// Its hinged flap, if it has one.
    pub flap: Option<Flap>,
    /// The ice on its leading edge.
    pub ice: Ice,
}

/// A wing's net force and moment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WingLoads {
    /// Force, N, in the wing's axes.
    pub force: DVec3,
    /// Moment about the wing's origin, N·m.
    pub moment: DVec3,
}

/// A lifting surface: its strips, their mutual influence and the circulation last solved.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Wing {
    strips: Vec<Strip>,
    frames: Vec<Axes>,
    /// `u_ij`: the velocity at strip i's control point per unit circulation on strip j, row-major.
    influence: Vec<DVec3>,
    circulation: Vec<f64>,
    forces: Vec<DVec3>,
    /// Each strip's own pitching moment, N·m, at the last solve.
    #[serde(default)]
    moments: Vec<DVec3>,
    /// Each strip's angle of attack and dynamic pressure at the last solve.
    flow: Vec<(f64, f64)>,
    /// The air's speed along each strip's chord at the last solve, m/s, and its Mach number.
    #[serde(default)]
    speeds: Vec<(f64, f64)>,
    /// Its span over its mean chord, as it was built.
    #[serde(default = "endless")]
    slender: f64,
    /// What the ground leaves of the wing's induced velocity: 1 in free air, `1 − σ` in ground effect.
    ground: f64,
    /// The way its wake trails from the chord line at the last solve: 1 to its trailing edge, −1 where the air comes from behind it.
    #[serde(default = "aft")]
    trails: f64,
    /// The viscosity of what it moves through, Pa·s.
    #[serde(default = "thin")]
    viscosity: f64,
    /// Its sections as they were in the last solve's air, flaps set and ice on.
    #[serde(default, skip)]
    sections: Vec<Section>,
    /// Its sections with their flaps set and ice on, before the air's Reynolds number; empty when one was set since.
    #[serde(default, skip)]
    dressed: Vec<Section>,
}

/// A strip's control point and section axes, in the wing's.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Axes {
    /// Its control point, on the quarter-chord line.
    pub point: DVec3,
    /// Along the span, back along the chord and to the lift's side, unit vectors.
    pub span: DVec3,
    /// Back along the chord.
    pub chord: DVec3,
    /// To the lift's side.
    pub normal: DVec3,
    /// The strip's length, m.
    pub length: f64,
}

impl Wing {
    /// A wing of `strips`, whose wake trails along `downstream` (the wing's +x for an aircraft's wing).
    #[must_use]
    pub fn new(strips: Vec<Strip>, downstream: DVec3) -> Self {
        let d = downstream.normalize_or_zero();
        let frames: Vec<Axes> = strips.iter().map(|s| Axes::new(s, d)).collect();
        let mut influence = Vec::with_capacity(strips.len() * strips.len());
        for f in &frames {
            for s in &strips {
                influence.push(vortex::horseshoe(f.point, s.start, s.end, d));
            }
        }
        let n = strips.len();
        let slender = slender(&strips, &frames);
        Self {
            strips,
            frames,
            influence,
            circulation: vec![0.0; n],
            forces: vec![DVec3::ZERO; n],
            moments: vec![DVec3::ZERO; n],
            flow: vec![(0.0, 0.0); n],
            speeds: vec![(0.0, 0.0); n],
            slender,
            ground: 1.0,
            trails: aft(),
            viscosity: thin(),
            sections: Vec::new(),
            dressed: Vec::new(),
        }
    }

    /// Has it move through something of `viscosity` from now on, by which its sections' Reynolds numbers go: sea-level air's till then.
    pub const fn meets(&mut self, viscosity: PascalSeconds) {
        self.viscosity = viscosity.value();
    }

    /// Strip `i`'s section, as it was in the last solve's air.
    fn section(&self, i: usize) -> Option<Section> {
        self.sections.get(i).copied().or_else(|| self.strips.get(i).map(Strip::section))
    }

    /// The same strips, each in two-dimensional air of its own: no wake reaches another strip or its own. Strip theory, for a wing between walls or one
    /// many times as long as its chord.
    #[must_use]
    pub fn by_strips(strips: Vec<Strip>, downstream: DVec3) -> Self {
        let mut wing = Self::new(strips, downstream);
        wing.influence.fill(DVec3::ZERO);
        wing.slender = endless();
        wing
    }

    /// Parts the wing at strip `at`: it keeps the strips before it and the rest are given back, each part in its own wake alone.
    #[must_use]
    pub fn split_off(&mut self, at: usize) -> Self {
        self.dressed.clear();
        let n = self.strips.len();
        let at = at.min(n);
        let block = |from: usize, to: usize| -> Vec<DVec3> {
            (from..to)
                .flat_map(|i| self.influence.get(i * n + from..i * n + to).unwrap_or(&[]).iter().copied())
                .collect()
        };
        let (kept, parted) = (block(0, at), block(at, n));
        self.influence = kept;
        let (strips, frames) = (self.strips.split_off(at), self.frames.split_off(at));
        // A wing without a wake has none in two either.
        let whole = self.slender;
        let of = |strips: &[Strip], frames: &[Axes]| if whole < endless() { slender(strips, frames) } else { whole };
        self.slender = of(&self.strips, &self.frames);
        Self {
            slender: of(&strips, &frames),
            strips,
            frames,
            influence: parted,
            circulation: self.circulation.split_off(at),
            forces: self.forces.split_off(at),
            moments: self.moments.split_off(at),
            flow: self.flow.split_off(at),
            speeds: self.speeds.split_off(at),
            ground: self.ground,
            trails: self.trails,
            viscosity: self.viscosity,
            sections: Vec::new(),
            dressed: Vec::new(),
        }
    }

    /// A straight, untwisted, rectangular wing along +y, centred on the origin, its quarter-chord line on the y axis,
    /// in `count` cosine-spaced strips with their control points at the mid-angles; its wake trails along +x.
    #[must_use]
    pub fn rectangular(span: Meters, chord: Meters, count: u32, section: Section) -> Self {
        let half = span.value() / 2.0;
        let edge = |k: u32| -half * det::cos(core::f64::consts::PI * f64::from(k) / f64::from(count.max(1)));
        let strips = (0..count)
            .map(|k| {
                let (y0, y1) = (edge(k), edge(k + 1));
                let mid = -half * det::cos(core::f64::consts::PI * (f64::from(k) + 0.5) / f64::from(count.max(1)));
                let control = if y1 > y0 { (mid - y0) / (y1 - y0) } else { 0.5 };
                Strip {
                    start: DVec3::new(0.0, y0, 0.0),
                    end: DVec3::new(0.0, y1, 0.0),
                    control,
                    chord,
                    twist: Radians::new(0.0),
                    section,
                    flap: None,
                    ice: Ice::default(),
                }
            })
            .collect();
        Self::new(strips, DVec3::X)
    }

    /// The strips.
    #[must_use]
    pub fn strips(&self) -> &[Strip] {
        &self.strips
    }

    /// The circulation on each strip at the last solve, m²/s.
    #[must_use]
    pub fn circulation(&self) -> &[f64] {
        &self.circulation
    }

    /// Each strip's force at the last solve, N, at its control point.
    #[must_use]
    pub fn strip_forces(&self) -> &[DVec3] {
        &self.forces
    }

    /// Strip `i`'s own moment at the last solve, N·m, about its control point, in the wing's axes.
    #[must_use]
    pub fn strip_moment(&self, i: usize) -> DVec3 {
        self.moments.get(i).copied().unwrap_or(DVec3::ZERO)
    }

    /// Strip `i`'s control point and axes, in the wing's.
    #[must_use]
    pub fn axes(&self, i: usize) -> Option<Axes> {
        self.frames.get(i).copied()
    }

    /// Sets strip `i`'s flap deflection (trailing edge down positive), as its hinge joint reads it; nothing if it has
    /// no flap.
    pub fn set_flap(&mut self, i: usize, deflection: Radians) {
        self.dressed.clear();
        if let Some(f) = self.strips.get_mut(i).and_then(|s| s.flap.as_mut()) {
            f.deflection = deflection;
        }
    }

    /// Fits strip `i`'s flap with a trim tab of `chord_ratio` of the section's chord; nothing if it has no flap.
    pub fn fit_tab(&mut self, i: usize, chord_ratio: f64) {
        self.dressed.clear();
        if let Some(flap) = self.strips.get_mut(i).and_then(|s| s.flap.as_mut()) {
            flap.tab = Some(Tab { chord_ratio, deflection: Radians::new(0.0) });
        }
    }

    /// Sets the trim tab on strip `i`'s flap `deflection` to it; nothing if it has none.
    pub fn set_tab(&mut self, i: usize, deflection: Radians) {
        self.dressed.clear();
        if let Some(tab) = self.strips.get_mut(i).and_then(|s| s.flap.as_mut()).and_then(|f| f.tab.as_mut()) {
            tab.deflection = deflection;
        }
    }

    /// Sets the wing's height above the ground (its quarter-chord line's, `None` in free air): the ground takes
    /// Wieselsberger's share `σ` of the induced velocity away ([`wieselsberger`]), which cuts the induced drag at a
    /// given lift by the same share and, at a given angle, raises the lift. The span it divides by is the strips'
    /// summed length.
    pub fn set_ground(&mut self, height: Option<Meters>) {
        let span: f64 = self.frames.iter().map(|f| f.length).sum();
        self.ground = height.map_or(1.0, |h| 1.0 - wieselsberger(h, Meters::new(span)));
    }

    /// Strip `i`'s ice, to grow each icing tick; `None` past the last strip.
    pub fn ice_mut(&mut self, i: usize) -> Option<&mut Ice> {
        self.dressed.clear();
        self.strips.get_mut(i).map(|s| &mut s.ice)
    }

    /// The aerodynamic moment on strip `i`'s flap hinge at the last solve, `q c_f² Δb C_h`, N·m, trailing edge down
    /// positive; `None` if the strip has no flap.
    #[must_use]
    pub fn hinge_moment(&self, i: usize) -> Option<NewtonMeters> {
        let (strip, frame, &(alpha, q)) = (self.strips.get(i)?, self.frames.get(i)?, self.flow.get(i)?);
        let flap = strip.flap?;
        let flap_chord = flap.chord_ratio * strip.chord.value();
        let mach = self.speeds.get(i).map_or(0.0, |s| s.1);
        let section = self.section(i).unwrap_or(strip.section);
        Some(NewtonMeters::new(
            q * flap_chord * flap_chord * frame.length * flap.hinge_on(&section, Radians::new(alpha), mach),
        ))
    }

    /// Each strip's control point, where it reads its air and its force acts.
    pub fn control_points(&self) -> impl Iterator<Item = DVec3> + '_ {
        self.frames.iter().map(|f| f.point)
    }

    /// What strip `i` pushes with at the last solve.
    pub(crate) fn pushes(&self, i: usize) -> Option<Push> {
        let (strip, frame, force) = (self.strips.get(i)?, self.frames.get(i)?, self.forces.get(i)?);
        let &(alpha, q) = self.flow.get(i)?;
        let (speed, mach) = self.speeds.get(i).copied()?;
        let (section, area) = (self.section(i)?, strip.chord.value() * frame.length);
        let at = |a: f64| section.coefficients(Radians::new(a), mach);
        let slope = (at(alpha + SLOPE_STEP).lift - at(alpha - SLOPE_STEP).lift) / (2.0 * SLOPE_STEP);
        // What its own wake leaves of it, as Prandtl's elliptic wing has it.
        let share = 1.0 + det::max(slope, 0.0) * self.ground / (core::f64::consts::PI * self.slender);
        Some(Push {
            lift: force.dot(frame.normal),
            moment: q * area * strip.chord.value() * at(alpha).moment,
            speed,
            gains: q * area * slope / (share * det::max(speed.abs(), 1.0)),
        })
    }

    /// The way strip `i` lifts: its section's normal, a unit vector.
    #[must_use]
    pub fn normal(&self, i: usize) -> DVec3 {
        self.frames.get(i).map_or(DVec3::ZERO, |f| f.normal)
    }

    /// Strip `i` comes off: from now on nothing is there.
    pub fn tear(&mut self, i: usize) {
        self.dressed.clear();
        if let Some(s) = self.strips.get_mut(i) {
            (s.chord, s.flap, s.ice) = (Meters::new(0.0), None, Ice::default());
        }
        if let Some(g) = self.circulation.get_mut(i) {
            *g = 0.0;
        }
    }

    /// Solves the circulation for `air`, the velocity of the air relative to each strip at its control point (wing
    /// axes, m/s; the wing's own induced flow excluded), in air of `density` and speed of sound `sound`, starting from
    /// the last solve; returns the net force and moment.
    pub fn solve(&mut self, air: &[DVec3], density: KilogramsPerCubicMeter, sound: MetersPerSecond) -> WingLoads {
        let n = self.strips.len();
        if air.len() != n {
            return WingLoads::default();
        }
        let sound = sound.value().max(1.0);
        self.face(air, density);
        let most = self.most(air);
        let mut matrix = vec![0.0; n * n];
        let mut step = vec![0.0; n];
        // A warm start in a slower air may be past what this air can hold up.
        self.circulation.iter_mut().zip(&most).for_each(|(g, m)| *g = det::clamp(*g, -m, *m));
        let mut astray = false;
        for _ in 0..STEPS {
            for i in 0..n {
                let row = self.linearise(i, air, sound, matrix.get_mut(i * n..(i + 1) * n).unwrap_or(&mut []));
                if let Some(s) = step.get_mut(i) {
                    *s = -row;
                }
            }
            if !dense::solve(&mut matrix, &mut step, n) {
                astray = true;
                break;
            }
            let largest = self.circulation.iter().fold(0.0_f64, |m, g| m.max(g.abs()));
            let mut change = 0.0_f64;
            for ((g, s), m) in self.circulation.iter_mut().zip(&step).zip(&most) {
                let was = *g;
                *g = det::clamp(was + s, -m, *m);
                change = change.max(if *g == was + s { s.abs() } else { (*g - was).abs() });
            }
            astray = change > ASTRAY * largest;
            if change <= CONVERGED * largest.max(1e-30) {
                break;
            }
        }
        if astray {
            self.creep(air, sound, &most);
        }
        self.loads(air, density.value(), sound)
    }

    /// Sets its sections for the Reynolds numbers they have in `air` of `density`, and the way its wake trails.
    fn face(&mut self, air: &[DVec3], density: KilogramsPerCubicMeter) {
        let thick = density.value() / self.viscosity.max(1e-9);
        if self.dressed.len() != self.strips.len() {
            self.dressed = self.strips.iter().map(Strip::section).collect();
        }
        let each = self.strips.iter().zip(&self.dressed).zip(air);
        self.sections.clear();
        self.sections.extend(each.map(|((s, own), v)| own.at(thick * v.length() * s.chord.value())));
        self.trails = self.wake(air);
    }

    /// Which way its wake goes in `air`. A stream from behind carries it over the leading edge, and what it induces at the bound vortex turns round with
    /// it, so that a wing holds as much less than its section backwards as forwards. Between the two, over the [`BROADSIDE`] either way of square on, it fades across.
    fn wake(&self, air: &[DVec3]) -> f64 {
        let (along, whole) =
            air.iter().zip(&self.frames).fold((0.0, 0.0), |(a, w), (v, f)| (a + v.dot(f.chord), w + v.length()));
        if whole > 0.0 { det::clamp(along / (BROADSIDE * whole), -1.0, 1.0) } else { 1.0 }
    }

    /// Finds the circulation by small steps from none where Newton's do not settle, as past the stall on a short wing: each strip goes half
    /// way, or less where its own wake answers it harder than that, to the lift its section has in the air it now meets.
    fn creep(&mut self, air: &[DVec3], sound: f64, most: &[f64]) {
        let n = self.strips.len();
        self.circulation.fill(0.0);
        let shares: Vec<f64> = (0..n)
            .map(|i| {
                let own = self.influence.get(i * n + i).map_or(0.0, |u| (*u * self.ground).length());
                let (chord, slope) = self
                    .strips
                    .get(i)
                    .zip(self.section(i))
                    .map_or((0.0, 0.0), |(s, c)| (s.chord.value(), c.lift_slope));
                0.5 / (1.0 + 0.5 * chord * slope * own)
            })
            .collect();
        for _ in 0..CREEPS {
            let wants: Vec<f64> = (0..n).map(|i| self.wanted(i, air, sound)).collect();
            for (((g, want), share), m) in self.circulation.iter_mut().zip(wants).zip(&shares).zip(most) {
                *g = det::clamp(*g + share * (want - *g), -m, *m);
            }
        }
    }

    /// The circulation strip `i`'s section has in the air it meets now, `½ |V_⊥| c c_l`.
    fn wanted(&self, i: usize, air: &[DVec3], sound: f64) -> f64 {
        let (Some(frame), Some(strip)) = (self.frames.get(i), self.strips.get(i)) else { return 0.0 };
        let v = self.local(i, air);
        let (vn, vc) = (v.dot(frame.normal), v.dot(frame.chord));
        let speed = det::sqrt((vn * vn + vc * vc).max(STILL));
        let Some(section) = self.section(i) else { return 0.0 };
        let lift = section.lift(det::atan2(vn, vc), speed / sound);
        0.5 * strip.chord.value() * speed * lift
    }

    /// The most circulation each strip may have in `air`: twice what its section's greatest lift, or a stalled plate's 1.2, makes of the
    /// fastest air over the wing. No attached or stalled solution comes near it. A short wing's tip strips are so narrow that their own
    /// wake outweighs the air past them: thrown far enough by a Newton step across the stall, the equations have another branch out there,
    /// where the wing lifts itself without end.
    fn most(&self, air: &[DVec3]) -> Vec<f64> {
        let fastest = det::sqrt(air.iter().map(|v| v.length_squared()).fold(0.0, det::max));
        let each = self.strips.iter().enumerate().map(|(i, s)| {
            let section = self.section(i).unwrap_or(s.section);
            let peak = det::max(det::max(section.lift_max, -section.lift_min), 1.2);
            s.chord.value() * fastest * peak
        });
        each.collect()
    }

    /// The air strip `i` meets: its own velocity plus the wing's induced velocity at its control point.
    fn local(&self, i: usize, air: &[DVec3]) -> DVec3 {
        let n = self.strips.len();
        let row = self.influence.get(i * n..(i + 1) * n).unwrap_or(&[]);
        let induced = row.iter().zip(&self.circulation).fold(DVec3::ZERO, |sum, (u, g)| sum + *u * *g);
        air.get(i).copied().unwrap_or(DVec3::ZERO) + induced * (self.ground * self.trails)
    }

    /// Fills `row` with strip i's row of the Newton Jacobian and returns its residual `Γ_i − ½ |V_⊥| c c_l`.
    fn linearise(&self, i: usize, air: &[DVec3], sound: f64, row: &mut [f64]) -> f64 {
        let (Some(frame), Some(strip)) = (self.frames.get(i), self.strips.get(i)) else { return 0.0 };
        let v = self.local(i, air);
        let (vn, vc) = (v.dot(frame.normal), v.dot(frame.chord));
        let speed2 = (vn * vn + vc * vc).max(STILL);
        let speed = det::sqrt(speed2);
        let alpha = det::atan2(vn, vc);
        let mach = speed / sound;
        let Some(section) = self.section(i) else { return 0.0 };
        let lift = section.lift(alpha, mach);
        let ahead = section.lift(alpha + SLOPE_STEP, mach);
        let behind = section.lift(alpha - SLOPE_STEP, mach);
        let slope = ((ahead - behind) / (2.0 * SLOPE_STEP)).max(0.0);
        let half_chord = 0.5 * strip.chord.value();
        let n = self.strips.len();
        let influence = self.influence.get(i * n..(i + 1) * n).unwrap_or(&[]);
        for (j, (cell, u)) in row.iter_mut().zip(influence).enumerate() {
            let u = *u * (self.ground * self.trails);
            let (un, uc) = (u.dot(frame.normal), u.dot(frame.chord));
            let d_alpha = (un * vc - uc * vn) / speed2;
            let d_speed = (vn * un + vc * uc) / speed;
            let identity = if i == j { 1.0 } else { 0.0 };
            *cell = identity - half_chord * (lift * d_speed + speed * slope * d_alpha);
        }
        self.circulation.get(i).copied().unwrap_or(0.0) - half_chord * speed * lift
    }

    /// Each strip's force and the wing's net loads at the solved circulation.
    fn loads(&mut self, air: &[DVec3], density: f64, sound: f64) -> WingLoads {
        let mut total = WingLoads::default();
        self.speeds = air.iter().zip(&self.frames).map(|(v, f)| (v.dot(f.chord), v.length() / sound)).collect();
        for i in 0..self.strips.len() {
            let force_moment = self.strip_load(i, air, density, sound);
            if let Some(f) = self.forces.get_mut(i) {
                *f = force_moment.0;
            }
            if let Some(m) = self.moments.get_mut(i) {
                *m = force_moment.1;
            }
            if let Some(f) = self.flow.get_mut(i) {
                *f = force_moment.2;
            }
            let point = self.frames.get(i).map_or(DVec3::ZERO, |f| f.point);
            total.force += force_moment.0;
            total.moment += point.cross(force_moment.0) + force_moment.1;
        }
        total
    }

    /// Strip i's force and pitching moment.
    fn strip_load(&self, i: usize, air: &[DVec3], density: f64, sound: f64) -> (DVec3, DVec3, (f64, f64)) {
        let (Some(frame), Some(strip)) = (self.frames.get(i), self.strips.get(i)) else {
            return (DVec3::ZERO, DVec3::ZERO, (0.0, 0.0));
        };
        let v = self.local(i, air);
        let (vn, vc) = (v.dot(frame.normal), v.dot(frame.chord));
        let speed2 = vn * vn + vc * vc;
        if speed2 <= STILL {
            return (DVec3::ZERO, DVec3::ZERO, (0.0, 0.0));
        }
        let speed = det::sqrt(speed2);
        let alpha = det::atan2(vn, vc);
        let c = self.section(i).unwrap_or(strip.section).coefficients(Radians::new(alpha), speed / sound);
        let gamma = self.circulation.get(i).copied().unwrap_or(0.0);
        let dl = strip.end - strip.start;
        let q_area = 0.5 * density * speed2 * strip.chord.value() * frame.length;
        let flow = (frame.normal * vn + frame.chord * vc) / speed;
        let force = v.cross(dl) * (density * gamma) + flow * (q_area * c.drag);
        let moment = frame.span * (q_area * strip.chord.value() * c.moment);
        (force, moment, (alpha, 0.5 * density * speed2))
    }
}

/// A strip's push at the last solve: its lift along its own normal, N, its section's own moment about the quarter chord, nose up, N·m, the air's speed
/// along its chord, m/s, and how much more it lifts for each metre a second more of upwash, N·s/m.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Push {
    pub lift: f64,
    pub moment: f64,
    pub speed: f64,
    pub gains: f64,
}

/// The span over the mean chord of a wing of `strips`.
fn slender(strips: &[Strip], frames: &[Axes]) -> f64 {
    let area: f64 = strips.iter().zip(frames).map(|(s, f)| s.chord.value() * f.length).sum();
    let span: f64 = frames.iter().map(|f| f.length).sum();
    span * span / area.max(1e-9)
}

/// The aspect ratio of a wing whose own is not known: its wake takes nothing.
const fn endless() -> f64 {
    f64::MAX
}

/// Sea-level air's viscosity, Pa·s.
const fn thin() -> f64 {
    1.789_4e-5
}

/// A wake off the trailing edge.
const fn aft() -> f64 {
    1.0
}

impl Strip {
    /// Its section with its flap set and its ice on.
    #[must_use]
    pub fn section(&self) -> Section {
        let flapped = self.flap.map_or(self.section, |f| f.applied(self.section));
        self.ice.applied(flapped, self.chord)
    }
}

impl Axes {
    /// A strip's control point and axes for a wake trailing along `d`.
    fn new(s: &Strip, d: DVec3) -> Self {
        let line = s.end - s.start;
        let span = line.normalize_or_zero();
        let chord0 = (d - span * d.dot(span)).normalize_or_zero();
        let normal0 = d.cross(span).normalize_or_zero();
        let (sin, cos) = det::sin_cos(s.twist.value());
        Self {
            point: s.start + line * s.control,
            span,
            chord: chord0 * cos - normal0 * sin,
            normal: normal0 * cos + chord0 * sin,
            length: line.length(),
        }
    }
}

#[cfg(test)]
mod tests;
