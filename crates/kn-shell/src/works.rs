//! The works of a machine as shapes that move (`PLAN.md` §14.2): a crank with its rods and pistons, a camshaft on its belt, a belt
//! or a chain round its pulleys, a shaft, a ram, a rope. A lab gives each its solver's own angle, travel or length, and
//! draws the [`Bit`]s with [`Cast`](crate::Cast). A machine makes the same bits in the same order at every angle, so each keeps its key.
//!
//! What goes too fast to be followed gives way to the shape it sweeps, as [`seen`](crate::beat::seen) has it: a crank its disc, a
//! piston its bore. With the lab's clock slowed it is there again.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3, det};
use kn_units::Meters;

use crate::beat::seen;
use crate::draw::f32_of;
use crate::line::pieces;
use crate::{Paint, Placed};

/// Steel, cast iron, rubber and the dark of what moves too fast.
pub const STEEL: Paint = Paint { rgb: [168, 174, 184], metal: true };
/// See [`STEEL`].
pub const IRON: Paint = Paint { rgb: [104, 110, 120], metal: true };
/// See [`STEEL`].
pub const RUBBER: Paint = Paint { rgb: [38, 38, 42], metal: false };
/// See [`STEEL`].
pub const VEIL: Paint = Paint { rgb: [74, 78, 88], metal: false };
/// The paint of the marks by which a turning thing is followed.
pub const MARK: Paint = Paint { rgb: [214, 150, 40], metal: false };

/// The least a hidden bit is drawn at: too thin to see, and still a size.
const GONE: f32 = 0.01;
/// How many straight pieces a belt lies round a pulley in.
const ROUND: u32 = 8;

/// One drawn piece.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bit {
    /// Its shape.
    pub shape: Shape,
    /// Its paint.
    pub paint: Paint,
    /// Where it is.
    pub at: Placed,
}

/// How far something has turned, rad, and how fast, rad/s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Spin {
    /// The angle.
    pub angle: f64,
    /// The rate.
    pub rate: f64,
}

impl Spin {
    /// What a wheel geared to it `ratio` times as fast does.
    #[must_use]
    pub fn geared(self, ratio: f64) -> Self {
        Self { angle: self.angle * ratio, rate: self.rate * ratio }
    }
}

/// One cylinder: its place along the crank, m, its bank's lean from upright and its throw's angle at crank angle nought, rad, both
/// towards `+z`, and the crank angle it fires at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Throw {
    /// Its place along the crank.
    pub along: f64,
    /// Its bank's lean.
    pub bank: f64,
    /// Its throw's angle.
    pub turn: f64,
    /// Where it fires.
    pub fires: f64,
}

/// An engine's moving parts, m: its bore, its stroke, its rods' length and its cylinders.
#[derive(Clone, Debug, PartialEq)]
pub struct Crank {
    /// The bore.
    pub bore: f64,
    /// The stroke.
    pub stroke: f64,
    /// The rods, centre to centre.
    pub rod: f64,
    /// The cylinders.
    pub throws: Vec<Throw>,
}

/// A pulley or a sprocket: its middle in the belt's plane and the radius the belt runs on it at, m; the radius it is drawn with where
/// that is another, a variable pulley's cheeks; and how it turns where the belt can slip on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pulley {
    /// Its middle, x and y of the frame.
    pub at: (f64, f64),
    /// Its radius to the belt.
    pub radius: f64,
    /// Its own radius.
    pub rim: Option<f64>,
    /// Its own turning.
    pub spin: Option<Spin>,
}

impl Pulley {
    /// One the belt turns.
    #[must_use]
    pub const fn new(at: (f64, f64), radius: f64) -> Self {
        Self { at, radius, rim: None, spin: None }
    }
}

/// A machine's works, piece by piece.
#[derive(Clone, Debug)]
pub struct Works {
    /// The pieces, in the same order at every angle.
    pub bits: Vec<Bit>,
    speed: f64,
}

/// `at`, given in `frame`'s own axes.
fn within(frame: &Placed, at: DVec3) -> DVec3 {
    frame.position + frame.rotation * at
}

/// A cylinder along x, `long` and of `radius`, m.
const fn rod_of(long: f64, radius: f64) -> Shape {
    Shape::Cylinder { half_length: Meters::new(0.5 * long), radius: Meters::new(radius) }
}

impl Works {
    /// None yet, in a lab whose clock goes at `speed` of real time.
    #[must_use]
    pub const fn new(speed: f64) -> Self {
        Self { bits: Vec::new(), speed }
    }

    /// Adds a piece that stands.
    pub fn put(&mut self, shape: Shape, paint: Paint, at: Placed) {
        self.bits.push(Bit { shape, paint, at });
    }

    /// How much of something is seen that turns at `rate`, and how much of what it sweeps, 0 to 1.
    fn split(&self, rate: f64) -> (f32, f32) {
        let there = seen(rate, self.speed);
        (there.max(GONE), (1.0 - there).max(GONE))
    }

    /// A round shaft or wheel along `frame`'s x, `long` and of `radius`, turned by `spin` about it, with a bar on it to follow.
    pub fn shaft(&mut self, (long, radius): (f64, f64), paint: Paint, frame: &Placed, spin: Spin) {
        let turned = frame.rotation * DQuat::from_rotation_x(spin.angle);
        let whirl = frame.rotation * DVec3::X * spin.rate;
        self.put(rod_of(long, radius), paint, frame.turned(turned).whirling(whirl));
        let (there, _) = self.split(spin.rate);
        // Standing out of the shaft's side and its ends, so that no face of the two lies in one plane.
        let bar = Shape::cuboid(DVec3::new(1.03 * long, 0.5 * radius, 0.28 * radius));
        let out = frame.position + turned * (DVec3::Y * (0.78 * radius));
        let at = Placed::at(out).turned(turned).whirling_about(whirl, frame.position);
        self.put(bar, MARK, at.scaled([1.0, there, there].into()));
    }

    /// An engine's crank, rods, pistons and camshaft, `frame`'s x along the crank and y up, turned by `spin`.
    pub fn engine(&mut self, crank: &Crank, frame: &Placed, spin: Spin) {
        let Crank { bore, stroke, rod, ref throws } = *crank;
        let (r, thick) = (0.5 * stroke, 0.16 * bore);
        let axis = frame.rotation * DVec3::X;
        let (there, swept) = self.split(spin.rate);
        let mut last = None;
        for t in throws {
            let turned = DQuat::from_rotation_x(spin.angle + t.turn);
            let pin = turned * (DVec3::Y * r);
            // Two banks' rods sit side by side on one throw.
            let aside = if t.bank.abs() < 1e-9 { 0.0 } else { 0.12 * bore * t.bank.signum() };
            if last != Some(t.along.to_bits()) && !throws.iter().take_while(|o| *o != t).any(|o| shares(o, t)) {
                last = Some(t.along.to_bits());
                self.throw((t.along, bore, r, thick), frame, (turned, axis * spin.rate), (there, swept));
            }
            self.piston((bore, r, rod), frame, (t, pin, aside), (there, swept));
        }
        self.cams(crank, frame, spin);
    }

    /// One throw of a crank `r` long at `along` it: two webs and the pin between them, and the disc they sweep.
    fn throw(
        &mut self,
        (along, bore, r, thick): (f64, f64, f64, f64),
        frame: &Placed,
        (turned, whirl): (DQuat, DVec3),
        (there, swept): (f32, f32),
    ) {
        let middle = within(frame, DVec3::X * along);
        let rotation = frame.rotation * turned;
        let web = Shape::cuboid(DVec3::new(thick, 1.7 * r, 0.62 * bore));
        for side in [-1.0, 1.0] {
            let at = rotation * DVec3::new(side * (0.3 * bore), 0.35 * r, 0.0);
            let placed = Placed::at(middle + at).turned(rotation).whirling_about(whirl, middle);
            self.put(web, IRON, placed.scaled([1.0, there, there].into()));
        }
        let pin = Placed::at(middle + rotation * (DVec3::Y * r)).turned(rotation).whirling_about(whirl, middle);
        self.put(rod_of(0.5 * bore, 0.3 * r), STEEL, pin.scaled([1.0, there, there].into()));
        let disc = Placed::at(middle).turned(frame.rotation);
        self.put(rod_of(0.52 * bore, 1.25 * r), VEIL, disc.scaled([1.0, swept, swept].into()));
        let journal = Placed::at(within(frame, DVec3::X * (along + 0.6 * bore))).turned(frame.rotation);
        self.put(rod_of(0.42 * bore, 0.3 * bore), STEEL, journal);
    }

    /// A cylinder's rod and piston, its big end at `pin` from the crank's axis, and the bore they go in.
    fn piston(
        &mut self,
        (bore, r, rod): (f64, f64, f64),
        frame: &Placed,
        (t, pin, aside): (&Throw, DVec3, f64),
        (there, swept): (f32, f32),
    ) {
        let lean = DQuat::from_rotation_x(t.bank);
        let up = lean * DVec3::Y;
        let along = pin.dot(up);
        let off = (pin.length_squared() - along * along).max(0.0);
        let height = along + det::sqrt((rod * rod - off).max(0.0));
        let place = DVec3::X * (t.along + aside);
        let small = up * height;
        let way = (small - pin).normalize_or(up);
        let turned = frame.rotation * DQuat::from_rotation_arc(DVec3::Y, way);
        let shank = Shape::cuboid(DVec3::new(0.16 * bore, rod, 0.24 * bore));
        let middle = Placed::at(within(frame, place + 0.5 * (pin + small))).turned(turned);
        self.put(shank, STEEL, middle.scaled([there, 1.0, there].into()));
        // The piston's own axis is its shape's x.
        let stands = frame.rotation * lean * DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let crown = Placed::at(within(frame, DVec3::X * t.along + up * (height + 0.05 * bore))).turned(stands);
        self.put(
            rod_of(0.62 * bore, 0.47 * bore),
            Paint { rgb: Paint::ALUMINIUM, metal: true },
            crown.scaled([1.0, there, there].into()),
        );
        let column = Placed::at(within(frame, DVec3::X * t.along + up * (rod + 0.05 * bore))).turned(stands);
        self.put(rod_of(2.0 * r + 0.62 * bore, 0.46 * bore), VEIL, column.scaled([1.0, swept, swept].into()));
        // The wall behind it, open to the eye.
        let wall = Shape::cuboid(DVec3::new(1.12 * bore, 2.0 * r + 0.8 * bore, 0.08 * bore));
        let behind = up * (rod + 0.1 * bore) + lean * DVec3::Z * (-0.56 * bore * back(t.bank));
        self.put(wall, IRON, Placed::at(within(frame, DVec3::X * t.along + behind)).turned(frame.rotation * lean));
    }

    /// The camshaft over each bank, half as fast as the crank, a lobe for each cylinder, and the belt that turns it.
    fn cams(&mut self, crank: &Crank, frame: &Placed, spin: Spin) {
        let Crank { bore, stroke, rod, ref throws } = *crank;
        let half = spin.geared(0.5);
        let ends = throws.iter().fold((f64::MAX, f64::MIN), |(a, b), t| (a.min(t.along), b.max(t.along)));
        let (front, back) = (ends.0 - 0.95 * bore, ends.1 + 0.7 * bore);
        let mut banks: Vec<f64> = Vec::new();
        for t in throws {
            if !banks.contains(&t.bank) {
                banks.push(t.bank);
            }
        }
        let over = 0.5 * stroke + rod + 0.95 * bore;
        for bank in banks {
            let lean = frame.rotation * DQuat::from_rotation_x(bank);
            let place = |along: f64| within(frame, DVec3::X * along) + lean * (DVec3::Y * over);
            let cam = Placed::at(place(0.5 * (front + back))).turned(lean);
            self.shaft((back - front, 0.09 * bore), STEEL, &cam, half);
            let (there, _) = self.split(half.rate);
            for t in throws.iter().filter(|t| t.bank.to_bits() == bank.to_bits()) {
                // Its nose is down on its valve a quarter turn of the cam after the cylinder fires.
                let nose = lean * DQuat::from_rotation_x(half.angle - 0.5 * t.fires + 0.75 * core::f64::consts::PI);
                let whirl = lean * DVec3::X * half.rate;
                let at = place(t.along) + nose * (DVec3::Y * (0.1 * bore));
                let lobe = Shape::cuboid(DVec3::new(0.2 * bore, 0.24 * bore, 0.15 * bore));
                let placed = Placed::at(at).turned(nose).whirling_about(whirl, place(t.along));
                self.put(lobe, IRON, placed.scaled([1.0, there.max(0.3), there.max(0.3)].into()));
            }
            // The belt runs in a plane across the crank: its x to the side, its y up the bank.
            let across = lean * DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
            let plane = Placed::at(within(frame, DVec3::X * (front - 0.1 * bore))).turned(across);
            let small = 0.3 * bore;
            let wheels = [Pulley::new((0.0, 0.0), small), Pulley::new((0.0, over), 2.0 * small)];
            // Seen from the front the crank goes the other way round than seen along it.
            self.belt(&wheels, &plane, (-spin.angle * small, -spin.rate * small), 0.16 * bore);
        }
    }

    /// A belt or a chain `wide` round `pulleys`, taken against the clock, in `frame`'s x and y: marks on it as far round as it has
    /// `(gone, going)`, m and m/s, and the pulleys turning by it.
    pub fn belt(&mut self, pulleys: &[Pulley], frame: &Placed, (gone, going): (f64, f64), wide: f64) {
        let thick = 0.12 * wide.max(1e-3) + 0.004;
        for p in pulleys {
            let face = Placed::at(within(frame, DVec3::new(p.at.0, p.at.1, 0.0)))
                .turned(frame.rotation * DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2));
            let spin = p.spin.unwrap_or(Spin { angle: gone / p.radius, rate: going / p.radius });
            self.shaft((0.86 * wide, p.rim.unwrap_or(p.radius - 0.5 * thick)), IRON, &face, spin);
        }
        let path = loop_round(pulleys);
        let points: Vec<DVec3> = path.iter().map(|&(x, y)| within(frame, DVec3::new(x, y, 0.0))).collect();
        for (place, _) in pieces(&points, 1.0) {
            let shape = Shape::cuboid(DVec3::new(1.0, thick, wide));
            // Lie across the belt's plane, whatever way the run goes.
            let along = place.rotation * DVec3::X;
            let across = frame.rotation * DVec3::Z;
            self.put(shape, RUBBER, place.turned(facing(along, across)));
        }
        let whole = length(&path);
        // As many as lie on it round the pulleys' own rims, so that a variable pulley's belt keeps its marks.
        let rims: Vec<Pulley> = pulleys.iter().map(|p| Pulley::new(p.at, p.rim.unwrap_or(p.radius))).collect();
        let count = (length(&loop_round(&rims)) / (2.2 * wide).max(0.04)).round().clamp(4.0, 60.0);
        let pitch = whole / count;
        // A row of marks looks the same a pitch on, as a bar across a wheel does half a turn on.
        let (there, _) = self.split(core::f64::consts::PI * going / pitch);
        let mark = Shape::cuboid(DVec3::new((0.48 * wide).max(0.01), 1.9 * thick, 1.04 * wide));
        let mut k = 0.0;
        while k < count {
            let (at, along) = on(&path, (k * pitch + gone).rem_euclid(whole));
            let turned = facing(frame.rotation * DVec3::new(along.0, along.1, 0.0), frame.rotation * DVec3::Z);
            // Leaning a little on the belt, so that its ends never lie in one plane with those of the belt's pieces.
            let leans = turned * DQuat::from_rotation_z(0.05);
            let place = Placed::at(within(frame, DVec3::new(at.0, at.1, 0.0))).turned(leans);
            self.put(mark, MARK, place.scaled([there, there, 1.0].into()));
            k += 1.0;
        }
    }

    /// A ram from its `foot` to its `eye`: its barrel, `closed` long, and as much of its rod as is out.
    pub fn ram(&mut self, [foot, eye]: [DVec3; 2], (bore, rod): (f64, f64), closed: f64) {
        let along = (eye - foot).normalize_or(DVec3::X);
        let turned = DQuat::from_rotation_arc(DVec3::X, along);
        self.put(rod_of(closed, 0.6 * bore), IRON, Placed::at(foot + along * (0.5 * closed)).turned(turned));
        let out = (eye - foot).length().max(closed);
        let shank = Placed::at(foot + along * (0.5 * out)).turned(turned);
        self.put(rod_of(1.0, 0.5 * rod), STEEL, shank.scaled([f32_of(out), 1.0, 1.0].into()));
        for end in [foot, eye] {
            self.put(Shape::Sphere { radius: Meters::new(0.62 * rod) }, STEEL, Placed::at(end));
        }
    }

    /// A rope `wide` along `points`.
    pub fn rope(&mut self, points: &[DVec3], wide: f64) {
        for (place, shape) in pieces(points, wide) {
            self.put(shape, crate::line::WIRE, place);
        }
    }
}

/// Whether two cylinders share a throw.
fn shares(a: &Throw, b: &Throw) -> bool {
    (a.along - b.along).abs() < 1e-9 && det::cos(a.turn - b.turn) > 1.0 - 1e-9
}

/// Which side of a bank its bore's wall stands: away from the eye, which looks along `−z`; a leaning bank's, on its outside.
fn back(bank: f64) -> f64 {
    if bank < 0.0 { -1.0 } else { 1.0 }
}

/// The turn that lays a box's x `along` and its z `across`, square to each other.
fn facing(along: DVec3, across: DVec3) -> DQuat {
    let up = across.cross(along).normalize_or(DVec3::Y);
    DQuat::from_mat3(&kn_math::DMat3::from_cols(along, up, across))
}

/// The points of a belt drawn tight round `pulleys`, taken against the clock, back to where it starts.
fn loop_round(pulleys: &[Pulley]) -> Vec<(f64, f64)> {
    let n = pulleys.len();
    let pair = |i: usize| Some((pulleys.get(i % n.max(1))?, pulleys.get((i + 1) % n.max(1))?));
    // Which way each run's outside faces.
    let faces: Vec<f64> = (0..n)
        .filter_map(pair)
        .map(|(a, b)| {
            let (dx, dy) = (b.at.0 - a.at.0, b.at.1 - a.at.1);
            let long = det::hypot(dx, dy).max(1e-9);
            det::atan2(dy, dx) - det::acos(((a.radius - b.radius) / long).clamp(-1.0, 1.0))
        })
        .collect();
    let mut points = Vec::new();
    for (i, p) in pulleys.iter().enumerate() {
        let (Some(&into), Some(&out)) = (faces.get((i + n - 1) % n), faces.get(i)) else { continue };
        let sweep = (out - into).rem_euclid(core::f64::consts::TAU);
        for k in 0..=ROUND {
            let (sin, cos) = det::sin_cos(into + sweep * f64::from(k) / f64::from(ROUND));
            points.push((p.at.0 + p.radius * cos, p.at.1 + p.radius * sin));
        }
    }
    points.extend(points.first().copied());
    points
}

/// How long `path` is.
fn length(path: &[(f64, f64)]) -> f64 {
    path.array_windows().map(|[a, b]| det::hypot(b.0 - a.0, b.1 - a.1)).sum()
}

/// The point `far` along `path`, and which way it goes there.
fn on(path: &[(f64, f64)], far: f64) -> ((f64, f64), (f64, f64)) {
    let mut left = far;
    for [a, b] in path.array_windows() {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let long = det::hypot(dx, dy);
        if long > 0.0 && left <= long {
            let (x, y) = (dx / long, dy / long);
            return ((a.0 + x * left, a.1 + y * left), (x, y));
        }
        left -= long;
    }
    (path.first().copied().unwrap_or_default(), (1.0, 0.0))
}

#[cfg(test)]
mod tests;
