//! The works of a machine as shapes that move (`PLAN.md` §14.2): a crank with its rods and pistons, a camshaft on its belt, a belt
//! or a chain round its pulleys, a shaft, a ram, a rope. A lab gives each its solver's own angle, travel or length, and
//! draws the [`Bit`]s with [`Cast`](crate::Cast). A machine makes the same bits in the same order at every angle, so each keeps its key.
//!
//! What goes too fast to be followed gives way to the shape it sweeps, as [`seen`](crate::beat::seen) has it: a crank its disc, a
//! piston its bore. With the lab's clock slowed it is there again.

mod body;
pub mod farm;
pub mod gears;
pub mod hauler;

pub use body::{Held, across, rod, six};

use kn_engine::engine::Engine;
use kn_engine::spec::{Layout, cylinders};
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
/// How far out the middle of a disc's mark is, of its radius: to a little past its rim, or well inside it.
const OUT: f64 = 0.78;
const INSIDE: f64 = 0.62;
/// How far the crank goes from a cylinder's firing to where its exhaust valve is open the furthest, rad: 250°, half way from its
/// opening 50° before the piston is down to its shutting 10° after it is up.
const LIFTS: f64 = 250.0 / 180.0 * core::f64::consts::PI;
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

impl Crank {
    /// An engine's own, from its specification, drawn no longer and no taller than `most`, and how long that is.
    #[must_use]
    pub fn of(engine: &Engine, most: [f64; 2]) -> (Self, f64) {
        let g = &engine.spec.geometry;
        let set = cylinders(engine.spec.layout, g.cylinders, g.cycle).unwrap_or_default();
        let ends = set.iter().fold((0.0_f64, 0.0_f64), |(a, b), c| (a.min(c.axial), b.max(c.axial)));
        let whole = (ends.1 - ends.0 + 2.0) * g.spacing();
        let [long, tall] = most;
        // A radial's cylinders hang below its crank as far as they stand over it.
        let star = matches!(engine.spec.layout, Layout::Radial(_));
        let high = if star { 0.5 * g.stroke + g.rod + 0.6 * g.bore } else { g.stroke + g.rod + 2.0 * g.bore };
        let k = (long / whole).min(if star { 0.46 * tall } else { tall } / high);
        let throws = set
            .iter()
            .map(|c| Throw { along: c.axial * g.spacing() * k, bank: c.bank, turn: c.throw, fires: c.fire })
            .collect();
        (Self { bore: g.bore * k, stroke: g.stroke * k, rod: g.rod * k, throws }, whole * k)
    }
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
        // Standing out of its ends, so that no face of the two lies in one plane, seen from afar neither.
        self.barred((long, radius, 1.03 * long + 0.06 * radius), OUT, paint, frame, spin);
    }

    /// The same with its bar `bar` long, its middle `far` of the radius out.
    fn barred(&mut self, (long, radius, bar): (f64, f64, f64), far: f64, paint: Paint, frame: &Placed, spin: Spin) {
        let turned = frame.rotation * DQuat::from_rotation_x(spin.angle);
        let whirl = frame.rotation * DVec3::X * spin.rate;
        self.put(rod_of(long, radius), paint, frame.turned(turned).whirling(whirl));
        let (there, _) = self.split(spin.rate);
        let bar = Shape::cuboid(DVec3::new(bar, 0.5 * radius, 0.28 * radius));
        let out = frame.position + turned * (DVec3::Y * (far * radius));
        let at = Placed::at(out).turned(turned).whirling_about(whirl, frame.position);
        self.put(bar, MARK, at.scaled([1.0, there, there].into()));
    }

    /// A flat blade that stands out from `frame`'s x from `near` to `far`, `wide`, turned by `spin` about it: a knife, a fan's or a mixer's. Too fast to follow, it goes and leaves the disc it sweeps.
    pub fn blade(&mut self, (near, far, wide): (f64, f64, f64), paint: Paint, frame: &Placed, spin: Spin) {
        let turned = frame.rotation * DQuat::from_rotation_x(spin.angle);
        let whirl = frame.rotation * DVec3::X * spin.rate;
        let (there, swept) = self.split(spin.rate);
        let out = frame.position + turned * (DVec3::Y * (0.5 * (near + far)));
        let at = Placed::at(out).turned(turned).whirling_about(whirl, frame.position);
        self.put(Shape::cuboid(DVec3::new(0.005, far - near, wide)), paint, at.scaled([1.0, there, there].into()));
        self.put(rod_of(0.004, far), VEIL, frame.scaled([1.0, swept, swept].into()));
    }

    /// An engine's crank, rods, pistons and camshaft, `frame`'s x along the crank and y up, turned by `spin`.
    pub fn engine(&mut self, crank: &Crank, frame: &Placed, spin: Spin) {
        if self.pistons(crank, frame, spin) {
            self.ring((crank.bore, 0.5 * crank.stroke, crank.rod), &crank.throws, frame, spin);
        } else {
            self.cams(crank, frame, spin);
        }
    }

    /// Its crank, rods and pistons alone, as a pump's: whether its cylinders stand in a star.
    pub fn pistons(&mut self, crank: &Crank, frame: &Placed, spin: Spin) -> bool {
        let Crank { bore, stroke, rod, ref throws } = *crank;
        let (r, thick) = (0.5 * stroke, 0.16 * bore);
        let axis = frame.rotation * DVec3::X;
        let (there, swept) = self.split(spin.rate);
        let star =
            throws.iter().filter(|t| (t.along - throws.first().map_or(0.0, |f| f.along)).abs() < 1e-9).count() > 2;
        let mut last = None;
        for t in throws {
            let turned = DQuat::from_rotation_x(spin.angle + t.turn);
            let pin = turned * (DVec3::Y * r);
            // Two banks' rods sit side by side on one throw.
            let aside = if star {
                // A radial's stand one behind the other, a little apart, to be told from each other.
                bore * (0.03 * t.bank - 0.09)
            } else if t.bank.abs() < 1e-9 {
                0.0
            } else {
                0.12 * bore * t.bank.signum()
            };
            if last != Some(t.along.to_bits()) && !throws.iter().take_while(|o| *o != t).any(|o| shares(o, t)) {
                last = Some(t.along.to_bits());
                self.throw((t.along, bore, r, thick), frame, (turned, axis * spin.rate), (there, swept));
            }
            self.piston((bore, r, rod), frame, (t, pin, aside), (there, swept));
        }
        star
    }

    /// A radial's cam ring before its crank, half as fast as it, and each cylinder's pushrod from it.
    fn ring(&mut self, (bore, r, rod): (f64, f64, f64), throws: &[Throw], frame: &Placed, spin: Spin) {
        let front = throws.iter().fold(f64::MAX, |a, t| a.min(t.along)) - 0.75 * bore;
        let radius = 0.9 * r;
        let at = Placed::at(within(frame, DVec3::X * front)).turned(frame.rotation);
        self.shaft((0.14 * bore, radius), STEEL, &at, spin.geared(-0.5));
        for t in throws.iter().filter(|t| t.along - front < bore) {
            // The cam lifts it as its cylinder breathes out, once in two turns.
            let up = 0.5 + 0.5 * det::cos(0.5 * (spin.angle - t.fires - LIFTS));
            let lift = 0.12 * bore * up * up;
            let lean = DQuat::from_rotation_x(t.bank);
            let (from, to) = (1.05 * radius + 0.02 * bore, rod + r);
            let middle = lean * (DVec3::Y * (0.5 * (from + to) + lift)) + DVec3::X * front;
            let bar = Shape::cuboid(DVec3::new(0.05 * bore, to - from, 0.05 * bore));
            self.put(bar, STEEL, Placed::at(within(frame, middle)).turned(frame.rotation * lean));
        }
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
            let (there, swept) = self.split(half.rate);
            for t in throws.iter().filter(|t| t.bank.to_bits() == bank.to_bits()) {
                // Its nose is down on its valve where that is open the furthest.
                let nose = lean * DQuat::from_rotation_x(half.angle - 0.5 * (t.fires + LIFTS) + core::f64::consts::PI);
                let whirl = lean * DVec3::X * half.rate;
                let at = place(t.along) + nose * (DVec3::Y * (0.1 * bore));
                let lobe = Shape::cuboid(DVec3::new(0.2 * bore, 0.24 * bore, 0.15 * bore));
                let placed = Placed::at(at).turned(nose).whirling_about(whirl, place(t.along));
                self.put(lobe, IRON, placed.scaled([1.0, there, there].into()));
                // Too fast to follow, a lobe leaves the disc its nose sweeps: a little of it left would flash from side to side.
                let disc = Placed::at(place(t.along)).turned(lean);
                self.put(rod_of(0.18 * bore, 0.21 * bore), VEIL, disc.scaled([1.0, swept, swept].into()));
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
            // Its bar ends well inside the belt: at the rim it would lie in the face of a piece of belt that cuts the corner there.
            let far = if p.rim.is_some() { OUT } else { INSIDE };
            self.barred((0.72 * wide, p.rim.unwrap_or(p.radius - 0.5 * thick), 1.24 * wide), far, IRON, &face, spin);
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
        // So much wider than the belt that from afar, where both are drawn wider than they are (MS-19), it still is.
        let mark = Shape::cuboid(DVec3::new((0.48 * wide).max(0.01), 1.9 * thick, 1.5 * wide));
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

    /// An electric motor `size` long along `frame`'s x: its rotor in the back half of its stator.
    pub fn electric(&mut self, frame: &Placed, size: f64, spin: Spin) {
        let copper = Paint { rgb: [150, 92, 52], metal: true };
        self.shaft((0.42 * size, 0.17 * size), copper, frame, spin);
        self.shaft((0.8 * size, 0.04 * size), STEEL, frame, spin);
        for k in 0..5 {
            let turn = frame.rotation * DQuat::from_rotation_x(core::f64::consts::PI * (0.5 + 0.25 * f64::from(k)));
            // From over the rotor round behind it to under it.
            let tooth = Shape::cuboid(DVec3::new(0.38 * size, 0.17 * size, 0.1 * size));
            let off = turn * (DVec3::Z * (0.25 * size));
            self.put(tooth, VEIL, Placed::at(frame.position + off).turned(turn));
        }
    }

    /// A ball bearing of `radius` over its balls' centres, its axle along `frame`'s x: the inner ring on its shaft, the balls going
    /// round between the rings as the cage takes them, and the outer ring's back half, standing.
    pub fn bearing(&mut self, frame: &Placed, radius: f64, spin: Spin) {
        const BALLS: u32 = 9;
        let ball = 0.21 * radius;
        self.shaft((2.2 * ball, radius - 0.6 * ball), STEEL, frame, spin);
        // The cage's share of the shaft's speed: `½ (1 − d / D)`.
        let cage = spin.geared(0.5 * (1.0 - ball / radius));
        let whirl = frame.rotation * DVec3::X * cage.rate;
        let (there, swept) = self.split(cage.rate);
        for k in 0..BALLS {
            let turn = DQuat::from_rotation_x(cage.angle + core::f64::consts::TAU * f64::from(k) / f64::from(BALLS));
            let at = within(frame, turn * (DVec3::Y * radius));
            let place = Placed::at(at).turned(frame.rotation * turn).whirling_about(whirl, frame.position);
            let shape = Shape::Sphere { radius: Meters::new(ball) };
            self.put(shape, IRON, place.scaled([there, there, there].into()));
        }
        // What they sweep, where they go too fast to be seen.
        let ring = rod_of(1.2 * ball, radius + 0.8 * ball);
        self.put(ring, VEIL, frame.turned(frame.rotation).scaled([1.0, swept, swept].into()));
        for k in 0..11 {
            let turn = frame.rotation * DQuat::from_rotation_x(core::f64::consts::TAU * f64::from(k) / 11.0);
            let long = 0.61 * radius;
            let segment = Shape::cuboid(DVec3::new(2.4 * ball, 0.5 * ball, long * (1.0 + ball / radius)));
            let off = turn * (DVec3::Y * (radius + 1.3 * ball));
            self.put(segment, IRON, Placed::at(frame.position + off).turned(turn));
        }
    }

    /// A disc brake, its axle along `frame`'s x: the disc `(radius, thick)` with its hub, and a caliper over its top whose two pads `gap`
    /// off its faces.
    pub fn brake(&mut self, frame: &Placed, (radius, thick): (f64, f64), paint: Paint, spin: Spin) {
        self.shaft((thick, radius), paint, frame, spin);
        self.shaft((4.0 * thick, 0.42 * radius), IRON, frame, spin);
        let pad = Shape::cuboid(DVec3::new(0.5 * thick, 0.36 * radius, 0.7 * radius));
        for side in [-1.0, 1.0] {
            let at = DVec3::new(side * 0.8 * thick, 0.78 * radius, 0.0);
            self.put(pad, RUBBER, Placed::at(within(frame, at)).turned(frame.rotation));
        }
        let bridge = Shape::cuboid(DVec3::new(4.5 * thick, 0.16 * radius, 0.5 * radius));
        let over = within(frame, DVec3::Y * (1.12 * radius));
        self.put(bridge, STEEL, Placed::at(over).turned(frame.rotation));
    }

    /// A drum brake, its axle along `frame`'s x and open towards it: the drum's back and its rim turning round two shoes that stand.
    pub fn drum(&mut self, frame: &Placed, (radius, wide): (f64, f64), spin: Spin) {
        const STAVES: u32 = 16;
        let back = Placed::at(within(frame, DVec3::X * (-0.5 * wide))).turned(frame.rotation);
        self.shaft((0.12 * wide, radius), IRON, &back, spin);
        let whirl = frame.rotation * DVec3::X * spin.rate;
        let step = core::f64::consts::TAU / f64::from(STAVES);
        // Neighbours lie over each other at the inside, so every other one is narrower: their sides never lie in one plane.
        let [stave, narrow] =
            [0.9, 0.84].map(|w| Shape::cuboid(DVec3::new(w * wide, 0.1 * radius, 1.07 * radius * step)));
        for k in 0..STAVES {
            let stave = if k % 2 == 0 { stave } else { narrow };
            let turn = frame.rotation * DQuat::from_rotation_x(spin.angle + step * f64::from(k));
            let at = frame.position + turn * (DVec3::Y * radius);
            // Every fourth is marked, so that one sees it go round.
            let paint = if k % 4 == 0 { STEEL } else { IRON };
            self.put(stave, paint, Placed::at(at).turned(turn).whirling_about(whirl, frame.position));
        }
        for k in 0..6 {
            let side = if k < 3 { 0.0 } else { core::f64::consts::PI };
            let angle = side + 0.65 * (f64::from(k % 3) - 1.0) + core::f64::consts::FRAC_PI_2;
            let turn = frame.rotation * DQuat::from_rotation_x(angle);
            let shoe = Shape::cuboid(DVec3::new(0.7 * wide, 0.16 * radius, 0.55 * radius));
            self.put(shoe, RUBBER, Placed::at(frame.position + turn * (DVec3::Y * (0.8 * radius))).turned(turn));
        }
    }

    /// A wheel of `count` blades, its axle along `frame`'s x: its hub, `wide` long, the blades from there out to `tip`, set at an angle, and in their place the disc they
    /// sweep once they pass too fast to be told apart.
    pub fn bladed(&mut self, frame: &Placed, (hub, tip, wide): (f64, f64, f64), count: u32, paint: Paint, spin: Spin) {
        /// How far a blade is set out of its axle's line, rad.
        const SET: f64 = 0.6;
        self.shaft((wide, hub), IRON, frame, spin);
        let whirl = frame.rotation * DVec3::X * spin.rate;
        let step = core::f64::consts::TAU / f64::from(count.max(1));
        // They look the same again after one step round: a bar does after half a turn.
        let (there, swept) = self.split(spin.rate * core::f64::consts::PI / step);
        let blade = Shape::cuboid(DVec3::new(0.95 * wide, tip - 0.8 * hub, 0.12 * wide));
        for k in 0..count {
            let turn = frame.rotation * DQuat::from_rotation_x(spin.angle + step * f64::from(k));
            let at = frame.position + turn * (DVec3::Y * (0.5 * (tip + 0.8 * hub)));
            let place = Placed::at(at).turned(turn * DQuat::from_rotation_y(SET)).whirling_about(whirl, frame.position);
            self.put(blade, paint, place.scaled([there, 1.0, there].into()));
        }
        let disc = frame.turned(frame.rotation).scaled([1.0, swept, swept].into());
        self.put(rod_of(0.5 * wide, 0.99 * tip), paint, disc);
    }

    /// The half behind of a round casing along `frame`'s x, `long` and of `radius` inside: what turns in it is seen from before it.
    pub fn half_case(&mut self, frame: &Placed, (long, radius): (f64, f64), paint: Paint) {
        const STAVES: u32 = 7;
        let step = core::f64::consts::PI / f64::from(STAVES);
        let thick = 0.06 * radius;
        let stave = Shape::cuboid(DVec3::new(long, thick, 0.98 * (radius + thick) * step));
        for k in 0..STAVES {
            let turn = frame.rotation * DQuat::from_rotation_x(-step * (0.5 + f64::from(k)));
            let at = frame.position + turn * (DVec3::Y * (radius + 0.5 * thick));
            self.put(stave, paint, Placed::at(at).turned(turn));
        }
    }

    /// A ram from its `foot` to its `eye`: its barrel, `closed` long, and as much of its rod as is out.
    pub fn ram(&mut self, [foot, eye]: [DVec3; 2], (bore, rod): (f64, f64), closed: f64) {
        let along = (eye - foot).normalize_or(DVec3::X);
        let turned = DQuat::from_rotation_arc(DVec3::X, along);
        self.put(rod_of(closed, 0.6 * bore), IRON, Placed::at(foot + along * (0.5 * closed)).turned(turned));
        let out = (eye - foot).length().max(closed);
        // Its near end is in the barrel, not in one plane with the barrel's own.
        let within = 0.1 * closed;
        let shank = Placed::at(foot + along * (0.5 * (out + within))).turned(turned);
        self.put(rod_of(1.0, 0.5 * rod), STEEL, shank.scaled([f32_of(out - within), 1.0, 1.0].into()));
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
