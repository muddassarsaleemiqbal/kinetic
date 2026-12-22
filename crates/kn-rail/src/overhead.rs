//! An overhead line for electric trains (`docs/catalogue/world.md`, `overhead_line`'s rail contact line; decisions §870): a contact wire hung by droppers from a
//! messenger wire, both under tension, and what a pantograph's push does to them.
//!
//! - **Both wires are strings with some stiffness,** `ρ ẅ = T w″ − E I w⁗`, in half-metre pieces, written as what they move by from where they hang still. Waves run
//!   along the contact wire at `√(T/ρ)`, 122 m/s here. A train nearing that rides on its own wave, which is why a line's speed is held to 0.7 of it (EN 50119).
//! - **A dropper is a thin wire.** It carries the contact wire's weight and goes slack when a pantograph lifts more than that off it; it never pushes.
//! - **It is stiff at its masts and soft between.** The messenger is held there; the contact wire has only its steady arm.
//!
//! Its spans close on themselves, so a train can run on it for ever; a little damping takes its own waves out before it meets them.

use kn_units::{Meters, Newtons, Seconds};

/// A node each half metre.
const DX: f64 = 0.5;
/// The longest piece of time that it stays steady at, s.
const PIECE: f64 = 1.05e-3;
const G: f64 = 9.806_65;

/// A wire: its tension, its mass, kg/m, and its bending stiffness, N·m².
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wire {
    /// What it is pulled with.
    pub tension: Newtons,
    /// Its mass, kg/m.
    pub mass: f64,
    /// Its bending stiffness, N·m².
    pub bending: f64,
}

/// How a line is made.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OverheadSpec {
    /// From mast to mast, m, a whole number of metres, and how many there are.
    pub span: f64,
    /// How many spans there are.
    pub spans: u16,
    /// Its contact wire and its messenger.
    pub contact: Wire,
    /// Its messenger wire.
    pub messenger: Wire,
    /// Where its droppers hang from a mast on, m, and each one's stiffness, N/m.
    pub droppers: Vec<f64>,
    /// Each dropper's stiffness, N/m.
    pub dropper: f64,
    /// The steady arm at each mast: its stiffness, N/m, and what of its mass goes with the wire, kg. The messenger is held there.
    pub arm: (f64, f64),
    /// How the wires' strands and clamps rub, as a time by which their pull follows their bend, s.
    pub rubs: f64,
    /// Its waves' decay, 1/s.
    pub decay: f64,
}

impl OverheadSpec {
    /// The line of EN 50318's reference model as Zdziebko and Uhl's group gives it (*Eksploatacja i Niezawodność* 24, 2022): 60 m spans, 16 kN on 1.07 kg/m of contact
    /// wire and 20 kN on 1.35 kg/m of messenger, nine droppers; closed on itself. Its droppers are softer than the 10⁵ N/m there for the pieces of time taken here, and
    /// its arms' mass and its rubbing are estimates.
    #[must_use]
    pub fn reference(spans: u16) -> Self {
        Self {
            span: 60.0,
            spans,
            contact: Wire { tension: Newtons::new(16e3), mass: 1.07, bending: 131.7 },
            messenger: Wire { tension: Newtons::new(20e3), mass: 1.35, bending: 195.0 },
            droppers: vec![5.0, 10.5, 17.0, 23.5, 30.0, 36.5, 43.0, 49.5, 55.0],
            dropper: 6e4,
            arm: (213.0, 0.4),
            rubs: 3e-4,
            decay: 0.0,
        }
    }
}

/// What a node of the two wires has besides its neighbours.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Node {
    /// The contact wire's lift and speed, and the messenger's.
    contact: (f64, f64),
    messenger: (f64, f64),
    /// What its dropper carries at rest, N; none, nothing.
    hangs: f64,
    mast: bool,
}

/// A line.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Overhead {
    /// How it is made.
    pub spec: OverheadSpec,
    nodes: Vec<Node>,
}

/// The weights of a point's four nearest nodes, `f` of the way from the second to the third.
fn weights(f: f64) -> [f64; 4] {
    let g = 1.0 - f;
    [-0.5 * f * g * g, 1.0 + f * f * (1.5 * f - 2.5), 1.0 + g * g * (1.5 * g - 2.5), -0.5 * g * f * f]
}

impl Overhead {
    /// It hanging still.
    #[must_use]
    pub fn new(spec: OverheadSpec) -> Self {
        let mut nodes = Vec::new();
        for _ in 0..spec.spans {
            let mut at = 0.0;
            while at < spec.span - 0.5 * DX {
                nodes.push(Node { mast: at < 0.5 * DX, ..Node::default() });
                at += DX;
            }
        }
        let n = spec.droppers.len();
        // Each dropper holds the contact wire half of the way to its neighbours.
        let next = |k: usize| spec.droppers.get(k).copied();
        for (k, at) in spec.droppers.iter().copied().enumerate() {
            let before = k.checked_sub(1).and_then(next).unwrap_or(0.0);
            let after = if k + 1 < n { next(k + 1).unwrap_or(spec.span) } else { spec.span };
            let share = 0.5 * (after - before) + if k == 0 { 0.5 * at } else { 0.0 };
            let share = share + if k + 1 == n { 0.5 * (spec.span - at) } else { 0.0 };
            for s in 0..spec.spans {
                let x = f64::from(s) * spec.span + at;
                if let Some(node) =
                    nodes.iter_mut().zip(0_u32..).find(|(_, i)| (f64::from(*i) * DX - x).abs() < 0.5 * DX - 1e-9)
                {
                    node.0.hangs = spec.contact.mass * G * share;
                }
            }
        }
        Self { spec, nodes }
    }

    /// Its length round.
    #[must_use]
    pub fn length(&self) -> Meters {
        Meters::new(self.spec.span * f64::from(self.spec.spans))
    }

    /// The speed that waves run along its contact wire at, m/s.
    #[must_use]
    pub fn wave_speed(&self) -> f64 {
        libm::sqrt(self.spec.contact.tension.value() / self.spec.contact.mass)
    }

    /// The four nodes round `at` and their weights.
    fn round(&self, at: f64) -> impl Iterator<Item = (usize, f64)> + use<> {
        let n = self.nodes.len().max(1);
        let along = libm::fmod(at / DX, self.length().value() / DX);
        let whole = libm::floor(along);
        let mut first = 0_usize;
        // The node below, without a cast.
        for bit in (0..20).rev() {
            let with = first | (1 << bit);
            if f64::from(u32::try_from(with).unwrap_or(u32::MAX)) <= whole {
                first = with;
            }
        }
        weights(along - whole).into_iter().zip(0..).map(move |(w, k): (f64, usize)| ((first + n + k - 1) % n, w))
    }

    /// How far its contact wire is lifted at `at`.
    #[must_use]
    pub fn lift(&self, at: Meters) -> Meters {
        Meters::new(self.round(at.value()).filter_map(|(i, w)| Some(w * self.nodes.get(i)?.contact.0)).sum())
    }

    /// How far its contact wire is lifted at the mast `k`.
    #[must_use]
    pub fn uplift(&self, k: u16) -> Meters {
        self.lift(Meters::new(f64::from(k) * self.spec.span))
    }

    /// The contact wire's lift at every second metre of the span `k`.
    pub fn shape(&self, k: u16) -> impl Iterator<Item = Meters> + '_ {
        let from = f64::from(k) * self.spec.span;
        (0_u16..)
            .map(|i| 2.0 * f64::from(i))
            .take_while(|x| *x < self.spec.span)
            .map(move |x| self.lift(Meters::new(from + x)))
    }

    /// The pieces that `dt` is taken in, and each one's length.
    #[must_use]
    pub fn pieces(dt: Seconds) -> (u32, Seconds) {
        let mut n = 1_u32;
        while dt.value() / f64::from(n) > PIECE {
            n += 1;
        }
        (n, Seconds::new(dt.value() / f64::from(n)))
    }

    /// Goes on by a piece `dt` of at most a millisecond with the `pushes` of whatever stands under it, each at its place.
    pub fn step(&mut self, pushes: &[(Meters, Newtons)], dt: Seconds) {
        let h = dt.value();
        let n = self.nodes.len();
        if n < 8 {
            return;
        }
        let speeds: Vec<(f64, f64)> = (0..n).map(|i| self.pulls(i)).collect();
        let keeps = 1.0 - h * self.spec.decay;
        for (node, (contact, messenger)) in self.nodes.iter_mut().zip(speeds) {
            node.contact.1 = keeps * node.contact.1 + h * contact;
            node.messenger.1 = if node.mast { 0.0 } else { keeps * node.messenger.1 + h * messenger };
        }
        for (at, push) in pushes {
            let mass = self.spec.contact.mass * DX;
            for (i, w) in self.round(at.value()) {
                if let Some(node) = self.nodes.get_mut(i) {
                    node.contact.1 += h * w * push.value() / mass;
                }
            }
        }
        for node in &mut self.nodes {
            node.contact.0 += h * node.contact.1;
            node.messenger.0 += h * node.messenger.1;
        }
    }

    /// What its neighbours, its dropper and its arm speed the two wires up by at the node `i`, m/s².
    fn pulls(&self, i: usize) -> (f64, f64) {
        let n = self.nodes.len();
        let near = |k: usize| self.nodes.get((i + n + k - 2) % n).copied().unwrap_or_default();
        let five = [near(0), near(1), near(2), near(3), near(4)];
        let wire = |w: Wire, y: [(f64, f64); 5]| {
            // Its pull on its bend, and on how fast it bends.
            let [_, p, q, r, _] = y.map(|(at, speed)| at + self.spec.rubs * speed);
            let [a, b, c, d, e] = y.map(|(at, _)| at);
            let bends = (p - 2.0 * q + r) / (DX * DX);
            let stiff = (a - 4.0 * b + 6.0 * c - 4.0 * d + e) / (DX * DX * DX * DX);
            (w.tension.value() * bends - w.bending * stiff) / w.mass
        };
        let here = near(2);
        let (contact, messenger) = (self.spec.contact, self.spec.messenger);
        // Its dropper: what it carries over what it carried hanging still, never less than none of it.
        let slack = if here.hangs > 0.0 {
            (self.spec.dropper * (here.messenger.0 - here.contact.0)).max(-here.hangs)
        } else {
            0.0
        };
        let (arm, rides) = if here.mast { (self.spec.arm.0 * here.contact.0, self.spec.arm.1) } else { (0.0, 0.0) };
        let holds = contact.mass * DX;
        (
            (wire(contact, five.map(|p| p.contact)) * holds + slack - arm) / (holds + rides),
            wire(messenger, five.map(|p| p.messenger)) - slack / (messenger.mass * DX),
        )
    }
}
