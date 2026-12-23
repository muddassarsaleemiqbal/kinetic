//! The trees that are felled as it is done in the weather lab's wood (`world-buildings-vegetation.md` §2.4), beside the logs: three spruces, sawn from the back.
//!
//! The first leans a little back: its cut closes on the bar, and wedges lift it over blow by blow. The second leans 9° forward and is sawn with no notch: it splits up
//! its grain and throws its butt back over its stump. The third leans as far, is notched, and is cut from behind its hinge with a strap left at its back until last: it goes over whole.
//! Nobody is drawn at the saws yet.

use kn_couple_tree::{Feller, Work};
use kn_math::DVec3;
use kn_physics::{Pose, Shape, World};
use kn_tree::{Saw, Species, Wedge};
use kn_units::{Joules, Meters};

use super::logs::{Bit, Held, Kind, MANY, STARTS, STUCK};
use super::woods::Stands;

/// The trees: how wide at breast height and tall, m, where they stand across the ground and where along it, m.
pub(super) const SPECIES: Species = Species::Spruce;
pub(super) const SIZE: [f64; 2] = [0.26, 15.0];
pub(super) const ACROSS: f64 = 44.0;
pub(super) const ALONG: [f64; 3] = [66.0, 72.0, 78.0];
/// How far each leans the way it is to go, degrees, its notch over its thickness, and the strap left at its back.
pub(super) const LEANS: [f64; 3] = [-0.6, 9.0, 9.0];
const NOTCH: [f64; 3] = [0.2, 0.0, 0.25];
const STRAP: [f64; 3] = [0.0, 0.0, 0.1];
/// How high they are cut, and the hinge a sawyer leaves, over the stem's thickness.
const HIGH: Meters = Meters::new(0.4);
const HINGE: f64 = 0.1;
/// A blow on a wedge: a 1.5 kg sledge at 7 m/s (an estimate), one each 1.2 s.
const BLOW: Joules = Joules::new(37.0);
const EACH: f64 = 1.2;
/// The notch's height over its depth, a wedge's length and width, m, and how far a drawn face stands off the bark.
const OPENS: f64 = 1.2;
const WEDGE: [f64; 2] = [0.11, 0.05];
const OFF: f64 = 0.01;

/// A tree of the three.
#[derive(Clone, Debug)]
struct One {
    feller: Feller,
    /// How often its wedge was struck, and when next, s.
    blows: u32,
    next: f64,
    /// How far its saw's chain has run, m.
    ran: f64,
}

/// The three.
#[derive(Clone, Debug)]
pub(super) struct Fells {
    ones: Vec<One>,
    /// Where they begin among the wood's trees.
    from: usize,
}

impl Fells {
    /// The trees of `stands` from `from` on, notched.
    pub(super) fn new(stands: &[Stands], from: usize) -> Option<Self> {
        let cuts = NOTCH.into_iter().zip(STRAP);
        let one = |(stands, (notch, strap)): (&Stands, (f64, f64))| {
            let thick = stands.tree.planted.stem.width(HIGH);
            let feller = Feller::new(&stands.tree, HIGH, -DVec3::Z, [thick * notch, thick * strap])?;
            Some(One { feller, blows: 0, next: 0.0, ran: 0.0 })
        };
        let ones = stands.iter().skip(from).zip(cuts).map(one).collect::<Option<_>>()?;
        Some(Self { ones, from })
    }

    /// Before a step of the world, `clock` s from the start.
    pub(super) fn before(&mut self, world: &mut World, stands: &mut [Stands], clock: f64) {
        if clock < STARTS {
            return;
        }
        let (saw, dt) = (Saw::FORESTER, world.settings().step.value());
        for (one, stands) in self.ones.iter_mut().zip(stands.iter_mut().skip(self.from)) {
            if stands.went.is_some() {
                continue;
            }
            let cut = &one.feller.felling;
            let (thick, left) = (cut.kerf.thick, cut.kerf.left());
            let gripped = one.feller.met.grip / saw.stalls();
            let thin = left <= thick * HINGE && cut.kerf.under > Meters::ZERO;
            let work = if (gripped > STUCK || thin && cut.strap <= Meters::ZERO) && clock >= one.next {
                one.next = clock + EACH;
                one.blows += 1;
                Work::Strikes(&Wedge::FORESTER, BLOW)
            } else if !thin {
                one.ran += saw.speed.value() * (1.0 - gripped).clamp(0.0, 1.0) * dt;
                Work::Saws(&saw)
            } else if cut.strap > Meters::ZERO {
                Work::Releases
            } else {
                Work::Rests
            };
            if let Some(how) = one.feller.before(world, &mut stands.tree, work) {
                stands.went = Some((how, clock));
            }
        }
    }

    /// How tree `n` of the wood gets on while it stands; none where it is not of the three.
    pub(super) fn told(&self, n: usize) -> Option<String> {
        let one = self.ones.get(n.checked_sub(self.from)?)?;
        let cut = &one.feller.felling;
        let left = cut.kerf.left().value() * 100.0;
        let lean = cut.lean.value().to_degrees();
        let way = if lean < 0.0 { "back" } else { "forward" };
        let more = match one.blows {
            0 => String::new(),
            n => format!(", {n} blows on its wedge"),
        };
        Some(format!("sawn from the back, leans {:.1}° {way}, {left:.0} cm of hinge{more}", lean.abs()))
    }

    /// What is seen of their saws, notches and wedges.
    pub(super) fn seen(&self, stands: &[Stands], out: &mut Vec<Bit>) {
        for (n, (one, stands)) in self.ones.iter().zip(stands.iter().skip(self.from)).enumerate() {
            let (cut, way) = (&one.feller.felling, one.feller.way);
            let stem = &stands.tree.planted.stem;
            let at = stands.tree.planted.foot + DVec3::Y * cut.up.value();
            let across = DVec3::Y.cross(way);
            // As thick as its lowest length is drawn.
            let half = 0.5 * stem.width(stem.height * 0.125).value();
            let scale = 2.0 * half / cut.kerf.thick.value();
            let down = stands.went.is_some();
            let first = (n + 3) * MANY;
            let edge = half - cut.kerf.over.value() * scale;
            let axes = [DVec3::Y, -way, across];
            Held { at, axes, half, edge, over: 1.0, clear: down, ran: one.ran }.draws(first, out);
            let turn = kn_math::DQuat::from_mat3(&kn_math::DMat3::from_cols(way, DVec3::Y, -across));
            let mut block = |kind, size: DVec3, out_by: f64, up: f64| {
                let pose = Pose::new(at + way * out_by + DVec3::Y * up, turn);
                out.push(Bit { kind, number: first, shape: Shape::cuboid(DVec3::ONE), size, pose });
            };
            let notch = cut.kerf.under.value() * scale;
            if notch > 0.0 && !down {
                let wide = 2.0 * libm::sqrt((half * half - (half - notch) * (half - notch)).max(0.0));
                let size = DVec3::new(notch + OFF, OPENS * notch, wide);
                block(Kind::Notch, size, half + OFF - 0.5 * size.x, 0.5 * size.y);
            }
            if one.blows > 0 {
                let thick = Wedge::FORESTER.head.value();
                let out_by = half - cut.driven.value() + 0.5 * WEDGE[0];
                block(Kind::Wedge, DVec3::new(WEDGE[0], thick, WEDGE[1]), -out_by, 0.5 * thick + 0.002);
            }
        }
    }
}
