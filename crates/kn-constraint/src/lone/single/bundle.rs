//! Eight contacts of up to `N` points in single precision: their rows, made once a step, and the passes over them.
//!
//! Every number is relative. Arms run from the bodies' centres, a gap and an anchor's error are the step's start's, and what each substep adds to them is read
//! from how far the two bodies have moved and turned since (`body.rs`): the places in the world, which need 64 bits, are subtracted before
//! anything is rounded. The rows act in the contact's frame: `x` along its normal, from a to b, `y` and `z` along its two tangents.

use kn_body::Pose;
use kn_contact::ContactPoint;
use kn_math::{DMat3, DVec3};

use super::body::{Body, Columns, Free, Which, read, write};
use super::eight::{Eight, LANES, Sym8, Vec8, above, at_least, inverse, near, select};
use super::number;
use crate::lone::STILL;
use crate::lone::bundle::Head;
use crate::lone::state::{BodyMass, BodyState};
use crate::solve::{MAX_PUSH, Soft};

/// The farthest a sticking point's anchors are taken to stand apart along a tangent, m: where the world lets them go (`kn-physics`,
/// `world/anchors.rs`, `DETACH`). One that slides within the step would else be drawn back over all it slid.
const APART: f32 = 1e-3;
/// A gap no body closes in a step, m: a lane's points beyond its own.
const FAR: f32 = 1e9;
/// Below this share of what they would be apart, two friction rows are one direction and what is left of the other is rounding.
const ONE_WAY: f32 = 1e-5;

/// A point's normal row.
#[derive(Clone, Copy, Debug, Default)]
struct Normal {
    /// The gap at the step's start, m, and the row's effective mass.
    gap: Eight,
    mass: Eight,
    push: Eight,
}

/// A point's two friction rows: the inverse of their block, one over its larger eigenvalue, and the anchors' error at the step's start.
#[derive(Clone, Copy, Debug, Default)]
struct Friction {
    yy: Eight,
    yz: Eight,
    zz: Eight,
    least: Eight,
    error: [Eight; 2],
    /// Set where the point has anchors.
    held: Eight,
    grip: [Eight; 2],
}

/// What a step's substeps gave a point: the last one's push, the one's before it, and the last one's friction; and all of them together.
pub(super) struct Given {
    pub(super) push: f64,
    pub(super) before: f64,
    pub(super) grip: [f64; 2],
    pub(super) all: [f64; 3],
}

/// Eight contacts, in the order the passes read them.
#[derive(Clone, Copy, Debug)]
pub(super) struct Bundle<const N: usize> {
    /// Each side's body, 0 for one that never moves.
    a: [u32; LANES],
    b: [u32; LANES],
    /// Each lane's constraint in the step's list ([`STILL`] for an empty lane).
    pub(super) heads: [u32; LANES],
    inv_mass: [Eight; 2],
    inv_inertia: [Sym8; 2],
    n: Vec8,
    t: [Vec8; 2],
    friction: Eight,
    /// How far each side's centre of curvature is inside its surface along the normal (none for a flat side): the contact of a round side
    /// moves with that centre, which no turn swings round the contact.
    round: [Eight; 2],
    /// What the free fall within a substep adds to b's displacement beyond a's, a speed: `½ g h` between a body and the ground.
    lag: Vec8,
    /// From a's arm to b's: both sides' rows act at one place (`kn_contact::shared_point`), so it is the same for every point.
    ab: Vec8,
    arms: [Vec8; N],
    normals: [Normal; N],
    frictions: [Friction; N],
    /// What only the substeps' ends read: each point's push in the substep before, and what it gave in the substeps before this and by the stop at the step's end.
    was: [Eight; N],
    sum: [Vec8; N],
}

/// The step's constants the passes read.
#[derive(Clone, Copy, Debug)]
pub(super) struct Pass {
    rate: Eight,
    bias: Eight,
    mass: Eight,
    keep: Eight,
}

impl Pass {
    pub(super) fn new(h: f64, soft: Soft) -> Self {
        let all = |x: f64| Eight::splat(near(x));
        Self {
            rate: all(1.0 / h),
            bias: all(soft.bias_rate),
            mass: all(soft.mass_scale),
            keep: all(soft.impulse_scale),
        }
    }
}

/// What the rows are made from.
#[derive(Clone, Copy)]
pub(super) struct Step<'a> {
    pub(super) heads: &'a [Head],
    /// Each packed body's place among the heaps' bodies, one more ([`super::Single`]), and those bodies, with their free motion.
    pub(super) place: &'a [u32],
    pub(super) sides: &'a [(&'a BodyMass, &'a BodyState)],
    pub(super) free: &'a [Free],
    pub(super) points: &'a [ContactPoint],
    /// A substep, and what the impulses the points keep are scaled by for one of its length, but for a blow's share ([`super::Single::keep`]).
    pub(super) h: f64,
    pub(super) kept: f64,
}

/// One side of a contact as the step begins.
struct Side {
    /// Its number among the bodies, 0 for what never moves.
    number: u32,
    pose: Pose,
    inv_mass: f64,
    inv_inertia: DMat3,
    lag: DVec3,
}

impl Step<'_> {
    fn side(&self, packed: u32, still: Pose) -> Side {
        let place = number(packed).and_then(|i| self.place.get(i)).copied().unwrap_or(0);
        let found = usize::try_from(place).ok().and_then(|i| i.checked_sub(1));
        let found = found.and_then(|i| Some((self.sides.get(i)?.0, self.free.get(i)?)));
        found.map_or(
            Side { number: 0, pose: still, inv_mass: 0.0, inv_inertia: DMat3::ZERO, lag: DVec3::ZERO },
            |(m, f)| Side {
                number: place,
                pose: m.start(),
                inv_mass: m.inv_mass(),
                inv_inertia: m.inv_inertia(),
                lag: f.lag(),
            },
        )
    }
}

/// A contact's numbers for one lane, in 64 bits.
struct Lane<const N: usize> {
    ids: [u32; 2],
    frame: DMat3,
    inv_mass: [f64; 2],
    inv_inertia: [DMat3; 2],
    lag: DVec3,
    friction: f64,
    round: [f64; 2],
    ab: DVec3,
    points: [Spot; N],
}

/// A point's.
#[derive(Clone, Copy)]
struct Spot {
    arm: DVec3,
    gap: f32,
    error: DVec3,
    held: bool,
    impulse: DVec3,
    /// The share of it that is a load and not a blow's ([`ContactPoint::blow`]).
    steady: f64,
    on: bool,
}

const NOWHERE: Spot =
    Spot { arm: DVec3::ZERO, gap: FAR, error: DVec3::ZERO, held: false, impulse: DVec3::ZERO, steady: 0.0, on: false };

impl<const N: usize> Lane<N> {
    const EMPTY: Self = Self {
        ids: [0; 2],
        frame: DMat3::IDENTITY,
        inv_mass: [0.0; 2],
        inv_inertia: [DMat3::ZERO; 2],
        lag: DVec3::ZERO,
        friction: 0.0,
        round: [0.0; 2],
        ab: DVec3::ZERO,
        points: [NOWHERE; N],
    };

    fn new(head: &Head, step: &Step<'_>) -> Self {
        let (a, b) = (step.side(head.a, head.still), step.side(head.b, head.still));
        let [t1, t2] = kn_contact::tangents(head.n);
        let frame = DMat3::from_cols(head.n, t1, t2);
        let into = frame.transpose();
        let between = b.pose.position - a.pose.position;
        let found = step.points.get(head.first..head.first + head.count).unwrap_or(&[]);
        let mut lane = Self {
            ids: [a.number, b.number],
            frame,
            inv_mass: [a.inv_mass, b.inv_mass],
            inv_inertia: [&a, &b].map(|s| into * s.inv_inertia * frame),
            lag: into * (b.lag - a.lag) / step.h,
            friction: head.friction,
            round: found.first().map_or([0.0; 2], |p| p.round),
            ..Self::EMPTY
        };
        for (k, (spot, p)) in lane.points.iter_mut().zip(found).enumerate() {
            let (ra, rb) = p.arms(a.pose.rotation, b.pose.rotation);
            // The two bodies' centres are far from the origin; what is between them is not.
            let apart = between + rb - ra;
            let gap = apart.dot(head.n);
            let flat = p.round == [0.0; 2];
            let share = kn_contact::shared_point(p.round);
            let to = if flat { head.n * gap } else { apart };
            let (arm, other) = (ra + to * share, rb - to * (1.0 - share));
            if k == 0 {
                lane.ab = into * (other - arm);
            }
            let held = p.anchored && flat;
            let error = if held {
                let [sa, sb] = p.stick;
                into * (between + b.pose.rotation * sb - a.pose.rotation * sa)
            } else {
                DVec3::ZERO
            };
            let [t1, t2] = p.lambda_t;
            let kept = step.kept + (1.0 - step.kept) * p.blow;
            let steady = if kept > 0.0 { step.kept * (1.0 - p.blow) / kept } else { 0.0 };
            let impulse = DVec3::new(p.lambda_n, t1, t2) * kept;
            *spot = Spot { arm: into * arm, gap: near(gap), error, held, impulse, steady, on: true };
        }
        lane
    }
}

impl<const N: usize> Bundle<N> {
    pub(super) const EMPTY: Self = Self {
        a: [0; LANES],
        b: [0; LANES],
        heads: [STILL; LANES],
        inv_mass: [Eight::ZERO; 2],
        inv_inertia: [Sym8::ZERO; 2],
        n: Vec8::ZERO,
        t: [Vec8::ZERO; 2],
        friction: Eight::ZERO,
        round: [Eight::ZERO; 2],
        lag: Vec8::ZERO,
        ab: Vec8::ZERO,
        arms: [Vec8::ZERO; N],
        normals: [Normal { gap: Eight::ZERO, mass: Eight::ZERO, push: Eight::ZERO }; N],
        frictions: [Friction {
            yy: Eight::ZERO,
            yz: Eight::ZERO,
            zz: Eight::ZERO,
            least: Eight::ZERO,
            error: [Eight::ZERO; 2],
            held: Eight::ZERO,
            grip: [Eight::ZERO; 2],
        }; N],
        was: [Eight::ZERO; N],
        sum: [Vec8::ZERO; N],
    };

    /// Makes the rows of the lanes' constraints (`heads`) as the step begins, and takes up the impulses their points kept.
    pub(super) fn prepare(&mut self, step: &Step<'_>) {
        let lanes: [Lane<N>; LANES] = self.heads.map(|i| {
            let head = usize::try_from(i).ok().and_then(|i| step.heads.get(i));
            head.map_or(Lane::EMPTY, |h| Lane::new(h, step))
        });
        let each = lanes.each_ref();
        let [id_a, id_b] = [0, 1].map(|s: usize| each.map(|l| l.ids.get(s).copied().unwrap_or(0)));
        (self.a, self.b) = (id_a, id_b);
        let number = |f: &dyn Fn(&Lane<N>) -> f64| Eight::new(each.map(|l| near(f(l))));
        self.inv_mass = [number(&|l| l.inv_mass[0]), number(&|l| l.inv_mass[1])];
        self.round = [number(&|l| l.round[0]), number(&|l| l.round[1])];
        self.friction = number(&|l| l.friction);
        self.inv_inertia = [Sym8::new(each.map(|l| l.inv_inertia[0])), Sym8::new(each.map(|l| l.inv_inertia[1]))];
        self.n = Vec8::new(each.map(|l| l.frame.x_axis));
        self.t = [Vec8::new(each.map(|l| l.frame.y_axis)), Vec8::new(each.map(|l| l.frame.z_axis))];
        self.lag = Vec8::new(each.map(|l| l.lag));
        self.ab = Vec8::new(each.map(|l| l.ab));
        let points = self.arms.iter_mut().zip(&mut self.normals).zip(&mut self.frictions).zip(&mut self.was);
        for (k, (((arm, normal), friction), was)) in points.enumerate() {
            let spots = each.map(|l| l.points.get(k).copied().unwrap_or(NOWHERE));
            *arm = Vec8::new(spots.map(|s| s.arm));
            let on = above(Eight::new(spots.map(|s| f32::from(u8::from(s.on)))), Eight::ZERO);
            let held = above(Eight::new(spots.map(|s| f32::from(u8::from(s.held)))), Eight::ZERO);
            let impulse = Vec8::new(spots.map(|s| s.impulse));
            *was = impulse.x * Eight::new(spots.map(|s| near(s.steady)));
            let error = Vec8::new(spots.map(|s| s.error));
            let masses = Masses::new(*arm, *arm + self.ab, self.inv_mass, &self.inv_inertia);
            let live = |x: Eight| select(on, x, Eight::ZERO);
            *normal = Normal { gap: Eight::new(spots.map(|s| s.gap)), mass: live(masses.normal), push: impulse.x };
            *friction = Friction {
                yy: live(masses.yy),
                yz: live(masses.yz),
                zz: live(masses.zz),
                least: live(masses.least),
                error: [error.y, error.z],
                held,
                grip: [impulse.y, impulse.z],
            };
        }
    }

    /// What the substeps gave lane `lane`'s point `k`.
    pub(super) fn given(&self, lane: usize, k: usize) -> Option<Given> {
        let one = |x: Eight| x.as_array().get(lane).copied().map(f64::from);
        let ([y, z], push) = (self.frictions.get(k)?.grip, self.normals.get(k)?.push);
        let sum = *self.sum.get(k)?;
        Some(Given {
            push: one(push)?,
            before: one(*self.was.get(k)?)?,
            grip: [one(y)?, one(z)?],
            all: [one(sum.x + push)?, one(sum.y + y)?, one(sum.z + z)?],
        })
    }

    #[inline(always)]
    fn inward(&self, v: Vec8) -> Vec8 {
        let [t1, t2] = self.t;
        Vec8 { x: self.n.dot(v), y: t1.dot(v), z: t2.dot(v) }
    }

    #[inline(always)]
    fn outward(&self, v: Vec8) -> Vec8 {
        let [t1, t2] = self.t;
        self.n * v.x + t1 * v.y + t2 * v.z
    }

    /// Gives the bodies the impulse `p` and the spins' changes `turns`, all in the frame, over the velocities `was`.
    #[inline(always)]
    fn give(&self, bodies: &[Body], was: [Columns; 2], p: Vec8, turns: [Vec8; 2]) {
        let [a, b] = was;
        let ([ma, mb], [wa, wb]) = (self.inv_mass, turns);
        let changed = |was: Columns, dv: Vec8, dw: Vec8| {
            let [x, y, z, r, i, j, k, s] = was;
            [x + dv.x, y + dv.y, z + dv.z, r, i + dw.x, j + dw.y, k + dw.z, s]
        };
        write(&self.a, bodies, changed(a, self.outward(p * (Eight::ZERO - ma)), self.outward(wa)));
        write(&self.b, bodies, changed(b, self.outward(p * mb), self.outward(wb)));
    }

    /// The impulses the points kept, given to the bodies again as a substep begins.
    pub(super) fn warm(&mut self, bodies: &[Body]) {
        for (((n, f), was), sum) in self.normals.iter().zip(&self.frictions).zip(&mut self.was).zip(&mut self.sum) {
            let [y, z] = f.grip;
            *was = n.push;
            *sum = *sum + Vec8 { x: n.push, y, z };
        }
        self.again(bodies, [Eight::splat(1.0); N]);
    }

    /// What the step before has not given of them, as the step begins ([`Self::lead`]).
    pub(super) fn begin(&mut self, bodies: &[Body]) {
        let given = self.leads();
        for (((n, f), sum), share) in self.normals.iter().zip(&self.frictions).zip(&mut self.sum).zip(given) {
            let [y, z] = f.grip;
            *sum = Vec8 { x: n.push, y, z } * (Eight::ZERO - share);
        }
        self.was = self.normals.map(|n| n.push);
        self.again(bodies, given.map(|share| Eight::splat(1.0) - share));
    }

    /// Half the last substep's loads, given as the step ends ([`super::Work::stages`]).
    pub(super) fn lead(&self, bodies: &[Body]) {
        self.again(bodies, self.leads());
    }

    /// The share of each point's impulses that a step's end gives ahead: half of what the substep before gave too. A blow is no load of the next step's, and half of
    /// one given again threw what it had stopped.
    fn leads(&self) -> [Eight; N] {
        let (zero, one, half) = (Eight::ZERO, Eight::splat(1.0), Eight::splat(0.5));
        let mut shares = [zero; N];
        for ((share, n), &was) in shares.iter_mut().zip(&self.normals).zip(&self.was) {
            let on = above(n.push, zero);
            *share = select(on, was.fast_min(n.push) / select(on, n.push, one) * half, zero);
        }
        shares
    }

    fn again(&self, bodies: &[Body], shares: [Eight; N]) {
        let was = [read(&self.a, bodies, Which::Speed), read(&self.b, bodies, Which::Speed)];
        let (mut p, mut turn) = (Vec8::ZERO, Vec8::ZERO);
        for (((r, n), f), share) in self.arms.iter().zip(&self.normals).zip(&self.frictions).zip(shares) {
            let [y, z] = f.grip;
            let j = Vec8 { x: n.push, y, z } * share;
            p = p + j;
            turn = turn + r.cross(j);
        }
        let [ia, ib] = &self.inv_inertia;
        let turns = [ia.times(Vec8::ZERO - turn), ib.times(turn + self.ab.cross(p))];
        self.give(bodies, was, p, turns);
    }

    /// A pass: the normals in order, then each point's friction. An overlap is pushed out softly, at most at [`MAX_PUSH`], and a sticking point drawn
    /// back to its anchors by a spring and damper as soft as the contact that holds it apart (§1580). A gap closes at most to touching.
    pub(super) fn push(&mut self, bodies: &[Body], pass: &Pass) {
        self.solve::<true>(bodies, pass);
    }

    /// Stops what would close as the step ends, whatever overlaps, and what would slip, from what [`Self::lead`] gave on.
    /// The points keep the last impulses.
    pub(super) fn relax(&mut self, bodies: &[Body], pass: &Pass) {
        let (pushes, grips) = (self.normals.map(|n| n.push), self.frictions.map(|f| f.grip));
        let given = self.leads();
        for ((n, f), share) in self.normals.iter_mut().zip(&mut self.frictions).zip(given) {
            (n.push, f.grip) = (n.push * share, f.grip.map(|g| g * share));
        }
        self.solve::<false>(bodies, pass);
        for ((n, f), sum) in self.normals.iter().zip(&self.frictions).zip(&mut self.sum) {
            let [y, z] = f.grip;
            *sum = *sum + Vec8 { x: n.push, y, z };
        }
        self.normals.iter_mut().zip(pushes).for_each(|(n, p)| n.push = p);
        self.frictions.iter_mut().zip(grips).for_each(|(f, g)| f.grip = g);
    }

    #[inline(always)]
    fn solve<const BIAS: bool>(&mut self, bodies: &[Body], pass: &Pass) {
        let was = [read(&self.a, bodies, Which::Speed), read(&self.b, bodies, Which::Speed)];
        let ([ax, ay, az, _, ai, aj, ak, _], [bx, by, bz, _, bi, bj, bk, _]) = (was[0], was[1]);
        let mut e = Ends {
            u: self.inward(Vec8 { x: bx - ax, y: by - ay, z: bz - az }),
            wa: self.inward(Vec8 { x: ai, y: aj, z: ak }),
            wb: self.inward(Vec8 { x: bi, y: bj, z: bk }),
        };
        let (wa, wb) = (e.wa, e.wb);
        let moved = self.moved(bodies);
        let x = self.stop::<BIAS>(&mut e, &moved, pass);
        let [y, z] = self.hold::<BIAS>(&mut e, &moved, pass);
        self.give(bodies, was, Vec8 { x, y, z }, [e.wa - wa, e.wb - wb]);
    }

    /// The normals' sweep: the impulse it gives in all.
    #[inline(always)]
    fn stop<const BIAS: bool>(&mut self, e: &mut Ends, moved: &[Vec8; N], pass: &Pass) -> Eight {
        let ([ma, mb], [ia, ib]) = (self.inv_mass, self.inv_inertia);
        let ims = ma + mb;
        let (zero, one) = (Eight::ZERO, Eight::splat(1.0));
        let slowest = Eight::splat(-near(MAX_PUSH));
        let mut given = zero;
        for ((q, &ra), g) in self.normals.iter_mut().zip(&self.arms).zip(moved) {
            let rb = ra + self.ab;
            let gap = q.gap + g.x;
            let open = above(gap, zero);
            let (aim, mass, keep) = if BIAS {
                let push = (pass.bias * gap).fast_max(slowest);
                let aim = self.lag.x + select(open, gap * pass.rate, push);
                (aim, select(open, one, pass.mass), select(open, zero, pass.keep))
            } else {
                (select(open, gap * pass.rate, zero), one, zero)
            };
            // Along the normal `r × x = (0, r.z, −r.y)`.
            let v = e.u.x + (e.wb.y * rb.z - e.wb.z * rb.y) - (e.wa.y * ra.z - e.wa.z * ra.y);
            let new = (q.push - q.mass * mass * (v + aim) - keep * q.push).fast_max(zero);
            let d = new - q.push;
            q.push = new;
            e.u.x += d * ims;
            let (la, lb) = ([ra.z * d, ra.y * d], [rb.z * d, rb.y * d]);
            e.wa = e.wa - normal_turn(&ia, la);
            e.wb = e.wb + normal_turn(&ib, lb);
            given += d;
        }
        given
    }

    /// The friction's sweep, point by point: the impulses it gives in all.
    #[inline(always)]
    fn hold<const BIAS: bool>(&mut self, e: &mut Ends, moved: &[Vec8; N], pass: &Pass) -> [Eight; 2] {
        let ([ma, mb], [ia, ib]) = (self.inv_mass, self.inv_inertia);
        let ims = ma + mb;
        let (zero, one, far) = (Eight::ZERO, Eight::splat(1.0), Eight::splat(APART));
        let mut given = [zero; 2];
        for (((f, n), &ra), g) in self.frictions.iter_mut().zip(&self.normals).zip(&self.arms).zip(moved) {
            let rb = ra + self.ab;
            let mut vy = e.u.y + (e.wb.z * rb.x - e.wb.x * rb.z) - (e.wa.z * ra.x - e.wa.x * ra.z);
            let mut vz = e.u.z + (e.wb.x * rb.y - e.wb.y * rb.x) - (e.wa.x * ra.y - e.wa.y * ra.x);
            let [y, z] = f.grip;
            let (mut mass, mut keep) = (one, zero);
            if BIAS {
                let [ey, ez] = f.error;
                let back = |e: Eight| select(f.held, e.fast_max(zero - far).fast_min(far) * pass.bias, zero);
                vy = vy + self.lag.y + back(ey + g.y);
                vz = vz + self.lag.z + back(ez + g.z);
                (mass, keep) = (select(f.held, pass.mass, one), select(f.held, pass.keep, zero));
            }
            // Stopped outright if the disk allows it; else a step of the rows' stiffest direction, brought back to the
            // disk: at rest there the friction is straight against the slip.
            let most = self.friction * n.push;
            let (sy, sz) =
                (y - (f.yy * vy + f.yz * vz) * mass - keep * y, z - (f.yz * vy + f.zz * vz) * mass - keep * z);
            let holds = at_least(most * most, sy * sy + sz * sz);
            let (gy, gz) = (y - f.least * vy, z - f.least * vz);
            let long = gy * gy + gz * gz;
            let over = above(long, most * most);
            let cut = select(over, most / select(over, long, one).sqrt(), one);
            let (new_y, new_z) = (select(holds, sy, gy * cut), select(holds, sz, gz * cut));
            let j = Vec8 { x: zero, y: new_y - y, z: new_z - z };
            f.grip = [new_y, new_z];
            e.u.y += j.y * ims;
            e.u.z += j.z * ims;
            e.wa = e.wa - ia.times(ra.cross(j));
            e.wb = e.wb + ib.times(rb.cross(j));
            given = [given[0] + j.y, given[1] + j.z];
        }
        given
    }

    /// How far each point of b's has moved from a's since the step began, in the frame.
    #[inline(always)]
    fn moved(&self, bodies: &[Body]) -> [Vec8; N] {
        let ([ax, ay, az, _, ai, aj, ak, sa], [bx, by, bz, _, bi, bj, bk, sb]) =
            (read(&self.a, bodies, Which::Moved), read(&self.b, bodies, Which::Moved));
        let d = self.inward(Vec8 { x: bx - ax, y: by - ay, z: bz - az });
        let (qa, qb) = (self.inward(Vec8 { x: ai, y: aj, z: ak }), self.inward(Vec8 { x: bi, y: bj, z: bk }));
        let [round_a, round_b] = self.round;
        self.arms.map(|ra| {
            let rb = ra + self.ab;
            // Round a's centre of curvature is inside it, against the normal; round b's along it.
            let (ca, cb) = (Vec8 { x: ra.x - round_a, ..ra }, Vec8 { x: rb.x + round_b, ..rb });
            d + qb.moves(sb, cb) - qa.moves(sa, ca)
        })
    }
}

/// The sides' velocities in the frame: b's less a's, and each one's spin.
#[derive(Clone, Copy)]
struct Ends {
    u: Vec8,
    wa: Vec8,
    wb: Vec8,
}

/// What an impulse along the normal, of moment `(0, y, −z)`, turns a body by.
#[inline(always)]
fn normal_turn(i: &Sym8, [y, z]: [Eight; 2]) -> Vec8 {
    Vec8 { x: i.xy * y - i.xz * z, y: i.yy * y - i.yz * z, z: i.yz * y - i.zz * z }
}

/// A point's effective masses: its normal row's; its two friction rows', as the inverse of their block; and one over that block's larger
/// eigenvalue.
struct Masses {
    normal: Eight,
    yy: Eight,
    yz: Eight,
    zz: Eight,
    least: Eight,
}

impl Masses {
    fn new(ra: Vec8, rb: Vec8, [ma, mb]: [Eight; 2], [ia, ib]: &[Sym8; 2]) -> Self {
        let (zero, one) = (Eight::ZERO, Eight::splat(1.0));
        let axes =
            [Vec8 { x: one, y: zero, z: zero }, Vec8 { x: zero, y: one, z: zero }, Vec8 { x: zero, y: zero, z: one }];
        let [(xa, xb), (ya, yb), (za, zb)] = axes.map(|t| (ra.cross(t), rb.cross(t)));
        let between = |a: Vec8, b: Vec8, c: Vec8, d: Vec8| a.dot(ia.times(c)) + b.dot(ib.times(d));
        let ims = ma + mb;
        let (kyy, kyz, kzz) = (ims + between(ya, yb, ya, yb), between(ya, yb, za, zb), ims + between(za, zb, za, zb));
        let half = Eight::splat(0.5);
        let apart = (kyy - kzz) * half;
        let most = (kyy + kzz) * half + (apart * apart + kyz * kyz).sqrt();
        let least = inverse(most);
        // Where the block has nearly one direction, a step of the larger eigenvalue both ways, which stops more slowly and is safe.
        let det = kyy * kzz - kyz * kyz;
        let sound = above(det, kyy * kzz * Eight::splat(ONE_WAY));
        let over = inverse(det);
        Self {
            normal: inverse(ims + between(xa, xb, xa, xb)),
            yy: select(sound, kzz * over, least),
            yz: select(sound, zero - kyz * over, zero),
            zz: select(sound, kyy * over, least),
            least,
        }
    }
}
