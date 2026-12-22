//! The chain on its running gear each step: bushes in the sprocket's gullets, rails on the wheels.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, Pose, RowSide, World};

use super::build::axes;
use super::{Bush, Link, LinkTrack, NEAR, Rail, Riding, Row, Wheel, assign, clear, place};

/// Steel's plane strain modulus over two like bodies, `E / (2 (1 − ν²))`, Pa.
const STEEL: f64 = 1.13e11;
/// How fast an overlap the chain was laid with is let out, m/s.
const EASING: f64 = 0.02;
/// `2 ln(4R / a) − 1` for an 80 mm roller under 20 kN on a 60 mm rail, whose contact is 0.5 mm wide.
const SPREAD: f64 = 11.8;

/// A steel line contact's stiffness over `width` metres, N/m.
fn steel(width: f64) -> f64 {
    core::f64::consts::PI * STEEL * width / SPREAD
}

/// Steps of a contact's stiffness its damping stands for ([`touching`]).
pub(super) const SETTLING: f64 = 2.5;

/// A one-sided steel contact row at `gap`, over steps of `h`. A link on steel rings at a kilohertz and is still within
/// a few milliseconds, neither of which a step can carry: undamped, a row much stiffer than `m / h²` hands the closing
/// speed back whole, `v₁ = −v₀`, step upon step. With `c = 2.5 h k` it gives back `v₁ = −v₀ / 6` (the row's
/// `λ = −h (k x₁ + c v₁)`, `x₁ = x₀ + h (v₀ + v₁) / 2`, as `k` grows), and holds what it held at rest.
const fn touching((stiffness, h): (f64, f64), gap: f64) -> ExternalKind {
    ExternalKind::Compliant {
        stiffness,
        damping: SETTLING * stiffness * h,
        position: gap,
        least: 0.0,
        most: f64::INFINITY,
    }
}

/// The track's plane as it stands: forward, up and to the side, world.
#[derive(Clone, Copy)]
struct Axes([DVec3; 3]);

impl Axes {
    /// `p` in the plane about `centre`, and how far to its side.
    fn of(&self, p: DVec3, centre: DVec3) -> ([f64; 2], f64) {
        let [x, y, z] = self.0;
        let d = p - centre;
        ([d.dot(x), d.dot(y)], d.dot(z))
    }

    /// The plane's vector `v`, world.
    fn out(&self, v: [f64; 2]) -> DVec3 {
        self.0[0] * v[0] + self.0[1] * v[1]
    }
}

/// Sets `row` to push `a` along `n` from `b` at `point`.
fn push(
    world: &mut World,
    row: &mut Row,
    (a, b): (BodyId, BodyId),
    (n, point): (DVec3, DVec3),
    kind: ExternalKind,
) -> bool {
    let sides = [
        RowSide::Body { body: a, force: n, point, moment: DVec3::ZERO },
        RowSide::Body { body: b, force: -n, point, moment: DVec3::ZERO },
    ];
    place(world, row, &sides, kind)
}

impl LinkTrack {
    /// Sets the running gear's rows for the coming step. `None` where a part is gone.
    pub(super) fn mesh(&mut self, world: &mut World) -> Option<bool> {
        let frame = world.pose(self.mount.frame)?;
        let turn = frame.rotation * axes(&self.mount)?;
        let plane = Axes([turn * DVec3::X, turn * DVec3::Y, turn * DVec3::Z]);
        let poses: Vec<Pose> = self.links.iter().map(|l| world.pose(*l)).collect::<Option<_>>()?;
        let mut ok = self.teeth(world, &poses, plane)?;
        ok &= self.close(world, &poses)?;
        let link = self.link;
        for riding in &mut self.wheels {
            ok &= riding.ride(world, (&self.links, &poses, &link), (self.mount.frame, plane))?;
        }
        Some(ok)
    }

    /// The pin that closes the loop: the last link's front held on the first link's rear by a steel pin in its bush.
    fn close(&mut self, world: &mut World, poses: &[Pose]) -> Option<bool> {
        let (pair, first, last) = ((*self.links.last()?, *self.links.first()?), poses.first()?, poses.last()?);
        let end = |x: f64| DVec3::new(x * self.link.pitch, -self.link.centre, 0.0);
        let (front, rear) = (last.transform_point(end(0.5)), first.transform_point(end(-0.5)));
        let k = steel(self.link.rails[1]);
        let damping = SETTLING * k * world.settings().step.value();
        Some([DVec3::X, DVec3::Y].into_iter().zip(&mut self.closing).all(|(axis, row)| {
            let n = last.rotation * axis;
            let (position, bound) = ((front - rear).dot(n), f64::INFINITY);
            let kind = ExternalKind::Compliant { stiffness: k, damping, position, least: -bound, most: bound };
            push(world, row, pair, (n, rear), kind)
        }))
    }

    /// The bushes in the sprocket's gullets.
    fn teeth(&mut self, world: &mut World, poses: &[Pose], plane: Axes) -> Option<bool> {
        let hub = world.pose(self.mount.sprocket)?;
        let side = plane.0[2];
        let x = hub.rotation * self.mount.gullet;
        let x = (x - side * x.dot(side)).try_normalize()?;
        let own = Axes([x, side.cross(x), side]);
        let teeth = self.sprocket.teeth;
        let rear = DVec3::new(-0.5 * self.link.pitch, -self.link.centre, 0.0);
        let bushes: Vec<([f64; 2], f64)> =
            poses.iter().map(|p| own.of(p.transform_point(rear), hub.position)).collect();
        let reach = teeth.tip() + 0.5 * teeth.bush;
        let wanted: Vec<usize> = bushes
            .iter()
            .enumerate()
            .filter(|(_, (at, _))| libm::hypot(at[0], at[1]) < reach)
            .map(|(i, _)| i)
            .collect();
        assign(&mut self.sprocket.bushes, &wanted, |b| &mut b.link, |b| clear(world, &mut b.rows));
        let mut ok = true;
        // The sprocket's rim fills the way between the rails but for the guides' clearance.
        let clearance = self.wheels.first().map_or(0.0, |w| w.wheel.tread.clearance);
        let stiffness = (steel(self.link.rails[1]), world.settings().step.value());
        for Bush { link, rows: [low, high, aside] } in &mut self.sprocket.bushes {
            let Some((body, (at, off))) = link.and_then(|l| Some((*self.links.get(l)?, *bushes.get(l)?))) else {
                continue;
            };
            let pair = (body, self.mount.sprocket);
            for (row, side_of) in [low, high].into_iter().zip(teeth.sides(at)) {
                ok &= match side_of {
                    Some(m) if m.gap < NEAR => {
                        let point = hub.position + own.out(m.point) + side * off;
                        push(world, row, pair, (own.out(m.normal), point), touching(stiffness, m.gap))
                    }
                    _ => {
                        clear(world, [row]);
                        true
                    }
                };
            }
            let way = if off >= 0.0 { 1.0 } else { -1.0 };
            let point = hub.position + own.out(at) + side * off;
            let kind = touching(stiffness, clearance - off.abs());
            ok &= push(world, aside, pair, (side * -way, point), kind);
        }
        Some(ok)
    }
}

/// One rail of a link over a wheel: where it meets the tread, its normal, its gap and how far aside it stands.
#[derive(Clone, Copy)]
struct Over {
    point: DVec3,
    normal: DVec3,
    gap: f64,
    aside: f64,
}

impl Wheel {
    /// The two rails of the link at `pose` over this wheel, its centre at `centre`: left (−z), then right. `None`
    /// where the link is out of reach.
    fn over(&self, link: &Link, pose: &Pose, (centre, plane): (DVec3, Axes)) -> Option<[Over; 2]> {
        let far = pose.position - centre;
        let reach = self.tread.radius + link.pitch + link.rail + link.centre.abs() + NEAR;
        if far.length_squared() > reach * reach {
            return None;
        }
        let face = -(link.centre + link.rail);
        let rail = |side: f64| {
            let end = |x: f64| pose.transform_point(DVec3::new(x * link.pitch, face, side * link.rails[0]));
            let ((a, za), (b, zb)) = (plane.of(end(-0.5), centre), plane.of(end(0.5), centre));
            let m = self.tread.rolls([a, b])?;
            let z = 0.5 * (za + zb);
            let point = centre + plane.out(m.point) + plane.0[2] * z;
            Some(Over { point, normal: plane.out(m.normal), gap: m.gap, aside: z - side * link.rails[0] })
        };
        Some([rail(-1.0)?, rail(1.0)?])
    }
}

impl Riding {
    /// Sets the wheel's rows from the links over it.
    fn ride(
        &mut self,
        world: &mut World,
        (links, poses, link): (&[BodyId], &[Pose], &Link),
        (frame, plane): (BodyId, Axes),
    ) -> Option<bool> {
        let wheel = self.wheel;
        let centre = world.pose(wheel.body)?.transform_point(wheel.at);
        let near: Vec<(usize, [Over; 2])> = poses
            .iter()
            .enumerate()
            .filter_map(|(i, p)| Some((i, wheel.over(link, p, (centre, plane))?)))
            .filter(|(_, rails)| rails.iter().any(|r| r.gap < NEAR && wheel.tread.holds(r.aside)))
            .collect();
        let wanted: Vec<usize> = near.iter().map(|(i, _)| *i).collect();
        assign(
            &mut self.slots,
            &wanted,
            |s| &mut s.link,
            |s| {
                clear(world, s.treads.iter_mut().chain(&mut s.flanges).chain([&mut s.drag]));
                (s.load, s.laid) = (0.0, None);
            },
        );
        let mut ok = true;
        let h = world.settings().step.value();
        let stiffness = (steel(link.rails[1]), h);
        let eased = EASING * h;
        for slot in &mut self.slots {
            let Some((i, rails)) = slot.link.and_then(|l| near.iter().find(|(i, _)| *i == l)) else { continue };
            let (Some(body), Some(pose)) = (links.get(*i), poses.get(*i)) else { continue };
            let pair = (*body, wheel.body);
            // A link laid over the wheel's edge comes off it slowly; one that rolls on comes from clear of it.
            let over = rails.each_ref().map(|r| (-r.gap).max(0.0)).into_iter().fold(0.0, f64::max);
            slot.laid = slot.laid.map_or(Some(over), |l| Some((l - eased).clamp(0.0, over)));
            let laid = slot.laid.unwrap_or(0.0);
            let sides = [-1.0, 1.0];
            for (((over, side), tread), flange) in rails.iter().zip(sides).zip(&mut slot.treads).zip(&mut slot.flanges)
            {
                let held = wheel.tread.holds(over.aside);
                ok &= if held && over.gap < NEAR {
                    push(world, tread, pair, (over.normal, over.point), touching(stiffness, over.gap + laid))
                } else {
                    clear(world, [tread]);
                    true
                };
                ok &= match wheel
                    .tread
                    .guides(over.gap.max(0.0), over.aside, side)
                    .filter(|(_, gap)| held && *gap < NEAR)
                {
                    Some(([out, along], gap)) => {
                        let n = over.normal * out + plane.0[2] * along;
                        push(world, flange, pair, (n, over.point), touching(stiffness, gap))
                    }
                    None => {
                        clear(world, [flange]);
                        true
                    }
                };
            }
            ok &= drag(world, slot, (*body, frame), (pose.rotation * DVec3::X, rails), wheel.drag);
        }
        Some(ok)
    }
}

/// The bearing's drag along the rails, holding the link to the frame up to its share of the load the wheel carried it
/// with.
fn drag(
    world: &mut World,
    slot: &mut Rail,
    pair: (BodyId, BodyId),
    (along, rails): (DVec3, &[Over; 2]),
    share: f64,
) -> bool {
    let [left, right] = rails;
    let point = 0.5 * (left.point + right.point);
    let kind = ExternalKind::Bounded { cap: share.max(0.0) * slot.load.max(0.0), slope: 0.0, rate: 0.0 };
    push(world, &mut slot.drag, pair, (along, point), kind)
}
