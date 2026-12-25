//! Setting a wheelset's rows for the coming step from its rails and its last state.

use kn_math::DVec3;
use kn_physics::{BodyId, Burden, ExternalKind, Pose, RowSide};
use kn_rail::creep::{Adhesion, Creepage, Rolling, STEEL_SHEAR, force, kalker};
use kn_rail::hertz::{contact_modulus, patch_of, shape};
use kn_rail::table::ContactTable;
use kn_rail_network::Heading;
use kn_units::{Kilograms, Meters, MetersPerSecond, Newtons, Pascals, RadiansPerMeter};
use libm::{asin, cos, pow, sin, sqrt};

use super::crossing::FLANGE;
use super::flats::Ground;
use super::spread::{Laid, load_at, struck};
use super::wheelset::{IDLE_NORMAL, IDLE_SERIES, Patch, Rails, State, Wheelset};

/// Wheel and rail steel: Young's modulus and Poisson's ratio (`rail.md` §2.3).
const STEEL: (f64, f64) = (210.0e9, 0.28);
/// The load each wheel's Hertz approach is scaled from: Hertz's approach goes as the load to the power 2/3 for a pair
/// of fixed curvatures (Johnson, *Contact Mechanics*, 1985, §4.2), so one patch gives the load at every approach.
const REFERENCE: f64 = 1.0e5;
/// The lightest load a wheel's stiffness and patch are taken at: a wheel just touching, or lifted clear.
const LIGHT: f64 = 1.0e3;
/// The slowest rolling speed creepages are taken over.
const CREEPING: f64 = 1.0e-6;
/// Cursor projections a step.
const PROJECTIONS: u32 = 2;

/// Where one wheel meets its rail this step.
#[derive(Clone, Copy)]
struct Touch {
    /// The contact point.
    point: DVec3,
    /// The rail's normal on the wheel, then along and across its tangent plane.
    frame: [DVec3; 3],
    /// The bodies' approach along the normal: positive where they press.
    approach: f64,
    /// The relative curvatures along and across, for Hertz.
    curvature: (f64, f64),
    /// The contact angle.
    angle: f64,
    /// The wheel's rolling radius there.
    radius: f64,
    /// The speed along the normal the solve reads in the wheel's spin there as its axle turns through the step, which
    /// brings the wheel no nearer.
    swung: f64,
}

/// The track's frame under the wheelset: the centreline point, tangent, lateral and up.
pub(super) struct Under {
    pub point: DVec3,
    pub tangent: DVec3,
    pub lateral: DVec3,
    pub up: DVec3,
    /// How fast the track's own direction turns, rad for each metre along it.
    pub turns: DVec3,
}

fn dvec(v: [f64; 3]) -> DVec3 {
    DVec3::new(v[0], v[1], v[2])
}

impl Wheelset {
    /// The track's frame under the centre, after rolling the cursor to stand under it.
    pub(super) fn under(&mut self, rails: &Rails<'_>, centre: DVec3) -> Option<Under> {
        let mut frame = None;
        for _ in 0..PROJECTIONS {
            let f = rails.network.edge(self.cursor.edge)?.frame(self.cursor.station);
            let tangent = dvec(f.tangent);
            let along =
                (centre - DVec3::new(f.position[0].value(), f.position[1].value(), f.position[2].value())).dot(tangent);
            let way = match self.cursor.heading {
                Heading::Up => along,
                Heading::Down => -along,
            };
            let (moved, met) = self.cursor.roll(rails.network, Meters::new(way));
            self.cursor = moved;
            if let Some(met) = met {
                self.meet(met);
            }
            frame = Some(rails.network.edge(self.cursor.edge)?.frame(self.cursor.station));
        }
        let f = frame?;
        let p = &f.position;
        Some(Under {
            point: DVec3::new(p[0].value(), p[1].value(), p[2].value()),
            tangent: dvec(f.tangent),
            lateral: dvec(f.lateral),
            up: dvec(f.up),
            turns: dvec(f.up) * -f.curvature.value(),
        })
    }

    /// Where each wheel meets its rail, from the contact table's seat of each wheel alone at its own offset: the
    /// seat's rigid height against the body's own height and roll give each place's approach (`rail.md` §1.1), the
    /// first place touching in the rigid pose and the second standing its gap clear of it. Each wheel's places come
    /// shallower first: its tread's, then its flange's.
    ///
    /// `None` where a wheel is past its flange's crest: the wheelset has derailed.
    ///
    /// Each rail lies `laid` out of its table's place (`spread.rs`), and a tread stands on its flats (`flats.rs`) as
    /// the wheelset turns at `spin` through the step `dt`.
    fn touches(
        &self,
        pose: &Pose,
        u: &Under,
        (rails, laid): (&Rails<'_>, &Laid),
        ((velocity, spin), dt): ((DVec3, DVec3), f64),
    ) -> Option<[[Option<Touch>; 2]; 2]> {
        let centre = pose.position;
        let axle = pose.rotation * self.axle.axis;
        let toward_left = if axle.dot(u.lateral) >= 0.0 { axle } else { -axle };
        let roll = asin(toward_left.dot(u.up).clamp(-1.0, 1.0));
        let shift = (centre - u.point).dot(u.lateral);
        let height = (centre - u.point).dot(u.up);
        // The axle level across the track: a wheelset yawed `ψ` meets its rails on its own wheels, each a little ahead of
        // or behind its centre, where its spin moves its tread along the rail and not into it.
        let level = (toward_left - u.up * toward_left.dot(u.up)).try_normalize().unwrap_or(u.lateral);
        let (low, turning) = (self.lowest(pose.rotation, u.up), spin.dot(axle));
        let [left_dip, right_dip] = laid.dips;
        let [left_stand, right_stand] = [0, 1].map(|k: usize| self.stand(k, low, turning, dt));
        // The way a flat ahead of the lowest steel lies.
        let ahead = u.up.cross(axle).try_normalize().unwrap_or(u.tangent);
        // The free motion turns the axle, and the wheel's spin with it, before the solve reads the rows. The place it touches
        // at stays where it was, under the disc, so what the turned spin adds along the normal there is no approach: at 260 km/h
        // an axle yawing at 0.1 rad/s would seem to drop a wheel on its rail at 0.05 m/s, and the wheels chattered.
        let turn = spin - axle * turning - u.turns * velocity.dot(u.tangent);
        let swing = turn.cross(axle) * (turning * dt);
        // One place of a wheel seated at `offset`: out `across` from the track's centre at `angle`, rolling radius
        // `radius`, its axle height on that place alone `on`. The wheel rolled `φ` (positive raising it) lifts the
        // place by its arm from the axle times `φ`.
        let touch = |side: f64, offset: f64, place: Place, radius: f64| {
            let Place { on, across, angle, curvature } = place;
            let arm = across - offset;
            // The flange is ground by no locked slide: only the tread stands on a flat.
            let (sink, bears) = if angle > FLANGE {
                (0.0, 0.0)
            } else if side > 0.0 {
                left_stand
            } else {
                right_stand
            };
            let dip = if side > 0.0 { left_dip } else { right_dip };
            let above = height + arm * side * roll - (on - sink) + dip.sag;
            let level_normal = u.up * cos(angle) - u.lateral * (side * sin(angle));
            let across = level_normal.cross(u.tangent).try_normalize().unwrap_or(u.lateral);
            // The rail runs down and aside with its joints and its wander, and the contact leans with it.
            let along = (u.tangent - u.up * dip.slope + u.lateral * dip.bend).try_normalize().unwrap_or(u.tangent);
            let normal = along.cross(across).try_normalize().unwrap_or(level_normal);
            // Where the wheel truly touches: the point of its surface whose own normal is the rail's, so that its spin
            // slides it along its surface and not off the rail, `n · (a × r) = 0` with `a` its axle. Yawed `ψ`, a
            // place leaning at `δ` touches `r tan δ tan ψ` from the point below its own centre, ahead of it on the
            // flange (the flange's contact lead: Wickens 2003, §2.3; Iwnicki 2006, ch. 8); on a tread it is nothing.
            let below = level * (side * arm) + u.up * (arm * side * roll - radius);
            let below = below - along * below.dot(along);
            let turn = normal.cross(toward_left);
            let lead = if turn.dot(along).abs() > 1e-9 { -below.dot(turn) / turn.dot(along) } else { 0.0 };
            let lever = below + along * lead + ahead * bears;
            Touch {
                swung: swing.cross(lever).dot(normal),
                point: centre + lever,
                frame: [normal, along, across],
                approach: -above * cos(angle),
                curvature: (if radius > 0.0 { 1.0 / radius } else { 0.0 }, curvature),
                angle,
                radius,
            }
        };
        // Each wheel is read alone at its own offset: the wheelset's shift, and the swing outward of its underside,
        // `r φ` below the axle, as the wheelset rolls (the rigid-profile contact of Wickens 2003, §2.3, taken wheel by
        // wheel). Read from the wheelset's rolled equilibrium instead, a flange's steep geometry would leave the
        // approach out of step with the rows' own motion along their normals, and the flange would gain energy at
        // each touch.
        let [out_left, out_right] = laid.out;
        let near = rails.table.seat(Meters::new(0.0)).contact.radius.value();
        let offset = |side: f64, out: f64| {
            let under = rails.table.seat(Meters::new(side * shift - out)).contact.radius.value();
            side * (shift + under * roll) - out
        };
        let offsets = [offset(1.0, out_left), offset(-1.0, out_right)];
        if laid.gone || Self::past_crest(rails, offsets) {
            return None;
        }
        // The radius each place rolls on is read where the wheelset will be as the step ends, as its slip is. It steers by the
        // difference of its wheels' radii, and read where it was, a step late, that would swing it wider the faster it
        // rolled: a coach's sway at 200 km/h turns a sixth of a radian a step.
        let (going, rolling) = (velocity.dot(u.lateral) * dt, spin.cross(toward_left).dot(u.up) * dt);
        let wheel = |side: f64, offset: f64| {
            let now = places(rails.table, offset);
            let soon = places(rails.table, offset + side * (going + near * rolling));
            core::array::from_fn(|k| {
                let (place, own) = now.get(k).copied().flatten()?;
                let radius = soon.get(k).copied().flatten().map_or(own, |(_, radius)| radius);
                Some(touch(side, offset, place, radius))
            })
        };
        let [left, right] = offsets;
        Some([wheel(1.0, left), wheel(-1.0, right)])
    }

    /// Sets the rows for the coming step from `rails` under the wheelset. False where the body is gone, the cursor's
    /// edge is not in the network, or the world refused a row.
    pub fn prepare(&mut self, world: &mut impl Burden, rails: &Rails<'_>) -> bool {
        let held = ExternalKind::Bounded { cap: self.brake, slope: 0.0, rate: 0.0 };
        if !world.set_external_row(self.hinge, held) {
            return false;
        }
        // A brake hung on a bogie turns with it round a curve.
        if let Some(frame) = self.frame {
            let Some(sides) = self.axle.turned_from(world.world(), frame) else { return false };
            if !world.set_external_row_sides(self.hinge, &sides) {
                return false;
            }
        }
        let Some(pose) = world.pose(self.axle.body) else { return false };
        let Some(under) = self.under(rails, pose.position) else { return false };
        let motion = world.velocity(self.axle.body).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let dt = world.settings().step.value();
        let laid = self.laid(rails).lying(self.dips(rails, motion.0.dot(under.tangent) * dt, dt));
        for (tread, dip) in self.treads.iter_mut().zip(laid.dips) {
            tread.joint = dip.blow;
        }
        let touches = if self.derailed { None } else { self.touches(&pose, &under, (rails, &laid), (motion, dt)) };
        let Some(mut touches) = touches else {
            self.derailed = true;
            return world.set_external_row(self.check, IDLE_NORMAL) && self.prepare_derailed(world, rails, &under);
        };
        let Some(track) = self.track(rails) else { return false };
        // Across a crossing's gap, the broken rail's wheel has no gauge face to flange on (`crossing.rs`).
        for side in self.gap_sides(rails) {
            if let Some(places) = touches.get_mut(if side > 0.0 { 0 } else { 1 }) {
                let mut kept = places.iter().flatten().filter(|t| t.angle <= FLANGE).copied();
                *places = [kept.next(), kept.next()];
            }
            if self.past_nose(rails.table, side, (pose.position - track.point).dot(track.lateral)) {
                self.picked = true;
                self.derailed = true;
            }
        }
        let radius = rails.table.seat(Meters::new(0.0)).contact.radius.value();
        if !self.set_check(world, rails, (pose.position, &track), radius) {
            return false;
        }
        self.wedge(world, rails.network, &pose, &under, radius);
        let speed = self.speed.abs();
        let (head, faces) = (self.head(rails), self.faces(rails));
        let mut ok = true;
        for ((wheel, places), face) in self.wheels.iter_mut().zip(touches).zip(faces) {
            // The tread runs on the head's friction, the flange on the gauge face's.
            for ((patch, touch), head) in wheel.patches.iter_mut().zip(places).zip([head, face]) {
                ok &= match touch {
                    Some(touch) => {
                        set(world, patch, &touch, (self.axle.body, pose.position, motion), (speed, laid.gives), head)
                    }
                    None => idle(world, patch),
                };
            }
        }
        ok
    }
}

/// One of a wheel's places: how high it stands the axle, how far out it is, at what angle, and its curvature.
#[derive(Clone, Copy)]
struct Place {
    on: f64,
    across: f64,
    angle: f64,
    curvature: f64,
}

/// A wheel's places seated at `offset`, each with the radius it rolls on, the shallower first: its tread's, then its flange's.
fn places(table: &ContactTable, offset: f64) -> [Option<(Place, f64)>; 2] {
    let seat = table.seat(Meters::new(offset));
    let (lift, c) = (seat.lift.value(), seat.contact);
    let first = Place { on: lift, across: c.across.value(), angle: c.angle.value(), curvature: c.curvature };
    let first = (first, c.radius.value());
    let second = c.second.map(|s| {
        let on = lift - s.gap.value();
        (Place { on, across: s.across.value(), angle: s.angle.value(), curvature: s.curvature }, s.radius.value())
    });
    match second {
        Some(second) if second.0.angle < first.0.angle => [Some(second), Some(first)],
        _ => [Some(first), second],
    }
}

/// One patch's rows: a Hertz normal, and two creep rows through the contact's tangential stiffness, paired at `μ N`.
fn set(
    world: &mut impl Burden,
    wheel: &mut Patch,
    touch: &Touch,
    (body, centre, (velocity, spin)): (BodyId, DVec3, (DVec3, DVec3)),
    (speed, gives): (f64, f64),
    head: Adhesion,
) -> bool {
    let modulus = contact_modulus((Pascals::new(STEEL.0), STEEL.1), (Pascals::new(STEEL.0), STEEL.1));
    // The ellipse's proportions come from the curvatures alone, so they are worked out once and used for both
    // the reference load and this step's (`kn_rail::shape`): the solve is sixty halvings with a pair of elliptic
    // integrals each, and only the load differs between the two patches below.
    let Some(form) = shape(touch.curvature) else { return idle(world, wheel) };
    let Some(reference) = patch_of(&form, Newtons::new(REFERENCE), modulus) else { return idle(world, wheel) };
    let scale = reference.approach.value();
    // The load at an approach, `N = N_ref (δ / δ_ref)^(3/2)`, and the normal row's stiffness its tangent `3 N / (2 δ)`;
    // a wheel clear of its rail by a gap is held off until the gap closes, at the stiffness of a light touch.
    let gives = gives * sin(touch.angle) * sin(touch.angle);
    let light = scale * pow(LIGHT / REFERENCE, 2.0 / 3.0);
    let ([n, ..], point) = (touch.frame, touch.point);
    let closing = -(velocity + spin.cross(point - centre)).dot(n);
    // A wheel clear of its rail that this step won't bring to it strikes nothing yet.
    let strikes = closing > 0.0 && touch.approach + closing * world.settings().step.value() > 0.0;
    let mass = if strikes { world.world().struck_mass(body, point, n).map_or(0.0, Kilograms::value) } else { 0.0 };
    let brings = 0.5 * mass * closing * closing;
    let (stiffness, position, load) = if touch.approach > light {
        let (load, k) = load_at(touch.approach, (REFERENCE, scale), gives);
        let k = struck((REFERENCE, scale), (load, brings), gives).max(k.value());
        (k, -load / k, load)
    } else {
        (struck((REFERENCE, scale), (0.0, brings), gives).max(1.5 * LIGHT / light), -touch.approach, 0.0)
    };
    let position = position - touch.swung * world.settings().step.value();
    let normal = ExternalKind::Compliant { stiffness, damping: 0.0, position, least: 0.0, most: f64::INFINITY };
    let Some(contact) = patch_of(&form, Newtons::new(load.max(LIGHT)), modulus) else {
        return idle(world, wheel);
    };
    let (a, b) = (contact.along.value(), contact.across.value());
    let Some(c) = kalker(contact.along, contact.across) else { return idle(world, wheel) };
    let shear = STEEL_SHEAR.value();
    // The patch's tangential stiffness with no slip, both bodies elastic: `8 a G / (2 − ν)` on each, in series, on the
    // circle of the ellipse's area (Mindlin 1949; Johnson 1985, §7.2).
    let tangential = 4.0 * sqrt(a * b) * shear / (2.0 - STEEL.1);
    // Polach's small-creep slope `(k_A + k_S)/2 · G a b C_ii` (Polach 2005, eq. 7 at small creepage), and his secant at
    // the last step's slip: the creep force per slip velocity, `c_s`, whose inverse the row's tread takes. At rest the
    // tread sticks and the patch's stiffness alone holds it (`rail.md` §2.3, correction 23).
    let linear = 0.5 * (head.stick + head.slip) * shear * a * b;
    let rolling = Rolling {
        load: Newtons::new(load),
        along: contact.along,
        across: contact.across,
        speed: MetersPerSecond::new(speed.max(CREEPING)),
        shear: STEEL_SHEAR,
    };
    let [wx, wy] = wheel.state.slip;
    let v = speed.max(CREEPING);
    // The wheel's spin about the contact's normal, `φ = (ω · n) / V` (`rail.md` §2.1): `sin γ / r` on a coned tread,
    // near 2 m⁻¹ on a flange. Kalker's axes run `x` along the rolling, `y` across and `z = x × y`, here `t × s = n`;
    // rolling backward turns `x` and `y` round together and leaves `z`. Its lateral force is the lateral creep's at
    // the equivalent creepage `ξ_y + √(ab) (C₂₃ / C₂₂) φ` (Kalker 1990, the linear `C₂₃` term; Polach 2005, eq. 11):
    // the across row carries it as its tread's own slip, `drift = −√(ab) (C₂₃ / C₂₂) (ω · n)` along `s`, at which it
    // pushes with the wheel's material still over the rail. It leans each tread's force outward, the coned wheelset's
    // camber thrust (Pacejka 2012, §3.2.4; Wickens 2003, §2.4).
    let [_, t, s] = touch.frame;
    let way = if velocity.dot(t) < 0.0 { -1.0 } else { 1.0 };
    let turning = spin.dot(n);
    let drift = -way * sqrt(a * b) * (c.c23 / c.c22) * turning;
    let creepage = Creepage { longitudinal: wx / v, lateral: way * wy / v, spin: RadiansPerMeter::new(turning / v) };
    let creep = force(&rolling, creepage, &head);
    let tread = |w: f64, f: f64, slope: f64| {
        if w.abs() > 1e-9 && f.abs() > 0.0 { w.abs() / f.abs() } else { speed / slope }
    };
    let slip = sqrt(wx * wx + wy * wy);
    let cap = head.at(MetersPerSecond::new(slip)) * load;
    let series = |k: usize, t: f64| ExternalKind::Series {
        stiffness: tangential,
        damping: 0.0,
        deflection: wheel.state.bend.get(k).copied().unwrap_or(0.0),
        tread: t,
        drift: if k == 1 { drift } else { 0.0 },
        cap,
    };
    let along = series(0, tread(wx, creep.longitudinal.value(), linear * c.c11));
    let across = series(1, tread(wy - drift, creep.lateral.value(), linear * c.c22));
    let lever = touch.point - centre;
    let side = |dir: DVec3| [RowSide::Body { body, force: dir, point: centre, moment: lever.cross(dir) }];
    let [r_normal, r_along, r_across] = wheel.rows;
    wheel.state.lever = lever;
    wheel.state.frame = touch.frame;
    wheel.state.ground = Ground { radius: touch.radius, wide: b, long: a, curve: touch.curvature.1 };
    world.set_external_row_sides(r_normal, &side(n))
        && world.set_external_row_sides(r_along, &side(t))
        && world.set_external_row_sides(r_across, &side(s))
        && world.set_external_row(r_normal, normal)
        && world.set_external_row(r_along, along)
        && world.set_external_row(r_across, across)
}

/// A patch with no contact this step: its rows carry nothing and it forgets.
pub(super) fn idle(world: &mut impl Burden, wheel: &mut Patch) -> bool {
    wheel.state = State::default();
    let [r_normal, r_along, r_across] = wheel.rows;
    world.set_external_row(r_normal, IDLE_NORMAL)
        && world.set_external_row(r_along, IDLE_SERIES)
        && world.set_external_row(r_across, IDLE_SERIES)
}
