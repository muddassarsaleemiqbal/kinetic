//! Setting a wheelset's rows for the coming step from its rails and its last state.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, RowSide, World};
use kn_rail::creep::{Creepage, Rolling, STEEL_SHEAR, force, kalker};
use kn_rail::hertz::{contact_modulus, patch};
use kn_rail::table::Contact;
use kn_rail_network::Heading;
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals};
use libm::{asin, cos, pow, sin, sqrt};

use super::wheelset::{IDLE_NORMAL, IDLE_SERIES, Rails, State, Wheel, Wheelset};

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
}

/// The track's frame under the wheelset: the centreline point, tangent, lateral and up.
struct Under {
    point: DVec3,
    tangent: DVec3,
    lateral: DVec3,
    up: DVec3,
}

fn dvec(v: [f64; 3]) -> DVec3 {
    DVec3::new(v[0], v[1], v[2])
}

impl Wheelset {
    /// The track's frame under the centre, after rolling the cursor to stand under it.
    fn under(&mut self, rails: &Rails<'_>, centre: DVec3) -> Option<Under> {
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
            if met.is_some() {
                self.event = met;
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
        })
    }

    /// Where each wheel meets its rail, from the contact table at the wheelset's lateral shift: the table's rigid lift
    /// and roll against the body's own height and roll give each wheel's approach (`rail.md` §1.1).
    fn touches(&mut self, world: &World, rails: &Rails<'_>) -> Option<[Touch; 2]> {
        let pose = world.pose(self.axle.body)?;
        let centre = pose.position;
        let u = self.under(rails, centre)?;
        let axle = pose.rotation * self.axle.axis;
        let toward_left = if axle.dot(u.lateral) >= 0.0 { axle } else { -axle };
        let roll = asin(toward_left.dot(u.up).clamp(-1.0, 1.0));
        let shift = (centre - u.point).dot(u.lateral);
        let height = (centre - u.point).dot(u.up);
        let entry = rails.table.at(Meters::new(shift));
        let (lift, table_roll) = (entry.lift.value(), entry.roll.value());
        let touch = |contact: Contact, side: f64| {
            let out = side * contact.across.value();
            let angle = contact.angle.value();
            let radius = contact.radius.value();
            // The contact point's height over where the table has it, roll positive raising the left wheel.
            let above = (height - lift) + out * (roll - table_roll);
            let normal = u.up * cos(angle) - u.lateral * (side * sin(angle));
            let along = u.tangent;
            let across = normal.cross(along).try_normalize().unwrap_or(u.lateral);
            Touch {
                point: u.point + u.lateral * out + u.up * (lift + out * table_roll - radius),
                frame: [normal, along, across],
                approach: -above * cos(angle),
                curvature: (if radius > 0.0 { 1.0 / radius } else { 0.0 }, contact.curvature),
            }
        };
        Some([touch(entry.left, 1.0), touch(entry.right, -1.0)])
    }

    /// Sets the rows for the coming step from `rails` under the wheelset. False where the body is gone, the cursor's
    /// edge is not in the network, or the world refused a row.
    pub fn prepare(&mut self, world: &mut World, rails: &Rails<'_>) -> bool {
        let held = ExternalKind::Bounded { cap: self.brake, slope: 0.0, rate: 0.0 };
        if !world.set_external_row(self.hinge, held) {
            return false;
        }
        let Some(touches) = self.touches(world, rails) else { return false };
        let Some(pose) = world.pose(self.axle.body) else { return false };
        let speed = self.speed.abs();
        let mut ok = true;
        for (k, touch) in touches.into_iter().enumerate() {
            let Some(wheel) = self.wheels.get_mut(k) else { continue };
            ok &= set(world, wheel, &touch, (self.axle.body, pose.position), speed, rails);
        }
        ok
    }
}

/// One wheel's rows: a Hertz normal, and two creep rows through the contact's tangential stiffness, paired at `μ N`.
fn set(
    world: &mut World,
    wheel: &mut Wheel,
    touch: &Touch,
    (body, centre): (BodyId, DVec3),
    speed: f64,
    rails: &Rails<'_>,
) -> bool {
    let modulus = contact_modulus((Pascals::new(STEEL.0), STEEL.1), (Pascals::new(STEEL.0), STEEL.1));
    let Some(reference) = patch(Newtons::new(REFERENCE), touch.curvature, modulus) else { return idle(world, wheel) };
    let scale = reference.approach.value();
    // The load at an approach, `N = N_ref (δ / δ_ref)^(3/2)`, and the normal row's stiffness its tangent `3 N / (2 δ)`;
    // a wheel clear of its rail by a gap is held off until the gap closes, at the stiffness of a light touch.
    let at = |delta: f64| REFERENCE * pow(delta / scale, 1.5);
    let light = scale * pow(LIGHT / REFERENCE, 2.0 / 3.0);
    let (stiffness, position, load) = if touch.approach > light {
        let load = at(touch.approach);
        let k = 1.5 * load / touch.approach;
        (k, -load / k, load)
    } else {
        (1.5 * LIGHT / light, -touch.approach, 0.0)
    };
    let normal = ExternalKind::Compliant { stiffness, damping: 0.0, position, least: 0.0, most: f64::INFINITY };
    let Some(contact) = patch(Newtons::new(load.max(LIGHT)), touch.curvature, modulus) else {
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
    let head = rails.head;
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
    let creep = force(&rolling, Creepage { longitudinal: wx / v, lateral: wy / v, ..Creepage::default() }, &head);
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
        drift: 0.0,
        cap,
    };
    let along = series(0, tread(wx, creep.longitudinal.value(), linear * c.c11));
    let across = series(1, tread(wy, creep.lateral.value(), linear * c.c22));
    let lever = touch.point - centre;
    let side = |dir: DVec3| [RowSide::Body { body, force: dir, point: centre, moment: lever.cross(dir) }];
    let [n, t, s] = touch.frame;
    let [r_normal, r_along, r_across] = wheel.rows;
    wheel.state.point = touch.point;
    wheel.state.dirs = [t, s];
    world.set_external_row_sides(r_normal, &side(n))
        && world.set_external_row_sides(r_along, &side(t))
        && world.set_external_row_sides(r_across, &side(s))
        && world.set_external_row(r_normal, normal)
        && world.set_external_row(r_along, along)
        && world.set_external_row(r_across, across)
}

/// A wheel with no contact this step: its rows carry nothing and its patch forgets.
fn idle(world: &mut World, wheel: &mut Wheel) -> bool {
    wheel.state = State::default();
    let [r_normal, r_along, r_across] = wheel.rows;
    world.set_external_row(r_normal, IDLE_NORMAL)
        && world.set_external_row(r_along, IDLE_SERIES)
        && world.set_external_row(r_across, IDLE_SERIES)
}
