//! People who give way to vehicles (`person-body-balance.md` §5: "hard yield / step back onto kerb").
//!
//! - **Before the lane.** A walker who means to cross a moving vehicle's lane takes the gap only if it is long enough:
//!   the *Highway Capacity Manual*'s critical headway, the lane's width at their own speed and [`MARGIN`] seconds to
//!   look and start (HCM 2010, chapter 19, equation 19-69). Otherwise they walk up to the lane's edge and stand there
//!   until it has gone by.
//! - **In the lane.** One who is caught on it goes on or steps back, whichever has them off it sooner, as fast as they
//!   go.
//! - **A vehicle that stands** is a wall: walkers go along it to its nearer corner and round, held off its side by
//!   Helbing & Molnár's push of a border (`U⁰ = 10 m²/s²`, `R = 0.2 m`; *Phys. Rev. E* 51, 1995, equation 5 and its
//!   values).

use kn_math::{DVec3, det};

/// The seconds a walker keeps in hand to look and to start: the manual's.
pub const MARGIN: f64 = 3.0;
/// How far ahead in time a walker looks for a vehicle, s: past any gap they would refuse on one lane.
const LOOKS: f64 = 12.0;
/// Under this speed a vehicle is taken as standing, m/s.
const STANDS: f64 = 0.3;
/// Half a walker's breadth and the room they leave, m (an estimate).
const ROOM: f64 = 0.5;
/// How near a standing vehicle's side a walker begins to go along it, m.
const ALONG: f64 = 1.0;
/// The time in which a walker comes to a stand at the lane's edge, s: the drive's own relaxation.
const STOPS: f64 = 0.5;
/// How far over the edge one still counts as standing at it, m: half a foot's length and more.
const EDGE: f64 = 0.25;
/// A border's push, m²/s², and its range, m.
const BORDER: (f64, f64) = (10.0, 0.2);

/// A vehicle, as a walker sees one: a box on the ground.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Vehicle {
    /// The middle of its footprint.
    pub position: DVec3,
    /// Its velocity over the ground, m/s.
    pub velocity: DVec3,
    /// Which way its nose points: a unit vector on the ground.
    pub nose: DVec3,
    /// Half its length and half its width, m.
    pub half: [f64; 2],
}

/// The velocity at which a walker at `at`, who means to go at `desired` and goes no faster than `fastest`, does go
/// among `vehicles`; and the push of their sides, m/s².
#[must_use]
pub fn give_way(at: DVec3, desired: DVec3, fastest: f64, vehicles: &[Vehicle]) -> (DVec3, DVec3) {
    let (mut go, mut push) = (desired, DVec3::ZERO);
    for v in vehicles {
        let from = DVec3::new(at.x - v.position.x, 0.0, at.z - v.position.z);
        let speed = det::hypot(v.velocity.x, v.velocity.z);
        let reach = v.half[0] + v.half[1] + speed * LOOKS + 2.0;
        if from.length_squared() > reach * reach {
            continue;
        }
        push += border(from, v);
        go = if speed > STANDS {
            let ahead = DVec3::new(v.velocity.x, 0.0, v.velocity.z) / speed;
            before(from, go, fastest, (ahead, speed), reaches(v, ahead))
        } else {
            round(from, go, v)
        };
    }
    (go, push)
}

/// How far the box of `v` reaches along `ahead` and across it, m.
fn reaches(v: &Vehicle, ahead: DVec3) -> [f64; 2] {
    let (along, over) = (v.nose.dot(ahead).abs(), v.nose.cross(ahead).length());
    [v.half[0] * along + v.half[1] * over, v.half[0] * over + v.half[1] * along]
}

/// Whether the walker at `from` the vehicle's middle crosses before a vehicle going `ahead` at `speed`, waits for it or
/// gets out of its way.
fn before(from: DVec3, go: DVec3, fastest: f64, (ahead, speed): (DVec3, f64), [long, wide]: [f64; 2]) -> DVec3 {
    let across = DVec3::new(-ahead.z, 0.0, ahead.x);
    let (along, off) = (from.dot(ahead), from.dot(across));
    let lane = wide + ROOM;
    // Its nose comes level after `comes`, its tail is past after `gone`.
    let (comes, gone) = ((along - long - ROOM) / speed, (along + long + ROOM) / speed);
    if gone < 0.0 || comes > LOOKS {
        return go;
    }
    let crossing = go.dot(across);
    if off.abs() < lane - EDGE {
        // In the lane: on, or back, whichever is off it sooner.
        let side = if off + 0.1 * crossing >= 0.0 { 1.0 } else { -1.0 };
        let on = if crossing > 0.0 { lane - off } else { lane + off };
        let clears = crossing.abs() > 0.1 && on / fastest.max(0.1) < comes;
        let way = if clears { crossing.signum() } else { side };
        return across * (way * fastest);
    }
    // Beside it: how fast they near its lane, and when they would be on it and off it again.
    let nears = -crossing * off.signum();
    if nears <= 0.0 {
        return go;
    }
    let edge = off.abs() - lane;
    let (on, over) = (edge / nears, (edge + 2.0 * lane) / nears);
    if on > gone || over + MARGIN < comes {
        return go;
    }
    // The gap is too short: up to the edge and no farther.
    let slow = nears.min(edge / STOPS).max(-fastest);
    go + across * (off.signum() * (nears - slow))
}

/// The way round a standing vehicle.
fn round(from: DVec3, go: DVec3, v: &Vehicle) -> DVec3 {
    let side = DVec3::new(-v.nose.z, 0.0, v.nose.x);
    let (x, y) = (from.dot(v.nose), from.dot(side));
    let [long, wide] = [v.half[0] + ROOM, v.half[1] + ROOM];
    let (past_x, past_y) = (x.abs() - long, y.abs() - wide);
    let speed = go.length();
    // Along a side, or along an end, if they mean to go into it.
    if past_x < 0.0 && past_y < ALONG && past_y >= past_x && go.dot(side) * y < 0.0 {
        let way = corner(go.dot(v.nose), x, speed);
        return v.nose * (way * speed) + side * (go.dot(side).abs().min(past_y.max(0.0) / STOPS) * -y.signum());
    }
    if past_y < 0.0 && past_x < ALONG && past_x > past_y && go.dot(v.nose) * x < 0.0 {
        let way = corner(go.dot(side), y, speed);
        return side * (way * speed) + v.nose * (go.dot(v.nose).abs().min(past_x.max(0.0) / STOPS) * -x.signum());
    }
    go
}

/// Which way along a side: the way they mean to go if they lean it, and otherwise to the nearer corner.
fn corner(lean: f64, at: f64, speed: f64) -> f64 {
    if lean.abs() > 0.2 * speed {
        lean.signum()
    } else if at >= 0.0 {
        1.0
    } else {
        -1.0
    }
}

/// The push of a vehicle's nearest side on a walker `from` its middle, m/s².
fn border(from: DVec3, v: &Vehicle) -> DVec3 {
    let side = DVec3::new(-v.nose.z, 0.0, v.nose.x);
    let (x, y) = (from.dot(v.nose), from.dot(side));
    let nearest = v.nose * x.clamp(-v.half[0], v.half[0]) + side * y.clamp(-v.half[1], v.half[1]);
    let off = from - nearest;
    let d = off.length();
    if d > 1e-6 && d < 1.5 { off / d * (BORDER.0 / BORDER.1 * det::exp(-d / BORDER.1)) } else { DVec3::ZERO }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A van 5 m by 2 m coming along x at `speed` from `far` m off; a walker sets off across its lane at 1.3 m/s from 5
    /// m beside it. How near its box they come, and how long they need to be 5 m beyond.
    fn meets(far: f64, speed: f64) -> (f64, f64) {
        let h = 1.0 / 30.0;
        let mut van = Vehicle {
            position: DVec3::new(-far, 0.0, 0.0),
            velocity: DVec3::X * speed,
            nose: DVec3::X,
            half: [2.5, 1.0],
        };
        let (mut at, mut v) = (DVec3::new(0.0, 0.0, -5.0), DVec3::Z * 1.3);
        let mut nearest = f64::MAX;
        for k in 0..3_000_u32 {
            let (go, push) = give_way(at, DVec3::Z * 1.3, 1.69, &[van]);
            v += ((go - v) / 0.5 + push) * h;
            at += v * h;
            van.position += van.velocity * h;
            let off = at - van.position;
            nearest = nearest.min(det::hypot((off.x.abs() - 2.5).max(0.0), (off.z.abs() - 1.0).max(0.0)));
            if at.z > 5.0 {
                return (nearest, f64::from(k) * h);
            }
        }
        (nearest, f64::INFINITY)
    }

    /// The lane is 3 m wide to a walker and starts 3.5 m from where they stand: at 1.3 m/s they are off it after 5.0 s,
    /// and want 3 more in hand. A van whose nose is 8.5 s off lets them cross without a pause, hurrying over it: 7 m at
    /// 1.3 and 3 at 1.69 take 7.2 s; one 6 s off has them wait at the edge until its tail is by, 6.6 s, and cross then.
    /// A van that stands across their way is walked round.
    #[test]
    fn a_walker_takes_a_long_gap_and_waits_out_a_short_one() {
        let (clear, quick) = meets(8.5 * 10.0 + 3.0, 10.0);
        assert!(clear > 10.0 && (quick - 7.2).abs() < 0.15, "{clear} m, {quick} s");
        let (near, waited) = meets(6.0 * 10.0 + 3.0, 10.0);
        println!("waits {waited} s, {near} m off it");
        assert!((0.4..0.8).contains(&near) && (waited - (6.6 + 6.5 / 1.3)).abs() < 1.0, "{near} m, {waited} s");
        let (near, round) = meets(0.5, 0.0);
        println!("round it in {round} s, {near} m off it");
        assert!(near > 0.2 && round < 14.0, "{near} m, {round} s");
    }

    /// Caught 0.3 m into the lane with a van 1.5 s off, a walker steps back: 0.3 m, where on is 2.7. Past its middle
    /// they go on.
    #[test]
    fn one_caught_in_the_lane_leaves_it_the_short_way() {
        let van = Vehicle {
            position: DVec3::new(-18.0, 0.0, 0.0),
            velocity: DVec3::X * 10.0,
            nose: DVec3::X,
            half: [2.5, 1.0],
        };
        let go = |z: f64| give_way(DVec3::new(0.0, 0.0, z), DVec3::Z * 1.3, 1.69, &[van]).0;
        assert!((go(-1.2) - DVec3::Z * -1.69).length() < 1e-9, "{}", go(-1.2));
        assert!((go(0.4) - DVec3::Z * 1.69).length() < 1e-9, "{}", go(0.4));
    }
}
