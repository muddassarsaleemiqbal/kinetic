//! Which entities something holds at full detail, and why (`lod.md` §3.1): the pins that follow from where things are and how they move. Boarding a
//! machine and putting an instrument on it are the caller's to say, as nothing here can see them; the other six are found from the site itself.
//!
//! - **Flow view:** what its focus touches.
//! - **Camera feeds:** the first thing on a feed's axis, while it fills more than 8° of the picture.
//! - **Reach:** what stands within 15 m of a player on foot.
//! - **A fault under way:** as each entity says of itself.
//! - **Contact:** what the guard of a thing pinned by any of these meets, or whose own guard meets it: each thing's box grown by 2 m and by what it can move in eight steps
//!   (`lod-mechanical.md` §7.2). It is not passed on, or one pinned machine would pin a whole site.
//! - **Tethers:** everything coupled to a pinned entity, however many couplings away, since they promote together.
//!
//! All in whole millimetres, so any machine finds the same.

use kn_lod_core::{PinMask, SimEntityId};

use crate::score::distance;

/// A player on foot reaches this far with a tool, mm.
const REACH: u64 = 15_000;
/// A thing in a feed is held while it fills more than this of the picture: 8°, in thousandths of a radian.
const FILLS: i128 = 140;
/// The guard round a thing: 2 m, and eight 240 Hz steps of its speed, a thirtieth of a second.
const GUARD: u64 = 2_000;
const STEPS: u64 = 30;

/// One entity as it stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Thing {
    /// Which it is.
    pub id: SimEntityId,
    /// Where it is, mm, and the radius of the sphere round it.
    pub at: [i64; 3],
    /// See [`Thing::at`].
    pub radius: u64,
    /// How fast it goes, mm/s.
    pub speed: u64,
    /// Whether a crash, a fire, a short or a break is under way in it.
    pub fault: bool,
    /// The pins the caller knows of: who sits in it, and what instrument is on it.
    pub given: PinMask,
}

/// A camera feed or a player's optics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Feed {
    /// Where it is, and any point on its axis ahead of it, mm.
    pub at: [i64; 3],
    /// See [`Feed::at`].
    pub aims: [i64; 3],
    /// How many times it magnifies, in tenths.
    pub zoom: u32,
}

/// Who watches.
#[derive(Clone, Copy, Debug, Default)]
pub struct Watch<'a> {
    /// The player, while on foot, mm.
    pub on_foot: Option<[i64; 3]>,
    /// The flow view's focus and its radius, mm.
    pub flow: Option<([i64; 3], u64)>,
    /// The feeds.
    pub feeds: &'a [Feed],
}

/// The pins of `things`, in their order, under `watch`, with the `ties` between those that are coupled by a hitch, a sling, a coupler or a hose.
#[must_use]
pub fn pins(watch: &Watch, things: &[Thing], ties: &[(SimEntityId, SimEntityId)]) -> Vec<PinMask> {
    let near = |a: [i64; 3], b: &Thing, within: u64| distance(a, b.at) <= u128::from(within) + u128::from(b.radius);
    let filmed: Vec<SimEntityId> = watch.feeds.iter().filter_map(|feed| in_shot(feed, things)).collect();
    let mut out: Vec<PinMask> = things
        .iter()
        .map(|t| {
            let when = |yes: bool, pin: PinMask| if yes { pin } else { PinMask::NONE };
            t.given
                .with(when(watch.on_foot.is_some_and(|p| near(p, t, REACH)), PinMask::PLAYER_REACH_TOOL))
                .with(when(watch.flow.is_some_and(|(p, r)| near(p, t, r)), PinMask::FLOW_VIEW_TARGET))
                .with(when(filmed.contains(&t.id), PinMask::CAMERA_FOCUS_ZOOM))
                .with(when(t.fault, PinMask::ACTIVE_TRANSIENT_FAULT))
        })
        .collect();
    let guard = |t: &Thing| GUARD + t.speed / STEPS;
    let held: Vec<&Thing> = things.iter().zip(&out).filter(|(_, pin)| pin.any()).map(|(t, _)| t).collect();
    let met: Vec<bool> = things
        .iter()
        .map(|t| held.iter().any(|h| h.id != t.id && near(h.at, t, h.radius + guard(h).max(guard(t)))))
        .collect();
    for (pin, met) in out.iter_mut().zip(met) {
        if met {
            *pin = pin.with(PinMask::CONTACT_PROXIMITY);
        }
    }
    tether(things, ties, &mut out);
    out
}

/// Pins everything coupled to what is pinned already.
fn tether(things: &[Thing], ties: &[(SimEntityId, SimEntityId)], out: &mut [PinMask]) {
    let place = |id: SimEntityId| things.iter().position(|t| t.id == id);
    let ends: Vec<(usize, usize)> = ties.iter().filter_map(|(a, b)| Some((place(*a)?, place(*b)?))).collect();
    let mut again = true;
    while again {
        again = false;
        for &(a, b) in &ends {
            let any = |k: usize, out: &[PinMask]| out.get(k).is_some_and(|p| p.any());
            for (from, to) in [(a, b), (b, a)] {
                if any(from, out)
                    && !any(to, out)
                    && let Some(pin) = out.get_mut(to)
                {
                    *pin = PinMask::COUPLED_TETHER;
                    again = true;
                }
            }
        }
    }
}

/// The nearest of `things` that `feed`'s axis goes through, if it fills enough of the picture.
fn in_shot(feed: &Feed, things: &[Thing]) -> Option<SimEntityId> {
    let less = |a: [i64; 3], b: [i64; 3]| {
        let mut out = [0_i128; 3];
        for (o, (a, b)) in out.iter_mut().zip(a.iter().zip(&b)) {
            *o = i128::from(*a) - i128::from(*b);
        }
        out
    };
    let dot = |a: &[i128; 3], b: &[i128; 3]| a.iter().zip(b).map(|(x, y)| x * y).sum::<i128>();
    let axis = less(feed.aims, feed.at);
    let long = dot(&axis, &axis);
    let hit = |t: &&Thing| {
        let to = less(t.at, feed.at);
        let (along, radius) = (dot(&to, &axis), i128::from(t.radius));
        // |to|² − along² / |axis|² ≤ R², in whole numbers.
        along > 0 && (dot(&to, &to) - radius * radius) * long <= along * along
    };
    let nearest = things.iter().filter(hit).min_by_key(|t| (distance(feed.at, t.at), t.id))?;
    let far = i128::try_from(distance(feed.at, nearest.at)).ok()?;
    let fills = 2 * i128::from(nearest.radius) * i128::from(feed.zoom) * 100;
    (fills > FILLS * far).then_some(nearest.id)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn thing(id: u64, x: i64) -> Thing {
        Thing { id: SimEntityId(id), at: [x, 0, 0], radius: 3_000, ..Thing::default() }
    }

    /// Five machines of 3 m, in a row: at 0, 10, 30, 60 and 100 m. Each reason alone holds what it should and names it.
    #[test]
    fn every_reason_holds_its_own() {
        let row = [0, 10_000, 30_000, 60_000, 100_000];
        let mut things: Vec<Thing> = (0..).zip(row).map(|(id, x)| thing(id, x)).collect();
        let none = PinMask::NONE;
        assert!(pins(&Watch::default(), &things, &[]).iter().all(|p| !p.any()));
        // On foot 17.9 m short of the one at 60 m: it is in reach, and the one at 30 m, 12.1 m behind them.
        let on_foot = Watch { on_foot: Some([42_100, 0, 0]), ..Watch::default() };
        let reach = PinMask::PLAYER_REACH_TOOL;
        assert_eq!(pins(&on_foot, &things, &[]), [none, none, reach, reach, none]);
        let flow = Watch { flow: Some(([30_000, 0, 0], 1_000)), ..Watch::default() };
        assert_eq!(pins(&flow, &things, &[])[2], PinMask::FLOW_VIEW_TARGET);
        // A feed 40 m behind the row, looking along it: 6 m at 40 m are 8.6°, and from 60 m 5.7°, or twice that at two times.
        let feed = |back: i64, zoom: u32| Feed { at: [-back, 0, 0], aims: [0, 0, 0], zoom };
        for (back, zoom, held) in [(40_000, 10, true), (60_000, 10, false), (60_000, 20, true)] {
            let feeds = [feed(back, zoom)];
            let got = pins(&Watch { feeds: &feeds, ..Watch::default() }, &things, &[]);
            assert_eq!(got[0] == PinMask::CAMERA_FOCUS_ZOOM, held, "{back} mm at {zoom}");
        }
        // One on fire holds itself, and the one that comes at it within 2 m and a thirtieth of its speed.
        things[0].fault = true;
        assert_eq!(pins(&Watch::default(), &things, &[])[..2], [PinMask::ACTIVE_TRANSIENT_FAULT, none]);
        things[1].speed = 61_000;
        assert_eq!(pins(&Watch::default(), &things, &[])[1], PinMask::CONTACT_PROXIMITY);
        // What is coupled to it goes with it, and what is coupled to that.
        let tie = |a: u64, b: u64| (SimEntityId(a), SimEntityId(b));
        let got = pins(&Watch::default(), &things, &[tie(4, 3), tie(0, 3)]);
        assert_eq!(got[2..], [none, PinMask::COUPLED_TETHER, PinMask::COUPLED_TETHER]);
    }
}
