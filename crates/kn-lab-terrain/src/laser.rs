//! Bench 4's rotating laser (`docs/decisions.md` §1017): its tripod and its head that goes round, the mast and the receiver on the dozer's blade, and the beam between them, drawn thin and red wherever the
//! laser sweeps, since the eye would not see it.

use bevy::prelude::*;
use kn_math::{DQuat, DVec3};
use kn_physics::{Pose, Shape};
use kn_shell::works::{Bit, IRON, Spin, Works};
use kn_shell::{Cast, Dress, Leap, Paint, Placed};
use kn_stress::terrain::benches::{Cabs, Hold};
use kn_stress::traction::dozer::{Beam, Guided};

use crate::sim::Lab;

/// How fast its head goes round, rad/s: ten times a second, drawn at a twentieth of that.
const ROUND: f64 = core::f64::consts::PI;
const YELLOW: Paint = Paint { rgb: [226, 178, 36], metal: false };
const RED: Paint = Paint { rgb: [230, 40, 30], metal: false };
const LAMPS: [Paint; 2] = [Paint { rgb: [60, 200, 80], metal: false }, Paint { rgb: [235, 140, 30], metal: false }];

/// A piece of it, by its place in the list.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Piece(usize);

/// The laser and its receiver as `guided` has them, the head turned by `turned`.
fn bits(guided: &Guided, [head, finder]: &[Pose; 2], turned: f64) -> Vec<Bit> {
    let mut out = Works::new(1.0);
    let top = head.position - DVec3::Y * 0.12;
    for k in 0..3 {
        let way = DQuat::from_rotation_y(core::f64::consts::TAU / 3.0 * f64::from(k)) * DVec3::X;
        out.rope(&[top, DVec3::new(top.x, 0.0, top.z) + way * 0.75], 0.03);
    }
    let round =
        Placed::at(head.position + DVec3::Y * 0.17).turned(DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2));
    let sweeps = guided.beam == Beam::Sweeping;
    out.shaft((0.10, 0.06), YELLOW, &round, Spin { angle: turned, rate: if sweeps { ROUND } else { 0.0 } });
    let up = finder.rotation * DVec3::Y;
    out.rope(&[finder.position - up * 1.6, finder.position], 0.05);
    let size = DVec3::new(0.09, 0.24, 0.09);
    let low = guided.low;
    let [on, off] = LAMPS;
    let lamp = if low.is_some_and(|l| l.abs() < 0.01) { on } else { off };
    out.put(
        Shape::cuboid(size),
        if low.is_some() { lamp } else { IRON },
        Placed::at(finder.position).turned(finder.rotation),
    );
    let far = if low.is_some() { finder.position + up * low.unwrap_or(0.0) } else { head.position + DVec3::X * 1e-3 };
    out.rope(&[head.position, if sweeps { far } else { head.position + DVec3::X * 1e-3 }], 0.012);
    if let Some(beam) = out.bits.last_mut() {
        beam.paint = RED;
    }
    out.bits
}

/// Draws it where the bench has one.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Piece>, mut turned: Local<f64>) {
    *turned = (*turned + ROUND * kn_shell::beat::BEAT.as_secs_f64()).rem_euclid(core::f64::consts::TAU);
    let guide = match &lab.hold {
        Some(Hold::Cabs(Cabs::Dozers(c))) if lab.drawn => c.readings().first().and_then(|r| r.guide),
        _ => None,
    };
    let parts = guide.map(|(guided, places)| bits(&guided, &places, *turned)).unwrap_or_default();
    let parts = parts.into_iter().enumerate().map(|(k, bit)| (Piece(k), bit.at, (bit.shape, bit.paint)));
    cast.show(parts, |(shape, paint), wardrobe| {
        let mesh = wardrobe.shape(shape);
        Some(Dress { mesh, paint: wardrobe.paint(paint), mark: None, leap: Leap::default() })
    });
}
