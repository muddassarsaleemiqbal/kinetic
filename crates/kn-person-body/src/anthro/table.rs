//! One row of de Leva's table per segment (`person-body-balance.md` §1.2).

use crate::skeleton::Segment;

/// A segment's anthropometric row: fractions of the whole body's bare mass and stature.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Row {
    /// Its share of the bare body mass (de Leva 1996, Table 4).
    pub mass_fraction: f64,
    /// Its length over the stature.
    pub length_ratio: f64,
    /// Where its centre of mass lies along it, as a fraction of its length from de Leva's origin end: the vertex
    /// (head), the cervicale (torso), the omphalion (pelvis), and the proximal joint of a limb (the heel for the foot).
    pub com_fraction: f64,
    /// Its radii of gyration over its length: about the medio-lateral axis (de Leva's sagittal), the third axis
    /// (transverse), and its own long axis (longitudinal).
    pub gyration: [f64; 3],
    /// The workwear or boot it carries, kg (`docs/decisions.md` §339: jacket, trousers and steel-toe boots, 2.5 kg).
    pub gear_kg: f64,
}

const fn r(mass_fraction: f64, length_ratio: f64, com_fraction: f64, gyration: [f64; 3], gear_kg: f64) -> Row {
    Row { mass_fraction, length_ratio, com_fraction, gyration, gear_kg }
}

/// The row of `segment` (`person-body-balance.md` §1.2's table, from de Leva 1996, Table 4, male).
#[must_use]
pub const fn row(segment: Segment) -> Row {
    match segment {
        Segment::Pelvis => r(0.1117, 0.083, 0.612, [0.615, 0.551, 0.587], 0.40),
        Segment::Torso => r(0.3229, 0.261, 0.480, [0.372, 0.347, 0.191], 0.70),
        Segment::HeadNeck => r(0.0694, 0.139, 0.500, [0.303, 0.315, 0.261], 0.0),
        Segment::UpperArmLeft | Segment::UpperArmRight => r(0.0271, 0.161, 0.577, [0.285, 0.269, 0.158], 0.10),
        Segment::ForearmLeft | Segment::ForearmRight => r(0.0162, 0.153, 0.457, [0.276, 0.265, 0.121], 0.0),
        Segment::HandLeft | Segment::HandRight => r(0.0061, 0.106, 0.369, [0.288, 0.235, 0.184], 0.0),
        Segment::ThighLeft | Segment::ThighRight => r(0.1416, 0.241, 0.410, [0.329, 0.329, 0.149], 0.0),
        Segment::ShankLeft | Segment::ShankRight => r(0.0433, 0.247, 0.446, [0.255, 0.249, 0.103], 0.0),
        Segment::FootLeft | Segment::FootRight => r(0.0137, 0.152, 0.442, [0.257, 0.245, 0.124], 0.60),
    }
}
