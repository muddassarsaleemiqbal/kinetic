//! IMP-05: the same 20 J blow on a toughened side pane and a laminated windscreen; a pane in a wound frame.

use kn_units::Meters;

use super::{Glazing, Kind, Pane, Rebate};

/// IMP-05: a 4 mm toughened side pane (dicing at 15 J blunt) and a 5.5 mm laminated windscreen (a ply cracks at
/// 5 J, the interlayer tears at 250 J) each take 20 J: the side pane dices and opens its whole frame; the windscreen
/// cracks into a web and stays shut. Struck again at 300 J it tears a breach of 1.2 times a 10 cm square.
#[test]
fn imp_05_toughened_dices_and_laminated_holds() {
    let mut side = Glazing::new(Kind::Toughened { dice: 15.0 });
    let mut screen = Glazing::new(Kind::Laminated { crack: 5.0, tear: 250.0 });
    side.strike(20.0);
    screen.strike(20.0);
    let frame = 0.4;
    assert_eq!(side.pane, Pane::Diced);
    assert!((side.open(frame) - frame).abs() < f64::EPSILON);
    assert!(matches!(screen.pane, Pane::Cracked { density } if density > 0.0), "{:?}", screen.pane);
    assert!(screen.open(frame) == 0.0);
    screen.strike(300.0);
    assert!(matches!(screen.pane, Pane::Torn { .. }), "{:?}", screen.pane);
    assert!((screen.open(frame) - 0.012).abs() < 1e-12, "{}", screen.open(frame));
}

/// A frame wound out of its plane winds its pane with it from the start: one corner of a 4 mm laminated pane of
/// 0.9 × 0.6 m brought 0.259 m off the others' plane puts 55 MPa on its faces, `G t w / (b h)`, so a cab's frame may wind
/// a hand's breadth and leave its glass whole.
#[test]
fn a_wound_frame_winds_its_pane() {
    let rebate = Rebate {
        size: [0.9, 0.6].map(Meters::new),
        thickness: Meters::new(0.004),
        gaps: [0.005, 0.004].map(Meters::new),
    };
    let warp: f64 = 55e6 * 2.44 / 70e9 * 0.9 * 0.6 / 0.004;
    assert!((warp - 0.259).abs() < 1e-3, "{warp}");
    let mut pane = Glazing::new(Kind::Laminated { crack: 5.0, tear: 250.0 });
    pane.rack(&rebate, 0.02, Meters::new(0.999 * warp));
    assert_eq!(pane.pane, Pane::Intact);
    pane.rack(&rebate, 0.02, Meters::new(1.001 * warp));
    assert!(matches!(pane.pane, Pane::Cracked { density } if density < 0.01), "{pane:?}");
}

/// Plastic panes: the 20 J that dices a toughened pane does nothing to a forestry cab's polycarbonate and runs a crack in a
/// canopy's acrylic, which the same again nearly breaks and a third goes through. A frame leaning a twentieth, that breaks glass at a
/// two-hundredth past its gaps, leaves both whole; at a tenth past them the polycarbonate, at 86 MPa against the 62 it yields at, stays bowed,
/// and the acrylic has cracked at 117 against 72.
#[test]
fn plastic_panes_bow_and_crack_where_glass_is_gone() {
    let (mut cab, mut canopy) = (Glazing::new(Kind::FORESTRY), Glazing::new(Kind::CANOPY));
    cab.strike(20.0);
    canopy.strike(20.0);
    assert!(cab.pane == Pane::Intact && matches!(canopy.pane, Pane::Cracked { .. }), "{canopy:?}");
    canopy.strike(20.0);
    assert!(canopy.open(1.0) == 0.0, "{canopy:?}");
    canopy.strike(20.0);
    assert!(matches!(canopy.pane, Pane::Torn { .. }), "{canopy:?}");
    cab.strike(100.0);
    assert!(matches!(cab.pane, Pane::Bowed { share } if (share - 0.4).abs() < 1e-12), "{cab:?}");
    cab.strike(160.0);
    assert!(cab.open(1.0) > 0.01, "{cab:?}");

    let gaps = [0.0025, 0.0025].map(Meters::new);
    let rebate = Rebate { size: [0.5, 0.5].map(Meters::new), thickness: Meters::new(0.005), gaps };
    let mut panes = [Kind::Toughened { dice: 15.0 }, Kind::FORESTRY, Kind::CANOPY].map(Glazing::new);
    let clear = rebate.clear();
    panes.iter_mut().for_each(|p| p.rack(&rebate, clear + 0.05, Meters::ZERO));
    assert_eq!(panes.map(|p| p.pane), [Pane::Diced, Pane::Intact, Pane::Intact]);
    panes.iter_mut().for_each(|p| p.rack(&rebate, clear + 0.1, Meters::ZERO));
    assert!(matches!(panes[1].pane, Pane::Bowed { share } if (share - 0.277).abs() < 1e-3), "{:?}", panes[1]);
    assert!(matches!(panes[2].pane, Pane::Cracked { .. }), "{:?}", panes[2]);
}
