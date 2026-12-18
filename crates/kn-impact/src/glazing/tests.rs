//! IMP-05: the same 20 J blow on a toughened side pane and a laminated windscreen.

use super::{Glazing, Kind, Pane};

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
