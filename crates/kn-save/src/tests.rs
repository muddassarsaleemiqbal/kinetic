//! A value of every kind the form holds round-trips bit for bit.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use super::{Error, from_bytes, to_bytes};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
enum Kind {
    Still,
    Moving(f64),
    Pair(u8, i64),
    Named { at: [f64; 3], tag: Option<char> },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Sample {
    flags: (bool, bool),
    small: i16,
    big: u128,
    text: String,
    list: Vec<Kind>,
    map: BTreeMap<u32, Option<f32>>,
    unit: (),
}

fn sample() -> Sample {
    Sample {
        flags: (true, false),
        small: -7,
        big: u128::MAX - 3,
        text: "über 2 m/s".into(),
        list: vec![
            Kind::Still,
            Kind::Moving(-0.0),
            Kind::Pair(255, i64::MIN),
            Kind::Named { at: [f64::INFINITY, f64::MIN_POSITIVE, 1.0 / 3.0], tag: Some('λ') },
        ],
        map: [(3, None), (1, Some(f32::NEG_INFINITY))].into_iter().collect(),
        unit: (),
    }
}

#[test]
fn every_kind_of_value_reads_back_the_same() {
    let bytes = to_bytes(&sample()).unwrap();
    let back: Sample = from_bytes(&bytes).unwrap();
    assert_eq!(back, sample());
    // A negative zero keeps its sign.
    assert!(matches!(back.list[1], Kind::Moving(z) if z.to_bits() == (-0.0f64).to_bits()));
}

#[test]
fn a_nan_keeps_its_bits() {
    let odd = f64::from_bits(0x7ff8_0000_dead_beef);
    let back: f64 = from_bytes(&to_bytes(&odd).unwrap()).unwrap();
    assert_eq!(back.to_bits(), odd.to_bits());
}

#[test]
fn a_bad_save_is_refused() {
    let bytes = to_bytes(&sample()).unwrap();
    assert_eq!(from_bytes::<Sample>(&bytes[..bytes.len() - 1]), Err(Error::Ended));
    let mut longer = bytes.clone();
    longer.push(0);
    assert_eq!(from_bytes::<Sample>(&longer), Err(Error::Trailing(1)));
    assert_eq!(from_bytes::<Sample>(b"nope0000"), Err(Error::NotASave));
    let mut other = bytes;
    other[4] = 99;
    assert_eq!(from_bytes::<Sample>(&other), Err(Error::Version(99)));
}

/// An array longer than `serde`'s own 32, alone, in a list and indexed, round-trips; a short one is refused.
#[test]
fn long_arrays_round_trip() {
    #[derive(serde::Serialize, serde::Deserialize, PartialEq, Debug)]
    struct Blocks {
        #[serde(with = "crate::array")]
        one: [f64; 36],
        #[serde(with = "crate::array::vec")]
        list: Vec<[f64; 36]>,
        #[serde(with = "crate::array::pairs")]
        indexed: Vec<(usize, [f64; 36])>,
    }
    let mut a = [0.0; 36];
    let mut x = -3.0;
    for v in &mut a {
        *v = x;
        x += 0.5;
    }
    let b = Blocks { one: a, list: vec![a, [7.0; 36]], indexed: vec![(4, a)] };
    let bytes = crate::to_bytes(&b).unwrap();
    assert_eq!(crate::from_bytes::<Blocks>(&bytes).unwrap(), b);
    assert_eq!(bytes.len(), 8 + 36 * 8 + 8 + 2 * 36 * 8 + 8 + 8 + 36 * 8);
    let short = crate::to_bytes(&[1.0_f64; 3]).unwrap();
    #[derive(serde::Deserialize, Debug)]
    struct Four(#[serde(with = "crate::array")] [f64; 4]);
    assert!(crate::from_bytes::<Four>(&short).map(|f| f.0).is_err());
}
