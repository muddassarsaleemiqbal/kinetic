//! Programs against truth tables and a stopwatch.

use kn_units::Seconds;

use super::{Controller, Place, Program};

const DT: Seconds = Seconds::new(0.01);

fn runs(text: &str) -> Controller {
    Controller::new(Program::read(text).unwrap())
}

/// Start and stop buttons with a contact that holds itself in, and a second output five seconds behind the first.
#[test]
fn a_starter_holds_itself_in() {
    let mut c = runs("LD I0 // start\nOR Q0\nANDN I1 // stop\nST Q0\nTON T0 5s\n\nLD T0\nST Q1\n");
    assert_eq!(c.scan(0b01, DT), 0b01);
    let mut scans = 1;
    while c.scan(0, DT) == 0b01 {
        scans += 1;
    }
    assert_eq!(scans, 499, "five seconds are five hundred scans, the last with both on");
    // Both pressed is stop: the second goes with the first, in the same scan.
    assert_eq!(c.scan(0b11, DT), 0);
}

/// `(I0 or I1) and (I2 or not I3)`, all sixteen ways, and an exclusive or turned about.
#[test]
fn blocks_join() {
    let mut c = runs("LD I0\nOR I1\nLD I2\nORN I3\nANB\nST Q0\nLD I0\nXOR I1\nNOT\nST Q1");
    let mut d = runs("LD I0\nAND I1\nLD I2\nANDN I3\nORB\nSTN Q0");
    for word in 0..16_u32 {
        let [a, b, x, y] = [1, 2, 4, 8].map(|m| word & m != 0);
        let want = u32::from((a || b) && (x || !y)) | u32::from(a == b) << 1;
        assert_eq!(c.scan(word, DT), want, "{word:04b}");
        assert_eq!(d.scan(word, DT), u32::from(!((a && b) || (x && !y))), "{word:04b}");
    }
}

/// Edges last a scan, a latch keeps, and a counter counts comings on, not scans, until it is cleared.
#[test]
fn edges_latches_and_counters() {
    let mut c = runs(
        "LD I0\nUP\nST Q0\nS M3\nLD I0\nDN\nST Q1\nLD I0\nCTU C0 3\nLD C0\nST Q2\nLD I1\nR C0\nR M3\nLD M3\nST Q3",
    );
    let mut seen = Vec::new();
    for on in [1, 1, 0, 0, 1, 0, 1, 1] {
        seen.push(c.scan(on, DT));
    }
    assert_eq!(seen, [0b1001, 0b1000, 0b1010, 0b1000, 0b1001, 0b1010, 0b1101, 0b1100]);
    assert_eq!(c.count(0), 3);
    assert_eq!(c.scan(0b11, DT), 0b0100, "cleared at the scan's end, after the rung that reads it");
    assert_eq!((c.scan(0b01, DT), c.count(0), c.on(Place::Memory(3))), (0, 0, false));
}

/// Losing its supply it forgets, and starts from nothing.
#[test]
fn a_stopped_controller_forgets() {
    let mut c = runs("LD I0\nS M0\nLD M0\nST Q0");
    assert_eq!(c.scan(1, DT), 1);
    c.stop();
    assert_eq!((c.outputs(), c.scan(0, DT)), (0, 0));
}

/// Every wrong line is named, and why.
#[test]
fn wrong_programs_are_refused_by_line() {
    for (text, line, says) in [
        ("AND I0\nST Q0", 1, "begins with LD"),
        ("LD I0\nFOO Q0", 2, "FOO"),
        ("LD I0\n\nST I3", 3, "outputs and memory"),
        ("LD I0\nANB\nST Q0", 2, "two blocks"),
        ("LD I0\nLD I1\nST Q0", 3, "left over"),
        ("LD I0\nST Q0\nAND I1", 3, "ended"),
        ("LD I0\nST Q99", 2, "last is Q31"),
        ("LD I0\nTON T0 5", 2, "no time"),
        ("LD I0\nTON Q0 5s", 2, "timer"),
        ("LD I0 I1", 1, "takes 1"),
        ("LD Z4", 1, "no place"),
        ("LD I0\nCTU C0", 2, "count"),
    ] {
        let fault = Program::read(text).unwrap_err();
        assert!(fault.line == line && fault.what.contains(says), "{text:?}: {fault}");
    }
    assert!(Program::read("// nothing\n\n").unwrap().is_empty());
}

/// Four thousand programs made at random are read or refused, some of each, and what is read runs.
#[test]
fn no_text_breaks_it() {
    let lines = [
        "LD I0",
        "LD T0",
        "AND I1",
        "ORN Q1",
        "XOR M2",
        "ANB",
        "ORB",
        "NOT",
        "UP",
        "DN",
        "ST Q1",
        "STN M2",
        "S M3",
        "R C1",
        "TON T0 5ms",
        "TOF T1 1s",
        "CTU C1 3",
        "ST I0",
        "",
    ];
    let mut seed = 7_u64;
    let mut read = 0;
    for _ in 0..4_000 {
        let mut text = String::from("LD I2\n");
        for _ in 0..8 {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            text += lines[usize::try_from(seed >> 40).unwrap() % lines.len()];
            text += "\n";
        }
        if let Ok(p) = Program::read(&text) {
            read += 1;
            let mut c = Controller::new(p);
            for k in 0..4 {
                c.scan(k, DT);
            }
        }
    }
    println!("{read} of 4,000 read");
    assert!((100..3_900).contains(&read));
}
