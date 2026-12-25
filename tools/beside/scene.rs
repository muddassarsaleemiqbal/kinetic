//! What both Rust runners share: reading a scene file and the command line, the clock, and writing what came out. The
//! format is described in `README.md`.

use std::collections::HashMap;
use std::io::Write as _;
use std::time::Instant;

/// One shape of a scene.
pub enum Form {
    Cuboid([f64; 3]),
    Ball(f64),
    /// Half width at the wide `-y` face, half height, half depth and taper, about its centre of mass.
    Wedge([f64; 3], f64),
    Hull(Vec<[f64; 3]>),
}

/// One body, its turn as `x y z w`.
pub struct Body {
    pub dynamic: bool,
    /// Bodies of one group above zero pass through one another.
    pub group: u32,
    pub density: f64,
    pub friction: f64,
    pub place: [f64; 3],
    pub turn: [f64; 4],
    pub velocity: [f64; 3],
    pub spin: [f64; 3],
    pub form: Form,
}

pub struct Joint {
    pub hinge: bool,
    pub a: usize,
    pub b: usize,
    pub at: [f64; 3],
    pub axis: [f64; 3],
}

pub struct Scene {
    pub gravity: [f64; 3],
    pub frames: usize,
    pub every: usize,
    pub bodies: Vec<Body>,
    pub joints: Vec<Joint>,
}

/// The next `N` numbers of a line.
fn take<const N: usize>(words: &mut std::str::SplitWhitespace<'_>) -> [f64; N] {
    core::array::from_fn(|_| words.next().and_then(|w| w.parse().ok()).expect("a number"))
}

fn whole(words: &mut std::str::SplitWhitespace<'_>) -> usize {
    words.next().and_then(|w| w.parse().ok()).expect("a whole number")
}

impl Scene {
    pub fn read(path: &str) -> Self {
        let text = std::fs::read_to_string(path).expect("the scene file");
        let mut s = Self { gravity: [0.0, -9.80665, 0.0], frames: 0, every: 0, bodies: Vec::new(), joints: Vec::new() };
        for line in text.lines() {
            let mut w = line.split_whitespace();
            match w.next() {
                Some("gravity") => s.gravity = take(&mut w),
                Some("frames") => s.frames = whole(&mut w),
                Some("every") => s.every = whole(&mut w),
                Some("body") => {
                    let dynamic = w.next() == Some("dynamic");
                    let group = u32::try_from(whole(&mut w)).expect("a group");
                    let [density, friction] = take(&mut w);
                    let (place, turn, velocity, spin) = (take(&mut w), take(&mut w), take(&mut w), take(&mut w));
                    let form = match w.next() {
                        Some("box") => Form::Cuboid(take(&mut w)),
                        Some("sphere") => Form::Ball(take::<1>(&mut w)[0]),
                        Some("wedge") => {
                            let half = take(&mut w);
                            Form::Wedge(half, take::<1>(&mut w)[0])
                        }
                        Some("hull") => {
                            let n = whole(&mut w);
                            Form::Hull((0..n).map(|_| take(&mut w)).collect())
                        }
                        other => panic!("no such shape: {other:?}"),
                    };
                    s.bodies.push(Body { dynamic, group, density, friction, place, turn, velocity, spin, form });
                }
                Some("joint") => {
                    let hinge = w.next() == Some("hinge");
                    let (a, b) = (whole(&mut w), whole(&mut w));
                    s.joints.push(Joint { hinge, a, b, at: take(&mut w), axis: take(&mut w) });
                }
                _ => {}
            }
        }
        s
    }
}

/// The command line's `key=value` words.
pub struct Options(HashMap<String, String>);

impl Options {
    pub fn read() -> Self {
        Self(std::env::args().skip(1).filter_map(|a| a.split_once('=').map(|(k, v)| (k.into(), v.into()))).collect())
    }

    pub fn text(&self, key: &str) -> &str {
        self.0.get(key).map_or("", String::as_str)
    }

    pub fn num(&self, key: &str, own: f64) -> f64 {
        self.0.get(key).and_then(|v| v.parse().ok()).unwrap_or(own)
    }

    pub fn count(&self, key: &str, own: usize) -> usize {
        self.0.get(key).and_then(|v| v.parse().ok()).unwrap_or(own)
    }

    #[allow(dead_code)]
    pub fn number(&self, key: &str, own: f64) -> f64 {
        self.0.get(key).and_then(|v| v.parse().ok()).unwrap_or(own)
    }
}

/// Steps the scene frame by frame, timing each, and writes the kept ones: `step` goes on a sixtieth of a second and
/// `state` gives a body's place, turn, velocity and spin.
pub fn run<W>(
    scene: &Scene,
    options: &Options,
    world: &mut W,
    step: impl Fn(&mut W),
    state: impl Fn(&W, usize) -> [f64; 13],
) {
    let mut out = std::io::BufWriter::new(std::fs::File::create(options.text("out")).expect("the output file"));
    let mut keep = |world: &W| {
        for x in (0..scene.bodies.len()).flat_map(|i| state(world, i)) {
            out.write_all(&x.to_le_bytes()).expect("writing");
        }
    };
    keep(world);
    let (cap, mut spent, mut finished) = (options.num("cap", 0.0), 0.0, true);
    let mut ms = Vec::with_capacity(scene.frames);
    for f in 1..=scene.frames {
        let t = Instant::now();
        step(world);
        let took = t.elapsed().as_secs_f64();
        ms.push(format!("{:.5}", took * 1e3));
        spent += took;
        let stop = cap > 0.0 && spent > cap;
        if (scene.every > 0 && f % scene.every == 0) || f == scene.frames || stop {
            keep(world);
        }
        if stop && f < scene.frames {
            finished = false;
            break;
        }
    }
    println!("{{\"whole\": {finished}, \"ms\": [{}]}}", ms.join(","));
}
