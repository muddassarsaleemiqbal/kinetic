// One band of the simulation's FFT ocean on the graphics card (`air-water-hydro.md` §1.2): the same waves from the
// same amplitudes, evolved and transformed in f32. Three fields come out of one transform of two complex grids, each
// real field riding one half: the elevation and the x displacement in the first, the z displacement in the second.

struct Band {
    // The grid's side N, its power of two, and whether this pass runs along x (0) or z (1).
    cells: u32,
    stages: u32,
    across: u32,
    // The time since the amplitudes' own, s: short, so that f32 holds every wave's phase.
    since: f32,
}

struct Wave {
    // h0(k) e^(i w T) and conj(h0(-k)) e^(-i w T) at the base time T.
    along: vec2<f32>,
    against: vec2<f32>,
    // coth(kh) k/|k|, by which the surface moves sideways.
    tilt: vec2<f32>,
    // w, rad/s.
    omega: f32,
    spare: f32,
}

const TAU: f32 = 6.283185307179586;
const LONGEST: u32 = 256u;
const TOGETHER: u32 = 64u;

@group(0) @binding(0) var<uniform> band: Band;
@group(0) @binding(1) var<storage, read> waves: array<Wave>;
// e^(i 2 pi k / N), worked out in f64: WGSL promises its own sine to only 2^-11.
@group(0) @binding(2) var<storage, read> turns: array<vec2<f32>>;
@group(0) @binding(3) var<storage, read_write> grid: array<vec4<f32>>;

var<workgroup> line: array<vec4<f32>, LONGEST>;

fn times(a: vec2<f32>, b: vec2<f32>) -> vec2<f32> {
    return vec2<f32>(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x);
}

// h(k, t) = A + B, with i coth(kh) k/|k| h its displacement: the first grid holds eta + i Dx, the second Dz.
@compute @workgroup_size(TOGETHER)
fn evolve(@builtin(global_invocation_id) id: vec3<u32>) {
    let bin = id.x;
    if bin >= band.cells * band.cells {
        return;
    }
    let wave = waves[bin];
    let turn = TAU * fract(wave.omega * band.since / TAU);
    let phase = vec2<f32>(cos(turn), sin(turn));
    let h = times(wave.along, phase) + times(wave.against, vec2<f32>(phase.x, -phase.y));
    grid[bin] = vec4<f32>(h * (1.0 - wave.tilt.x), wave.tilt.y * vec2<f32>(-h.y, h.x));
}

fn cell(number: u32, i: u32) -> u32 {
    if band.across == 0u {
        return number * band.cells + i;
    }
    return i * band.cells + number;
}

// One row or column's inverse transform, sum h e^(+i 2 pi k x / N) with no 1/N: Cooley and Tukey's radix 2, decimated
// in time, the line held in the workgroup.
@compute @workgroup_size(TOGETHER)
fn transform(@builtin(workgroup_id) group: vec3<u32>, @builtin(local_invocation_index) at: u32) {
    let n = band.cells;
    for (var i = at; i < n; i += TOGETHER) {
        line[reverseBits(i) >> (32u - band.stages)] = grid[cell(group.x, i)];
    }
    workgroupBarrier();
    for (var stage = 0u; stage < band.stages; stage += 1u) {
        let half_ = 1u << stage;
        for (var j = at; j < n / 2u; j += TOGETHER) {
            let k = j & (half_ - 1u);
            let low = ((j >> stage) << (stage + 1u)) + k;
            let w = turns[k * (n >> (stage + 1u))];
            let a = line[low];
            let b = line[low + half_];
            let turned = vec4<f32>(times(b.xy, w), times(b.zw, w));
            line[low] = a + turned;
            line[low + half_] = a - turned;
        }
        workgroupBarrier();
    }
    for (var i = at; i < n; i += TOGETHER) {
        grid[cell(group.x, i)] = line[i];
    }
}
