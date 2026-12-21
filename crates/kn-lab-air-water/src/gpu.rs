//! The CPU–GPU ocean check (`air-water-hydro.md` §1.2, `air-water.md` §9.1's `test_ocean_parity`; plan 1.24): the sea
//! the boats float on worked out again on the graphics card, by a compute pass from the simulation's own amplitudes
//! (`ocean.wgsl`), read back and set against the simulation's.
//!
//! The renderer has only f32, where a phase `ω t` an hour in has lost its third decimal. So the card is given each
//! wave's phase at a base time, worked out in f64, and adds only the time since: whoever draws with it sends the
//! amplitudes afresh every [`BASE`] seconds of simulation time.

use bevy::render::render_resource::{
    BindGroup, BindGroupEntry, BindGroupLayout, BindGroupLayoutEntry, BindingType, Buffer, BufferBindingType,
    BufferInitDescriptor, BufferUsages, CommandEncoderDescriptor, ComputePassDescriptor, ComputePipeline, MapMode,
    PipelineCompilationOptions, PipelineLayoutDescriptor, PollType, RawComputePipelineDescriptor,
    ShaderModuleDescriptor, ShaderSource, ShaderStages,
};
use bevy::render::renderer::{RenderDevice, RenderQueue};
use kn_shell::draw::f32_of;
use kn_units::Seconds;
use kn_water_surface::{Band, Ocean};

/// How long one set of base phases serves, s of simulation time.
const BASE: f64 = 64.0;
/// The shader's workgroup size.
const TOGETHER: u32 = 64;
/// The largest gap allowed between the card's sea and the simulation's, m (`air-water.md` §9.1).
pub(crate) const ALLOWED: f64 = 1e-3;

/// The ocean's compute pipelines.
pub(crate) struct Card {
    layout: BindGroupLayout,
    evolve: ComputePipeline,
    transform: ComputePipeline,
}

/// The widest gaps between the card's sea and the simulation's over both bands' grids, m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Gap {
    /// In elevation.
    pub(crate) height: f64,
    /// In horizontal displacement.
    pub(crate) shift: f64,
    /// The highest elevation compared, for scale.
    pub(crate) crest: f64,
}

/// `values` as the little-endian bytes a buffer takes.
fn bytes(values: impl IntoIterator<Item = f32>) -> Vec<u8> {
    values.into_iter().flat_map(f32::to_le_bytes).collect()
}

impl Card {
    /// The pipelines on `device`.
    pub(crate) fn new(device: &RenderDevice) -> Self {
        let source = ShaderSource::Wgsl(include_str!("ocean.wgsl").into());
        let module = device.create_and_validate_shader_module(ShaderModuleDescriptor { label: Some("ocean"), source });
        let entry = |binding: u32, ty: BufferBindingType| BindGroupLayoutEntry {
            binding,
            visibility: ShaderStages::COMPUTE,
            ty: BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None },
            count: None,
        };
        let layout = device.create_bind_group_layout(
            "ocean band",
            &[
                entry(0, BufferBindingType::Uniform),
                entry(1, BufferBindingType::Storage { read_only: true }),
                entry(2, BufferBindingType::Storage { read_only: true }),
                entry(3, BufferBindingType::Storage { read_only: false }),
            ],
        );
        let pipelines = device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some("ocean"),
            bind_group_layouts: &[Some(&*layout)],
            immediate_size: 0,
        });
        let pipeline = |entry_point: &str| {
            device.create_compute_pipeline(&RawComputePipelineDescriptor {
                label: Some(entry_point),
                layout: Some(&pipelines),
                module: &module,
                entry_point: Some(entry_point),
                compilation_options: PipelineCompilationOptions::default(),
                cache: None,
            })
        };
        let (evolve, transform) = (pipeline("evolve"), pipeline("transform"));
        Self { layout, evolve, transform }
    }

    /// `band`'s surface at `t` on its own grid, worked out on the card: elevation, and displacement along x and z.
    fn surface(
        &self,
        device: &RenderDevice,
        queue: &RenderQueue,
        band: &Band,
        t: Seconds,
    ) -> Result<Vec<[f32; 3]>, String> {
        let n = u32::try_from(band.cells()).map_err(|e| e.to_string())?;
        let whole = kn_math::det::max((t.value() / BASE).floor(), 0.0) * BASE;
        let since = f32_of(t.value() - whole);
        let buffer = |label: &str, contents: &[u8], usage: BufferUsages| {
            device.create_buffer_with_data(&BufferInitDescriptor { label: Some(label), contents, usage })
        };
        let waves = buffer(
            "waves",
            &bytes(band.waves(Seconds::new(whole)).into_iter().flat_map(|w| {
                [w.along.re, w.along.im, w.against.re, w.against.im, w.tilt[0], w.tilt[1], w.omega, 0.0].map(f32_of)
            })),
            BufferUsages::STORAGE,
        );
        let step = core::f64::consts::TAU / f64::from(n);
        let turns = (0..n / 2).flat_map(|k| {
            let angle = step * f64::from(k);
            [f32_of(kn_math::det::cos(angle)), f32_of(kn_math::det::sin(angle))]
        });
        let turns = buffer("turns", &bytes(turns), BufferUsages::STORAGE);
        let room = vec![0_u8; band.cells() * band.cells() * 16];
        let grid = buffer("grid", &room, BufferUsages::STORAGE | BufferUsages::COPY_SRC);
        let back = buffer("read back", &room, BufferUsages::COPY_DST | BufferUsages::MAP_READ);
        let group = |across: u32| {
            let words = [n, n.trailing_zeros(), across].into_iter().flat_map(u32::to_le_bytes);
            let settings =
                buffer("band", &words.chain(since.to_le_bytes()).collect::<Vec<u8>>(), BufferUsages::UNIFORM);
            self.group(device, [&settings, &waves, &turns, &grid])
        };
        let (along, across) = (group(0), group(1));
        let mut encoder = device.create_command_encoder(&CommandEncoderDescriptor { label: Some("ocean") });
        {
            let mut pass = encoder.begin_compute_pass(&ComputePassDescriptor::default());
            pass.set_pipeline(&self.evolve);
            pass.set_bind_group(0, &*along, &[]);
            pass.dispatch_workgroups((n * n).div_ceil(TOGETHER), 1, 1);
            pass.set_pipeline(&self.transform);
            pass.dispatch_workgroups(n, 1, 1);
            pass.set_bind_group(0, &*across, &[]);
            pass.dispatch_workgroups(n, 1, 1);
        }
        encoder.copy_buffer_to_buffer(&grid, 0, &back, 0, None);
        let _ = queue.submit([encoder.finish()]);
        read(device, &back)
    }

    /// The four buffers bound in order.
    fn group(&self, device: &RenderDevice, buffers: [&Buffer; 4]) -> BindGroup {
        let mut number = 0_u32..;
        let entries = buffers
            .map(|buffer| BindGroupEntry { binding: number.next().unwrap_or(0), resource: buffer.as_entire_binding() });
        device.create_bind_group("ocean band", &self.layout, &entries)
    }
}

/// `buffer`'s grid, once the card has written it: elevation and the two displacements a cell.
fn read(device: &RenderDevice, buffer: &Buffer) -> Result<Vec<[f32; 3]>, String> {
    let slice = buffer.slice(..);
    let (send, done) = std::sync::mpsc::channel();
    device.map_buffer(&slice, MapMode::Read, move |outcome| {
        let _ = send.send(outcome);
    });
    device.poll(PollType::wait_indefinitely()).map_err(|e| format!("waiting for the graphics card: {e}"))?;
    done.recv().map_err(|e| e.to_string())?.map_err(|e| format!("reading the graphics card: {e}"))?;
    let mapped = slice.get_mapped_range().map_err(|e| format!("reading the graphics card: {e}"))?;
    // Four numbers a cell, the fourth the second grid's unused half.
    let (words, _) = mapped.as_chunks::<4>();
    let values: Vec<f32> = words.iter().copied().map(f32::from_le_bytes).collect();
    let (cells, _) = values.as_chunks::<4>();
    Ok(cells.iter().map(|&[height, x, z, _]| [height, x, z]).collect())
}

/// `ocean` at `t` on the card against the simulation's, over every cell of both bands.
///
/// # Errors
/// The card's own, or a grid of another size than the simulation's.
pub(crate) fn compare(
    (device, queue): (&RenderDevice, &RenderQueue),
    ocean: &Ocean,
    t: Seconds,
) -> Result<Gap, String> {
    let card = Card::new(device);
    let mut gap = Gap { height: 0.0, shift: 0.0, crest: 0.0 };
    for band in &ocean.bands {
        let (ours, theirs) = (band.frame(t), card.surface(device, queue, band, t)?);
        if theirs.len() != ours.height.len() {
            return Err(format!("the card gave {} cells of {}", theirs.len(), ours.height.len()));
        }
        let [sx, sz] = &ours.shift;
        for (((height, x), z), found) in ours.height.iter().zip(sx).zip(sz).zip(&theirs) {
            let [gh, gx, gz] = found.map(f64::from);
            gap.height = kn_math::det::max(gap.height, (gh - height).abs());
            gap.shift = kn_math::det::max(gap.shift, kn_math::det::max((gx - x).abs(), (gz - z).abs()));
            gap.crest = kn_math::det::max(gap.crest, *height);
        }
    }
    Ok(gap)
}

#[cfg(test)]
mod tests {
    use bevy::render::renderer::initialize_renderer;
    use bevy::render::settings::{Backends, WgpuSettings};
    use bevy::tasks::block_on;
    use kn_stress::air_water::storm;
    use kn_units::Seconds;
    use kn_water_surface::Ocean;

    use super::{ALLOWED, compare};

    /// `test_ocean_parity`: the storm's sea from its start to two hours in, within 1 mm on every cell. A machine with
    /// no graphics card at all, nor a software one, has nothing to check and says so.
    #[test]
    fn test_ocean_parity() {
        let settings = WgpuSettings::default();
        let card = std::panic::catch_unwind(|| block_on(initialize_renderer(Backends::all(), None, &settings)));
        let Ok(card) = card else {
            println!("no graphics card here: the ocean's parity was not checked");
            return;
        };
        let ocean = Ocean::new(7, &storm(), None);
        for t in [0.0, 1.25, 63.9, 7_200.4] {
            let gap = compare((&card.0, &card.1), &ocean, Seconds::new(t)).unwrap();
            println!("{t} s: {gap:?}");
            assert!(gap.height < ALLOWED && gap.shift < ALLOWED && gap.crest > 1.0, "{t} s: {gap:?}");
        }
    }
}
