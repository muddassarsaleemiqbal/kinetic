//! A frame of a clip, in 8-bit RGB as the screen shows it.

use std::path::Path;

/// One frame.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Its width and height, pixels.
    pub size: (usize, usize),
    /// Its pixels, row by row.
    pub pixels: Vec<[u8; 3]>,
}

/// The build stamp's corner, which stands still over every scene: its width and height, pixels at a scale of 1.
const STAMP: (usize, usize) = (330, 26);

impl Frame {
    /// A frame of one colour.
    #[must_use]
    pub fn plain(size: (usize, usize), colour: [u8; 3]) -> Self {
        Self { size, pixels: vec![colour; size.0 * size.1] }
    }

    /// The pixel at (`x`, `y`), if it is on the frame.
    #[must_use]
    pub fn at(&self, x: usize, y: usize) -> Option<[u8; 3]> {
        if x < self.size.0 { self.pixels.get(y * self.size.0 + x).copied() } else { None }
    }

    /// Reads a PNG.
    ///
    /// # Errors
    ///
    /// Why it could not be read.
    pub fn read(path: &Path) -> Result<Self, String> {
        let told = |e: &dyn std::fmt::Display| format!("cannot read {}: {e}", path.display());
        let file = std::fs::File::open(path).map_err(|e| told(&e))?;
        let mut reader = png::Decoder::new(std::io::BufReader::new(file)).read_info().map_err(|e| told(&e))?;
        let mut bytes = vec![0; reader.output_buffer_size().ok_or_else(|| told(&"too large"))?];
        let info = reader.next_frame(&mut bytes).map_err(|e| told(&e))?;
        if (info.color_type, info.bit_depth) != (png::ColorType::Rgb, png::BitDepth::Eight) {
            return Err(told(&"not 8-bit RGB"));
        }
        let size = [info.width, info.height].map(|n| usize::try_from(n).unwrap_or(0));
        let pixels = bytes.as_chunks::<3>().0.to_vec();
        Ok(Self { size: (size[0], size[1]), pixels })
    }

    /// Writes it as a PNG.
    ///
    /// # Errors
    ///
    /// Why it could not be written.
    pub fn write(&self, path: &Path) -> Result<(), String> {
        let told = |e: &dyn std::fmt::Display| format!("cannot write {}: {e}", path.display());
        let file = std::fs::File::create(path).map_err(|e| told(&e))?;
        let [w, h] = [self.size.0, self.size.1].map(|n| u32::try_from(n).unwrap_or(0));
        let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), w, h);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().map_err(|e| told(&e))?;
        writer.write_image_data(self.pixels.as_flattened()).map_err(|e| told(&e))
    }

    /// Covers the build stamp, which is no part of the scene.
    pub fn cover_stamp(&mut self) {
        let (w, h) = self.size;
        let (left, top) = (w.saturating_sub(STAMP.0), h.saturating_sub(STAMP.1));
        for row in self.pixels.chunks_mut(w.max(1)).skip(top) {
            row.iter_mut().skip(left).for_each(|p| *p = [128; 3]);
        }
    }
}

/// The largest difference of two pixels' channels, levels of 255.
#[must_use]
pub fn apart(a: [u8; 3], b: [u8; 3]) -> u8 {
    a.iter().zip(b).map(|(a, b)| a.abs_diff(b)).max().unwrap_or(0)
}

/// Every frame of the clip in `folder`, in order, the build stamp covered.
///
/// # Errors
///
/// The first frame that could not be read, or that there is none.
pub fn clip(folder: &Path) -> Result<Vec<Frame>, String> {
    use rayon::prelude::*;
    let listed = std::fs::read_dir(folder).map_err(|e| format!("cannot open {}: {e}", folder.display()))?;
    let mut paths: Vec<_> = listed.filter_map(|f| f.ok().map(|f| f.path())).collect();
    paths.retain(|p| p.extension().is_some_and(|e| e == "png"));
    paths.sort();
    if paths.is_empty() {
        return Err(format!("no frame in {}", folder.display()));
    }
    let read = |p: &std::path::PathBuf| {
        let mut frame = Frame::read(p)?;
        frame.cover_stamp();
        Ok(frame)
    };
    paths.par_iter().map(read).collect()
}
