//! One frame of the interface drawn offscreen into a PNG, without a window, a surface or an event loop
//! (ADR 0058 item 4). It is a picture for a reader, not a test oracle.
use super::App;
use eframe::egui_wgpu::{Renderer, RendererOptions, ScreenDescriptor};
use eframe::{egui, wgpu};
use pollster::block_on;

/// Why there is no picture.
#[derive(Debug, thiserror::Error)]
pub enum PictureError {
    /// No graphics adapter, hardware or software.
    #[error("no graphics adapter: {0}")]
    Adapter(#[from] wgpu::RequestAdapterError),
    /// The adapter gave no device.
    #[error("no graphics device: {0}")]
    Device(#[from] wgpu::RequestDeviceError),
    /// The device refused the texture, as for a side of zero or over its limit.
    #[error("the device cannot draw it: {0}")]
    Texture(#[from] wgpu::Error),
    /// The device did not finish the frame.
    #[error("the frame did not finish: {0}")]
    Poll(#[from] wgpu::PollError),
    /// The drawn pixels could not be read back.
    #[error("the frame could not be read back: {0}")]
    Read(#[from] wgpu::MapRangeError),
    /// The body's colour map does not decode.
    #[error("the body's colour map: {0}")]
    Map(#[from] image::ImageError),
    /// PNG encoding failed.
    #[error("PNG encoding: {0}")]
    Encoding(#[from] png::EncodingError),
    /// The file could not be written.
    #[error("writing the file: {0}")]
    File(#[from] std::io::Error),
}

/// The settled layout of `app` in the dark theme, `size` pixels at scale 1, as the bytes of a PNG file.
pub fn render(app: &mut App, size @ [width, height]: [u32; 2]) -> Result<Vec<u8>, PictureError> {
    let instance = wgpu::Instance::default();
    let adapter = block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))?;
    let (device, queue) = block_on(adapter.request_device(&wgpu::DeviceDescriptor::default()))?;
    let pixels = draw(app, &device, &queue, size)?;
    let mut bytes = Vec::new();
    let mut png = png::Encoder::new(&mut bytes, width, height);
    png.set_color(png::ColorType::Rgba);
    png.set_depth(png::BitDepth::Eight);
    let mut writer = png.write_header()?;
    writer.write_image_data(&pixels)?;
    writer.finish()?;
    Ok(bytes)
}

/// The egui pass to draw, `size` pixels at scale 1, and its context.
fn settle(app: &mut App, [width, height]: [u32; 2]) -> (egui::Context, egui::FullOutput) {
    let ctx = egui::Context::default();
    ctx.set_theme(egui::Theme::Dark);
    let screen = egui::vec2(width as f32, height as f32);
    let screen = Some(egui::Rect::from_min_size(egui::Pos2::ZERO, screen));
    let input = egui::RawInput { screen_rect: screen, ..Default::default() };
    let mut window = eframe::Frame::_new_kittest();
    let mut frame = || {
        let output = ctx.run_ui(input.clone(), |ui| eframe::App::ui(app, ui, &mut window));
        app.wait();
        output
    };
    // The first pass only sizes the panels, the second the palette in them; the third is a settled window's.
    let mut output = frame();
    output.append(frame());
    output.append(frame());
    (ctx, output)
}

/// The texture to draw into: not sRGB, so egui blends in gamma space, as in a window of eframe's.
fn target(device: &wgpu::Device, [width, height]: [u32; 2]) -> Result<wgpu::Texture, PictureError> {
    // Without the scope, wgpu panics on a size the device cannot hold.
    let scope = device.push_error_scope(wgpu::ErrorFilter::Validation);
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    if let Some(error) = block_on(scope.pop()) {
        return Err(error.into());
    }
    Ok(texture)
}

/// The frame's gamma-encoded RGBA bytes, row by row.
fn draw(
    app: &mut App,
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    size @ [width, height]: [u32; 2],
) -> Result<Vec<u8>, PictureError> {
    let texture = target(device, size)?;
    let row = (width * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
    let buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(row) * u64::from(height),
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });

    let mut renderer = Renderer::new(device, texture.format(), RendererOptions::default());
    app.install(&mut renderer, (device, queue, texture.format()))?;

    let (ctx, mut output) = settle(app, size);

    for (id, deltas) in &output.textures_delta.set {
        deltas.iter().for_each(|delta| renderer.update_texture(device, queue, *id, delta));
    }
    output.textures_delta.clear();
    let jobs = ctx.tessellate(output.shapes, output.pixels_per_point);
    let screen =
        ScreenDescriptor { size_in_pixels: size, pixels_per_point: output.pixels_per_point };

    let [r, g, b, a] = eframe::App::clear_color(app, &ctx.global_style().visuals).map(f64::from);
    let clear = wgpu::Color { r, g, b, a };

    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
    let uploads = renderer.update_buffers(device, queue, &mut encoder, &jobs, &screen);
    let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
    let attachment = wgpu::RenderPassColorAttachment {
        view: &view,
        depth_slice: None,
        resolve_target: None,
        ops: wgpu::Operations { load: wgpu::LoadOp::Clear(clear), store: wgpu::StoreOp::Store },
    };
    let pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
        color_attachments: &[Some(attachment)],
        ..Default::default()
    });
    renderer.render(&mut pass.forget_lifetime(), &jobs, &screen);
    let layout =
        wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: None };
    let target = wgpu::TexelCopyBufferInfo { buffer: &buffer, layout };
    encoder.copy_texture_to_buffer(texture.as_image_copy(), target, texture.size());
    queue.submit(uploads.into_iter().chain([encoder.finish()]));

    // A failed mapping shows as an error of `get_mapped_range`.
    buffer.map_async(wgpu::MapMode::Read, .., |_| {});
    device.poll(wgpu::PollType::wait_indefinitely())?;
    let mapped = buffer.get_mapped_range(..)?;
    Ok(mapped.chunks(row as usize).flat_map(|line| &line[..width as usize * 4]).copied().collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZE: [u32; 2] = [640, 360];

    type Picture = ([u32; 2], Vec<[u8; 4]>);

    /// The size and the RGBA pixels of a new app's picture at [`SIZE`].
    fn picture() -> Result<Picture, Box<dyn std::error::Error>> {
        let png = render(&mut App::new(), SIZE)?;
        let mut reader = png::Decoder::new(std::io::Cursor::new(png)).read_info()?;
        let mut bytes = vec![0; reader.output_buffer_size().ok_or("too large")?];
        let info = reader.next_frame(&mut bytes)?;
        Ok(([info.width, info.height], bytes.as_chunks().0.to_vec()))
    }

    #[test]
    fn a_picture_has_the_asked_size_and_more_than_one_colour()
    -> Result<(), Box<dyn std::error::Error>> {
        let (size, pixels) = picture()?;
        assert_eq!(size, SIZE);
        assert!(pixels.iter().any(|pixel| pixel != &pixels[0]));
        assert!(pixels.iter().all(|pixel| pixel[3] == u8::MAX));
        Ok(())
    }

    #[test]
    fn strip_and_timeline_are_panel_grey_around_black_space()
    -> Result<(), Box<dyn std::error::Error>> {
        let (_, pixels) = picture()?;
        // Right of every label; egui dithers each channel by one level.
        let is = |x: usize, y: usize, fill: egui::Color32| {
            let pixel = pixels[y * SIZE[0] as usize + x];
            pixel.iter().zip(fill.to_array()).all(|(a, b)| a.abs_diff(b) <= 1)
        };
        let panel = egui::Visuals::dark().panel_fill;
        assert!(is(630, 3, panel));
        assert!(is(630, 345, panel));
        assert!(is(320, 180, egui::Color32::BLACK));
        Ok(())
    }

    #[test]
    fn a_side_of_zero_is_a_texture_error() {
        let refused = render(&mut App::new(), [0, 360]);
        assert!(matches!(refused, Err(PictureError::Texture(_))), "{refused:?}");
    }
}
