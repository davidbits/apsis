//! The renderer of the space viewport on the interface's own device (ADR 0058): the central body and the
//! trajectories into a texture of their own, with depth and four samples a pixel, then that into egui's pass.

use std::path::Path;

use eframe::egui_wgpu::{CallbackResources, CallbackTrait, Renderer, ScreenDescriptor};
use eframe::{egui, wgpu};
use nalgebra::{Matrix4, Vector3};
use wgpu::util::DeviceExt as _;

use crate::body::{Body, Pose};
use crate::track::{Lines, PIECE, Track};
use crate::view::{Eye, to_render};

const COLOR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// A pixel.
const SAMPLES: u32 = 4;
/// Of the globe, around and from pole to pole (ADR 0058 item 2).
const SEGMENTS: [u32; 2] = [512, 256];

/// An anchor and a colour, as `Piece` in the shader.
type PieceData = [[f32; 4]; 2];

/// What outlives a frame, kept with egui's renderer.
struct Painter {
    body: wgpu::RenderPipeline,
    line: wgpu::RenderPipeline,
    copy: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    map: wgpu::TextureView,
    globe: wgpu::Buffer,
    tracks: wgpu::Buffer,
    /// Whether the interface's pass takes linear colours.
    linear: bool,
    /// The viewport as drawn last, to be copied.
    finished: Option<wgpu::BindGroup>,
}

/// One frame of the viewport.
pub struct Shot {
    size: [u32; 2],
    /// `View` in the shader.
    view: Vec<[f32; 4]>,
    globe: bool,
    /// Of the run's own vertices, by track.
    pieces: Vec<PieceData>,
    /// Pieces of a track, and those of them that are past.
    of_track: usize,
    split: usize,
    /// Of the vertices near the eye.
    near: Vec<[f32; 3]>,
    near_pieces: Vec<PieceData>,
    /// Pieces of `near` ahead of the cursor, which come first.
    near_ahead: usize,
}

/// A spacecraft's line colour, dimmer ahead of the cursor.
fn line_color(color: egui::Color32, past: bool) -> [f32; 4] {
    let dim = if past { 1.0 } else { 0.22 };
    let [r, g, b, _] = egui::Rgba::from(color).to_array();
    [r * dim, g * dim, b * dim, 1.0]
}

impl Shot {
    /// The frame `eye` sees; `colors` are the spacecraft's, by id.
    pub fn new(
        eye: &Eye,
        body: &Body,
        pose: &Pose,
        lines: &Lines,
        colors: &[egui::Color32],
    ) -> Self {
        let radii = body.radii.unwrap_or_default();
        let model = Matrix4::new_translation(&-eye.position)
            * pose.attitude.unwrap_or_default().to_homogeneous()
            * Matrix4::new_nonuniform_scaling(&radii);
        let four = |v: Vector3<f64>, w: bool| {
            let [x, y, z] = to_render(&v);
            [x, y, z, f32::from(u8::from(w))]
        };
        let mut view = eye.matrix().to_vec();
        view.extend(<[[f32; 4]; 4]>::from(model.cast::<f32>()));
        view.push(four(radii.map(|r| r.powi(-2)), body.map.is_ok()));
        view.push(four(pose.sun.unwrap_or_default(), pose.sun.is_some()));
        view.push(four(Vector3::new(eye.size[0], eye.size[1], 0.0), false));

        let pieces = lines.anchors.iter().zip(colors).flat_map(|(anchors, color)| {
            anchors.iter().enumerate().map(|(k, anchor)| match anchor {
                Some(anchor) => [four(*anchor, false), line_color(*color, k < lines.split)],
                None => [[0.0; 4]; 2],
            })
        });
        let (mut near, mut near_pieces) = (vec![], vec![]);
        let mut add = |past: bool| {
            for strip in lines.near.iter().filter(|s| s.past == past && s.points.len() > 1) {
                for first in (0..strip.points.len() - 1).step_by(PIECE - 1) {
                    let last = strip.points.len() - 1;
                    near.extend((0..PIECE).map(|i| to_render(&strip.points[last.min(first + i)])));
                    near_pieces.push([[0.0; 4], line_color(colors[strip.craft], past)]);
                }
            }
            near_pieces.len()
        };
        let near_ahead = add(false);
        add(true);
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "whole pixels")]
        let size = eye.size.map(|x| x as u32);
        Self {
            size,
            view,
            globe: body.radii.is_some(),
            pieces: pieces.collect(),
            of_track: lines.anchors.first().map_or(1, Vec::len),
            split: lines.split,
            near,
            near_pieces,
            near_ahead,
        }
    }
}

/// The unit sphere's triangles, x, y, z and texture coordinates: longitude 0 at the middle of the map, and its
/// latitude the geodetic one on an ellipsoid of these `radii`.
fn globe(radii: &Vector3<f64>) -> Vec<[f32; 5]> {
    use std::f64::consts::{PI, TAU};
    let [n, m] = SEGMENTS;
    let vertex = |i: u32, j: u32| {
        // The last meridian is the first, to the bit.
        let (sin, cos) = (f64::from(i % n) / f64::from(n) * TAU - PI).sin_cos();
        let (rho, z) = (f64::from(j) / f64::from(m) * PI).sin_cos();
        let north = (z / radii.z).atan2(rho / radii.x);
        let [x, y, z] = to_render(&Vector3::new(rho * cos, rho * sin, z));
        #[expect(clippy::cast_possible_truncation, reason = "the renderer takes f32")]
        let [u, v] = [f64::from(i) / f64::from(n), 0.5 - north / PI].map(|x| x as f32);
        [x, y, z, u, v]
    };
    (0..n * m)
        .flat_map(|k| {
            let (i, j) = (k % n, k / n);
            [(i, j), (i, j + 1), (i + 1, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)]
        })
        .map(|(i, j)| vertex(i, j))
        .collect()
}

/// A colour map with all its smaller levels.
fn upload(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    mut level: image::RgbaImage,
) -> wgpu::TextureView {
    let extent = |width, height| wgpu::Extent3d { width, height, depth_or_array_layers: 1 };
    let size = extent(level.width(), level.height());
    let mip_level_count = size.max_mips(wgpu::TextureDimension::D2);
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("map"),
        size,
        mip_level_count,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: COLOR,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    for mip_level in 0..mip_level_count {
        let (width, height) = level.dimensions();
        let layout = wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(4 * width),
            rows_per_image: None,
        };
        let target = wgpu::TexelCopyTextureInfo { mip_level, ..texture.as_image_copy() };
        queue.write_texture(target, &level, layout, extent(width, height));
        let (width, height) = ((width / 2).max(1), (height / 2).max(1));
        level =
            image::imageops::resize(&level, width, height, image::imageops::FilterType::Triangle);
    }
    texture.create_view(&wgpu::TextureViewDescriptor::default())
}

fn entry(binding: u32, resource: wgpu::BindingResource) -> wgpu::BindGroupEntry {
    wgpu::BindGroupEntry { binding, resource }
}

/// The pixels of a colour map.
pub fn decode(file: &Path) -> Result<image::RgbaImage, image::ImageError> {
    Ok(image::open(file)?.into_rgba8())
}

/// The pipeline of the shader's `<name>_vertex` and `<name>_fragment`: of the `scene`, or of egui's own pass.
fn pipeline(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    (name, format, scene): (&str, wgpu::TextureFormat, bool),
    buffers: &[Option<wgpu::VertexBufferLayout>],
    blend: Option<wgpu::BlendState>,
) -> wgpu::RenderPipeline {
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(name),
        layout: None,
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some(&format!("{name}_vertex")),
            compilation_options: wgpu::PipelineCompilationOptions::default(),
            buffers,
        },
        primitive: wgpu::PrimitiveState::default(),
        // Reversed depth: the nearer is the greater. Lines write none, so the one drawn last is on top.
        depth_stencil: scene.then(|| wgpu::DepthStencilState {
            format: DEPTH,
            depth_write_enabled: Some(blend.is_none()),
            depth_compare: Some(wgpu::CompareFunction::Greater),
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: if scene { SAMPLES } else { 1 },
            ..Default::default()
        },
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some(&format!("{name}_fragment")),
            compilation_options: wgpu::PipelineCompilationOptions::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format,
                blend,
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        multiview_mask: None,
        cache: None,
    })
}

fn buffer(device: &wgpu::Device, contents: &[u8], usage: wgpu::BufferUsages) -> wgpu::Buffer {
    device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: None, contents, usage })
}

/// Prepares `renderer`, whose pass has colours in `format`, to draw [`Shot`]s of these tracks around this body.
pub fn install(
    renderer: &mut Renderer,
    (device, queue, format): (&wgpu::Device, &wgpu::Queue, wgpu::TextureFormat),
    (tracks, radii, map): (&[Track], Option<Vector3<f64>>, Option<image::RgbaImage>),
) {
    let shader = device.create_shader_module(wgpu::include_wgsl!("scene.wgsl"));
    let surface = Some(wgpu::VertexBufferLayout {
        array_stride: 20,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x2],
    });
    // A chord is an instance: the same vertices twice, the second time from the next one on.
    let point = |attributes| {
        let step_mode = wgpu::VertexStepMode::Instance;
        Some(wgpu::VertexBufferLayout { array_stride: 12, step_mode, attributes })
    };
    let chord = [
        point(&wgpu::vertex_attr_array![0 => Float32x3]),
        point(&wgpu::vertex_attr_array![1 => Float32x3]),
    ];
    let blend = Some(wgpu::BlendState::ALPHA_BLENDING);
    let white = || image::RgbaImage::from_pixel(1, 1, image::Rgba([u8::MAX; 4]));
    let globe = globe(&radii.unwrap_or(Vector3::repeat(1.0)));
    let vertices: Vec<_> = tracks.iter().flat_map(Track::vertices).collect();
    renderer.callback_resources.insert(Painter {
        body: pipeline(device, &shader, ("body", COLOR, true), &[surface], None),
        line: pipeline(device, &shader, ("line", COLOR, true), &chord, blend),
        copy: pipeline(device, &shader, ("copy", format, false), &[], None),
        sampler: device.create_sampler(&wgpu::SamplerDescriptor {
            address_mode_u: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            anisotropy_clamp: 16,
            ..Default::default()
        }),
        map: upload(device, queue, map.unwrap_or_else(white)),
        globe: buffer(device, bytemuck::cast_slice(&globe), wgpu::BufferUsages::VERTEX),
        tracks: buffer(device, bytemuck::cast_slice(&vertices), wgpu::BufferUsages::VERTEX),
        linear: format.is_srgb(),
        finished: None,
    });
}

fn bind(
    device: &wgpu::Device,
    pipeline: &wgpu::RenderPipeline,
    entries: &[wgpu::BindGroupEntry],
) -> wgpu::BindGroup {
    let layout = &pipeline.get_bind_group_layout(0);
    device.create_bind_group(&wgpu::BindGroupDescriptor { label: None, layout, entries })
}

impl Shot {
    /// Draws the body and the lines.
    fn draw(&self, device: &wgpu::Device, painter: &Painter, pass: &mut wgpu::RenderPass) {
        let view = bytemuck::cast_slice(&self.view);
        let view = buffer(device, view, wgpu::BufferUsages::UNIFORM);
        if self.globe {
            let entries = [
                entry(0, view.as_entire_binding()),
                entry(1, wgpu::BindingResource::TextureView(&painter.map)),
                entry(2, wgpu::BindingResource::Sampler(&painter.sampler)),
            ];
            pass.set_pipeline(&painter.body);
            pass.set_bind_group(0, &bind(device, &painter.body, &entries), &[]);
            pass.set_vertex_buffer(0, painter.globe.slice(..));
            pass.draw(0..6 * SEGMENTS[0] * SEGMENTS[1], 0..1);
        }
        // The cursor's piece is always near, so there are pieces of both kinds or of none.
        if self.near_pieces.is_empty() {
            return;
        }
        let bound = |pieces: &[PieceData]| {
            let pieces = buffer(device, bytemuck::cast_slice(pieces), wgpu::BufferUsages::STORAGE);
            let entries =
                [entry(0, view.as_entire_binding()), entry(3, pieces.as_entire_binding())];
            bind(device, &painter.line, &entries)
        };
        let near = buffer(device, bytemuck::cast_slice(&self.near), wgpu::BufferUsages::VERTEX);
        let whole = (&painter.tracks, &bound(&self.pieces));
        let near = (&near, &bound(&self.near_pieces));
        pass.set_pipeline(&painter.line);
        let mut draw = |(vertices, pieces): (&wgpu::Buffer, &wgpu::BindGroup), from, to| {
            if from < to {
                pass.set_bind_group(0, pieces, &[]);
                pass.set_vertex_buffer(0, vertices.slice(..));
                pass.set_vertex_buffer(1, vertices.slice(12..));
                #[expect(clippy::cast_possible_truncation, reason = "a buffer holds fewer")]
                pass.draw(0..6, (from * PIECE) as u32..(to * PIECE - 1) as u32);
            }
        };
        // What is past goes over what is ahead.
        let tracks = || (0..self.pieces.len()).step_by(self.of_track);
        tracks().for_each(|first| draw(whole, first + self.split, first + self.of_track));
        draw(near, 0, self.near_ahead);
        tracks().for_each(|first| draw(whole, first, first + self.split));
        draw(near, self.near_ahead, self.near_pieces.len());
    }
}

impl CallbackTrait for Shot {
    fn prepare(
        &self,
        device: &wgpu::Device,
        _: &wgpu::Queue,
        _: &ScreenDescriptor,
        encoder: &mut wgpu::CommandEncoder,
        resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        // Without `install` there is nothing to draw with.
        let Some(painter) = resources.get_mut::<Painter>() else { return vec![] };
        let texture = |format, sample_count, usage, view_formats: &[_]| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some("viewport"),
                size: wgpu::Extent3d {
                    width: self.size[0],
                    height: self.size[1],
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: usage | wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats,
            })
        };
        let whole = wgpu::TextureViewDescriptor::default();
        let encoded = wgpu::TextureFormat::Rgba8Unorm;
        let resolved = texture(COLOR, 1, wgpu::TextureUsages::TEXTURE_BINDING, &[encoded]);
        let [samples, depth] = [COLOR, DEPTH].map(|format| {
            texture(format, SAMPLES, wgpu::TextureUsages::empty(), &[]).create_view(&whole)
        });
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("viewport"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &samples,
                depth_slice: None,
                resolve_target: Some(&resolved.create_view(&whole)),
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Discard,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &depth,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(0.0),
                    store: wgpu::StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        self.draw(device, painter, &mut pass);
        drop(pass);

        // egui blends encoded colours: those go through as they are, unless its target decodes them.
        let sampled = resolved.create_view(&wgpu::TextureViewDescriptor {
            format: Some(if painter.linear { COLOR } else { encoded }),
            usage: Some(wgpu::TextureUsages::TEXTURE_BINDING),
            ..Default::default()
        });
        let entries = [
            entry(0, wgpu::BindingResource::TextureView(&sampled)),
            entry(1, wgpu::BindingResource::Sampler(&painter.sampler)),
        ];
        painter.finished = Some(bind(device, &painter.copy, &entries));
        vec![]
    }

    fn paint(
        &self,
        _: egui::PaintCallbackInfo,
        pass: &mut wgpu::RenderPass<'static>,
        resources: &CallbackResources,
    ) {
        let Some(painter) = resources.get::<Painter>() else { return };
        pass.set_pipeline(&painter.copy);
        pass.set_bind_group(0, &painter.finished, &[]);
        pass.draw(0..3, 0..1);
    }
}
