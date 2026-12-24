//! The renderer of the space viewport on the interface's own device (ADR 0058): the central body and the
//! trajectories into a texture of their own, with depth and four samples a pixel, then that into egui's pass.

use std::collections::HashMap;
use std::path::Path;
use std::sync::{Arc, Weak};

use eframe::egui_wgpu::{CallbackResources, CallbackTrait, Renderer, ScreenDescriptor};
use eframe::{egui, wgpu};
use nalgebra::{Matrix4, Vector3};
use wgpu::util::DeviceExt as _;

use crate::body::{Body, Pose};
use crate::frame::Frame;
use crate::source::State;
use crate::track::{self, Dash, Lines, PIECE, Seen, Track};
use crate::view::{Eye, to_render};

const COLOR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// A pixel.
const SAMPLES: u32 = 4;
/// Of the globe, around and from pole to pole (ADR 0058 item 2).
const SEGMENTS: [u32; 2] = [512, 256];

/// Bytes of a line's vertex: its place and its turn.
const VERTEX: u64 = 16;

/// An anchor with its turn, a colour and a style, as `Piece` in the shader.
type PieceData = [[f32; 4]; 3];
/// Half the width of a trajectory, px.
const TRACK: f32 = 0.9;

/// What outlives a frame, kept with egui's renderer.
struct Painter {
    body: wgpu::RenderPipeline,
    line: wgpu::RenderPipeline,
    copy: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    map: wgpu::TextureView,
    globe: wgpu::Buffer,
    /// The vertices of each frame's tracks, as long as a viewport shows them.
    tracks: HashMap<Frame, (Weak<Seen>, wgpu::Buffer)>,
    /// Whether the interface's pass takes linear colours.
    linear: bool,
    /// Each viewport as drawn last, to be copied.
    finished: HashMap<usize, wgpu::BindGroup>,
}

impl Painter {
    /// Keeps the vertices of `seen`, and of no other that no viewport shows any more.
    fn keep(&mut self, device: &wgpu::Device, seen: &Arc<Seen>) {
        // Those of the same frame are of another time of a session.
        self.tracks.retain(|frame, (kept, _)| {
            kept.strong_count() > 0 && (*frame != seen.frame || kept.as_ptr() == Arc::as_ptr(seen))
        });
        self.tracks.entry(seen.frame).or_insert_with(|| {
            let vertices: Vec<_> = seen.tracks.iter().flat_map(Track::vertices).collect();
            let vertices = bytemuck::cast_slice(&vertices);
            (Arc::downgrade(seen), buffer(device, vertices, wgpu::BufferUsages::VERTEX))
        });
    }
}

/// A line that is not a trajectory.
pub struct Stroke {
    /// Along it, m from the eye.
    pub points: Vec<Vector3<f64>>,
    pub color: egui::Color32,
    /// Half of it, px.
    pub half_width: f32,
}

/// Vertices with their pieces, made for one frame.
#[derive(Default)]
struct Own {
    vertices: Vec<[f32; 4]>,
    pieces: Vec<PieceData>,
}

impl Own {
    fn new(strokes: &[Stroke]) -> Self {
        let mut own = Self::default();
        for Stroke { points, color, half_width } in strokes.iter().filter(|s| s.points.len() > 1) {
            let color = egui::Rgba::from(*color).to_array();
            let last = points.len() - 1;
            for first in (0..last).step_by(PIECE - 1) {
                let vertices = (0..PIECE).map(|i| track::point(&points[last.min(first + i)], 0.0));
                own.vertices.extend(vertices);
                own.pieces.push([[0.0; 4], color, [*half_width, 0.0, 0.0, 0.0]]);
            }
        }
        own
    }
}

/// The pieces of a set of vertices, drawn twice: their whole length dim, then what is past as a trail that fades away
/// over a revolution. So the way a spacecraft goes shows also where it has been before, and where others have.
struct Pieces {
    dim: Vec<PieceData>,
    trail: Vec<PieceData>,
}

/// One frame of the viewport.
pub struct Shot {
    /// Of the viewport.
    viewport: usize,
    seen: Arc<Seen>,
    size: [u32; 2],
    /// `View` in the shader.
    view: Vec<[f32; 4]>,
    globe: bool,
    /// Of the run's own vertices, by track.
    whole: Pieces,
    /// Pieces of a track, and those of them before the cursor's.
    of_track: usize,
    split: usize,
    /// Of the vertices near the eye.
    near: Vec<[f32; 4]>,
    near_pieces: Pieces,
    /// Lines under the trajectories, and over them.
    under: Own,
    over: Own,
}

/// A spacecraft's dim colour, and that of its trail: a `w` of 2 is for the shader to fade. What is predicted is
/// brighter, for its dashes to be seen, and what is outdated has lost most of its colour.
fn line_colors(color: egui::Color32, state: State) -> [[f32; 4]; 2] {
    let [r, g, b, _] = egui::Rgba::from(color).to_array();
    let grey = |x: f32| if state == State::Outdated { 0.25 * x + 0.12 } else { x };
    let dim = match state {
        State::Recorded | State::Past => 0.13,
        State::Predicted => 0.55,
        State::Outdated => 0.7,
    };
    [(dim, 1.0), (1.0, 2.0)].map(|(dim, w)| [grey(r) * dim, grey(g) * dim, grey(b) * dim, w])
}

/// Half a width, a period, a phase and the share of a period that is drawn: solid lines are of what is recorded or past,
/// long dashes of what is predicted and dots of what is outdated.
fn style(Dash { state, period, phase }: Dash) -> [f32; 4] {
    let share = match state {
        State::Recorded | State::Past => 0.0,
        State::Predicted => 0.65,
        State::Outdated => 0.25,
    };
    #[expect(clippy::cast_possible_truncation, reason = "the renderer takes f32")]
    let [period, phase] = [period as f32, phase as f32];
    [TRACK, period, phase, if period > 0.0 { share } else { 0.0 }]
}

impl Shot {
    /// What `eye` sees of `seen` in this viewport; `colors` are the spacecraft's, by id, and `strokes` the lines under
    /// the trajectories and over them.
    pub fn new(
        (viewport, seen): (usize, Arc<Seen>),
        eye: &Eye,
        (body, pose): (&Body, &Pose),
        lines: &Lines,
        colors: &[egui::Color32],
        [under, over]: [&[Stroke]; 2],
    ) -> Self {
        let radii = body.radii.unwrap_or_default();
        let model = Matrix4::new_translation(&(pose.centre - eye.position))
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

        let of_track = lines.anchors.first().map_or(1, Vec::len);
        let mut whole = Pieces { dim: vec![], trail: vec![] };
        for (id, color) in colors.iter().enumerate() {
            let pieces = lines.anchors[id].iter().zip(&lines.turns[id]).zip(&lines.dashes[id]);
            for ((anchor, turn), dash) in pieces {
                let [dim, trail] = line_colors(*color, dash.state);
                let anchor = anchor.map(|anchor| track::point(&anchor, *turn));
                let piece =
                    |color| anchor.map_or([[0.0; 4]; 3], |anchor| [anchor, color, style(*dash)]);
                whole.dim.push(piece(dim));
                whole.trail.push(piece(trail));
            }
        }
        let (mut near, mut near_pieces) = (vec![], Pieces { dim: vec![], trail: vec![] });
        for strip in lines.near.iter().filter(|s| s.points.len() > 1) {
            let last = strip.points.len() - 1;
            let [dim, trail] = line_colors(colors[strip.craft], strip.state);
            let length = strip.points.windows(2).map(|w| (w[1] - w[0]).norm()).sum();
            let distance = strip.points.iter().map(Vector3::norm).fold(f64::INFINITY, f64::min);
            let turned = [strip.turns[0], strip.turns[last]];
            // Its vertices' turns are from the cursor's.
            let period = Dash::new(strip.state, length, turned, distance, eye).period;
            let phase = if period > 0.0 { lines.turned[strip.craft] / period } else { 0.0 };
            let style = style(Dash { state: strip.state, period, phase: phase.rem_euclid(1.0) });
            for first in (0..last).step_by(PIECE - 1) {
                let vertices = (0..PIECE).map(|i| last.min(first + i));
                near.extend(vertices.map(|i| track::point(&strip.points[i], strip.turns[i])));
                near_pieces.dim.push([[0.0; 4], dim, style]);
                let trail = if strip.past { trail } else { [0.0; 4] };
                near_pieces.trail.push([[0.0; 4], trail, style]);
            }
        }
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "whole pixels")]
        let size = eye.size.map(|x| x as u32);
        Self {
            viewport,
            seen,
            size,
            view,
            globe: body.radii.is_some(),
            whole,
            of_track,
            split: lines.split,
            near,
            near_pieces,
            under: Own::new(under),
            over: Own::new(over),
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

/// Prepares `renderer`, whose pass has colours in `format`, to draw [`Shot`]s around this body.
pub fn install(
    renderer: &mut Renderer,
    (device, queue, format): (&wgpu::Device, &wgpu::Queue, wgpu::TextureFormat),
    (radii, map): (Option<Vector3<f64>>, Option<image::RgbaImage>),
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
        Some(wgpu::VertexBufferLayout { array_stride: VERTEX, step_mode, attributes })
    };
    let chord = [
        point(&wgpu::vertex_attr_array![0 => Float32x4]),
        point(&wgpu::vertex_attr_array![1 => Float32x4]),
    ];
    let blend = Some(wgpu::BlendState::ALPHA_BLENDING);
    let white = || image::RgbaImage::from_pixel(1, 1, image::Rgba([u8::MAX; 4]));
    let globe = globe(&radii.unwrap_or(Vector3::repeat(1.0)));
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
        tracks: HashMap::new(),
        linear: format.is_srgb(),
        finished: HashMap::new(),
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
        if self.near.is_empty() {
            return;
        }
        let Some((_, tracks)) = painter.tracks.get(&self.seen.frame) else { return };
        let vertices = |all: &[[f32; 4]]| {
            buffer(device, bytemuck::cast_slice(all), wgpu::BufferUsages::VERTEX)
        };
        let [near, under, over] =
            [&self.near, &self.under.vertices, &self.over.vertices].map(|all| vertices(all));
        pass.set_pipeline(&painter.line);
        let mut draw = |vertices: &wgpu::Buffer, pieces: &[PieceData], ranges: &[[usize; 2]]| {
            if pieces.is_empty() {
                return;
            }
            let pieces = buffer(device, bytemuck::cast_slice(pieces), wgpu::BufferUsages::STORAGE);
            let entries =
                [entry(0, view.as_entire_binding()), entry(3, pieces.as_entire_binding())];
            pass.set_bind_group(0, &bind(device, &painter.line, &entries), &[]);
            pass.set_vertex_buffer(0, vertices.slice(..));
            pass.set_vertex_buffer(1, vertices.slice(VERTEX..));
            for [from, to] in ranges.iter().filter(|[from, to]| from < to) {
                #[expect(clippy::cast_possible_truncation, reason = "a buffer holds fewer")]
                pass.draw(0..6, (from * PIECE) as u32..(to * PIECE - 1) as u32);
            }
        };
        let (whole, near_all) = (&self.whole, [[0, self.near_pieces.dim.len()]]);
        draw(&under, &self.under.pieces, &[[0, self.under.pieces.len()]]);
        draw(tracks, &whole.dim, &[[0, whole.dim.len()]]);
        draw(&near, &self.near_pieces.dim, &near_all);
        let past = (0..whole.trail.len()).step_by(self.of_track);
        let past: Vec<_> = past.map(|first| [first, first + self.split]).collect();
        draw(tracks, &whole.trail, &past);
        draw(&near, &self.near_pieces.trail, &near_all);
        draw(&over, &self.over.pieces, &[[0, self.over.pieces.len()]]);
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
        painter.keep(device, &self.seen);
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
        let finished = bind(device, &painter.copy, &entries);
        painter.finished.insert(self.viewport, finished);
        vec![]
    }

    fn paint(
        &self,
        _: egui::PaintCallbackInfo,
        pass: &mut wgpu::RenderPass<'static>,
        resources: &CallbackResources,
    ) {
        let Some(painter) = resources.get::<Painter>() else { return };
        let Some(finished) = painter.finished.get(&self.viewport) else { return };
        pass.set_pipeline(&painter.copy);
        pass.set_bind_group(0, finished, &[]);
        pass.draw(0..3, 0..1);
    }
}
