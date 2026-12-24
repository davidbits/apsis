struct View {
    // From metres about the eye to clip coordinates.
    clip: mat4x4f,
    // The unit sphere to metres about the eye.
    body: mat4x4f,
    // 1 / radius^2 along the body's axes; w is 1 with a colour map.
    shape: vec4f,
    // Unit vector to the Sun; w is 0 when it is not known.
    sun: vec4f,
    // Width and height, px.
    size: vec4f,
};
@group(0) @binding(0) var<uniform> view: View;

@group(0) @binding(1) var color_map: texture_2d<f32>;
@group(0) @binding(2) var color_sampler: sampler;

struct BodyOut {
    @builtin(position) clip: vec4f,
    @location(0) normal: vec3f,
    @location(1) uv: vec2f,
};

@vertex fn body_vertex(@location(0) p: vec3f, @location(1) uv: vec2f) -> BodyOut {
    let normal = (view.body * vec4f(p * view.shape.xyz, 0.0)).xyz;
    return BodyOut(view.clip * (view.body * vec4f(p, 1.0)), normal, uv);
}

@fragment fn body_fragment(in: BodyOut) -> @location(0) vec4f {
    // Lines every 15 degrees, one pixel wide.
    let grid = in.uv * vec2f(24.0, 12.0);
    let width = fwidth(grid);
    let off = abs(fract(grid - 0.5) - 0.5) / max(width, vec2f(1e-6));
    let line = 1.0 - clamp(min(off.x, off.y), 0.0, 1.0);
    let flat_color = mix(vec3f(0.10, 0.13, 0.17), vec3f(0.45, 0.50, 0.55), line);
    let texel = textureSample(color_map, color_sampler, in.uv).rgb;
    let color = select(flat_color, texel, view.shape.w > 0.0);
    let day = max(dot(normalize(in.normal), view.sun.xyz), 0.0);
    // The night side, oceans too, stays dimly visible against space.
    let lit = color * 1.5 * day + 0.05 * (color + 0.12);
    return vec4f(select(color, lit, view.sun.w > 0.0), 1.0);
}

// One for each piece: its anchor, m from the eye, with its first vertex's turn from the cursor, rad; and its colour,
// whose w is its opacity, or 2 to fade over a revolution before the cursor; and in style half its width, px, then of its
// dashes the period in turn, rad, how far into one the turn 0 is, in periods, and the share drawn, 0 for a solid line.
struct Piece { offset: vec4f, color: vec4f, style: vec4f };
@group(0) @binding(3) var<storage, read> pieces: array<Piece>;
// `track::PIECE`: the last vertex of a piece starts no chord.
const PIECE: u32 = 129u;
const REVOLUTION: f32 = 6.2831853;

struct LineOut {
    @builtin(position) clip: vec4f,
    @location(0) @interpolate(linear) across: f32,
    @location(1) @interpolate(linear) color: vec4f,
    // Half the width, and the share of a dash.
    @location(2) @interpolate(flat) style: vec2f,
    // In periods of its dashes, from the last whole one before the chord.
    @location(3) @interpolate(linear) dash: f32,
};

@vertex fn line_vertex(@builtin(vertex_index) v: u32, @builtin(instance_index) i: u32, @location(0) a: vec4f, @location(1) b: vec4f) -> LineOut {
    let piece = pieces[i / PIECE];
    var ca = view.clip * vec4f(a.xyz + piece.offset.xyz, 1.0);
    var cb = view.clip * vec4f(b.xyz + piece.offset.xyz, 1.0);
    let turn = piece.offset.w + vec2f(a.w, b.w);
    let faded = piece.color.a == 0.0 || piece.color.a == 2.0 && turn.y < -REVOLUTION;
    if i % PIECE == PIECE - 1u || faded || max(ca.w, cb.w) <= 0.1 {
        return LineOut(vec4f(0.0, 0.0, 0.0, 1.0), 0.0, vec4f(), vec2f(), 0.0);
    }
    // Cut at the near plane.
    let cut = (0.1 - ca.w) / (cb.w - ca.w);
    let at_near = mix(ca, cb, cut);
    if ca.w < 0.1 { ca = at_near; } else if cb.w < 0.1 { cb = at_near; }
    let d = (cb.xy / cb.w - ca.xy / ca.w) * view.size.xy;
    let along = select(vec2f(1.0, 0.0), d / length(d), length(d) > 1e-6);
    let side = f32(v & 1u) * 2.0 - 1.0;
    let reach = side * (piece.style.x + 1.0);
    let far = v == 2u || v >= 4u;
    let c = select(ca, cb, far);
    let left = clamp(1.0 + select(turn.x, turn.y, far) / REVOLUTION, 0.0, 1.0);
    let alpha = select(piece.color.a, left * left, piece.color.a == 2.0);
    let shift = 2.0 * reach * vec2f(-along.y, along.x) / view.size.xy;
    var dash = 0.0;
    if piece.style.w > 0.0 {
        let phase = vec2f(a.w, b.w) / piece.style.y + piece.style.z;
        dash = select(phase.x, phase.y, far) - floor(phase.x);
    }
    let position = vec4f(c.xy + shift * c.w, c.zw);
    return LineOut(position, reach, vec4f(piece.color.rgb, alpha), piece.style.xw, dash);
}

@fragment fn line_fragment(in: LineOut) -> @location(0) vec4f {
    let width = max(fwidth(in.dash), 1e-6);
    let across = clamp(in.style.x + 0.5 - abs(in.across), 0.0, 1.0);
    let share = in.style.y;
    // From the middle of the dash to its ends; as dense as the dashes are where they are finer than pixels.
    let off = abs(fract(in.dash - share * 0.5 + 0.5) - 0.5);
    let dashed = mix(clamp((share * 0.5 - off) / width + 0.5, 0.0, 1.0), share, clamp(width * 2.0 - 0.5, 0.0, 1.0));
    return vec4f(in.color.rgb, in.color.a * across * select(1.0, dashed, share > 0.0));
}

// The finished viewport, pixel for pixel, into the interface's own pass.
@group(0) @binding(0) var finished: texture_2d<f32>;
@group(0) @binding(1) var finished_sampler: sampler;

struct CopyOut { @builtin(position) clip: vec4f, @location(0) uv: vec2f };

@vertex fn copy_vertex(@builtin(vertex_index) v: u32) -> CopyOut {
    let uv = vec2f(f32(v & 1u), f32(v >> 1u)) * 2.0;
    return CopyOut(vec4f(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, 0.0, 1.0), uv);
}

@fragment fn copy_fragment(in: CopyOut) -> @location(0) vec4f {
    return textureSample(finished, finished_sampler, in.uv);
}
