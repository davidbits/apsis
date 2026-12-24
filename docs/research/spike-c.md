# Spike C: `egui` with the scene on `wgpu` or on `re_renderer`

Measurements for ADR 0058 item 1, not a recommendation. Taken on 2026-12-24: Ryzen 9 5900XT (32 threads), RTX 3050,
driver 620.85.02, Hyprland 0.57.2. S = `/home/davidyoung/claude-scratch/apsis-T-0368`; the prototype is `S/proto`, run
in the background slice. **plain** is the scene on `wgpu` 30; **rr** is the scene on `re_renderer` 0.47.0. The machine
was never idle, and at times spike A used the same GPU, so *thread* (processor time of the one thread that does all the
work) says more than wall time.

```sh
S=/home/davidyoung/claude-scratch/apsis-T-0368; export CARGO_TARGET_DIR=$S/t-proto; P=$S/t-proto/release/proto-c
cd $S/proto && cargo build --release --features rerun    # without the feature: plain only; <r> is plain or rerun
$P bench <r> <width> <height> <scale> <frames> <kept|reduced|raw>    # item 1
$P plot 300; $P probe <r>; $P pick rerun; $P precision; $P shot <r> <width> <height> <scale> <png>
$S/window.sh <log> window <r> 200 none    # a window in the hidden workspace, killed if it shows elsewhere
$S/nested.sh start; $S/nested.sh run <log> window <r> 1200 none    # windowed frames; "plain 1300 detach" for item 4
$S/nested.sh stop; $S/builds.sh; $S/builds2.sh; python3 -I $S/count.py    # the end: build cost, lines written
```

## 1. Frame time
Milliseconds, median / p99 of 2000 frames, lowest to highest of four rounds (`S/bench.sh`, `S/bench4.sh`; output in
`S/bench-2.txt`, `S/bench-4.txt`). Offscreen, two viewports, all panels; CPU is the interface, tessellation, encoding
and submit; GPU is by timestamps. The plot's reduced line is kept until its range or width changes.

| Renderer, size | CPU wall | CPU thread | GPU | Load average |
|---|---|---|---|---|
| plain, 1920x1080 | 1.4-4.3 / 3.3-24 | 1.3-2.5 / 2.8-3.7 | 0.5-2.6 / 0.6-7.0 | 57-205 |
| plain, 3840x2160 at scale 2 | 1.6-5.6 / 4.8-28 | 1.6-2.7 / 2.7-4.2 | 1.1-3.1 / 2.3-5.0 | 57-200 |
| rr, 1920x1080 | 7.8-13.6 / 34-58 | 7.2-9.3 / 12-17 | 1.1-2.1 / 7.0-8.1 | 95-179 |
| rr, 3840x2160 at scale 2 | 16-21 / 53-123 | 9.9-13.8 / 13-25 | 3.7-6.8 / 12-21 | 121-218 |

- rr's extra processor time is the trajectory: its line data lives for one frame and one view, so 1e5 vertices are
  copied for each view each frame (3.1 and 2.0 ms for the two viewports; plain 0.3 and 0.1). Plain keeps the pieces on
  the GPU and moves only anchors. At ADR 0059's 1e6 samples rr's share would grow about tenfold (derived, not run).
- **In a window** (1878x1038 on a 60 Hz headless output, see item 4): frame interval plain 16.7 / 36, rr 19.6 / 103;
  eframe's own `cpu_usage` plain 2.6 / 22, rr 14.6 / 75; load 140 and 175. No real monitor and no 4K window was
  measured.
- eframe does not paint a hidden window: it runs only `App::logic`, so reading the engine belongs there, not in `ui`.
  In the hidden workspace a window drew no measurable frames, even with `RequestPaintWhileHidden`.

## 2. Plot
One 1900x300 plot alone, median / p99 of 300 frames, three runs, load 75-79; an empty plot costs 0.2.

| Points | Raw, thread | Reduced each frame, thread | `reduce` alone, wall |
|---|---|---|---|
| 1e5 | 1.3-1.7 / 2.5-2.6 | 1.6-1.8 / 2.4-3.0 | 1.1-1.7 |
| 1e6 | 12.0-12.6 / 17-20 | 10.3-12.6 / 17-18 | 10.1-12.4 |

GPU at most 1.0 at p99. Reducing each frame saves nothing, because the reduction itself reads every point. Kept while
the range and width stand still, the whole plot panel costs 0.3 in the full frame. A pan changes the range every frame
and pays the 1e6 row; avoiding that needs a pyramid of extremes, written here. The full 1080p frame reduced each time:
19.9 / 22.5 thread, load 159.

## 3. Input
`probe`: 20 synthetic cases through egui's own event queue, the same result for both renderers, 0 wrong (load 94-108).

| Input | Reaches | What it took |
|---|---|---|
| Drag | the widget it began on, also when it ends over another | nothing: `Response::dragged_by` |
| Wheel | the viewport, plot or tree under the pointer | one `hovered()` test per viewport |
| Keys for a viewport (F) | the viewport under the pointer | the same test |
| Keys for the viewer (Space, L) | the viewer, whatever is under the pointer | one early return on `egui_wants_keyboard_input` |
| Keys while text is typed | the text field only | the same return |
| Tab | egui's focus, not the viewer | removed in `App::raw_input_hook` (5 lines); arrows and Esc need the same |

Not tested: real devices, and keys typed in a detached window. Each window has its own input, so the viewer's keys must
be read in every window; the prototype reads them in the main one only.

## 4. Second window and saved layout
| Behaviour | Result |
|---|---|
| Plot and a viewport each in a system window, drawn live, sharing cursor and camera | works, both at once |
| Back to its old place, by program or by closing the window | works |
| Tree, splits, cameras and detached set saved as JSON and restored, windows reopened | works; the same layout by value, but the text differs, as `egui_tiles` saves hash maps |
| Window position | not possible on Wayland: egui gets no position and cannot set one; size was not saved |

Load 177-182. `egui_tiles` has no detaching: about 20 lines here on `show_viewport_immediate`, which redraws all windows
together. Hyprland's workspace rule holds only for a process's first window (read in its source, not tried), so this ran
in a second Hyprland inside the hidden workspace
(`S/nested/hyprland.lua`), closed afterwards; nothing was shown or focused in the user's session. `dispatch exec` now
takes Lua, so `S/window.sh` states the same rule in that syntax.

## 5. What ADR 0059 item 8 would rest on
"Here" is written in this repository. Not marked: read or judged, not built. **P**: in the prototype, at least in part.

| Element | Rests on |
|---|---|
| Space viewport **P** | host `wgpu` 30.0.2; targets, depth and passes here, or `re_renderer` 0.47.0 |
| Body **P** | here under both: rr's lights are two fixed ones and its textures have no mipmaps; levels of detail, tiles here |
| Trajectory line **P** | here (shader), or rr's lines; rr has no dashes (its stipple flag is ignored), so they are strips cut here |
| Status strip **P** | egui 0.38.1; epoch and rate parsing here |
| Timeline **P** (a bar) | here, on egui's painter; `dopesheet-egui` 0.5.0 counts integer ticks |
| Labels and markers **P** (one) | egui's painter; declutter here |
| Palette and key map | here on egui, with `nucleo` 0.5.0 for matching |
| Object and branch tree **P** | `egui_ltreeview` 0.11.0 (1e4 rows not tried); prototype: egui's own rows |
| Inspector **P** (read only) | egui's fields; units, refusals and exact copy here |
| Plot **P** | `egui_plot` 0.39.0 and `reduce`; pyramid for panning here |
| Tiled dock **P** | `egui_tiles` 0.19.0; detaching here |
| Arrows, access lines, shadow arcs | the line renderer; arrow heads and arcs here |
| Ground map | egui's painter or `egui_plot`; antimeridian and poles here |
| Alert list, margin board **P** (a grid) | `egui_table` 0.12.0; acknowledging here |
| 3D handle | here; `transform-gizmo` 0.11.0 is on egui 0.36 |
| Uncertainty ellipsoid and tube | here: a transparent pass, or a custom renderer in rr's `Transparent` phase |
| Distribution view | `egui_plot` heat map; drawing 1e4 futures and picking one here |

**Judged hardest**: the *body* (0.1 px to filling the view, night side, textures over 8192 px: no crate found for it);
the *timeline* (1e5 instants merged and scrubbed at display rate, all on egui's CPU painter); the *3D handle* (usable
edge-on, and no crate for this egui).

## 6. Screenshots
In `S/shots/`: `plain-1080.png`, `plain-2160.png`, `rerun-1080.png`, `rerun-2160.png`, `rerun-builtin-earth-1080.png`
(rr's own mesh and lights: no night side, aliased), `detached.png` (three windows). In `rerun-1080.png` the line ahead
of the craft looks solid: a dash there cannot be shorter than one segment, and a segment is wider than the view.

## Lines written
Rust and WGSL without blanks and comments, formatted by this repository's `rustfmt.toml`, by region tags in the source.

| Part | plain | rr |
|---|---|---|
| Earth, lit and textured | 89 | 260 as a custom `Renderer`, with a picking pass; about 15 with rr's fixed lights |
| Trajectory lines | 62 | 55 |
| Picking | 56, a ray and pixel distances on the CPU: craft, epoch, longitude and latitude; 2.2-3.7 ms a click, load 94-115 | 32, on the GPU: object, first vertex of the strip and position, some frames later; the exact epoch needs the CPU |
| Device, targets, passes | 173 | 49 |
| Craft meshes | in the lines above | 23 |
| Shared: pieces, transforms, sphere, image | 64 | 64 |

## Precision, pins and build cost
**Precision** (ADR 0058's cases, seed and 20000 draws, through each renderer's own matrices): worst error in px.

| Case | `f32` positions | plain | rr |
|---|---|---|---|
| Earth-centred, craft at 10 m / 1 au | 84 / 1.8e-4 | 2.3e-4 / 1.5e-4 | 4.0e-4 / 3.0e-4 |
| Sun-centred, 10 m / 1 au | 4.2e7 / 2.1e-4 | 2.0e-4 / 1.6e-4 | 3.1e-4 / 3.1e-4 |
| 30 au from the centre, 10 m / 1 au | 1.3e8 / 4.8e-3 | 1.9e-4 / 1.6e-4 | 3.5e-4 / 3.1e-4 |
| A globe's own vertex from 400, 10, 1 km | | 0.002, 0.085, 0.82 | 0.002, 0.085, 0.82 |

**Pins** (`S/repo/Cargo.toml`, `S/repo-rr/Cargo.toml`): both resolve beside the workspace and move none of its versions.
`cargo deny --all-features check` fails on licences only:

| Tree | Packages, duplicated crates | `allow` needs |
|---|---|---|
| Workspace today | 307, 14 | nothing |
| plain | 541, 43 | the fonts exception (`default_fonts`), and `"BSL-1.0"` for eframe's `clipboard` (Windows-only crates), which ADR 0058's table omits; with both features off it passes |
| rr | 656, 50 | also `"CC0-1.0"` (`notify`, `tiny-keccak`, `to_method`) |

**Build** (`RUSTC_WRAPPER=` empty; processor s / wall s; load at start in brackets; log `S/times.txt`):

| Step | Workspace today | plain | rr |
|---|---|---|---|
| Cold, tests | 1797 / 207 [128] | 2708 / 176 [195] | 3654 / 376 [79] |
| then clippy | 163 / 70 [197] | 308 / 175 [157] | 354 / 67 [152] |
| then docs | 40 / 48 [214] | 59 / 152 [174] | 66 / 22 [111] |
| `target` after these, GB | 11.6 | 13.6 | 15.2 |
| Tests after a change in `apsis-sim` | 1058 / 88 [184] | 1004 / 197 [170] | 1022 / 90 [97] |
| Tests after a change in the viewer, 4 runs | | 2.4-4.1 / 1.3-116 [61-97] | 2.8-3.9 / 1.7-50 [61-109] |
| Viewer clippy after a change in it | | 86 / 28 [78] | 106 / 24 [73] |

Wall times follow the load more than the work. The incremental figures come from a prototype with no tests of its own.
