# Spike A: Bevy with `bevy_egui`

Measured on 2026-12-24 for ADR 0058 item 1; it recommends nothing. Pins, licences, precision and build cost are in ADR
0058. Added here: `egui_tiles` 0.17.1 with `serde`. Prototype: `S` = `/home/davidyoung/claude-scratch/apsis-T-0367`.

**Machine**: 32 threads, RTX 3050, driver 620.85.02, Hyprland 0.57.2, three 1920x1080 monitors. **The load average was 62
to 193 throughout, and the runs were in the low-priority slice.** Wall times are therefore upper bounds, p99 above all is
mostly waiting for a core, and no quiet run was had. "On CPU" (thread time) and "process CPU" (all threads, per frame)
leave that waiting out. Spike T-0368 used the GPU during some runs, and GPU clocks were not fixed.

**Scene**: as the contract asks; Blue Marble texture, MSAA 4x, no shadows, atmosphere or stars; placeholder content.
Release profile. Build with `$S/run.sh cargo build --release`; `run.sh` is the slice wrapper.

## 1. Frame time

2000 frames after 300 of warm-up, both cameras moving, ms as median / p99. Offscreen, uncapped, waiting for the GPU every
frame. GPU is a timestamp pair around all passes, without buffer uploads. Load is at the end of the run; two runs each.

| Run | Load | Frame | CPU, main world | CPU, render world | GPU | Process CPU |
|---|---|---|---|---|---|---|
| 1920x1080 | 127 | 13.5 / 20.6 | 13.2 / 17.7 | 4.1 / 15.1 | 3.8 / 6.7 | 23.4 |
| | 102 | 13.9 / 40.7 | 13.5 / 35.6 | 4.8 / 24.9 | 4.1 / 10.1 | 27.8 |
| 3840x2160, UI scale 1 | 142 | 17.3 / 112 | 16.7 / 98.4 | 6.0 / 67.3 | 4.7 / 13.6 | 30.5 |
| | 103 | 40.1 / 192 | 36.7 / 175 | 21.1 / 139 | 9.4 / 34.0 | 36.2 |
| Hidden window, 1872x984, no vsync | 78 | 14.4 / 40.2 | 13.8 / 37.8 | 5.1 / 23.4 | 4.3 / 8.9 | 25.1 |
| 1920x1080, plot pane empty | 103 | 4.2 / 5.7 | 1.2 / 1.9 | 2.3 / 3.5 | 1.5 / 1.9 | 8.1 |
| | 76 | 7.0 / 17.5 | 2.0 / 7.5 | 3.9 / 12.3 | 2.0 / 4.4 | 11.8 |
| the same, 2e3 vertices | 100 | 3.9 / 6.6 | 1.1 / 2.8 | 2.0 / 4.8 | 1.2 / 1.8 | 7.1 |
| the same, 1e6 vertices, 500 frames | 115 | 14.8 / 21.0 | 1.9 / 4.0 | 7.8 / 13.3 | 5.4 / 6.7 | 19.3 |

Most of the full scene's frame is `reduce` over 1e6 points, run again every frame (item 2). Not used: a first 1080p run
at load 218 (37.2 / 247), and a first window run that overlapped another of mine (23.3 / 253). 4K was never in a window:
no monitor has it. Reproduce: `$S/bench.sh <load limit> <file>`; raw output in `$S/results-{a,b,loaded}.txt`,
`$S/shots/window.log`.

## 2. Plot cost

1920x1080, plot about 1860 px wide, one solid line, still cameras; medians of two runs, ms. "Pane" is the plot's own code
on CPU, `reduce` included. Tessellation is all panels', as wall time.

| Points | Load | Pane | Tessellate | Render world | GPU | Frame | Process CPU |
|---|---|---|---|---|---|---|---|
| no plot | 124, 106 | 0 | 0.4, 0.8 | 2.4, 4.3 | 1.5, 3.4 | 4.3, 9.2 | 8.3, 13.4 |
| 1e5 raw | 193, 64 | 0.4, 0.5 | 14.5, 9.3 | 16.8, 11.9 | 6.0, 4.5 | 28.2, 19.3 | 38.8, 31.6 |
| 1e5 reduced | 174, 90 | 1.6, 1.5 | 1.1, 0.9 | 4.3, 3.6 | 1.8, 1.7 | 7.3, 6.2 | 15.8, 15.0 |
| 1e6 raw, 300 frames | 134, 117 | 3.3, 5.7 | 72, 171 | 63, 184 | 10.8, 17.7 | 96, 241 | 190, 290 |
| 1e6 reduced | 173, 62 | 10.7, 10.8 | 0.7, 0.8 | 3.8, 4.6 | 3.1, 4.0 | 12.9, 13.4 | 23.2, 24.4 |
| 1e6 raw, dashed ahead, 60 frames | 114, 94 | 29.7, 37.1 | 87, 70 | 58, 69 | 15.5, 10.5 | 124, 114 | 206, 204 |

`reduce` itself is 10.8 ms of the 1e6 pane and is the same in any stack; keeping its result while range and data stand
still was not tried. A reduced line cannot drive `egui_plot`'s automatic range (it holds only what the range shows, so the
range never widens): the range must be set. Reproduce: the same script.

## 3. Input

22 of 22 cases right: wheel, left and right drags, keys and typing over views, tree, plot, timeline, margins and a
detached plot. A drag stays with the pane it began in; F acts on the view under the pointer; Space, L and K act everywhere
except while text is typed. Load does not matter here. Reproduce: `$S/run.sh target/release/spike input`.
- **What it took**: each viewport is an egui widget over the 3D rectangle (about 10 lines), and no Bevy system reads input.
- **`bevy_egui`'s own guard does not work for docked panes**: of 27 pointer messages, all over panes, 21 to 23 passed
  `not(egui_wants_any_pointer_input)`, as egui does not count its background layer. Ready-made Bevy cameras would leak.
- `egui_plot` zooms with Ctrl and the wheel; the wheel alone took 4 lines.
- **Limits**: messages were written as winit writes them, without system windows. The path from Wayland through winit,
  touch, input methods and the clipboard were not tested.

## 4. Second window and layout

| | Result |
|---|---|
| Panel or 3D view in a system window | Works: `Window`, camera, egui context and schedule per pane, about 56 lines. Tried with the plot and with view 1 |
| Main window and detached window on screen together | **Not measured.** The hidden-workspace rule covers a process's first window only (`initial_workspace_tracking` is 1), so the main one was an image. In item 3 both contexts ran at once, without system windows |
| Restore a layout in a new process | Works: tile moved to a tab, share changed, two panes detached, cameras and plot range; all three pictures identical to the pixel. JSON, 129 lines |
| Size and place of a window | Partly: size is saved and requested, but the compositor tiled 900x420 to 1872x984. Place is not saved: Wayland does not let a program set it |
| Dragging a tab out to detach | No: `egui_tiles` stays in one context; a button does it. Closing the window to dock again is written, not run |

Reproduce: `$S/window.sh detplot window --screen detached --detach plot`, and `$S/shot.sh` with `--save` and `--layout`.
This Hyprland has a Lua configuration, so the contract's `dispatch exec` line is a syntax error; `window.sh` gives the same
rule as `hl.dsp.exec_cmd(cmd, { workspace = "special:apsis silent" })`. Every window stayed there and focus did not move.

## 5. What each element would rest on

"Built" is in the prototype. Crates marked * were compiled with these pins, not run. "Ours" is written here.

| Element | Rests on |
|---|---|
| Space viewport | Built: Bevy camera per view, ours for eye and projection (66 lines); 30 au not tried here |
| Body | Built: Bevy sphere and `StandardMaterial`; ours: mip levels (34 lines, Bevy makes none for a loaded image). Night lights: a shader of ours |
| Trajectory line | Built: retained `bevy_gizmos`; ours: pieces, split and dashes (124 lines) |
| Status strip | Built as text: egui; ours: typed epoch and rate. Default font's digits are equally wide (tested) |
| Timeline | Built as a bar: egui painter, ours (46 lines). Zoom, 1e5 instants and merging: ours |
| Labels and markers | Built for two objects: egui painter, ours. 1e3 without flicker: ours |
| Palette, key map | `nucleo-matcher` 0.3.1*; window and map ours |
| Object tree | Built plain: egui; `egui_ltreeview` 0.9.0*, or `ScrollArea::show_rows` |
| Inspector | Built plain: egui; quantity fields ours; copying needs `bevy_egui`'s clipboard feature (ADR 0058) |
| Plot | Built: `egui_plot` 0.37.0 and `reduce` |
| Tiled dock | Built: `egui_tiles` 0.17.1; windows ours |
| Arrows, access lines, shadow arcs | `bevy_gizmos`; constant pixel size of heads ours |
| Ground map | egui painter or `egui_plot` image; cuts at antimeridian and poles ours |
| Alerts, margin board | Built as a grid: egui; `egui_table` 0.10.0* for many rows |
| 3D handle | `transform-gizmo-egui` 0.11.0* (takes `f64` matrices); maneuver axes and epoch handle ours |
| Ellipsoid, tube | Bevy mesh and blending, with its order-independent transparency; tube mesh ours |
| Distribution view | `bevy_gizmos` lines or a line shader of ours; picking one of 1e4 ours |

**Judged hardest here**: (1) **trajectory line**: `Dashed` in `bevy_gizmos` restarts at every vertex, so a dense line looks
solid; dashes are cut by vertex count (9 to 18 px, not constant) and, near the eye, in screen space on the CPU. Four
styles at 1e6 samples probably want our own shader. (2) **Timeline**: no crate, all ours. (3) **Uncertainty tube**:
transparent, long, thin, against a body, in `f32` pieces.

**Lines written**, without blanks and comments: scene 169, lines 124, view 66, panels 592, windows and start-up 361.

## 6. Pictures

In `$S/shots/`: `scene-1080.png`, `scene-4k.png` (UI scale 2), `scene-4k-scale1.png` (as timed), `window.png` (the hidden
window), `detplot-Plot.png`, `detview-View1.png` (detached), `before.png`, `after.png` (layout saved, restored). Reproduce:
`$S/shot.sh <name> [--size 3840x2160 --scale 2]`. `Screenshot::image` gives a black picture, without an error, when the
target's scale is not 1; the capture must name the target with its scale.
