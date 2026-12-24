# 0058. Viewer rendering stack

Status: accepted (item 1 decided 2026-12-24 by the amendment at the end; items 2 to 5 as written)
Date: 2026-12-24

## Decision
**1. UI and 3D layer: open.** Candidates A (Bevy + `bevy_egui`), C (eframe + `wgpu` or `re_renderer`) and E (GPUI) are
those of `docs/research/ui-frameworks.md`, section 3. A is the one measured here. Its pins, which resolve together and
with the workspace (`nalgebra` stays 0.35.0; Bevy's `glam` is 0.33.12):
```toml
bevy = { version = "=0.20.1", default-features = false, features = ["bevy_gizmos_render", "bevy_log", "bevy_pbr", "bevy_winit", "jpeg", "keyboard", "mouse", "multi_threaded", "png", "std", "wayland", "x11"] }
bevy_egui = { version = "=0.43.2", default-features = false, features = ["default_fonts", "render"] }
egui_plot = "=0.37.0"
```
`bevy_egui` 0.43.2 wants egui `^0.36`, so `egui_plot` 0.38 and 0.39 do not fit. Of Bevy's defaults these are off: audio,
gamepad, animation, glTF, scenes, sprites, text and `bevy_ui`, picking, post-processing, anti-aliasing, and the
tonemapping tables, so the camera must name a `Tonemapping` that needs none (the default does). No candidate but C with
its fonts off passes `deny.toml` as it is. **The lead decides these lines**; my own `cargo deny` runs:

| Candidate | `allow` needs | Else |
|---|---|---|
| A, pins above | `"MIT-0"` (`encase`, 3 crates, unavoidable) | the fonts exception below |
| A, `bevy_egui` defaults | also `"BSL-1.0"` | from the clipboard, on Windows only; without `manage_clipboard`, no copy and paste |
| C, eframe 0.38.1 with `wgpu`, `egui_plot` 0.39.0 | nothing | the fonts exception, or `default_fonts` off and a font of our own |
| C with `re_renderer` 0.47.0 | `"CC0-1.0"` (3 crates) | `default-features = false`: `import-dae` brings RUSTSEC-2026-0194 and -0195 |
| D, Bevy + Feathers | `"MIT-0"` | |
| E, `gpui` 0.3.0 + `gpui-component` | `"0BSD"`, `"CC0-1.0"`, `"BSL-1.0"` (5 crates) | |

The fonts exception: `exceptions = [{ allow = ["OFL-1.1", "Ubuntu-font-1.0"], crate = "epaint_default_fonts" }]`.

**2. Precision: camera-relative, by hand; no `big_space`.** It holds for any GPU renderer, as the error is in the `f32`
sums of the matrices, which all share. New plain module `apps/apsis-viewer/src/view.rs`:
- Every position is `f64` metres about the run's frame centre. Each frame, for each viewport, the CPU takes
  `position - eye` in `f64` and narrows it in one function, the only `f64` to `f32` conversion of a position and the
  only bridge to another vector type: `pub fn to_render(relative: &Vector3<f64>) -> [f32; 3]` (`glam`: `Vec3::from_array`).
  `nalgebra`'s `convert-glam033` is not used: it ties `nalgebra` to the renderer's `glam`. The eye is the origin and the
  view matrix a rotation. In Bevy a `Transform` serves one eye, so each viewport needs its own entities on its own
  render layer; with `wgpu` it is a uniform per view.
- Depth is reversed, infinite `f32`, near plane 0.1 m. Bevy culls beyond `far`, 1000 m by default: set it.
- A body is a unit sphere of 512 x 256 segments scaled to its PCK radii (a sphere would put Earth's pole 21 km out). A
  facet sags 120 m, 0.07 px at the limb from 400 km. Below 10 km the globe's own `f32` vertices show (table below):
  points on the ground are placed as positions, never as globe vertices.
- A trajectory is cut into pieces, each with an `f64` anchor and `f32` vertices about it. A piece longer than 1000 times
  its distance to the eye is rebuilt about the eye that frame; the rest only move their anchor (0.13 px, derived).
- **True scale and illustrative** differ in two factors only, one for bodies and one for spacecraft, each about the
  object's own centre and 1 in true scale. Positions, trajectories and camera never change. The viewport's caption shows
  the mode and both factors; ADR 0059 item 3 says what is hidden in it.

**3. Gate: a workspace member, its interface behind a feature.** `apsis-viewer` has a feature `gui`, off by default,
that brings every UI and 3D dependency (`optional = true`) and `src/gui/`; the binary has `required-features = ["gui"]`.
The plain modules and their tests (ADR 0057 items 3 and 5) build without it and run in every gate as any crate's, so
`crates/apsis-view` is not needed. `xtask` turns it on by what a branch changed:

| Changed | Compile steps |
|---|---|
| `apps/apsis-viewer/`, or a path that means the workspace (root `Cargo.toml`), and a full `check` | all, with `--features apsis-viewer/gui` |
| any of `crates/` | as today, and clippy also takes `--package apsis-viewer --features apsis-viewer/gui`: an API change that breaks the interface cannot merge |
| only `apps/apsis-cli`, docs or tasks | as today |

So the `gui` tests of a merge that changes only `crates/` first run at the batch check. `cargo xtask mutants` needs the
feature too when `src/gui/` changed (`--features`; not tried). **`deny.toml` gets `[graph]
all-features = true`**: without it `cargo deny` passed with `MIT-0` missing, as it does not see optional crates.

**4. Tests without a screen.** In every gate, as ordinary tests: `view.rs` (narrowing, the case below under 0.01 px,
projection and its inverse, picking by ray and by pixel distance, scale factors, the piece rule), `interpolate.rs`,
`cursor.rs`, and `plot.rs` (each pixel column's extremes, gaps). With `gui`: the systems that place, show and remove
things, run without window or GPU (Bevy: `MinimalPlugins`, `app.update()`; the prototype's passed with no display set;
egui: `egui_kittest` queries, no images). Bevy systems take parameters by value: `src/gui/` allows
`clippy::needless_pass_by_value`; `Component`, `Resource`, `SystemParam` and `QueryData` derive under our
`unsafe_code = "forbid"`. **No image comparison**: it needs a software Vulkan driver (this machine has only NVIDIA's),
so the gate would depend on a system package, and would test the driver. Not tested and checked by eye, on a list
in the merge report: shaders, colour, texture orientation, blending, fonts, layout, windows, pointer focus, frame rate.

**5. Assets.** In `datasets.toml` (ADR 0007), fetched by `cargo xtask fetch`, never committed; 3.0 MB, so no optional
group yet. Read as bytes through `dataset::locate` and decoded by us, not by a framework's asset folder. Longitude 0 is
at the centre of both. Licence text for both: "NASA media guidelines: generally not subject to copyright in the US;
acknowledge NASA (nasa.gov/nasa-brand-center/images-and-media)".

| Name | `url`, under `https://assets.science.nasa.gov/content/dam/science/` | Pixels | `size_bytes` | `sha256` |
|---|---|---|---|---|
| `blue_marble` | `esd/eo/images/bmng/bmng-topography-bathymetry/december/world.topo.bathy.200412.3x5400x2700.jpg` | 5400 x 2700 | 2566770 | `a9f0088972dee0254610af851c4d6838ca3f2cf79176987e0a5713e2c15ec042` |
| `moon_color` | `cds/svs/a000000/a004700/a004720/lroc_color_2k.jpg` | 2048 x 1024 | 457942 | `f7130a1822681fa7512d7dcfd40db8c10b9ba4f06777910348698260ed7a2170` |

The 21600 x 10800 Blue Marble (29.9 MB) is over `wgpu`'s default texture limit of 8192, and Mars (USGS, public domain)
is one 12 GB file: both wait for tiling. **A texture absent or failing its hash**: the body is drawn in one flat colour
with a 15 degree graticule, and the status strip names the dataset and `cargo xtask fetch`. The viewer never downloads.

**6. Tasks.** The crate exists (T-0359). T1 to T4 need no choice of stack; T5 on wait for it. V = `apps/apsis-viewer/`.

| Task | Owns | Cases |
|---|---|---|
| T1, the lead's tooling | `xtask/src/{check,task}.rs`, `deny.toml` | 5: item 3's rows, a lower crate with the viewer, `check -p apsis-viewer` |
| T2 | `V/src/{view,lib}.rs`, `V/Cargo.toml` | 9: item 4's list for `view.rs`, both distances, eye at 30 au |
| T3 | `V/src/{plot,lib}.rs` | 5: one point, a spike kept, a gap, more columns than points, 1e6 points |
| T4 | `crates/apsis-io/datasets.toml` | the manifest's own tests |
| T5, after the lead's `deny.toml` lines | root `Cargo.toml` (A: the three lines of item 1), `V/Cargo.toml` (`gui`), `V/src/{main,lib}.rs`, `V/src/gui/mod.rs` | 2: the app updates without a window; an empty `Shown` |
| T6 | `V/src/gui/bodies.rs` | 5: radii, place, attitude, absent texture, bad hash |
| T7 | `V/src/gui/lines.rs` | 4: anchors, a piece near the eye, style by state, split at the cursor |
| T8 | `V/src/gui/camera.rs` | 5: focus, orbit, zoom, pick, input over a panel ignored |
| T9 | `V/src/gui/panels.rs` | 4: ADR 0059's step 1 |

**7. What a spike must measure to be compared.** This machine, in the background slice, with `RUSTC_WRAPPER=` empty,
load average noted. First the three below, with the scripts named there: (a) pins beside this workspace and `cargo deny
--all-features check`; (b) the four rows of the precision table through its own matrices; (c) `cold.sh` around the same
commands: cold, after a change in `apsis-sim`, after one in the viewer, and `target` size. Then the survey's list, on
its scene. **Of that list A has only (b) and (c)**, (b) for one viewport. **Not measured for A**: frame time (median,
p99, CPU, GPU), plot cost at 1e5 and 1e6 points, raw and decimated, and whether drag, scroll and keys reach only the
panel under the pointer. No window was opened.

## Why
Prototypes, not merged, in `/home/davidyoung/claude-scratch/apsis-T-0355/`: `repo/` (this tree with A), `base/`
(without), `base-c/` (with the feature), `precision/`, `lic/`; `build.sh`, `incr.sh`, `third.sh`, `times.txt`.
**A's dependencies.** `Cargo.lock` goes from 306 to 650 packages, all targets; second versions of a crate from 14 to 39.
No existing pin moves.

**Precision.** Worst error, px, of 20 000 random views each (1080 px high, 45 degrees): a point of a craft 400 km up,
through Bevy's `f32` view, projection and model matrices, against `f64`. "Storage" is what `f64` itself loses by holding
eye and craft about a far centre, in both methods alike.

| Frame centre, seen from | `f32` positions | camera-relative | `big_space`, 2000 m cells (its default) | 10 m cells | storage |
|---|---|---|---|---|---|
| Earth, 10 m | 294 | **3.7e-4** | 5.4e-2 | 4.0e-4 | 1.0e-7 |
| Earth, 1 au | 2.9e-4 | **3.1e-4** | 2.6e-4 | 2.8e-4 | 8.8e-14 |
| Sun, 10 m | inf | **3.9e-4** | 4.4e-2 | 3.9e-4 | 2.4e-3 |
| Sun, 1 au | 5.0e-4 | **3.6e-4** | 2.6e-4 | 2.6e-4 | 6.2e-13 |

With the craft 30 au from the centre, from 10 m: 3.3e-4, 4.7e-2 (2000 m cells), storage 7.4e-2. A globe vertex from
400, 10 and 1 km: 0.002, 0.085 and 0.83 px. Both methods are far below a pixel, so cost decides: about 12 lines against
one crate of 9066 lines, for Bevy 0.20 only as 0.14.0-rc.0, that replaces Bevy's `TransformPlugin`, puts every object in
a grid hierarchy and wants one such hierarchy per viewport.

**Build cost of A**, dev profile (optimised), CPU s (user + system) and wall s. Other work ran beside it (load average
41 to 157 on 32 threads), so compare the CPU figures; wall is indicative.

| | Without | With A |
|---|---|---|
| Tests, cold, no `sccache` | 1690 CPU, 136 wall | 4604 CPU, 286 wall |
| then clippy; docs, workspace | 131; 27 CPU | 375; 119 CPU |
| `target` after the three | 11.5 GB | 17.2 GB |
| Tests, a third worktree, `sccache` filled by two others | 86 wall | 206 wall: 135 crates missed, against 36 |
| Tests after a change in `apsis-sim` | 1018 CPU, 72 wall | 1075 CPU, 83 wall |
| Tests after a change in `apsis-net` | 500 CPU | 565 CPU |
| Tests after a change in the viewer only | | 23 CPU, 9 wall |

A merge that does not touch the viewer pays 6 to 13 %, which is little; what costs is the first build of every worktree,
2.7 times the CPU and half as much disk again, and each task has its own. With item 3's feature that build adds 2 CPU s;
the interface's type check adds 337 CPU s and 0.9 GB once per worktree, then 7 CPU s a change.

## Rejected
- `big_space`: above. A default member without a feature: the first build of every worktree, above.
- `--exclude apsis-viewer` in `xtask`: the plain modules' tests would not run when a lower crate changes (ADR 0057).
- A workspace of its own: a second list of versions and a second lock file.
- One `f32` origin moved now and then (rebasing): state to keep, and an error that grows until the next move.
- A new crate for the plain modules (ADR 0057's fallback): the feature does it without a layer.

## Amendment 2026-12-24: the stack is C, `egui` with our own `wgpu` renderer
The user saw both spikes' pictures, found no difference that decides, and set the criteria: **(1) performance of the
stack, (2) ease of agentic use** (the code is written and tested by agents, each task in its own worktree). Numbers:
`docs/research/spike-a.md`, `spike-c.md`, and this ADR's own tables; all taken on a loaded machine (load 57 to 218), so
only the large differences are used.

| Criterion | A: Bevy + `bevy_egui` | C: eframe + plain `wgpu` |
|---|---|---|
| 1. Frame without the big plot, CPU | 1.2 ms main + 2.3 ms render world, about 8 ms of process CPU | 1.3 to 2.5 ms on one thread |
| 1. Plot of 1e6 points, raw | 96 ms and more (egui 0.36, `egui_plot` 0.37.0) | 12 ms (`egui_plot` 0.39.0) |
| 1. Trajectory | `bevy_gizmos`; dashes cut by hand, look solid when dense | own shader, pieces kept on the GPU, real dashes |
| 2. First build of a worktree | 2.7 times today's CPU, +5.7 GB | 1.5 times, +2.0 GB |
| 2. Release trains to follow | three (Bevy, `bevy_egui`, egui held at 0.36); third-party crates a version behind | two (egui, `wgpu`) |
| 2. What an agent writes | ECS systems, by-value parameters, render layers per viewport, a pointer guard that fails for docked panes | plain functions over `view.rs`; one device, one loop |
| 2. Tests without a screen | `MinimalPlugins` for systems; `egui_kittest` 0.36 | `egui_kittest` 0.38.1: queries by accessibility tree |
| 2. Packages, licences | 650; `MIT-0` and the fonts | 541; the fonts and `BSL-1.0` |

**Decided.** UI: `eframe` and `egui` 0.38.1, `egui_tiles` 0.19.0, `egui_plot` 0.39.0, `egui_table`, `egui_ltreeview`
as needed. 3D: `wgpu` 30 directly, the host's device, a renderer written here on `view.rs` (spike C's plain variant: 380
lines for Earth, lines, picking and the passes). **Not `re_renderer`**: it copies the trajectory for each view each
frame (7 to 9 ms against 1.3 to 2.5) and has no dashes. Exact pins are T5's, by `cargo deny --all-features check`.
What C costs, known and accepted: lighting, atmosphere, materials and model loading are written here (under A only the
atmosphere was to be had, with open issues); `wgpu` had three major versions in 2026, so the renderer follows egui's
`wgpu` and no other. **Licences**, the lead's lines for `deny.toml`: `[graph] all-features = true`; `"BSL-1.0"` in
`allow` (eframe's clipboard, Windows-only crates; ADR 0059 item 5 needs copying); `exceptions = [{ allow = ["OFL-1.1",
"Ubuntu-font-1.0"], crate = "epaint_default_fonts" }]`. Item 3's `xtask` table stands, read for `eframe` in place of
Bevy; item 4's Bevy lines (`MinimalPlugins`, `needless_pass_by_value`) fall away; in item 6, T5 takes eframe's pins and
T6 to T9 keep their files. Rule from the spike: eframe does not paint a hidden window, only `App::logic`, so reading the
session belongs there. Rejected: A, on both criteria above; E (GPUI), no released way to composite a GPU texture on
Linux (`docs/research/ui-frameworks.md`).
