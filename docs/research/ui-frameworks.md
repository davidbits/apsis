# Rust UI frameworks for the viewer

Survey for ADR 0058, read on 2026-12-24; it decides nothing. Every fact is from a source in section 6. **(u)** marks
what was not verified. "main" is the default branch at the commit listed there. Nothing was built or run: crate counts
and licence results come from resolving manifests and running `cargo deny` with this repository's `deny.toml`.

**Findings that move the decision**

- Rune is a UI framework, public since 2026-10-22. It **deleted `wgpu` on 2026-12-16**, so no `wgpu` renderer (Bevy,
  `re_renderer`) can share its GPU device: the whole 3D scene would be written here, against Rune's own GPU API.
- GPUI is a separate Apache-2.0 repository and crate (0.3.0, 2026-12-09). **On Linux it cannot composite an
  application's GPU texture**: its `wgpu` renderer skips those primitives, and the request (issue #14) is open. Applications
  that show 3D in it on Linux copy every frame through the CPU or use a fork.
- Of the larger UI frameworks, egui, Bevy, iced and Slint host an own 3D scene on Linux by a released, documented route.
  Slint fails `deny.toml`; iced 0.14 is on `wgpu` 27, which Bevy 0.20 (`wgpu` 30) cannot share.
- `bevy_egui` 0.43.2 needs egui 0.36, two breaking releases behind. That pins `egui_plot` to 0.37.0, which lacks the
  dense-line speed-up of 0.38.0.
- **Of the combinations in section 3, only eframe with plain `wgpu` and its default fonts off passes `deny.toml`
  unchanged.** Bevy, GPUI and `re_renderer` each need a decision on the allow list.

## 1. The two named projects

### Rune (`anomalyco/rune`)

| | |
|---|---|
| What | Native GPU-rendered UI framework in Rust: own renderer, text, layout, animation, windowing. macOS, Windows, Linux, iOS, Android, web |
| Who | Anomaly, the makers of OpenCode. One author has 7,467 of 9,956 commits. No outside pull requests: "our agents usually turn it around fast" |
| Licence | MIT. Of its 60 Linux crates, almost all its own, one fails `deny.toml` (`rune-text-fonts`, OFL-1.1) |
| Published | Git only, "pin a rev of `dev`". No tag, no release. The README describes `rune-ui` snapshots on crates.io; no such crate exists there |
| Pace | First commit 2026-10-22; 6,949 commits since 2026-11-24; last read 2026-12-23. The changelog is one undivided "dev" section of 8,000 lines |
| Wayland | Own backend, X11 optional. Open: fullscreen on a chosen monitor (#11500), a drag that cancels itself on GNOME (#11850) |
| Own 3D scene | Yes, by design: `El::effect` reserves a slot in the layout and a `Compositor` draws there; its docs name "an MSAA + depth 3D scene". `rune::wgpu` is now an alias of Rune's own `rune-gpu` |
| Panels | `rune-kit`: tables, tabs, code editor, `LineChart` (`Vec<f32>` values, no x values). `rune-headless`: a dock model without its view |
| Text, input, a11y | Own shaping, editing and IME; own bridges to AT-SPI2, UI Automation and NSAccessibility |
| Headless | The broadest here: PNG, element tree and scripted input with no display server, on a virtual clock, also from `cargo test` |
| Built with it | OpenCode Desktop (rewrite); BIMCraft is building an experimental Rune front end beside its egui one |

**For Apsis.** The user probably pointed at it for its finish and its headless tooling, which suits agent-written code.
Against it: no version to pin but a commit, one dominant author, documents behind the code (`PLAN.md` still says `wgpu`
on Linux), and the 3D side starts from zero on a GPU API that only Rune provides. Worth another look after a
first tagged release.

### GPUI (`zed-industries/gpui`)

| | |
|---|---|
| What | The UI framework of the Zed editor, now in its own repository; Zed itself depends on it by git revision |
| Who | Zed Industries, many authors. A community fork, `gpui-ce`, exists (0.3.0, 2026-10-20) |
| Licence | Apache-2.0 |
| Published | crates.io: `gpui` with `gpui_platform`. 0.2.0 2025-10-09, 0.2.2 2025-10-22, 0.3.0 2026-12-09 |
| Churn | Pre-1.0. Main already lists 53 breaking notes after 0.3.0 |
| Wayland | Yes, a feature of `gpui_platform` (X11 too). Linux renders with `wgpu` 31, macOS with Metal, Windows with Direct3D 11 |
| Own 3D scene | **Not on Linux.** `paint_surface` is macOS and iOS only and takes a CoreVideo buffer; native views are drawn by the Metal renderer only. The portable route copies GPU to CPU to GPU each frame: a user measured 29 to 37 ms per 4K video frame (#14) |
| Workarounds on Linux | *CPU copy*: rbx-native, gpui-maps ("a frame or two of latency"). *Fork*: `gpui_interop` 0.2.1 (2026-11-03) shares a texture or dma-buf without a copy, but calls itself experimental and needs the `bite-gpui` fork (one publisher). *Surface below the window*: `parallax-3d` 0.10.1 (2026-12-16), nothing translucent above it, one author |
| Text, input, a11y | `cosmic-text` on Linux; IME; AccessKit |
| Headless | `#[gpui::test]` with a seeded scheduler and virtual clock, simulated input, screenshots from a headless window |
| Built with it | Zed, Delta, Longbridge Pro, 401 entries in its showcase. With 3D: rbx-native (a scene editor on GPUI Kit and `wgpu`, used daily on X11 by its author), Pomelo (circuit boards) |

`gpui-component` (repository `longbridge/gpui-kit`, Apache-2.0, 1.1.0 of 2026-12-21, weekly releases) adds what an
engineering tool needs: serialisable docks, virtual tables, 75+ components, charts. Its line shape takes `f32`; no
decimation was found in it.

**For Apsis.** The richest set of desktop panels among the released options. Today the main viewport can sit among them on
Linux only by a copy per frame or on a fork of the framework. If #14 lands, it becomes a full candidate.

## 2. The field

Release dates are crates.io. Breaking = releases that break the API. A11y = accessibility.

| Framework | Last release; breaking pace | Licence; maintainer | Wayland | Own 3D scene in the layout | Text, input, a11y | Headless tests | Built with it |
|---|---|---|---|---|---|---|---|
| Bevy UI + Feathers | 0.20.1, 2026-10-28; about every 3 months | MIT/Apache; Bevy organisation | yes | native (`ViewportNode` shows a camera) | `parley`; text input; AccessKit, on Unix "only works with experimental screen readers" | app without window; render to image | bevyearth |
| Bevy + `bevy_egui` | 0.43.2, 2026-12-11; follows both parents | MIT; one main author | yes | native; egui drawn over or beside cameras | as egui | as Bevy | Elodin, SolarSim |
| egui / eframe | 0.38.1, 2026-12-15; 4 since June | MIT/Apache; one main author, sponsored by Rerun | yes; child-window bugs (#5145, #9296) | `wgpu` paint callback, or a registered texture | `harfrust` shaping, no right-to-left yet; IME; AccessKit | `egui_kittest`: queries and image snapshots | Rerun, BIMCraft, leo-viz |
| GPUI + kit | 0.3.0, 2026-12-09 | Apache; Zed, Longbridge | yes | on Linux only by CPU copy or a fork | `cosmic-text`; IME; AccessKit | yes | Zed, rbx-native |
| Rune | none (git) | MIT; Anomaly | yes | yes, own GPU API only | own; own bridges | yes, the broadest | OpenCode Desktop |
| iced | 0.14.0, 2025-12-07; one a year | MIT; one main author; "experimental" | yes | `shader` widget, `wgpu` 27 (main: 30) | `cosmic-text`; IME; **no a11y** (#552) | `iced_test` | COSMIC desktop (`libcosmic`) |
| Slint | 1.19.1, 2026-11-24; stable 1.x | **GPL-3.0, royalty-free or paid**; SixtyFPS | yes | `wgpu` 30 texture, feature `unstable-wgpu-30`; Bevy examples both ways | own; a11y feature | testing backend | (u) |
| Xilem / Masonry | 0.5.0, 2026-12-03; 2 in 14 months | Apache; Linebender; "experimental" | yes (winit) | placeholder layer only; the winit host draws no external content | `parley`; AccessKit | `masonry_testing` | small apps |
| Floem | 0.2.0, 2024-11-14; 0.3.0 unreleased | MIT; Lapce | yes | `webgpu` example on main | AccessKit optional on main | test crate on main | Lapce |
| Makepad | 1.0.0, 2025-05-13; work is git only | MIT/Apache; Makepad | in source (u) | own 3D renderer; no `wgpu` route found | semantic tree; OS a11y (u) | remote control tool | Robrix |
| Dioxus | 0.7.10, 2026-07-30; 0.8 alpha | MIT/Apache; DioxusLabs | yes (WebKitGTK) | web view: no. Native renderer: `wgpu` texture example, "experimental" | web; native (u) | native headless example | (u) |
| Tauri | 2.13.1, 2026-12-12; stable 2.x | MIT/Apache; Tauri | yes (WebKitGTK) | no: #15213 open; child web views are X11 only | web | (u) | (u) |
| Freya | 0.5.4, 2026-11-22; 0.6 alpha | MIT; one main author | yes | Skia canvas callback; no `wgpu` found | Skia; AccessKit | `freya-testing` | (u) |
| Vizia | 0.5.0, 2026-12-12 | MIT; one main author | (u) | Skia; (u) | AccessKit | (u) | (u) |
| `dear-imgui-rs` | 0.24.0, 2026-12-10; 6 from 2026-10-10 | MIT/Apache; one author | (u) | `wgpu` and experimental Bevy backends | C++ library; a11y (u) | (u) | (u) |
| Fyrox (own UI) | 1.0.1, 2026-03-28; 2.0 candidate on main | MIT; one main author | (u) | native engine, UI with docks | own; a11y (u) | (u) | its editor |

**Web technology.** Tauri's interface is HTML and script in WebKitGTK. The scene would be WebGL or WebGPU inside the web
view, fed by copying snapshots across the process boundary at display rate, and rule 1 (all application code is Rust)
would bend. It is the right tool for forms and documents. Dioxus' own `wgpu` renderer avoids the web view but is
labelled experimental.

**Bevy's own widgets.** 0.20 ships buttons, sliders, number and text input, lists, menus and headless tabs. Split panes,
the tree view, docking and dock styling merged between October and December and are on main only; saving layouts and
floating panels are open (#25958). No plot widget was found.

**The 3D side**

| Option | State | For Apsis |
|---|---|---|
| Bevy as renderer | 0.20.1, `wgpu` 30 (main: 31). `RenderCreation::Manual` accepts a device made elsewhere | Lighting, atmosphere, glTF, picking, gizmos. `big_space` for `f64` range: 0.13.0 is for Bevy 0.19, only 0.14.0-rc.0 for 0.20; one main author |
| `wgpu` directly | 31.0.1, 2026-12-05; three majors in 2026 (29, 30, 31) | Full control of precision and depth; everything else written here |
| `re_renderer` (Rerun) | 0.47.0, 2026-12-16, `wgpu` 30, MIT/Apache | Lines and points are first class, many views, usable alone. View matrices are `f32`: subtract the camera first. A new version with every Rerun release |
| `three-d` | 0.19.0, 2026-04-17, MIT; one main author | OpenGL, so no sharing with `wgpu` |
| Fyrox | see above | An engine with its own editor and UI; `f64` support (u) |
| `rend3` | archived, last commit 2024-05-03 | Out |
| `viewport-lib` | 0.24.1, 2026-11-16 | Made for this (egui, iced, Slint hosts), but **GPL-3.0-only**: out |

## 3. Combinations that could carry the application

Crates = Linux dependencies resolved, a proxy for build cost, which no project documents in figures (Bevy only advises
dynamic linking and a fast linker). `deny.toml` = licences it would have to allow; no advisory was reported.

| | A. Bevy + `bevy_egui` | B. eframe + Bevy into a texture | C. eframe + `wgpu` or `re_renderer` | D. Bevy + Feathers | E. GPUI + kit + `wgpu` |
|---|---|---|---|---|---|
| Free | Engine, camera, picking, `big_space`; docks (`egui_tiles` 0.17.1), `egui_plot` 0.37.0 | The same engine; current egui, `egui_plot` 0.39.0, `egui_kittest` | Current egui and its tests; one device, one loop | One engine, one UI, no bridge crate | The widest set of panels, docks and tables |
| Written here | Pointer ownership between panels and scene; decimation; perhaps a GPU plot | The device and texture bridge (Slint's example is a model), input forwarding, resize | Camera, spheres, textures, atmosphere, glTF, picking; `f64` origin | Docks until the next release; plots, tables | The frame path into GPUI, the renderer of C (or Bevy without a window), decimated plots |
| Risk | Three release trains; `bevy_egui` is one person; egui 0.38 waits in #517 | Bevy main is on `wgpu` 31, egui on 30 (#9018): the next Bevy can break the bridge until egui moves | Scope of the renderer; `re_renderer` follows Rerun's needs | Young widgets, changing each release | A copy per frame or a fork until #14 lands; 53 breaking notes pending; GPUI is on `wgpu` 31, Bevy 0.20 on 30 |
| Crates | 388 | 367 | 230 with `wgpu`; 392 with `re_renderer` (video and Arrow crates) | 359 | 509 |
| `deny.toml` | MIT-0 (`encase`, 3 crates); OFL-1.1 and Ubuntu-font (egui's default fonts) | as A | with `wgpu`: the fonts only, and **passes** with them off; with `re_renderer`: CC0-1.0 too | MIT-0 | 0BSD, CC0-1.0, BSL-1.0 (5 crates) |

**Plots at 1e5 to 1e6 points** are solved by none of them. The authors of `egui_plot` report 10 lines of 20,000 values
falling from 10 ms to 3.5 ms per frame with 0.38.0; A cannot use that version yet. Rerun and Elodin both moved plot
lines to the GPU and aggregate them. Plan a decimation step here whatever is chosen.

**Worth a spike: A, C and E.** B needs none of its own first: A measures its renderer and C its host. The same scene for
each: Earth and a spacecraft at 400 km, a trajectory of 1e5 vertices, two viewports, six docked panels, one plot of 1e6
points, a snapshot every frame, on this machine's Wayland session.

| Spike | Measure |
|---|---|
| A | Median and 99th percentile frame time, CPU and GPU; plot cost at 1e5 and 1e6 points, raw and decimated; worst screen-space error from 10 m and from 1 au with `big_space` 0.14.0-rc.0; whether drag, scroll and keys reach only the panel under the pointer; cold and incremental build |
| C | The same frame, plot and build figures; the same error with a camera-relative origin; lines written for a lit textured Earth, trajectory lines and picking, with plain `wgpu` and with `re_renderer`; an `egui_kittest` snapshot on a software Vulkan driver |
| E | Only if the finish of A or C is judged too low. First the copy per frame with released GPUI: frame time and added latency for two viewports at full window size, and the redraw cost of the panels at display rate. Only if that fails: lines changed in `gpui_renderer_wgpu` to draw one application texture, and whether #14 would take them |

## 4. What comparable Rust applications use

| Application | Stack | What its authors report |
|---|---|---|
| Elodin Editor (aerospace simulation and telemetry), 0.23.0, 2026-12-13 | A: Bevy 0.19, `bevy_egui` 0.40, `egui_tiles`, `big_space` with `i128` cells | Input leaked through panels until every consumer asked who owns the pointer (#637). Own GPU plots, about 12,400 lines, "one envelope per pixel column". Still on Bevy 0.19, with git pins while `big_space` and a camera crate caught up |
| Rerun Viewer, 0.47.0, 2026-12-16 | C: eframe, `egui_tiles`, `egui_plot`, own `re_renderer` | Immediate mode "removes all state management" and forces optimisation, but several million points will need caching and background work |
| SolarSim, 2026-11-09 | A: Bevy 0.19, `bevy_egui`; reads SPICE files with ANISE | True-scale Solar System; no stack report found |
| bevyearth (satellites), 2026-12-01 | D: Bevy 0.20 with Feathers | "Resizable panels", a self-described toy |
| leo-viz (constellations), 2026-12-17 | C: eframe 0.33 with `wgpu`, `egui_dock`, `egui_plot` | Carries a patched egui for an anti-aliasing fault |
| BIMCraft (building models), 2026-12-21 | egui 0.38; a Rune front end in a separate workspace | Rune kept separate because it needed patched dependencies at the commit used |
| rbx-native (3D scene editor), 2026-12-21 | E: GPUI Kit, own `wgpu` renderer, CPU copy | Carries patched copies of GPUI crates and of `wgpu-hal` |
| orts (astrodynamics), 2026-12-21 | Rust engine, browser viewer, charts in uPlot | No native interface |
| xtce-gs (ground station), 2026-12-23 | eframe, `egui_plot` | Immediate mode reading a store the decoder writes |

The two mature applications nearest to Apsis chose A (Elodin) and C (Rerun). No space or simulation
application was found on GPUI, iced, Slint or Rune.

## 5. Not covered

GTK (`gtk4` 0.11.5, 2026-09-20), Qt (`cxx-qt` 0.10.0, 2026-08-24), Ribir and Cushy were read on crates.io only. No
framework's Wayland behaviour, frame time or look was tried. Contributor counts are GitHub's and are a rough bus factor.

## 6. Sources

Opened 2026-12-24. Repositories are on `github.com`; the date is the commit read.

- **Rune** `anomalyco/rune` fe9b5cfd5, 2026-12-23: README, ARCHITECTURE, PLAN, CHANGELOG, `crates/{rune,rune-gpu}/Cargo.toml`,
  `crates/rune-host/src/compose.rs`, `crates/rune-headless/src/dock.rs`, `docs/*api-index.md`, issues #11500, #11850; `wgpu` removal
  a91e271e9, 2026-12-16. `anomalyco/opencode` `packages/desktop/README.md`.
- **GPUI** `zed-industries/gpui` c267f389, 2026-12-23: README, RELEASING, `docs/src`, `release_notes`, `gpui_renderer_wgpu/src/wgpu_renderer.rs`,
  `gpui/src/window.rs`, issues #11 (2026-11-27), #14 (2026-12-08, last comment 2026-12-20);
  `https://gpui.rs/docs/reference/release-notes/`. `zed-industries/zed` `Cargo.toml` 61d40031, 2026-12-23;
  `zed-industries/awesome-gpui` 9795d9f, 2026-12-21; `longbridge/gpui-kit` a8b719f, 2026-12-24; `gpui-ce/gpui-ce` 2026-12-15;
  `xuckless/parallax` 2026-12-24; `bite-gpui/gpui_interop` bb859259, 2026-11-03; `chteau/rbx-native` 1862406a, 2026-12-21;
  `swatmobility/gpui-maps` 2d1b20b, 2026-12-20; `HaiwenZhang/Pomelo-Desktop` 2026-12-20.
- **Bevy** `bevyengine/bevy` d2fc3155, 2026-12-24, and tag v0.20.1, 2026-10-28: README, `Cargo.toml`, `bevy_ui_widgets`, `bevy_feathers`,
  `bevy_render/src/settings.rs`, `examples/app`, issue #25958 (2026-12-04); `https://bevy.org/news/bevy-0-20/` (2026-10-08);
  `https://bevy.org/learn/quick-start/getting-started/setup/`. `vladbat00/bevy_egui` dd1f8d8a, 2026-10-25, #517 (2026-12-07);
  `aevyrie/big_space` 1cdf1ad0, 2026-10-08.
- **egui** `emilk/egui` 74e4dac7, 2026-12-17: README, changelogs, `docs/accessibility.md`, `egui-wgpu/src`, `egui_kittest/README.md`,
  issues #5145, #8577, #9018, #9296, #9328. `emilk/egui_plot` ac7a50f7, 2026-12-01: CHANGELOG, #258, #260 (merged 2026-09-23).
- **Others** `iced-rs/iced` 1778a675, 2026-12-11, #552; `pop-os/libcosmic` 2026-12-23; `slint-ui/slint` 8c40384b, 2026-12-23 (LICENSE,
  CHANGELOG, `examples/bevy`); `linebender/xilem` dfaf9bab, 2026-12-23 (README, `masonry_core/src/app/visual_layers.rs`,
  `masonry_winit/src/event_loop_runner.rs`); `lapce/floem` fb3f1f3c, 2026-12-23; `lapce/lapce` README; `makepad/makepad` 15cf31c3,
  2026-12-02; `project-robius/robrix` README; `DioxusLabs/dioxus` 6fb42d6b, 2026-12-22; `tauri-apps/tauri` 3da58562, 2026-12-23,
  #13740, #15213; `tauri-apps/wry` README; `freya-rs/freya` 979abff1, 2026-12-22; `vizia/vizia` 153db5f1, 2026-12-18;
  `Latias94/dear-imgui-rs` 2026-12-13; `FyroxEngine/Fyrox` 042fed91, 2026-12-22; `asny/three-d` 0e5ece5f, 2026-06-24;
  `BVE-Reborn/rend3` d088a841, 2024-05-03.
- **Applications** `elodin-sys/elodin` ac6a7b32, 2026-12-23 (CHANGELOG, `Cargo.toml` files, `elodin-editor-dev/SKILL.md`,
  #637 merged 2026-05-28); `rerun-io/rerun` c026e1ec, 2026-12-23 (ARCHITECTURE, CHANGELOG, `re_renderer`, `examples/rust`);
  `jan-tennert/SolarSim` de5e25f4, 2026-11-09; `jwhelland/bevyearth` 058a1041, 2026-12-01; `LeoDOS-Project/leo-viz` 13c80cbd, 2026-12-17;
  `IPedrax/BIMCraft` 77029ecb, 2026-12-21; `sksat/orts` ff597383, 2026-12-21; `RustSpaceLab/xtce-gs` 575c7f2d, 2026-12-23.
- **crates.io** `https://crates.io/api/v1/crates/<name>` (versions, dates, licences) and `/<version>/dependencies` for every crate
  named above with a version.
