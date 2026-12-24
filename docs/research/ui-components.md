# Components and crates for the viewer

A survey for ADR 0058, not a decision. Read on 2026-12-24; the frameworks themselves are in `ui-frameworks.md` (T-0356).
Versions, dates, licences, target versions and downloads are from the crates.io API; limits are from each repository.
Nothing here was compiled or measured: performance figures are their authors'. "k/90d" is thousands of downloads in 90
days, inflated by CI.

## What it shows

1. **Bevy is the only host with a 3D scene to buy.** Under `egui` one general renderer exists (`re_renderer`). Under
   GPUI and `iced` the scene is written here on `wgpu`.
2. **Planets are written here under every host**: ellipsoid level of detail, night lights, rings and eclipse shadows
   have no maintained crate. Bevy 0.20.1 supplies only the atmosphere.
3. **Bevy's third-party crates lag it.** For 0.20, `big_space` has only a release candidate; `bevy_polyline` and
   `transform-gizmo-bevy` stop at 0.19.
4. **`bevy_egui` 0.43.2 is on `egui` 0.36, two releases behind 0.38.** Most panel crates below have a 0.36 release, but
   `egui_plot`'s is 0.37.0, before the dense-line path of 0.38.0 (author's benchmark: 10 ms to 3.5 ms).
5. **GPUI has the fullest panel set** (`gpui-kit`), but official `gpui` 0.3.0 paints external surfaces on Apple only.
6. **No proven mission timeline exists.** The nearest, `dopesheet-egui`, is a new, unused animation editor.
7. **Three licence traps.** Bevy's `screenrecording` feature links x264, which is GPL. `epaint_default_fonts` (0.38.1,
   optional) and `re_ui` add OFL-1.1, not in `deny.toml`. Hipparcos and Gaia data are CC BY-NC.

Hosts: Bevy 0.20.1 (2026-10-28, MIT OR Apache-2.0, `wgpu` 30); `egui`/`eframe` 0.38.1 (2026-12-15, MIT OR Apache-2.0,
`wgpu` 30); `gpui` 0.3.0 (2026-12-09, Apache-2.0, `wgpu` 31); `iced` 0.14.0 (2025-12-07, MIT, `wgpu` 27). A `wgpu` crate
shares a device with a host only on the same major version.

## Crate register

`~` before a licence: also Apache-2.0 at the user's choice. "0.36: x" is the release that fits `bevy_egui`.

| Crate | Version, released | Licence | Targets | k/90d | Gives; does not do; open issues |
|---|---|---|---|---|---|
| `big_space` | 0.13.0, 2026-10-08 | ~MIT | Bevy 0.19 | 10 | Integer grids plus `f32` `Transform`, floating origin; 0.14.0-rc.0 targets 0.20.0-rc.2, PR #83 open |
| `bevy_camera_controller` | 0.20.1, 2026-10-28 | ~MIT | Bevy 0.20 | 68 | Free, pan and pan-orbit cameras (upstreamed `bevy_editor_cam`); no follow; `bevy_panorbit_camera` 0.36.0 (2026-10-20, ~MIT) is the alternative |
| `bevy_picking` | 0.20.1, 2026-10-28 | ~MIT | Bevy 0.20 | 1751 | Mesh, sprite and UI hits; no line or point backend seen |
| `bevy` (`bevy_gizmos`) | 0.20.1, 2026-10-28 | ~MIT | - | 2723 | Pixel-width lines, retained assets, arrows, text, transform gizmo; no feathering (#12219) |
| `bevy_polyline` | 0.15.0, 2026-12-09 | ~MIT | Bevy 0.19 | 37 | Pixel-width lines; author: 500 x 4096 segments at 60 fps; no dashes (#40), joins (#1) or gradient (#68); 0.20 is PR #91 |
| `bevy_hanabi` | 0.20.0, 2026-11-01 | ~MIT | Bevy 0.20 | 105 | GPU particles with billboards; an effects system, not a catalogue renderer; 62 issues |
| `bevy_rich_text3d` | 0.8.1, 2026-11-09 | ~MIT | Bevy 0.20 | 14 | Text as mesh and atlas; no declutter |
| `transform-gizmo` | 0.11.0, 2026-08-17 | ~MIT | any; Bevy 0.19, `egui` 0.36 | 121 | Move, rotate, scale handles; no vector arrows |
| `bevy_3d_tiles` | 0.7.2, 2026-12-17 | ~MIT | Bevy 0.20 | 0.7 | OGC 3D Tiles streaming; needs a prepared tileset; 8 stars |
| `re_renderer` | 0.47.0, 2026-12-16 | ~MIT | `wgpu` 30 | 428 | Lines and points sized in UI points, meshes, sky box, GPU picking, reversed depth; built for Rerun's needs |
| `hexasphere` | 20.0.0, 2026-11-06 | ~MIT | any | 3339 | Subdivides an icosahedron or cube; no view-dependent detail offered |
| `starfield-catalogs` | 0.20.1, 2026-12-22 | MIT | any | 0.4 | Hipparcos and Gaia readers; 11 stars; the data keep their own licences |
| `jackdaw_panels` | 0.20.2, 2026-11-10 | ~MIT | Bevy 0.20 | 1.2 | Dock tree with saved layouts; no README; being upstreamed to Bevy (#25958) |
| `bevy_feathers` | 0.20.1, 2026-10-28 | ~MIT | Bevy 0.20 | 1193 | Editor widgets, list view, themes; no table, tree, plot, toast or palette |
| `bevy_egui` | 0.43.2, 2026-12-11 | MIT | Bevy 0.20, `egui` 0.36 | 757 | `egui` in Bevy; newer `egui` is PRs #510, #512, #517 |
| `bevy-inspector-egui` | 0.38.0, 2026-10-17 | ~MIT | Bevy 0.20, `egui` 0.36 | 233 | Reflection inspector; shows ECS state, not engine state |
| `bevy_enhanced_input` | 0.27.2, 2026-10-26 | ~MIT | Bevy 0.20 | 143 | Actions, contexts, chords; `leafwing-input-manager` 0.22.0 (2026-10-15, ~MIT) is the alternative |
| `egui_tiles` | 0.19.0, 2026-12-02 | ~MIT | `egui` 0.38 | 840 | Tiles, tabs, grids, `serde`; no detached windows; 0.36: 0.17.1 |
| `egui_dock` | 0.23.0, 2026-12-02 | MIT | `egui` 0.38 | 361 | Tabs, splits, tabs to `egui` windows, `serde`; wrong detached sizes (#340); 0.36: 0.21.1 |
| `egui_plot` | 0.39.0, 2026-12-01 | ~MIT | `egui` 0.38 | 1388 | Line, scatter, heat map, linked axes and cursors; CPU tessellation, points by value (#18, #222); 0.36: 0.37.0 |
| `egui_table` | 0.12.0, 2026-12-02 | ~MIT | `egui` 0.38 | 517 | "Millions of rows", sticky columns; "batteries not included"; 0.36: 0.10.0 |
| `egui_ltreeview` | 0.11.0, 2026-12-09 | MIT | `egui` 0.38 | 39 | Tree with selection and drag; virtualisation not verified; 0.36: 0.9.0 |
| `egui-probe` | 0.15.0, 2026-12-23 | ~MIT | `egui` 0.38 | 27 | Property editor by derive macro; 0.36: 0.13.0 |
| `egui_timeline` | 0.5.0, 2026-10-26 | ~MIT | `egui` 0.36 | 0.1 | Ruler, grid, playhead; no events or intervals |
| `dopesheet-egui` | 0.5.0, 2026-12-23 | ~MIT | `egui` 0.38 | 0.02 | Tracks, clips, markers, playhead for animation; integer ticks, not epochs; 0 stars |
| `egui-notify` | 0.24.0, 2026-10-30 | MIT | `egui` 0.37 | 62 | Toasts; no release for 0.38; 0.36: 0.23.0 |
| `egui-file-dialog` | 0.17.0, 2026-12-07 | MIT | `egui` 0.38 | 123 | In-app dialog; 0.36: 0.15.0 |
| `egui-phosphor` | 0.15.0, 2026-12-03 | ~MIT | `egui` 0.38 | 327 | Phosphor icon font; 0.36: 0.14.0 |
| `egui_kittest` | 0.38.1, 2026-12-15 | ~MIT | `egui` 0.38 | 2667 | Queries by AccessKit, image snapshots; 0.36: 0.36.2 |
| `re_ui` | 0.47.0, 2026-12-16 | ~MIT and OFL-1.1, Bitstream-Vera | `egui` 0.38 | 406 | Rerun's theme and a command palette; licence outside `deny.toml` |
| `gpui-kit` (`gpui-component`) | 1.1.0, 2026-12-21 | Apache-2.0 | `gpui` 0.3.0 | 1164 | Dock with saved state, data table, tree, command palette, toasts, themes, Lucide icons; `LineChart` draws one series (PR #5097) |
| `gpui-liveplot` | 0.4.0, 2026-11-10 | MIT | `gpui-kit` 0.9 | 1.3 | Append-only series, decimation, linked views and cursors; no heat map; not on `gpui-kit` 1.x; 8 stars |
| `ruviz-gpui` | 0.16.0, 2026-12-15 | ~MIT | `gpui` 0.3 | 2.1 | 30 plot types; interactive speed at 1e6 points not verified |
| `gpui_interop` | 0.2.1, 2026-11-03 | Apache-2.0 | `bite-gpui` 1.25, a fork | 2.2 | External 3D surface on Linux and Windows; not official `gpui`; no macOS |
| `iced_aw` | 0.14.1, 2026-04-27 | MIT | `iced` 0.14 | 132 | Tabs, menus, number input, pickers |
| `iced_plot` | 0.6.0, 2026-12-06 | MIT | `iced` 0.14 | 0.7 | GPU buffers, "millions of points", heat map example, linked axes; 87 stars |
| `iced_table` | 0.14.0, 2026-05-19 | MIT | `iced` 0.14 | 1.2 | Resizable columns; virtualisation not verified |
| `iced_palette` | 0.1.1, 2026-07-26 | MIT | `iced` 0.14 | 0.6 | Fuzzy palette; its README says work in progress |
| `iced_toaster` | 0.2.0, 2026-03-05 | MIT | `iced` 0.14 | 0.3 | Toasts; repository (Codeberg) not opened |
| `iced_test` | 0.14.0, 2025-12-07 | MIT | `iced` 0.14 | 135 | Simulated input and selectors |
| `lucide-icons` | 1.95.0, 2026-12-22 | MIT AND ISC | any, `iced` | 110 | Icon font |
| `rfd` | 0.18.0, 2026-11-07 | MIT | any | 28620 | Native dialogs, XDG portal or GTK; 88 issues |
| `nucleo` | 0.5.0, 2024-04-02 | MPL-2.0 | any | 668 | Fuzzy matcher for a palette; no release since, repository active 2026-06 |
| `bevy_image_export` | 0.18.0, 2026-10-09 | ~MIT | Bevy 0.20 | 1.0 | Frame sequence to files |
| `bevy_capture` | 0.6.0, 2026-06-27 | ~MIT | Bevy 0.19 | 0.8 | GIF and MP4 (`openh264` or the ffmpeg program); headless only |
| `ffmpeg-sidecar` | 2.7.1, 2026-11-27 | MIT | any | 718 | Pipes frames to an installed ffmpeg |
| `bevy_settings` | 0.20.1, 2026-10-28 | ~MIT | Bevy 0.20 | 22 | Settings resources to files |
| `confy` | 2.0.0, 2025-10-27 | MIT/X11 OR Apache-2.0 | any | 313 | Typed settings file; `serde`, `toml` and `dirs` 7.0.0 (2026-09-05, ~MIT) do the same |
| `tracing` | 0.1.45, 2026-12-14 | MIT | any | 366720 | Spans and logs |
| `tracing-tracy` | 0.12.0, 2026-08-25 | ~MIT | any | 2584 | Spans to the Tracy profiler |
| `wgpu-profiler` | 0.28.0, 2026-07-31 | ~MIT | `wgpu` 30 | 191 | GPU timer scopes; no `wgpu` 31 or 27 in this release |
| `accesskit` | 0.25.2, 2026-10-25 | ~MIT | any | 21156 | Accessibility tree |
| `image`; `tiff` | 0.25.10, 2026-03-10; 0.11.3, 2026-02-10 | ~MIT; MIT | any | 113661; 69316 | Decoding; no tiling into a level-of-detail pyramid |

Passed over: `bevy_vector_shapes` (early stage by its README), `bevy_mod_picking` and `bevy_mod_raycast` (archived),
`rend3` (archived), `bevy_mod_billboard` (Bevy 0.14), `bevy_atmosphere` (Bevy 0.16), `bevy_terrain` (never on crates.io,
Bevy 0.14, last push 2025-04), `three-d` 0.19.0 (OpenGL, `egui` 0.34), `re_time_panel` (depends on Rerun's data store),
`facett-map3d-flight` 0.3.0 (claims an `f64` floating origin for `egui` 0.36; 0.1k/90d, source host not read),
`egui_keybinds` (GPL-3.0).

## Needs by host

A bare feature name is part of the host at the version above. `egui` crates in the Bevy column are the 0.36 releases.

| 1. The 3D scene | Bevy | `egui` | GPUI | `iced` |
|---|---|---|---|---|
| Large scale, floating origin | `big_space` 0.14.0-rc.0 | absent | absent | absent |
| Orbit and follow camera | `bevy_camera_controller` 0.20.1; follow absent | absent | absent | absent |
| Picking | `bevy_picking` 0.20.1 (meshes) | `re_renderer` 0.47.0 | absent | absent |
| Pixel-width polylines | `bevy_gizmos` 0.20.1; `bevy_polyline` 0.15.0 at 0.19 | `re_renderer` 0.47.0 | absent | absent |
| Instanced points | `bevy_hanabi` 0.20.0, partly | `re_renderer` 0.47.0 | absent | absent |
| Labels on 3D points | `bevy_rich_text3d` 0.8.1; declutter absent | the host's painter; projection and declutter absent | absent | absent |
| Gizmos, vector arrows | `bevy_gizmos` 0.20.1 | `transform-gizmo-egui` 0.11.0 at 0.36; arrows absent | absent | absent |
| Ellipsoid, level of detail, textures | absent (`hexasphere` 20.0.0 for a sphere) | absent (same) | absent (same) | absent (same) |
| Atmosphere | Bevy `Atmosphere` 0.20.1 | absent | absent | absent |
| Rings, night lights, eclipse shadow | absent | absent | absent | absent |
| Star catalogue, sky box | `starfield-catalogs` 0.20.1; Bevy `Skybox` | `starfield-catalogs` 0.20.1; `re_renderer` 0.47.0 | `starfield-catalogs` 0.20.1; drawing absent | as GPUI |
| Reversed or logarithmic depth | Bevy, infinite reversed | `re_renderer` 0.47.0, infinite reversed | absent | absent |

Bevy's atmosphere takes `f32` radii in metres, with Earth and Mars presets; each camera uses only the nearest one. Open
against it: LUT precision (#26208), directional-light transmittance in space view (#24888), several cameras (#26332).
GPUI and `iced` differ in one respect: `iced` has a `shader` widget for custom `wgpu` passes, while hosting GPUI beside
a `wgpu` renderer is an open request (#11).

| 2. The panels | Bevy | `egui` | GPUI | `iced` |
|---|---|---|---|---|
| Docking, saved workspaces | `egui_tiles` 0.17.1; `jackdaw_panels` 0.20.2 | `egui_tiles` 0.19.0; `egui_dock` 0.23.0 | `gpui-kit` 1.1.0 | `pane_grid`, `iced_aw` 0.14.1 tabs; saving absent |
| Plots, 1e5 to 1e6 points | `egui_plot` 0.37.0, decimate here | `egui_plot` 0.39.0, decimate here | `gpui-liveplot` 0.4.0 at `gpui-kit` 0.9 | `iced_plot` 0.6.0 |
| Heat map | `egui_plot` 0.37.0 | `egui_plot` 0.39.0 | `ruviz-gpui` 0.16.0 | `iced_plot` 0.6.0 |
| Timeline | `egui_timeline` 0.5.0, ruler only | `dopesheet-egui` 0.5.0 | absent | absent |
| Table, 1e4 rows | `egui_table` 0.10.0 | `egui_table` 0.12.0 | `gpui-kit` 1.1.0 | `iced_table` 0.14.0 |
| Tree | `egui_ltreeview` 0.9.0 | `egui_ltreeview` 0.11.0 | `gpui-kit` 1.1.0 | absent |
| Property inspector | `egui-probe` 0.13.0 | `egui-probe` 0.15.0 | absent; form parts in `gpui-kit` 1.1.0 | absent |
| Command palette | absent (`nucleo` 0.5.0 matches) | `re_ui` 0.47.0, licence; else as Bevy | `gpui-kit` 1.1.0 | `iced_palette` 0.1.1 |
| Key bindings | `bevy_enhanced_input` 0.27.2 | `KeyboardShortcut`; a rebindable map absent | actions and `bind_keys` | absent; raw events only |
| Notifications | `egui-notify` 0.23.0 | `egui-notify` 0.24.0 at 0.37 | `gpui-kit` 1.1.0 | `iced_toaster` 0.2.0 |
| File dialogs | `rfd` 0.18.0 | `rfd` 0.18.0 | host prompts | `rfd` 0.18.0 |
| Theme, fonts, icons | `egui` style; `egui-phosphor` 0.14.0 | `egui` style; `egui-phosphor` 0.15.0 | `gpui-kit` 1.1.0 | `iced` themes; `lucide-icons` 1.95.0 |

One theme found is made for instrument displays: `egui_bench` 0.10.0 (2026-11-14, MIT AND OFL-1.1, `egui` 0.37,
2.8k/90d, no stars). Otherwise that layer is written here under every host.

| 3. Around them | Bevy | `egui` | GPUI | `iced` |
|---|---|---|---|---|
| Screenshot | `Screenshot` | `ViewportCommand::Screenshot` | `render_to_image`, tests only | `window::screenshot` |
| Video | `bevy_image_export` 0.18.0 and ffmpeg | `ffmpeg-sidecar` 2.7.1 | `ffmpeg-sidecar` 2.7.1; frame source absent | `ffmpeg-sidecar` 2.7.1 |
| Headless UI tests | `egui_kittest` 0.36.2 for panels; headless renderer example for the scene | `egui_kittest` 0.38.1 | test contexts in `gpui` 0.3.0 | `iced_test` 0.14.0 |
| Settings | `bevy_settings` 0.20.1 | `eframe` `persistence`; `confy` 2.0.0 | `confy` 2.0.0 | `confy` 2.0.0 |
| Logs, frame profile | `tracing` 0.1.45, `trace_tracy`, frame graph | `tracing-tracy` 0.12.0, `wgpu-profiler` 0.28.0 | `gpui` profiler; `tracing` 0.1.45 | `iced` devtools; `tracing` 0.1.45 |
| Accessibility | `accesskit`, by `bevy_egui` or `bevy_a11y`; the scene absent | `accesskit` 0.25.2 | `accesskit` 0.25.2 | absent (#552 open) |

## 4. Assets

Sizes are bytes from the server. "NASA media" is NASA's guideline: generally not copyrighted in the United States,
acknowledge NASA, imply no endorsement, third-party items excepted.

| Need | Dataset and file | Bytes | Licence |
|---|---|---|---|
| Earth colour | Blue Marble Next Generation, `world.topo.bathy.200407.3x21600x10800_geo.tif` (5400x2700) | 255 799 706 (19 812 553) | NASA media; credit "NASA Earth Observatory" |
| Earth at night | Black Marble 2016, `BlackMarble_2016_3km_geo.tif`, 13500x6750 | 64 383 740 | NASA media |
| Earth relief | ETOPO 2022 ice surface, 60 arc-second (30) | 465 969 062 (1 585 813 987) | NOAA, citation given; no licence line on the page read |
| Moon colour, relief | CGI Moon Kit, `lroc_color_16bit_srgb_4k.tif`; `ldem_16_uint.tif` | 61 891 324; 33 201 026 | NASA media |
| Mars colour | Viking MDIM 2.1 colour, 232 m | 12 742 411 029 | Public domain (USGS); too large to pin whole |
| Mars relief | MOLA 463 m | 2 125 771 142 | CC0 (USGS) |
| Mercury | MESSENGER enhanced colour, 665 m | "759 MB" | No access constraint; cite authors (USGS) |
| Other bodies, clouds, rings | Solar System Scope: `8k_jupiter.jpg`; `8k_saturn_ring_alpha.png`; `8k_earth_clouds.jpg` | 3 080 980; 64 790; 11 619 184 | CC BY 4.0; gaps are "fictional terrain"; the Jupiter file is 4096x2048 |
| Sky background | Deep Star Maps 2020, `milkyway_2020_4k.exr`, bright stars omitted (`_8k`) | 36 436 668 (137 307 727) | NASA media; built from Hipparcos-2, Tycho-2 and Gaia DR2 |
| Stars | HYG 4.4, `hyg_v44.csv.gz`, 119 614 stars | 13 636 362 | CC BY-SA 4.0 |
| Stars | Yale Bright Star Catalog 5, `bsc5.dat.gz`, 9 110 stars | 590 228 | None stated on the page read: ask or avoid |
| Stars | Hipparcos and Tycho; Gaia | not sized | CC BY-NC 3.0 IGO; commercial use needs ESA's authorisation |

HYG fits as a downloaded, attributed file (its raw URL returns a Git LFS pointer; the `media/` URL returns the file);
share-alike then covers any adapted table we publish. Whether HYG and the NASA map clear ESA's non-commercial term,
since both use Hipparcos, is a legal question this survey does not settle.

The manifest of ADR 0007 pins `url`, `version`, `retrieved`, `sha256`, `size_bytes` and `licence` as they stand;
`valid_from` and `valid_to` are omitted. For ADR 0058 or a successor to decide:
- `verify` and `merge` run `fetch` first, so imagery in the one manifest would be downloaded by every gate on a cold
  cache. It needs an optional group.
- `locate` hashes on every call: ADR 0007's 19 ms for 32 MB scales to about 0.15 s for the 2 km Blue Marble.
- `wgpu`'s default 2D texture limit is 8192, below the 21600 and 13500 wide maps: they must be tiled or resampled, and
  the manifest pins the source, not the derived tiles.

## Matrix

C: a maintained crate or the host covers it at the host's current release. P: partly, or only at an older host release,
a release candidate, or a crate with little use. A: absent, written here. In the Bevy column panels are `bevy_egui`'s.

| Need | Bevy | `egui` | GPUI | `iced` |
|---|---|---|---|---|
| Large scale, floating origin | P | A | A | A |
| Cameras | P | A | A | A |
| Picking | P | C | A | A |
| Polylines | P | C | A | A |
| Instanced points | P | C | A | A |
| 3D labels | P | P | A | A |
| Gizmos, arrows | C | P | A | A |
| Ellipsoid with level of detail | A | A | A | A |
| Atmosphere | P | A | A | A |
| Rings, night lights, eclipse shadow | A | A | A | A |
| Stars, sky box | P | P | P | P |
| Depth | C | C | A | A |
| Docking, workspaces | C | C | C | P |
| Plots, heat map | P | P | P | P |
| Timeline | P | P | A | A |
| Tables | C | C | C | P |
| Trees | P | P | C | A |
| Property inspector | P | P | P | A |
| Command palette | A | P | C | P |
| Key bindings | C | P | C | A |
| Notifications | C | P | C | P |
| File dialogs | C | C | C | C |
| Theme, fonts, icons | P | P | P | P |
| Screenshot | C | C | P | C |
| Video | P | P | P | P |
| Headless UI tests | P | C | C | C |
| Settings | C | C | C | C |
| Logs, profiling | C | C | C | P |
| Accessibility | P | C | C | A |

## Sources

All read 2026-12-24. A version named above was read at `https://crates.io/api/v1/crates/<name>`, with its
`/<version>/dependencies`; gaps rest on searches at `https://crates.io/api/v1/crates?q=` (about 85 queries, host name
with need). An absence means that these found nothing maintained, not that nothing exists.
- Repositories, on `https://github.com/`: `bevyengine/bevy` (tag v0.20.1; issues 12219, 24888, 25958, 26208, 26332),
  `bevyengine/bevy-website` (0.19 and 0.20 news), `aevyrie/big_space` (PR 83), `fslabs/bevy_polyline` (issues 1, 40, 68;
  PR 91), `james-j-obrien/bevy_vector_shapes`, `djeedai/bevy_hanabi`, `mintlu8/bevy_rich_text3d`,
  `Plonq/bevy_panorbit_camera`, `urholaukkarinen/transform-gizmo`, `Arvikasoft/bevy_3d_tiles`, `jbuehler23/jackdaw`,
  `kurtkuehnert/bevy_terrain`, `kurtkuehnert/terrain_renderer`, `simgine/bevy_enhanced_input`, `jannik4/bevy_capture`,
  `vladbat00/bevy_egui` (PRs 510, 512, 517), `OptimisticPeach/hexasphere`.
- `emilk/egui` (tag 0.38.1), `emilk/egui_plot` (issues 18, 222; PR 260), `rerun-io/egui_crates`, `rerun-io/rerun`,
  `anhosh/egui_dock` (issue 340), `mitchmindtree/egui_timeline`, `Latias94/dopesheet`, `LennysLounge/egui_ltreeview`,
  `zakarumych/egui-probe`, `ItsEthra/egui-notify`, `v0l/egui_bench`, `asny/three-d`, `PolyMeilex/rfd`, `gfx-rs/wgpu`
  (limits, v31.0.1), `quadrupleslap/x264`, `OrbitalCommons/starfield`, `vedika-io/xalen-ephemeris`.
- `zed-industries/gpui` (tag v0.3.0; issue 11), `longbridge/gpui-kit` (tag v1.1.0; PR 5097), `Modolet/gpui-liveplot`,
  `Ameyanagi/ruviz`, `bite-gpui/gpui_interop`, `nathanbabcock/ffmpeg-sidecar`, `iced-rs/iced` (tag 0.14.0; issues 552,
  3577), `iced-rs/iced_aw`, `donkeyteethUX/iced_plot`, `QuistHQ/iced_aksel`, `tarkah/iced_table`, `tuco86/iced_palette`.
- NASA: https://www.nasa.gov/nasa-brand-center/images-and-media/ , https://science.nasa.gov/svs/cgi-moon-kit/ ,
  https://science.nasa.gov/svs/deep-star-maps-2020/ , and under https://science.nasa.gov/earth/earth-observatory/ :
  `blue-marble-next-generation/`, `blue-marble-next-generation/base-topography-bathymetry/`, `earth-at-night/`,
  `earth-at-night/maps/`
- USGS: https://www.usgs.gov/information-policies-and-instructions/copyrights-and-credits , and under
  https://astrogeology.usgs.gov/search/map/ : `mars_viking_colorized_global_mosaic_232m`, `mars_mgs_mola_dem_463m`,
  `mercury_messenger_mdis_basemap_enhanced_color_global_mosaic_665m`
- NOAA and ESA: https://www.ncei.noaa.gov/products/etopo-global-relief-model ,
  https://www.cosmos.esa.int/web/gaia-users/license , https://www.cosmos.esa.int/web/hipparcos/catalogues ,
  https://www.cosmos.esa.int/web/hipparcos/hipparcos-2 , https://www.cosmos.esa.int/web/esdc/terms-and-conditions
- https://www.videolan.org/developers/x264.html , https://codeberg.org/astronexus/hyg ,
  http://tdc-www.harvard.edu/catalogs/bsc5.html , https://www.solarsystemscope.com/textures/ ;
  https://cdsarc.cds.unistra.fr was unavailable, so VizieR's terms are unread.
