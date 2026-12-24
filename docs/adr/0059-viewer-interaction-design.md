# 0059. Viewer interaction design

Status: proposed (the lead accepts each item; where two ways are defensible, **A** is the one recommended)
Date: 2026-12-24

## Decision
`apsis-viewer` is an instrument, not a document: one window onto space, one clock, and panels docked around the scene
that all read the same moment, the *cursor*. Recorded, live and predicted states always look different. A change is a
*draft*: a branch the engine computes, shown beside the plan before it is committed. The viewer computes no physics, and
what is not published reads "not computed". This ADR names behaviours; ADRs 0057 and 0058 choose how to build them.

### 1. The screen
- **Always visible**: the space viewport, the status strip (run, state word, epoch, rate, draft, alerts) and the
  timeline. One key summons or dismisses anything else. The scene keeps at least half of the window, free of panels.
- **A. Tiled panels** dock, split and tab around the scene and never overlap; this costs scene area. **B. Panels over a
  full-window scene, placed by the program** [1] show more scene but move. A: an engineer reads by position.
- **Viewports**: one by default, up to four, each with its own focus, frame and scale; a ground map is one. All show the
  cursor's epoch: with a clock each, two moments would be misread as one.
- **Sizes**: any panel or viewport detaches to a system window for another monitor. Below 1600 logical px of width the
  side columns merge into one with tabs; below 1200 it is summoned. Named workspaces restore everything.
```text
+----------------------------------------------------------------------------------------------------------------+
| leo-constraints | LIVE | 2025-06-01 14:00:00.000 UTC | 1000x (asked 1000x) | draft: burn +10 min | 1 caution   |
+----------------+-----------------------------------------------------------------------+-----------------------+
| OBJECTS        | chaser | Earth inertial | true scale                                  | INSPECTOR chaser      |
| v Earth        |                     . - ~ ~ - .   <- predicted (dashed)               | altitude   500.0 km   |
|   > leo        |                   /   ( Earth )  \                                    | to leo     24.31 km   |
|   > chaser     |                   \              /                                    +-----------------------+
| BRANCHES       |                     ' o----<+>--'  <- recorded (solid)                | MARGINS   plan  draft |
| * plan         |                             + handle: T +2.000 m/s                    | tilt, deg  0.10  0.10 |
|   burn +10 min |  |--- 2000 km ---|                                                    | keepout, km -0.7 +1.2 |
+----------------+-----------------------------------------------------------------------+-----------------------+
| PLOT range chaser to leo, km    ~~~~~\____/~~~~~~|- - - - -                       (all values illustrative)    |
+----------------------------------------------------------------------------------------------------------------+
| TIMELINE   recorded ============================ | NOW - - - - - - - - predicted - - - - - - - - - - - - - - - |
| burns              ^                             |        ^ draft                                              |
| keepout                                          |            [!!!!!!!!!!!!!]                                  |
+----------------------------------------------------------------------------------------------------------------+
```

### 2. Time
- **The rate moves the cursor, never the integration.** The cursor plays samples the engine has computed, so a high rate
  costs no accuracy, whereas in Orbiter it does [10]. Past the last sample it waits and says so.
- **Rate**: 0.1x (separation, tumbling) to 1e7x (a year in 3 s), forwards or back, in 10x and 2x steps, typed, or by a
  held control that springs back [17]. The strip shows it asked and achieved [3]. Above 1/20 revolution a frame (1.7e4x
  in LEO, 60 Hz) the marker becomes the arc swept.
- **Steps** go by sample or by event. "Run to next" stops a set lead before a burn, contact, eclipse, violation or mode
  change (one minute by default, as in KSP [8]); the user picks which kinds stop the clock.
- **The timeline** zooms from the whole run to one second. Instants (burns, commands, failures) and intervals (eclipses,
  contacts, violations, modes) have rows; crowded instants merge into a count. Without its detector a row reads "not
  computed": empty means nothing happens.
- **Past, now, future** differ by state word (`RECORDED`, `LIVE`, `PREDICTED`, `DRAFT`), line (solid, bright marker,
  dashed, dash-dot) and side of NOW, never by colour alone. One key returns to now. An older plan's prediction is marked
  outdated.
- **A jump** is immediate; a gradual one can disorient [17]. The camera keeps its offset from its focus, so the object
  stays in view; plots move only if the cursor left their range. Before the focus exists, the view goes to its parent.

### 3. Space and scale
- **There is always a focus**; the camera moves relative to it. Selecting and going there are two actions; "back"
  returns.
- **Frames**, named in each caption: inertial, body-fixed, RTN of a spacecraft, and Sun-fixed. Trajectories are drawn in
  the viewport's frame, so a rendezvous in RTN reads as relative motion.
- **Zoom is logarithmic**, metres to Solar System, with a scale bar. What is too small to see keeps a marker and label
  of constant size: from 1 au Earth is 0.12 px wide (45 degree view, 1080 px), and a 10 m craft is 1 px at 14 km.
- **Scale: A. true by default, illustrative as a labelled mode of a viewport**, without distances, handles and shadows,
  which would lie. **B. Automatic enlargement** is always legible, but no clearance on screen can be trusted.
- **Trajectories** are curves through the samples' r and v, for display only: between 60 s LEO samples a chord is 3.8 km
  off and the cubic 0.35 m, but at 600 s the cubic is 3.5 km off. A reading between samples says "interpolated".
- **Declutter**: hue tells spacecraft apart (past six, only selected ones) and line style kinds of data. Labels yield by
  rank (focus, selection, alert, rest) unless pinned. By default: one revolution back and the prediction ahead; vectors,
  access lines and ground track of the selection; shadow as dark arcs; uncertainty as a 3-sigma ellipsoid at the cursor
  and a tube ahead.

### 4. Changing the mission
- **In the scene**: a maneuver's three components, on handles in its own axes; its epoch, along the trajectory; a burn's
  ends and direction; a fork point, which snaps to samples because the engine forks there. A handle shows its value, has
  a fine mode and takes a typed number. **In a panel only**: thrust, specific impulse, modes, failures, stations,
  constraints, variations, optimiser problems. A position is never draggable: it comes from an estimate or a scenario.
- **Every edit makes a draft**, drawn over the plan with each constraint's margin before and after, delta-v and
  propellant. Drafts can be kept and compared. An optimiser solution arrives as one, with its status.
- **While dragging: A. the engine's own prediction, growing outward from the edit**, a newer edit cancelling the last:
  at the measured 2.7e5 times real time (`docs/benchmarks.md`) a LEO revolution takes 21 ms, a day 0.32 s, and three
  times that with covariance. **B. A linear preview** (transition matrix) is instant but wrong for large changes.
- **Commit** is one deliberate action: `Cancel` and `Schedule` to a live twin, or a new scenario file, never over the
  old one. A refusal leaves the draft open with the engine's reason beside the value.
- **Undo** has no limit inside a draft. After a commit it is a new, reversing command, accepted only while the event is
  after the plan's start, which moves with every estimate. Estimates and observations are facts and have no undo.

### 5. Reading the mission
- **One selection, one cursor**, shared by tree, scene, timeline, plots and inspector (state, elements, mass,
  subsystems, frame, force models, data source). **Plots** share the timeline's axis, draw limits as bands and
  predictions dashed with sigma, and keep every pixel's extremes when reduced for display, so no spike vanishes.
- **Margins**: a board of all constraints, least margin first, with unit and epoch. A violation recorded or under way is
  a warning; a predicted one (with its probability after a campaign) or stale telemetry is a caution. Alerts stay listed
  until acknowledged; selecting one moves the cursor there.
- **Numbers** always carry a unit, with equal-width digits and fixed decimals so that a changing value does not shake;
  digits below one sigma are dimmed. Units change only when the user says: m or km, au about the Sun, degrees, UTC to
  the ms, ET and elapsed time one key away. Copying gives the full `f64` in SI.
- **Colour**: dark grey panels, black space, text contrast at least 7:1. Red and amber mean only warning and caution; at
  most six coded colours; no thin red or blue on black, so an alert is a filled plate [36] that blinks for 5 s, then
  stays lit. **Type**: one sans-serif family, 13 px in 20 px rows, scaled 80 to 200 %.

### 6. Input
- **One palette (Ctrl+P) finds every command, object and epoch**: "goto chaser", "rate 1e4", "2025-06-01 14:10".
- **A. Single keys for the constant actions, the palette for the rest. B. A key for everything**, like Celestia's 110
  entries [15], is hard to learn. From Celestia: Space play, L and K 10x faster and slower (Shift 2x), J reverse, G go
  to, F follow. Ours: `,` `.` step a sample, `[` `]` an event, N now, Tab next viewport, Esc out. Keys can be changed
  and mean the same in every panel, except while text is typed.
- **Mouse**: left selects and drags handles, right orbits, middle pans, the wheel zooms; nothing needs a double click or
  a hover. **Later**, as the same commands: a 3D mouse moves the camera on six axes; a gamepad's sticks orbit and zoom,
  its triggers set the rate, its shoulder buttons step events. Neither edits a plan.

### 7. Not taken from web and form applications
| Not taken | Because | Instead, mostly from games and simulators |
|---|---|---|
| Page navigation | leaving a page loses the situation | the scene stays; only panels change |
| Modal dialogs, Submit forms | they cover the scene; the effect shows late | fields and handles on a live draft |
| Hamburger menus, hiding toolbars | what is not seen is not known to exist | a visible menu bar, the palette |
| Cards with whitespace | they cost the rows an engineer compares | dense tables, instruments with ranges |
| Infinite scroll, paging | a place in a mission is an epoch | the timeline, go-to, run to next event |
| Messages that fade, spinners | alarms are lost, known data is hidden | alerts that stay; the last result, marked |
| Responsive reflow | position is memory | saved workspaces, the two width rules of item 1 |

### 8. Elements and build order
| Element, by behaviour | Hardest requirement | Step |
|---|---|---|
| Space viewport | metres to 30 au, no visible jitter at a craft 30 au from the origin | 1 |
| Body with shape, attitude, texture and night side | legible from 0.1 px to filling the view | 1 |
| Trajectory line | 1e6 samples, constant pixel width, four styles, split at the cursor | 1 |
| Status strip with typed epoch and rate | digits steady at display rate | 1 |
| Timeline | 1e5 instants, 1e3 intervals, whole run to 1 s, scrubbed at display rate | 1 as a bar, 2 |
| Scene labels and markers | 1e3 objects without overlap or flicker | 2 |
| Command palette and key map | every command and 1e4 objects, answered as one types | 2 |
| Object and branch tree | 1e4 rows, filtered, shared selection | 3 |
| Inspector with quantity fields | typing with units, refusals in place, exact copy | 3 |
| Plot | 1e6 points panned at display rate, extremes kept, shared cursor | 3 |
| Tiled dock | detach to a system window and restore exactly | 3 |
| Arrows, access lines, shadow arcs | constant pixel size, correctly hidden behind bodies | 4 |
| Ground map | tracks across the antimeridian and the poles, station masks | 4 |
| Alert list and margin board | nothing lost at 1e7x; plan beside draft | 5 |
| 3D handle | usable edge-on and at any zoom | 6 |
| Uncertainty ellipsoid and tube | axis ratios over 1e3, seen through and against a body | 7 |
| Distribution view | 1e4 futures, from any one to its trajectory | 7 |

Each step is usable: **(1)** a finished run's trajectory around its central body, with play, rate, scrub and camera;
**(2)** its events, stepping, go-to by name; **(3)** inspector, linked plots, workspaces; **(4)** frames, more
viewports, ground map, access, eclipses, vectors; **(5)** a live twin with predictions, margins and alerts; **(6)**
drafts, by typed values and then handles, commit and undo; **(7)** campaigns and optimiser solutions; **(8)** attitude,
subsystems, launch.

**Asked of the engine** (for ADR 0057): predictions readable as they grow, not only finished; an event replaced in one
input (between `Cancel` and `Schedule` the plan has no burn); drafts in a session and over the service; margins as
series; subsystem `Change`s in a `Prediction`; a campaign's spread along time, not only at its end.

## Why
BRIEF 16 asks "what happens if a maneuver occurs ten minutes later?": a draft beside a plan at one moment answers it.
The programs were studied in documents, not run. *Wrong* is our judgement for an engineer; **U** is unverified.
- **Universe Sandbox.** Right: the program places panels [1], as floating ones proved "cumbersome" [2]; target and
  actual speed [3]; undo with trails [4]. Wrong: accuracy traded for speed [3]. U: today's layout and keys (its site did
  not answer; [3] is an archived copy).
- **Kerbal Space Program.** Right: nodes dragged on the orbit [6], run to a burn [7], alarms [9]. Wrong: a precise node
  editor came only in 1.7 [5]. U: map view, handles, warp rates (the wiki refuses automated readers, so only release
  notes were read).
- **Orbiter.** Right: one grammar for all displays [11]; camera axes of the target or global [10]; replay marked on
  screen, then control handed back [12]. Wrong: high time rates degrade the integration [10].
- **SpaceEngine.** Right: find by name, then go [13]; interface scale to 200 % [14]. Wrong: toolbars hidden until the
  pointer reaches the screen's edge [13]. U: its full key list. **Celestia.** Right: one key each for time and travel,
  split views [15]. Wrong: 110 key entries with no order to learn them in [15].
- **OpenSpace.** Right: always a focus [16]; immediate or gradual jumps [17]; 3D mouse and gamepad [18]. Wrong: with the
  focus out of view, motion turns "counterintuitive" [16]. **NASA Eyes.** Right: a link carries object, epoch and rate
  [19], which we keep as a copyable view. Wrong for us: 1950 to 2050, in a browser [20]. U: its on-screen controls.
- **Cosmographia.** Right: four named camera frames [21]. Wrong: in a data gap an object may jump to the Sun, and losing
  sight of it is a listed common problem [22]; hence "not computed" and the permanent focus. **STK.** Right: a zooming
  timeline with interval rows [23]; docked, tabbed and floating windows [24]. Wrong: 3D editing takes one object at a
  time, hides models, and lists no satellite among what it edits [25].
- **GMAT.** Right: solver iterations drawn: all, current or none [26]. Wrong: script and GUI can diverge and are not
  merged [27]. **FreeFlyer.** Right: layouts in proportions that rescale [28]. Wrong: plots thinned after 2000 points by
  default [29]; input dialogs that hold the run [30].
- **Children of a Dead Earth.** Right: n-body orbits, not conics [31]; burns moved in time [32]; intercept figures in
  the view [33]. Wrong: a burn dragger once deleted earlier burns [34]; hence drafts. U: the rest of its interface.
- **X-Plane and its G1000.** Right: a value on a tape with coloured ranges, displays dragged to other monitors [35];
  replay with a slider and any view [37]. Wrong: below 20 frames a second simulated time slows [37]. Item 5's colour
  rules are the FAA's [36].

## Rejected
- Overlapping panels inside the window: arranging them becomes the work [2]. Committing when a drag ends: a live plan
  would change by accident. Plots first, with 3D as an extra window: eclipses and approaches are geometry.

## Sources, all opened 2026-12-24
Numbers are the developers' Steam posts, in `api.steampowered.com/ISteamNews/GetNewsForApp/v2/?appid=<app>`. App 230290:
[1] 1792751526151346, [2] 2408775863523493196, [4] 1802354289735201; [3]
web.archive.org/web/2026/https://universesandbox.com/faq. App 220200: [5] 2507851250558338932, [6] 2578812118953626213,
[7] 2404285581858026383, [8] 2417769111284253305, [9] 4032392655064331186. App 314650: [14] 4292505348821824545. App
476530: [32] 75837698132169462, [33] 182787402057492046, [34] 2442505391489469212. github.com/orbitersim/orbiter,
`Doc/Orbiter User Manual/`: [10] MENU.tex, [11] MFD.tex, [12] FLIGHT_RECORDER.tex. [13] spaceengine.org/manual/faq/.
[15] github.com/CelestiaProject/Celestia, controls.txt. docs.openspaceproject.com/latest/: [16]
getting-started/navigation/, [17] using-openspace/toolbar/time/, [18] using-openspace/navigation/joystick.html.
science.nasa.gov/: [19] wp-content/uploads/2024/08/nasa-eyes-for-museums-relevant-links.pdf, [20] eyes/.
cosmoguide.org/: [21] selecting-a-rendering-frame/, [22] common-problems-and-possible-solutions/.
help.agi.com/stk/Content/: [23] gettingstarted/GetStart_7_TimelineView.htm, [24] gettingstarted/Docking.htm, [25]
vo/3DObjectEditor.htm. documentation.help/GMAT/ (a mirror): [26] OrbitView.html, [27] TourOfGmat.html.
ai-solutions.com/_help_Files/: [28] output_layout_control.htm, [29] plotwindows.htm, [30] user_interfaces.htm. [31]
childrenofadeadearth.wordpress.com/2016/05/17/fun-with-orbital-mechanics/. [35] x-plane.com/manuals/G1000_Manual.pdf.
[36] faa.gov/documentLibrary/media/Advisory_Circular/AC_25-11B.pdf (5.8, 5.10.3, 5.11.4). [37]
x-plane.com/manuals/desktop/.
