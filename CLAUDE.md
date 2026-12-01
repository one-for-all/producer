# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repo is

**Producer** helps a robot builder get from a finished CAD design to the things they
have to buy. A STEP file of the assembly is dropped on the page; the app checks that
mating holes agree with each other and with the hardware in them, and lists the
fasteners (screws, nuts, washers, standoffs, inserts) as a BOM. Hovering a BOM row or a
finding lights up where it is in the 3D model.

Same stack as the sibling `../simulator` -- a Rust crate compiled to wasm, a TypeScript
page, three.js, rspack -- but it shares no code with it and depends on no sibling repo.

## Commands

All npm commands run from `www/`:

```bash
npm start          # rspack dev server (opens browser), development mode
npm run prod       # the same server, production-mode build
npm run build      # tsc typecheck -> production bundle into ../docs
npm run typecheck  # tsc --noEmit for www/src only
```

Rust:

```bash
cargo test                                         # the analysis, on the host
cargo run --example dump -- file.step              # print a report (add --json for what the page gets)
cargo run --release --example meshcheck -- file.step out.bmp   # time the pipeline and render the display mesh
cargo check --target wasm32-unknown-unknown        # the wasm binding in src/lib.rs
wasm-pack build --out-dir pkg --out-name index     # what rspack's WasmPackPlugin runs
```

Unlike the simulator, **the analysis is not cfg-gated to wasm**: every module is plain
Rust and `cargo test` on the host is the meaningful check. Only `mod wasm` in
`src/lib.rs` is wasm-only.

## How it fits together

**Everything is worked out in Rust (`src/`)**, from the dropped file's bytes: the
analysis and the triangles to draw. One wasm call, `analyze_options`, returns an
`Analysis` holding the JSON `Report` and one mesh per distinct part, and hands over
an `Analyzer` (`analyze::Session`) that re-runs only the analysis with new
`scope::Options` -- what to buy, chosen hardware -- without parsing or
meshing again. `www/src/report.ts` mirrors `analyze::Report` and `scope::Options` by
hand -- change them together. The page (`www/src/`) only draws
and wires rows to parts: `Instance.mesh` and `Instance.matrix` say which mesh a placed
part uses and where.

There is no CAD kernel. The first version meshed with OpenCascade (`occt-import-js`) and
it was dropped: on a real 72 MB assembly it took four minutes and returned nothing,
where the Rust mesher takes four seconds for the whole pipeline. Do not reach for it
again without measuring.

The Rust pipeline, in order:

| Module | Does |
| --- | --- |
| `step.rs` | ISO 10303-21 records -> parameter trees. No semantics. Keeps every record in memory. |
| `model.rs` | Assembly tree (`NEXT_ASSEMBLY_USAGE_OCCURRENCE` + placements) and, per part, its **full cylinders**: a concave one is a hole, a convex one a shaft. Units are converted to mm here. |
| `fasten.rs` | Is a part a fastener? By **name** first (`ISO 4762 M3x12`), by **shape** otherwise (a McMaster part is named `91290A117`). Also yields the axis segment used for mating. |
| `metric.rs` | ISO metric tables: tap drill, clearance holes, nut heights, stock lengths, and `Metric::role` -- what a hole diameter *is* to a given screw. |
| `mesh.rs` | Display triangles and outline edges per part, and face colours. Each face is meshed in its surface's (u, v) space; see the module doc. |
| `room.rs` | From the display meshes: which hole ends have another part too close past them for a nut or a head. Such an end is closed, as a blind one is. |
| `analyze.rs` | Groups holes and fasteners sharing an axis into **joints** (union-find), checks each, proposes hardware for empty hole stacks, builds the BOM. |

## Things that are easy to get wrong

- **A hole is recognised only as an analytic `CYLINDRICAL_SURFACE` that goes at least
  three quarters round** (a shaft must go the full 360 degrees). Kernels split
  cylinders at a seam or into halves; `merge_cylinders` reassembles them and drops
  partial ones (fillets, slot ends). The three-quarter rule keeps a hole slit open to
  an edge, like a servo's mounting tab. Slots, and holes modelled as splines, are not
  seen.
- **A thread modelled as real helical geometry** shows as a cylinder face bounded by
  helices, with no rim that goes all the way round. A face between helices of a turn or
  more each is taken as full and given the helix's pitch (`helix`, `Cyl::pitch`);
  `metric::from_modelled_thread` sizes it by pitch, which settles collisions a diameter
  cannot. Some threads have a **sharp crest**: two spline flanks meeting in an edge, with
  no face at the crest, so a screw's shaft seemed to stop where its thread starts and the
  screw got no axis. `Ctx::sharp_threads` finds those from their edges -- helices round
  one of the part's axes at a crest and a root radius, of one pitch, a thread's depth
  apart -- and adds the cylinder a face would have given: the crest, convex or concave by
  which way the flanks face (`mesh::spline_normal`). A lone helix (a spring) or a pitch
  longer than the radius (a knurl) is not a thread. The analysis trusts **only** such a
  hole as threaded (`Hole::thread`).
  A thread-sized hole with no thread modelled is never assumed tapped, even in a
  part to buy: a screw into it there gets a note to check that the part comes
  tapped, and the hole settles neither the screw's size (`propose_sizes`) nor that
  a joint clamps rather than pivots -- unless it is blind at the end of the stack
  (below). Its depth is still the vendor's, so a shallow
  one is a note, not a warning. One in the designer's own parts is taken to be
  printed and gets a self-tapping screw, with a note, unless the part's name says
  it is metal (`named_metal`): STEP carries no material.
- **A blind hole is one closed by a face bounded by its rim alone** -- a flat floor,
  a drill point (`Cap`, `close_blind_ends`, `Cyl::closed`). A floor split by other
  edges is not seen, and the hole is taken as open, as before. Nothing goes on past
  a closed end of a stack (`closed_ends`): no through-bolt with its head or nut
  there, no screw in from that side to a nut trap or thread, no nut added as a fix,
  no shoulder screw and nut for a pivot. So a stack blind at one end is held by the
  hole there or not at all: one thread- or insert-sized for a size settles that size
  as a modelled thread does (`blind_anchor`), and one drawn at a size's nominal
  diameter is taken for its thread when no size finds it thread-sized (Ø1.6 is
  M2's tap drill before it is M1.6 at nominal). This is what keeps an M1.6 + nut
  out of a servo case's Ø1.6 pilot hole. Blind is no sign of clamping: a printed
  hinge's fork is often blind in its far leg for the screw to cut into, so it does
  not change whether a joint pivots.
- **An end with another part right past it is closed too** (`room::crowded_ends`,
  folded into `Hole::closed`): a part's triangles within `ROOM` (4 mm) on the
  hole's axis, or round it inside the bore, leave no room for a nut or a head.
  A servo horn's plain Ø2.5 under a bracket's Ø3.1 is an M2.5 with a nut behind
  the horn while nothing is there, and an M3 into the horn once the servo's case
  is 1.4 mm behind it. Worked out once per file from the display meshes, in
  `analyze::open`, and kept in the `Session`. Only *other* parts count, and no
  hardware (it is what goes there): a part's own mesh is no guide inside its
  bores -- a modelled thread is meshed with flanks across the bore -- and its own
  blind floors are `Cyl::closed`'s. Tests that call `build` without meshes see
  nothing crowded.
- **A nut trap is found from flat faces, not cylinders** (`model::find_traps`): a
  blind hexagonal pocket, at least four of its six sides running all three ways, with
  a floor that carries its corners. A hexagon open at both ends is a hex shaft's bore
  and is left alone. The trap's segment takes in the part under its floor, so it
  joins the next part's hole even when the bore through that floor is not seen (a
  bore opened into a neighbouring cut-out is half a cylinder). The nut goes on the
  floor; the holes, not the trap, decide the size, and `trap_fit` reports a trap
  too small for that nut or wide enough for it to turn.
- **Concave vs convex comes from `ADVANCED_FACE`'s `same_sense` flag** (`.F.` on a
  cylinder = hole). That assumes outward-oriented shells, which every mainstream
  exporter writes.
- **`ITEM_DEFINED_TRANSFORMATION` direction is a convention, not in the standard.** See
  `Ctx::usage_xform`; if a file from a new CAD system shows parts piled at the origin or
  mirrored, look there first.
- **Ø2.5 is both an M3 tap drill and an M2.5 nominal**, and similar collisions run through
  the whole table. A diameter alone never decides a size: a screw's size comes from the
  screw, and a bare hole stack's from the size that makes sense of *all* its holes
  (`analyze::propose`).
- **Shape recognition is deliberately conservative** (`Profile::classify`): one solid,
  axis through the middle, proportions inside fastener ranges, and names like `bearing`
  veto it. A false "screw" in the BOM is worse than a missed one, which still shows up
  under Make.
- **A pivot is inferred, never read**: STEP exports carry no mates. A joint is
  `Motion::Pivot` when a shoulder screw is modelled in it, or when two of its parts
  meet at no other joint, one plain bore runs through them, and no thread is modelled
  in it (a servo output whose thread is modelled clamps; it does not pivot). An empty pivot gets a shoulder
  screw plus a nut (`propose_pivot`), and holes a shoulder turns in are judged against
  the shoulder, not the thread. A part held by one screw plus something the analysis
  cannot see (a boss, a glued face) reads as a pivot.
- **A pivot's nut either bears on the shoulder or is left backed off.** A shoulder
  standing `END_PLAY`..`MAX_END_PLAY` (0.1–0.5 mm) past its stack lets the nut be
  tightened against its end; flush or short, a tightened nut clamps the parts. Then
  only a lock nut, backed off and held by its insert, lets them turn -- if the
  thread reaches past the stack far enough for the whole nut plus end play, and the
  shoulder falls short by no more than `MAX_ON_THREAD` (`backs_off`). Proposals
  (`propose_pivot`) take, in order: a *stocked* shoulder (`metric::Shoulder`, per
  diameter) with the right end play; the longest shorter one with the lock nut
  backed off; the shortest that clears the stack, with washers. Modelled shoulders
  are checked the same way (`shoulder_end`); `end_play_fixes` words the remedy. A
  shoulder screw's thread length is fixed and short, so e.g. Ø4 × M3 cannot take a
  lock nut at all: it gets a plain nut tightened against the shoulder.
- **A standoff is checked end by end** (`fasten::End`, read from its shape): a male
  stud threaded into another standoff, nut or insert mates both and joins their
  joints, so a stacked column is one joint. An open female end gets a screw through
  the holes beyond it, an open stud a nut where it leaves its holes (`fit_end`).
  Each modelled column is also a template (`find_columns`): empty holes in the same
  two parts, of the same size and spacing, are given the same column -- by
  instance, not product, so a second copy of a plate does not count.
  A spacer (plain bore) that a modelled screw *stops inside* is taken for a
  female-female standoff whose thread is drawn at clearance size -- nothing else
  could hold that screw -- and its other end is fastened like any standoff's.
  A screw from the open end stops `TIP_GAP` short of the one already in it.
- **Two pieces of hardware on different BOM lines must not look alike in the
  viewer.** Kind, size and length show in the shape. A style that changes what you
  buy (self-tapping, lock, shoulder) is a `Variant` in `viewer.ts`, with its own
  colour (lit and proposed) and its own proposed shape; a style that changes
  only the shape (a round standoff) is handled in `ghost`. Rust passes the style
  through as `Ghost::style` and `InstanceOut::style`. A new style gets a look in
  the same change.
- **An empty joint carries every way to fill it** (`Joint::alternatives`, likeliest
  first): each size `propose_sizes` allows, and for each how it is held (`Hold`:
  nut, lock nut, tapped or self-tapping thread, insert or through-bolt, nut trap; a
  pivot's shoulder screw or backed-off lock nut). The label is the key, so it names
  no length. Choices are per connection (`Joint::connection`, the hole owners'
  instance ids) as a list of picks, because one connection can hold kinds of stack
  with nothing in common; a joint takes the first pick it offers. The findings that
  explain a proposal belong to its `Alt`, so they follow the choice. The page
  groups connections coarser than Rust does (`placeOf` in `index.ts`): an
  assembly to buy is one part whichever body has the hole, and copies of a connection
  (four motor mounts on one plate) are one heading, "4× ..."; a choice there is
  written to every connection the heading stands for. Confirming is page-only,
  per heading, for the session.
- **A modelled screw with warnings gets fixes** (`Joint::fixes`, `screw_fixes`):
  another stock length, a nut where nothing holds it, another stock shoulder (the
  nut moving with its end) or a backed-off lock nut. Each candidate goes through
  `check_screw` -- the very checks the modelled screw got -- and is offered only if
  what it leaves weighs less (an error 4; a warning 1, or 2 if the joint does not
  work at all: bottoming out, nothing holding it, a clamped pivot), nothing worse,
  it still joins every part the modelled one did, and any extra length runs
  through holes or open space
  (`open_at`; part boxes stand in for solids). "As modelled" comes first. A chosen
  fix marks what it replaces `InstanceOut::replaced`: out of the BOM, hidden in the
  viewer, the replacement proposed and drawn in its place. Warnings about the
  geometry or a name (holes out of line, a mislabelled part) get no fix. Only the
  least-wrong fixes are listed; one that trades a warning for a milder one -- a
  thread too shallow for any stock length, so the screw engages less instead of
  bottoming out -- says "(a lesser warning remains)". `examples/dump.rs --options`
  takes the page's options, to try a choice on a file.
- **A screw proposed into a thread is checked like a modelled one**
  (`fit_proposed`): `propose_size`'s rule of thumb for its length knows nothing of
  a blind hole's bottom, so the proposal goes through `check_screw` and, if that
  warns, takes the stock length `weigh` finds least wrong, keeping the warnings
  that still stand. A proposal and a fix for a modelled screw in the same holes
  come out the same.
- **`Severity::Info` is a note, `Warning` is something to change.** The page shows
  notes only in a row's tooltip, and colours only warnings and errors -- the
  summary counts nothing else. So a finding that explains a choice the row
  already shows (a pivot taken, a self-tapping screw, a template copied) is
  Info, and one the designer has to act on (holes drawn at a shoulder's own
  size) is a Warning. Nothing the designer cannot change is a warning: a thread
  in a part *to buy* too shallow for the next stock length is a note
  (`check_screw`), and a shoulder that stops short does not also warn that its
  nut engages too little -- the longer shoulder cures both.
- **A part to buy only takes what it comes with.** No heat-set insert goes into a
  hole in a part to buy or a PCB's (`Hole::role` makes it `Oversize`), and a joint
  whose only parts outside one assembly to buy have holes 1.6× wider than any
  screw its own holes take -- a bracket's access hole over a servo's horn
  screw -- is internal, like one wholly inside it (`internal`).
- **The Buy tab lists an assembly to buy as one line** (`PartLine::buy`;
  the rest are on Make),
  its copies by name counted together: a servo exported as 482 bodies is "3 ×
  STS3215". What to buy is inferred in `scope::assemblies`, outermost
  first: an assembly by its name (`named_to_buy`), or by two or more
  different electronic packages directly in it (`electronic`: `C0805`,
  `TSSOP-16` -- a `Modulo DRV8833` is a module whatever it is called); a
  single body by its own name (`body_named_to_buy`: an MG90S or a bearing
  exported as one solid), never a fastener or a wire. A body to buy is a
  boundary of its own, listed and overridable like an assembly. Any other
  body can be made one by hand: a Make row's Buy button sets an override on
  each of its bodies' `InstanceOut::key` (a breadboard's loose `Top` and
  `Bottom`, a `Part 1`), and a Buy row's Make button takes it back. A solid on an
  assembly's own node has no key, its occurrence being the assembly's. A
  body to buy by itself shares its line with its copies by product, not by
  name: two `Top`s of different sizes are two lines. The page's
  Assemblies to buy list (`scopeTree` in `index.ts`) is that tree without
  the root, copies side by side folded into one row ("4× N20", unfolding to
  each), and nothing inside a checked boundary: the outermost owns it all, so
  a tick in there would change nothing. It sits above the tabs, outside
  the list's scroll, since it decides what every tab lists.
- **Wire is one line per diameter**, under Buy, whatever each piece
  is named (`PartGeom::wire`): one curved side between two flat ends on equal
  circles. A straight one is a cylinder, as much a rod or a pin, and stays a part.
- The analysis and meshing run on the main thread in one synchronous call: seconds of
  frozen page on a large file. Moving it to a worker is the obvious next step.
- Thresholds (`CONTACT_GAP`, `MAX_HOLE_DIAMETER`, `room::ROOM`, the tolerances in `Metric::role`) are
  first guesses tuned on the fixture, not on real exports.

## Checking the mesher

`mesh.rs` cannot be judged from numbers alone. `examples/meshcheck.rs` renders an
assembly to a `.bmp` without a browser (`sips -s format png` converts it), painting
back-facing surfaces **red** -- a red patch means a face is inside out or the wall in
front of it is missing. `--only NAME` isolates one part, `--back` views from behind,
`--heavy` lists the densest parts. Mistakes made once already:

- A loop that runs once round a cylinder is *open* in (u, v). Two bound a band, one
  alone closes over a pole or apex (`polygon`). The band is cut open where no hole lies.
- Rim points are collinear in (u, v) and must be dropped before triangulating
  (`straighten`), or every hole becomes a fan of slivers -- 40x the triangles.
- A spline surface can be closed (a revolved shape); its period is found by evaluation.
  A band round it is unwrapped to wherever its loops start, often outside the
  spline's own range, so a closed direction is wrapped, not clamped -- clamped,
  a wire's side collapsed onto its seam and drew as a flat ribbon.
- A spline is cut where its shape needs it (`SplineSurface::cuts`), not every
  eighth of its range: candidates split each knot span, merged while the
  surface stays within `CHORD_TOLERANCE` (and a 20-degree arc) of the chord. A
  wire's bend into its connector sits inside one eighth.
- `DEGENERATE_TOROIDAL_SURFACE` with `select_outer = .F.` is the spindle, where the
  radius is negative: both the parameters and the normal flip.
- A face whose mesh strays beyond its own edges is dropped, and counted in
  `stats.skipped_faces`, rather than drawn as a flap across the model.

## The test fixture

`tests/fixtures/demo.step` is generated by `tools/make_fixture.py` (CadQuery, so a real
OpenCascade export) and **committed on purpose**: `cargo test` and the web build never
need Python. Its deliberate mistakes are listed at the top of that script and pinned by
`tests/demo.rs`. The page's "try the demo assembly" link serves the same file -- rspack
copies it into the bundle.

`tests/fixtures/sharp-thread.step` holds two solids cut from a real Onshape export, an
M2 shoulder bolt whose thread has a sharp crest and an M2 lock nut whose thread has a
crest face, pinned by `tests/sharp_thread.rs`.
`tests/fixtures/wire.step` is a bent Ø1 wire cut from a real Onshape export, its
side one closed rational spline, pinned by `tests/wire.rs`.

Besides it, the code has been run against one real assembly (an Onshape export, in
metres, ~2,600 placed bodies), which is what shaped the mesher. A second (a robot arm
and chassis with STS3215 servos and a gripper, ~2,570 bodies) shaped the findings:
down from 22 to the 3 warnings that are real, the rest notes. Parts to buy are
recognised by name and by the packages on a board (see Parts above), so one
flattened into loose bodies with generic names -- a ball bearing exported as
`Part 1`..`Part 19` beside the designer's own parts -- still lists its bodies
under Make: nothing in the file says what they are. A name
like `Screw_terminal` is taken for a screw. Files from other CAD
systems will differ again; when one misbehaves, add it (or a cut-down version) under
`tests/fixtures/` with a test.

## Build output

`npm run build` writes to `../docs` (i.e. `producer/docs`), following the simulator's
convention for Pages-style hosting. `www/pkg/` is a `WasmPackPlugin` placeholder, not
the real package -- that is `pkg/` at the repo root.
