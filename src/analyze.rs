//! The whole pipeline: STEP bytes in, a report out.
//!
//! Parts are sorted into fasteners and everything else. Holes in everything
//! else, and the fasteners, are then grouped into **joints** -- everything
//! sharing one axis at one place -- and each joint is checked: do the holes
//! line up, does the screw fit each of them, does it have something to thread
//! into. A stack of holes with nothing in it gets hardware proposed for it.
//! The bill of materials is the fasteners found plus the ones proposed.

use std::collections::BTreeMap;

use serde::Serialize;

use crate::fasten::{self, Fastener, Kind, Source};
use crate::geom::*;
use crate::mesh::{self, Mesh};
use crate::metric::{self, Metric, Role};
use crate::model::{self, Model};
use crate::room;
use crate::step;
use crate::scope::{self, Assembly, Options};

/// Holes wider than this are not for fasteners this tool knows about.
const MAX_HOLE_DIAMETER: f64 = 16.0;
/// Parts this close along an axis are taken to be touching.
const CONTACT_GAP: f64 = 1.0;
/// How far a screw may run past the end of a thread-sized hole before it is
/// taken to reach the bottom: a drawn screw and hole rarely end flush.
const PAST_THE_END: f64 = 0.2;
/// The most a hole may be wider than the shoulder turning in it before the
/// pivot is sloppy.
const SHOULDER_PLAY: f64 = 0.4;
/// A hole closer than this to the shoulder's own size is line-to-line: it
/// will not turn freely once printed or drilled.
const SHOULDER_SNUG: f64 = 0.05;
/// The least a pivot's shoulder should stand past the far side of what turns
/// on it. The nut tightens against the shoulder's end; a shoulder that ends
/// flush lets it bear on the parts too, and a printed part comes out a little
/// thicker than drawn, so then it clamps them.
const END_PLAY: f64 = 0.1;
/// More end play than this lets the parts rattle along the shoulder: it is
/// taken up with washers.
const MAX_END_PLAY: f64 = 0.5;
/// The most a stack is worth thinning to take a shorter stock shoulder, before
/// a longer one with washers is the better advice.
const MAX_TRIM: f64 = 1.0;
/// A shoulder ending this close to a face ends at it.
const AT_FACE: f64 = 0.02;
/// The most of a stack a pivot may ride on thread rather than on its
/// shoulder, where the shoulder ends short and the lock nut is backed off.
const MAX_ON_THREAD: f64 = 1.0;
/// Holes in one stack no further apart in diameter than this are one bore
/// that a pin runs through.
const SAME_BORE: f64 = 0.3;
/// Room left between the tips of two screws in one standoff, one from each end.
const TIP_GAP: f64 = 0.5;

#[derive(Serialize, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
#[serde(rename_all = "lowercase")]
pub enum Severity {
    Ok,
    Info,
    Warning,
    Error,
}

/// A capsule to draw where there is no part to light up.
#[derive(Serialize, Clone, Debug)]
pub struct Marker {
    pub a: V3,
    pub b: V3,
    pub r: f64,
}

/// A piece of proposed hardware where it would go, for the page to draw in
/// place of the part the model does not have. Sizes are the catalogue ones
/// (`Metric`), not the holes'.
#[derive(Serialize, Clone, Debug)]
pub struct Ghost {
    pub kind: Kind,
    /// Nominal thread diameter.
    pub d: f64,
    /// Where it starts on the joint's axis: under a screw's head, or the face
    /// of a nut or insert that the screw comes in through.
    pub at: V3,
    /// Unit, along the axis from `at` the way the screw runs to its tip.
    pub dir: V3,
    /// From `at` along `dir`: a screw's length under the head, a nut's or
    /// insert's height.
    pub length: f64,
    /// Across the axis: a screw head's diameter, a nut's width across flats,
    /// an insert's outside diameter.
    pub width: f64,
    /// A screw head's height, behind `at`; 0 for anything else.
    pub head: f64,
    /// What sets it apart from the plain one of its kind, as its BOM line
    /// says it ("self-tapping", "lock", "shoulder", "male-female hex", ...).
    /// Two pieces on different BOM lines must not look alike, so the page
    /// draws each style its own way.
    pub style: Option<&'static str>,
    /// A shoulder screw's shoulder, as (diameter, length) from under the
    /// head; the thread (`d`) runs on from its end to `length`.
    pub shoulder: Option<[f64; 2]>,
    /// A standoff's male stud, running on past `length`; 0 for anything
    /// else. A standoff starts at its female end.
    pub stud: f64,
}

impl Ghost {
    fn new(kind: Kind, m: &Metric, at: V3, dir: V3, length: f64) -> Ghost {
        let (width, head) = match kind {
            Kind::Screw | Kind::SetScrew => (m.head[0], m.head[1]),
            Kind::Nut => (m.nut_width, 0.0),
            _ => (m.insert, 0.0),
        };
        Ghost { kind, d: m.d, at, dir, length, width, head, style: None, shoulder: None, stud: 0.0 }
    }

    /// A shoulder screw: its shoulder `shoulder` long, then its thread. The
    /// head is ISO 7379's, in proportion.
    fn shoulder_screw(m: &Metric, size: &metric::Shoulder, shoulder: f64, at: V3, dir: V3) -> Ghost {
        Ghost {
            kind: Kind::Screw,
            d: m.d,
            at,
            dir,
            length: shoulder + size.thread_len,
            width: 1.6 * size.d,
            head: 0.7 * size.d,
            style: Some("shoulder"),
            shoulder: Some([size.d, shoulder]),
            stud: 0.0,
        }
    }
}

/// How long a proposed heat-set insert is drawn: a common length, or the
/// hole's depth when that is shallower.
fn insert_length(m: &Metric, depth: f64) -> f64 {
    (1.5 * m.d).min(depth)
}

#[derive(Serialize, Debug)]
pub struct InstanceOut {
    pub id: usize,
    pub name: String,
    pub product: String,
    pub path: Vec<String>,
    pub min: V3,
    pub max: V3,
    pub fastener: bool,
    /// A fastener's style ("self-tapping", "lock", ...): lit in its own
    /// colour where that makes it a different thing to buy.
    pub style: Option<&'static str>,
    /// Which mesh draws it (an index into the meshes returned beside the
    /// report), and where: a column-major 4x4, as three.js takes it.
    pub mesh: usize,
    pub matrix: [f64; 16],
    /// Modelled hardware a chosen fix replaces: not to buy, and not drawn.
    pub replaced: bool,
    /// The key that marks this body to buy by itself in
    /// `Options::buy_overrides`. None for a solid attached to an
    /// assembly's own node: its occurrence is the assembly's, so it is
    /// to buy only with it.
    pub key: Option<String>,
}

#[derive(Serialize, Debug)]
pub struct BomLine {
    pub kind: Kind,
    pub description: String,
    pub size: Option<String>,
    pub length: Option<f64>,
    pub standard: Option<String>,
    pub qty: usize,
    /// How the line came about: read from part names, recognised by shape, or
    /// proposed for holes that have nothing in them.
    pub source: &'static str,
    /// The part names behind this line, as the CAD file has them.
    pub names: Vec<String>,
    pub instances: Vec<usize>,
    /// Proposed hardware, one per joint in `joints`; modelled hardware is in
    /// `instances` instead.
    pub hardware: Vec<Ghost>,
    pub joints: Vec<usize>,
}

#[derive(Serialize, Debug)]
pub struct PartLine {
    pub name: String,
    pub qty: usize,
    /// Bounding dimensions, largest first.
    pub size: V3,
    pub instances: Vec<usize>,
    /// To buy: an assembly, as one line, with every body in every copy of it
    /// in `instances`; or wire. These come first.
    pub buy: bool,
    /// Wire of this diameter (`model::PartGeom::wire`): every piece of it
    /// not inside an assembly to buy, as one line, `qty` pieces. `size` is
    /// then zero, a box round a bent wire saying nothing.
    pub wire: Option<f64>,
}

#[derive(Serialize, Debug)]
pub struct HoleOut {
    pub instance: usize,
    /// For a nut trap, its width across flats.
    pub diameter: f64,
    pub depth: f64,
    /// "thread (modelled)", "thread-sized (unverified)", "nominal (thread
    /// unknown)", "clearance", "insert", "oversize", "too small", "shoulder"
    /// (a shoulder screw turns in it), "nut trap" (a hexagonal pocket, not a
    /// hole), or "" when the joint has no size to judge by.
    pub role: &'static str,
}

/// Whether the parts a joint holds can turn about it.
#[derive(Serialize, Clone, Copy, PartialEq, Eq, Debug)]
#[serde(rename_all = "lowercase")]
pub enum Motion {
    Fixed,
    /// A shoulder screw is modelled in it, or two of its parts meet nowhere
    /// else and a plain bore runs through both: one pin cannot stop them
    /// turning, so that is taken to be the intent.
    Pivot,
}

#[derive(Serialize, Debug)]
pub struct Joint {
    pub id: usize,
    pub size: Option<String>,
    pub status: Severity,
    pub motion: Motion,
    pub holes: Vec<HoleOut>,
    pub fasteners: Vec<usize>,
    pub marker: Marker,
    /// The hardware proposed for it, drawn where it would go.
    pub hardware: Vec<Ghost>,
    /// The connection it belongs to: the parts with holes in it, as sorted
    /// instance ids joined by commas. A choice is made per connection.
    pub connection: String,
    /// The ways to fill it the user can choose between, likeliest first:
    /// empty unless it is an empty stack with something to propose.
    pub alternatives: Vec<String>,
    /// Which of `alternatives` is proposed.
    pub choice: Option<String>,
    /// Modelled screws here the checks find fault with, and what could
    /// replace them.
    pub fixes: Vec<FixOut>,
}

/// What first of `FixOut::alternatives` says: keep the modelled hardware.
pub const AS_MODELLED: &str = "As modelled";

/// A modelled screw with warnings, and replacements that the same checks find
/// better, to choose between per connection as `Joint::alternatives` are.
#[derive(Serialize, Debug)]
pub struct FixOut {
    pub instance: usize,
    /// `AS_MODELLED`, then the replacements, likeliest first.
    pub alternatives: Vec<String>,
    pub choice: Option<String>,
    /// What the chosen replacement brings, among the joint's `hardware`;
    /// nothing as modelled.
    pub hardware: Vec<Ghost>,
}

/// A replacement for a modelled screw (`screw_fixes`).
struct Fix {
    /// What it is, as offered: "M3 × 6 socket head cap screw instead".
    label: String,
    /// What its findings call the screw.
    name: String,
    /// The modelled instances it takes the place of: the screw, and a nut it
    /// moves or swaps.
    replaces: Vec<usize>,
    /// What to buy instead, as (kind, length, shoulder, where it goes).
    items: Vec<(Kind, Option<f64>, Option<f64>, Ghost)>,
    /// The checks on it.
    notes: Vec<Found>,
    /// How wrong it still is, weighed as `screw_fixes` weighs it.
    cost: usize,
    /// How far its length is from the modelled one: less is likelier.
    change: f64,
}

/// One finding, said once: joints that would raise the very same message (the
/// same screw in the same part, at several places) share one entry.
#[derive(Serialize, Debug)]
pub struct Issue {
    pub severity: Severity,
    pub message: String,
    pub joints: Vec<usize>,
    pub instances: Vec<usize>,
    pub markers: Vec<Marker>,
}

#[derive(Serialize, Debug, Default)]
pub struct Stats {
    pub entities: usize,
    pub parts: usize,
    pub fasteners: usize,
    pub holes: usize,
    pub joints: usize,
    /// Holes that mate with nothing: mounting points for things not in the
    /// model, or simply spare.
    pub open_holes: usize,
    /// Faces the display mesh leaves out; nothing to do with the analysis.
    pub skipped_faces: usize,
    pub excluded_internal_joints: usize,
    pub excluded_internal_fasteners: usize,
}

#[derive(Serialize, Debug)]
pub struct Report {
    pub instances: Vec<InstanceOut>,
    pub bom: Vec<BomLine>,
    pub parts: Vec<PartLine>,
    pub joints: Vec<Joint>,
    pub issues: Vec<Issue>,
    pub stats: Stats,
    pub assemblies: Vec<Assembly>,
}

pub fn analyze(bytes: &[u8]) -> Result<Report, String> {
    analyze_with_meshes(bytes).map(|(report, _)| report)
}

/// The report, and the triangles to draw each part with (one mesh per
/// distinct part; `InstanceOut::mesh` says which one an instance uses).
pub fn analyze_with_meshes(bytes: &[u8]) -> Result<(Report, Vec<Mesh>), String> {
    analyze_with_options(bytes, &Options::default())
}

pub fn analyze_with_options(bytes: &[u8], options: &Options) -> Result<(Report, Vec<Mesh>), String> {
    let (session, meshes) = open(bytes)?;
    Ok((session.report(options), meshes))
}

/// A parsed assembly, kept so it can be analysed again with other options
/// without parsing or meshing it again: the geometry does not change.
pub struct Session {
    model: Model,
    /// Which ends of each hole another part crowds (`room::crowded_ends`).
    crowded: Vec<Vec<[bool; 2]>>,
    entities: usize,
    skipped_faces: usize,
}

/// Parse and mesh STEP bytes: the assembly to analyse, and the triangles to
/// draw each part with (one mesh per distinct part).
pub fn open(bytes: &[u8]) -> Result<(Session, Vec<Mesh>), String> {
    let file = step::parse(bytes)?;
    let model = model::load(&file);
    if model.instances.is_empty() {
        return Err("no solid parts found in the STEP file".into());
    }
    let meshes = mesh::build(&file, &model);
    let skipped_faces = meshes.iter().map(|m| m.skipped).sum();
    let hardware: Vec<bool> = model.products.iter().map(|p| fasten::classify(&p.name, &p.geom).is_some()).collect();
    let crowded = room::crowded_ends(&model, &meshes, &hardware);
    Ok((Session { model, crowded, entities: file.len(), skipped_faces }, meshes))
}

impl Session {
    pub fn report(&self, options: &Options) -> Report {
        let mut report = build_with(&self.model, &self.crowded, options);
        report.stats.entities = self.entities;
        report.stats.skipped_faces = self.skipped_faces;
        report
    }
}

/// Whether two segments share some of their length along a common axis.
fn seg_overlaps(a: &Seg, b: &Seg) -> bool {
    a.relate(b).is_some_and(|(lateral, gap)| lateral < b.r && gap <= -0.2)
}

/// What is wrong with a screw, weighed (`check_screw` gives `broken`): an
/// error over everything, a warning that the joint does not work at all over
/// one that it works less well. A screw too long for a shallow thread can only
/// be swapped for one that engages less of it, and that is still the better
/// screw.
fn weigh(notes: &[Found], broken: usize) -> usize {
    broken
        + notes
            .iter()
            .map(|n| match n.0 {
                Severity::Error => 4,
                Severity::Warning => 1,
                _ => 0,
            })
            .sum::<usize>()
}

/// A finding: how bad, what it says, the instances it is about.
type Found = (Severity, String, Vec<usize>);

/// A stretch of an axis in world space.
#[derive(Clone, Copy)]
struct Seg {
    a: V3,
    d: V3,
    len: f64,
    r: f64,
}

impl Seg {
    fn new(xf: &Xform, o: V3, d: V3, t0: f64, t1: f64, r: f64) -> Seg {
        Seg { a: xf.point(add(o, mul(d, t0))), d: xf.dir(d), len: t1 - t0, r }
    }
    fn end(&self) -> V3 {
        add(self.a, mul(self.d, self.len))
    }
    fn mid(&self) -> V3 {
        add(self.a, mul(self.d, self.len / 2.0))
    }
    /// For a parallel segment: how far apart the two axes are, and the gap
    /// between the segments along them (negative when they overlap, by that
    /// much).
    fn relate(&self, other: &Seg) -> Option<(f64, f64)> {
        if dot(self.d, other.d).abs() < 0.9994 {
            return None; // more than 2 degrees apart
        }
        let lateral = line_dist(other.mid(), self.a, self.d);
        let s0 = dot(sub(other.a, self.a), self.d);
        let s1 = dot(sub(other.end(), self.a), self.d);
        let (lo, hi) = (s0.min(s1), s0.max(s1));
        Some((lateral, (lo - self.len).max(-hi)))
    }
}

struct Hole {
    instance: usize,
    seg: Seg,
    can_thread: bool,
    /// The size of a thread modelled in it as real helical geometry: a thread
    /// the part certainly has, not one a diameter merely allows. The only
    /// thread taken on trust -- the thread-sized hole of a part to buy is not
    /// assumed tapped either.
    thread: Option<f64>,
    /// Inside an assembly to buy: nothing is melted into it, and what is
    /// there is as deep as the vendor made it.
    buy: bool,
    /// Closed at `seg.a` and at `seg.end()`: blind (`model::Cyl::closed`), or
    /// with another part too close past it for a nut or a head
    /// (`room::crowded_ends`) -- a horn's hole over the servo's case.
    closed: [bool; 2],
}

impl Hole {
    /// Whether it is blind at its end that faces `out`.
    fn closed_toward(&self, out: V3) -> bool {
        self.closed[usize::from(dot(self.seg.d, out) > 0.0)]
    }

    fn role(&self, m: &Metric) -> Role {
        if let Some(size) = self.thread {
            return if (size - m.d).abs() < 1e-6 {
                Role::Thread
            } else if m.d > size {
                Role::TooSmall
            } else {
                m.role(size)
            };
        }
        match m.role(2.0 * self.seg.r) {
            Role::Thread if !self.can_thread => Role::TooSmall,
            // An insert is melted into a printed part of one's own, never
            // into a circuit board or a part to buy: there a hole
            // that size only lets the screw through, loosely.
            Role::Insert if !self.can_thread || self.buy => Role::Oversize,
            role => role,
        }
    }
}

/// A nut trap (`model::Trap`) in world space.
struct Trap {
    instance: usize,
    /// From where the part ends under the floor to the mouth, out of the
    /// pocket; `r` is half the width across flats.
    seg: Seg,
    /// How far along `seg` the floor is.
    floor: f64,
    across: f64,
}

impl Trap {
    /// Where a nut sits: on the floor.
    fn floor(&self) -> V3 {
        add(self.seg.a, mul(self.seg.d, self.floor))
    }
}

/// What a trap `across` wide does with the nut of size `m`, said as a finding
/// about the trap in `part`; `None` when the nut fits. A nut is held while it
/// is no smaller than the pocket and its corners cannot turn inside it --
/// that is, while the pocket is narrower than the nut is across its corners.
fn trap_fit(across: f64, m: &Metric, part: &str) -> Option<(Severity, String)> {
    let (label, nut) = (metric::label(m.d), m.nut_width);
    let corners = nut * 2.0 / 3f64.sqrt();
    if across < nut - 0.05 {
        let instead = metric::SIZES.iter().rev().find(|s| (s.nut_width - 0.05..s.nut_width * 2.0 / 3f64.sqrt() - 0.05).contains(&across));
        let instead = instead.map(|s| format!(" As drawn it takes an {} nut ({} mm).", metric::label(s.d), mm(s.nut_width))).unwrap_or_default();
        return Some((Severity::Warning, format!("The nut trap in {part} is {} mm across flats, too small for the {} mm of an {label} nut: open it to about {} mm.{instead}", mm(across), mm(nut), mm(nut + 0.2))));
    }
    if across >= corners - 0.05 {
        return Some((Severity::Warning, format!("The nut trap in {part} is {} mm across flats, and an {label} nut is {} mm across flats and {} mm across corners: it turns in the trap instead of being held while the screw is driven. Close it down to about {} mm.", mm(across), mm(nut), mm(corners), mm(nut + 0.2))));
    }
    None
}

struct Placed<'a> {
    instance: usize,
    f: &'a Fastener,
    seg: Seg,
    /// Where a screw's tip is, in world space, when its head was found.
    tip: Option<V3>,
    /// What a screw or stud threads into: `seg` less any studs.
    socket: Seg,
    /// A standoff's ends that take a screw or a nut, at `socket.a` (0) and
    /// its far end (1).
    ends: [Option<PostEnd>; 2],
}

/// One end of a standoff, in world space.
#[derive(Clone, Copy)]
struct PostEnd {
    /// The end face: a female end's, or a stud's tip.
    face: V3,
    /// Unit, out of the standoff.
    out: V3,
    what: fasten::End,
}

impl PostEnd {
    fn moved(&self, by: V3) -> PostEnd {
        PostEnd { face: add(self.face, by), ..*self }
    }
    /// The stud, from where it leaves the body to its tip.
    fn stud(&self) -> Option<Seg> {
        let fasten::End::Stud(length, r) = self.what else { return None };
        Some(Seg { a: sub(self.face, mul(self.out, length)), d: self.out, len: length, r })
    }
}

/// Standoffs threaded into one another in a line between two parts, which
/// holes this side of `posts` and beyond them in the same two parts can be
/// given again.
struct Column {
    /// The holes at its two ends, first and last along the column.
    holes: [usize; 2],
    posts: Vec<usize>,
    /// The ends not threaded into another of its posts.
    ends: Vec<(usize, PostEnd)>,
    size: &'static Metric,
}

struct Proposal {
    kind: Kind,
    size: f64,
    length: Option<f64>,
    /// A shoulder screw's shoulder diameter.
    shoulder: Option<f64>,
    joint: usize,
    ghost: Ghost,
}

/// The shoulder diameter of a shoulder screw: from its name, else its
/// measured shaft (which is the shoulder; the thread is narrower).
fn shoulder_of(p: &Placed) -> Option<f64> {
    (p.f.kind == Kind::Screw && p.f.style == Some("shoulder")).then(|| p.f.shoulder.unwrap_or(2.0 * p.seg.r))
}

/// The holes of a stack that a pin through it would fit: all but those far
/// wider than the narrowest (a counterbore, an access hole for a head), which
/// only make room.
fn fitting<'a>(stack: &[&'a Hole]) -> Vec<&'a Hole> {
    let narrowest = stack.iter().map(|h| h.seg.r).fold(f64::INFINITY, f64::min);
    stack.iter().copied().filter(|h| h.seg.r < 1.6 * narrowest).collect()
}

/// A hole of a stack laid out along the first one's axis: from, to, what it
/// is to the hardware, and the hole.
type Span<'a> = (f64, f64, Role, &'a Hole);

/// The holes of `stack` that hardware goes through or into, laid out along
/// the first one's axis, in order. `role` says what each is to it; an
/// oversized one is only room around it, and left out.
fn lay_out<'a>(stack: &[&'a Hole], role: impl Fn(&Hole) -> Role) -> Vec<Span<'a>> {
    let reference = stack[0].seg;
    let mut spans: Vec<Span> = stack
        .iter()
        .filter_map(|&h| {
            let role = role(h);
            let s0 = dot(sub(h.seg.a, reference.a), reference.d);
            let s1 = dot(sub(h.seg.end(), reference.a), reference.d);
            (role != Role::Oversize).then_some((s0.min(s1), s0.max(s1), role, h))
        })
        .collect();
    spans.sort_by(|a, b| a.0.total_cmp(&b.0));
    spans
}

/// What closes the stack laid out in `spans` at its low end and at its high
/// end along `axis`: the span of a hole that reaches that end and is blind
/// there. Nothing goes on past a closed end -- no nut, no head, no screw in
/// from beyond it -- so a stack closed at one end is held by the hole there
/// or not at all.
fn closed_ends(spans: &[Span], axis: V3) -> [Option<usize>; 2] {
    let lo = spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
    let hi = spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
    [
        spans.iter().position(|s| s.0 <= lo + AT_FACE && s.3.closed_toward(mul(axis, -1.0))),
        spans.iter().position(|s| s.1 >= hi - AT_FACE && s.3.closed_toward(axis)),
    ]
}

/// How surely a blind hole at an end of `stack` holds hardware of size
/// `m`: 2 if it is thread-sized or insert-sized for it, 1 if drawn at its
/// nominal size (a screw cannot pass it, so it must be threaded), 0 if
/// neither, or if no end is blind.
fn blind_anchor(stack: &[&Hole], m: &Metric) -> u8 {
    let spans = lay_out(stack, |h| h.role(m));
    closed_ends(&spans, stack[0].seg.d)
        .iter()
        .flatten()
        .map(|&i| match spans[i].2 {
            Role::Thread | Role::Insert => 2,
            Role::Nominal => 1,
            _ => 0,
        })
        .max()
        .unwrap_or(0)
}

/// The parts a stack of holes holds: the owners of its fitting holes.
fn held_parts(stack: &[&Hole]) -> Vec<usize> {
    let mut parts: Vec<usize> = fitting(stack).iter().map(|h| h.instance).collect();
    parts.sort_unstable();
    parts.dedup();
    parts
}

/// The report for a model with nothing known about what crowds its holes.
#[cfg(test)]
fn build(model: &Model, options: &Options) -> Report {
    build_with(model, &[], options)
}

/// The report. `crowded` says, per instance and cylinder, which ends of a
/// hole another part sits too close to for a nut or a head
/// (`room::crowded_ends`): they are closed as a blind end is.
fn build_with(model: &Model, crowded: &[Vec<[bool; 2]>], options: &Options) -> Report {
    let kinds: Vec<Option<Fastener>> = model.products.iter().map(|p| fasten::classify(&p.name, &p.geom)).collect();
    // Each spacer again as a female-female standoff, for the instances of it
    // a screw turns out to be threaded into.
    let as_standoff: Vec<Option<Fastener>> = kinds.iter().map(|k| k.as_ref().and_then(Fastener::as_female_standoff)).collect();
    let hardware: Vec<bool> = kinds.iter().map(Option::is_some).collect();
    let assemblies = scope::assemblies(model, options, &hardware);
    let owners = scope::owners(&assemblies, model.instances.len());
    let by_key: BTreeMap<&str, &Assembly> = assemblies.iter().map(|a| (a.key.as_str(), a)).collect();

    let mut instances = Vec::new();
    let mut holes: Vec<Hole> = Vec::new();
    let mut traps: Vec<Trap> = Vec::new();
    let mut placed: Vec<Placed> = Vec::new();
    for (id, inst) in model.instances.iter().enumerate() {
        let product = &model.products[inst.product];
        let mut bbox = Aabb::EMPTY;
        for &p in &product.geom.points {
            bbox.grow(inst.xf.point(p));
        }
        let fastener = kinds[inst.product].as_ref();
        instances.push(InstanceOut {
            id,
            name: inst.name.clone(),
            product: product.name.clone(),
            path: inst.path.clone(),
            min: bbox.min,
            max: bbox.max,
            fastener: fastener.is_some(),
            style: fastener.and_then(|f| f.style),
            mesh: inst.product,
            matrix: {
                let (r, t) = (inst.xf.r, inst.xf.t);
                [r[0][0], r[1][0], r[2][0], 0.0, r[0][1], r[1][1], r[2][1], 0.0, r[0][2], r[1][2], r[2][2], 0.0, t[0], t[1], t[2], 1.0]
            },
            replaced: false,
            key: {
                let key = scope::key_of(&inst.occurrence);
                by_key.get(key.as_str()).is_none_or(|a| a.instances == [id]).then_some(key)
            },
        });
        match fastener {
            Some(f) => {
                if let Some(ax) = &f.axis {
                    let tip = ax.tip.map(|t| inst.xf.point(add(ax.o, mul(ax.d, t))));
                    let stud = |i: usize| match ax.ends[i] {
                        fasten::End::Stud(length, _) => length,
                        _ => 0.0,
                    };
                    let (s0, s1) = (ax.t0 + stud(0), ax.t1 - stud(1));
                    placed.push(Placed {
                        instance: id,
                        f,
                        seg: Seg::new(&inst.xf, ax.o, ax.d, ax.t0, ax.t1, ax.r),
                        tip,
                        socket: Seg::new(&inst.xf, ax.o, ax.d, s0, s1.max(s0), ax.r),
                        ends: post_ends(&inst.xf, ax),
                    });
                }
            }
            None => {
                let lower = product.name.to_lowercase();
                let can_thread = !lower.contains("pcb") && !lower.contains("circuit board");
                for (n, c) in product.geom.cyls.iter().enumerate().filter(|(_, c)| c.concave && c.r * 2.0 <= MAX_HOLE_DIAMETER && c.r >= 0.4) {
                    let thread = c.pitch.and_then(|pitch| metric::from_modelled_thread(c.r * 2.0, pitch, true)).map(|m| m.d);
                    let buy = owners[id].is_some();
                    let crowd = crowded.get(id).and_then(|c| c.get(n)).copied().unwrap_or_default();
                    let closed = [c.closed[0] || crowd[0], c.closed[1] || crowd[1]];
                    holes.push(Hole { instance: id, seg: Seg::new(&inst.xf, c.o, c.d, c.t0, c.t1, c.r), can_thread, thread, buy, closed });
                }
                for t in &product.geom.traps {
                    let seg = Seg::new(&inst.xf, t.o, t.d, -t.under, t.depth, t.across / 2.0);
                    traps.push(Trap { instance: id, seg, floor: t.under, across: t.across });
                }
            }
        }
    }

    // ---- group into joints: union-find over holes, then fasteners ----------
    let nh = holes.len();
    // Traps come after holes and fasteners: trap `t` is `nt0 + t`.
    let nt0 = nh + placed.len();
    let mut uf = UnionFind::new(nt0 + traps.len());
    for i in 0..nh {
        for j in i + 1..nh {
            if let Some((lateral, gap)) = holes[i].seg.relate(&holes[j].seg) {
                if lateral < holes[i].seg.r.min(holes[j].seg.r) && gap <= CONTACT_GAP {
                    uf.union(i, j);
                }
            }
        }
    }
    // What each screw passes through or into, with the length of the overlap.
    let mut through: Vec<Vec<(usize, f64)>> = vec![Vec::new(); placed.len()];
    let mut into: Vec<Vec<(usize, f64)>> = vec![Vec::new(); placed.len()];
    for (pi, p) in placed.iter().enumerate() {
        let is_screw = matches!(p.f.kind, Kind::Screw | Kind::SetScrew);
        for (hi, h) in holes.iter().enumerate() {
            let Some((lateral, gap)) = p.seg.relate(&h.seg) else { continue };
            if is_screw && lateral < h.seg.r && gap <= -0.2 {
                uf.union(nh + pi, hi);
                through[pi].push((hi, -gap));
            } else if !is_screw && lateral < h.seg.r.min(p.seg.r.max(0.5)) && gap <= CONTACT_GAP {
                uf.union(nh + pi, hi);
            }
        }
        if !is_screw {
            continue;
        }
        for (qi, q) in placed.iter().enumerate() {
            if matches!(q.f.kind, Kind::Screw | Kind::SetScrew) {
                continue;
            }
            if let Some((lateral, gap)) = p.seg.relate(&q.socket) {
                if lateral < q.socket.r.max(0.5) && gap <= -0.2 {
                    uf.union(nh + pi, nh + qi);
                    into[pi].push((qi, -gap));
                }
            }
        }
    }
    // Nut traps: on the axis of the holes beyond their floors, and of the
    // screws or nuts in them. A trap's segment takes in the part under its
    // floor, so it meets the next part's hole even where the bore through
    // that floor is not one the model sees.
    let mut trapped: Vec<Vec<usize>> = vec![Vec::new(); placed.len()];
    for (ti, t) in traps.iter().enumerate() {
        for (hi, h) in holes.iter().enumerate() {
            if let Some((lateral, gap)) = t.seg.relate(&h.seg) {
                if lateral < h.seg.r.min(t.seg.r) && gap <= CONTACT_GAP {
                    uf.union(nt0 + ti, hi);
                }
            }
        }
        for (pi, p) in placed.iter().enumerate() {
            if let Some((lateral, gap)) = t.seg.relate(&p.seg) {
                if lateral < t.seg.r && gap <= -0.2 {
                    uf.union(nt0 + ti, nh + pi);
                    trapped[pi].push(ti);
                }
            }
        }
    }
    // A screw that stops inside a spacer can only be held by a thread there:
    // the spacer is a female-female standoff with its thread drawn at
    // clearance size. Taken for one, its other end is fastened like any
    // standoff's.
    let mut threaded_spacer = vec![false; placed.len()];
    for pi in 0..placed.len() {
        for &(qi, _) in &into[pi] {
            let (p, q) = (&placed[pi], &placed[qi]);
            if q.f.kind != Kind::Spacer || as_standoff[model.instances[q.instance].product].is_none() {
                continue;
            }
            let inside = |v: V3| {
                let t = dot(sub(v, q.socket.a), q.socket.d);
                t > PAST_THE_END && t < q.socket.len - PAST_THE_END
            };
            if p.tip.map_or(inside(p.seg.a) || inside(p.seg.end()), inside) {
                threaded_spacer[qi] = true;
            }
        }
    }
    // What each placed instance is to buy as: its product's classification,
    // unless that was a spacer found to be threaded.
    let mut hardware_of: Vec<Option<&Fastener>> = model.instances.iter().map(|i| kinds[i.product].as_ref()).collect();
    for (q, _) in placed.iter_mut().zip(&threaded_spacer).filter(|(_, threaded)| **threaded) {
        let inst = &model.instances[q.instance];
        let f = as_standoff[inst.product].as_ref().expect("checked above");
        q.f = f;
        q.ends = post_ends(&inst.xf, f.axis.as_ref().expect("a spacer's axis"));
        instances[q.instance].style = f.style;
        hardware_of[q.instance] = Some(f);
    }
    // What each standoff's studs thread into -- another standoff, a nut, an
    // insert -- as (which end, what, overlap).
    let mut stud_into: Vec<Vec<(usize, usize, f64)>> = vec![Vec::new(); placed.len()];
    for (pi, p) in placed.iter().enumerate() {
        for (e, stud) in p.ends.iter().enumerate().filter_map(|(e, end)| Some((e, end.as_ref()?.stud()?))) {
            for (qi, q) in placed.iter().enumerate() {
                if qi == pi || !q.f.kind.holds_thread() {
                    continue;
                }
                if let Some((lateral, gap)) = stud.relate(&q.socket) {
                    if lateral < q.socket.r.max(0.5) && gap <= -0.2 {
                        uf.union(nh + pi, nh + qi);
                        stud_into[pi].push((e, qi, -gap));
                    }
                }
            }
        }
    }

    // Standoff columns, and the empty holes in the same two parts that are
    // spaced just like one: they get the same column.
    let columns = find_columns(&placed, &stud_into, &holes);
    let mut column_of: Vec<Option<(usize, V3)>> = vec![None; nh];
    {
        let filled: std::collections::BTreeSet<usize> = (0..placed.len()).map(|i| uf.find(nh + i)).collect();
        let mut empty: Vec<bool> = (0..nh).map(|h| !filled.contains(&uf.find(h))).collect();
        for (c, column) in columns.iter().enumerate() {
            let [a, b] = column.holes.map(|h| &holes[h]);
            let span = sub(b.seg.mid(), a.seg.mid());
            for i in 0..nh {
                let like = |h: &Hole, to: &Hole| h.instance == to.instance && (h.seg.r - to.seg.r).abs() < 0.03 && (h.seg.len - to.seg.len).abs() < 0.1;
                if !empty[i] || !like(&holes[i], a) {
                    continue;
                }
                let far = add(holes[i].seg.mid(), span);
                let Some(j) = (0..nh).find(|&j| j != i && empty[j] && like(&holes[j], b) && norm(sub(holes[j].seg.mid(), far)) < 0.3) else { continue };
                uf.union(i, j);
                empty[i] = false;
                empty[j] = false;
                column_of[i] = Some((c, sub(holes[i].seg.mid(), a.seg.mid())));
            }
        }
    }
    // Each joint as (holes, fasteners, traps).
    type Group = (Vec<usize>, Vec<usize>, Vec<usize>);
    let mut groups: BTreeMap<usize, Group> = BTreeMap::new();
    for i in 0..nh {
        groups.entry(uf.find(i)).or_default().0.push(i);
    }
    for i in 0..placed.len() {
        groups.entry(uf.find(nh + i)).or_default().1.push(i);
    }
    for i in 0..traps.len() {
        groups.entry(uf.find(nt0 + i)).or_default().2.push(i);
    }

    // Holes a modelled self-tapping screw cuts its own thread in, by product
    // and diameter (in hundredths): a screw proposed for a hole just like
    // one of them, in a part to buy, is that kind of screw too.
    let hole_key = |h: &Hole| (model.instances[h.instance].product, (h.seg.r * 200.0).round() as i64);
    let mut self_tapped: std::collections::BTreeSet<(usize, i64)> = Default::default();
    for (pi, p) in placed.iter().enumerate() {
        let Some(m) = p.f.size.and_then(metric::by_size) else { continue };
        if p.f.style.is_some_and(|s| s.contains("self-tapping")) {
            self_tapped.extend(through[pi].iter().filter(|&&(h, _)| holes[h].role(m) == Role::Thread).map(|&(h, _)| hole_key(&holes[h])));
        }
    }

    // A joint wholly inside one assembly to buy is the vendor's business.
    // So is one where every other part only makes room: its holes there all
    // far wider than any screw the holes of the part to buy take, as a bracket's
    // access hole over a servo's own horn screw is.
    let members = |(hs, fs, ts): &Group| -> Vec<usize> {
        hs.iter().map(|&h| holes[h].instance).chain(fs.iter().map(|&f| placed[f].instance)).chain(ts.iter().map(|&t| traps[t].instance)).collect()
    };
    let internal = |group: &Group| {
        if options.include_buy_internals {
            return false;
        }
        let (hs, fs, ts) = group;
        let Some(owner) = members(group).iter().find_map(|&i| owners[i]) else { return false };
        let inside = |i: usize| owners[i] == Some(owner);
        if !fs.iter().all(|&f| inside(placed[f].instance)) || !ts.iter().all(|&t| inside(traps[t].instance)) {
            return false;
        }
        let (ins, outs): (Vec<&Hole>, Vec<&Hole>) = hs.iter().map(|&h| &holes[h]).partition(|h| inside(h.instance));
        if outs.is_empty() {
            return true;
        }
        // The widest screw the narrowest hole of the part to buy could take, even
        // threaded into it; a hole 1.6 times that is room, not a fit.
        let narrowest = ins.iter().map(|h| 2.0 * h.seg.r).fold(f64::INFINITY, f64::min);
        let widest = metric::SIZES.iter().filter(|m| narrowest >= m.tap - 0.15).map(|m| m.d).fold(0.0, f64::max);
        !ins.is_empty() && widest > 0.0 && outs.iter().all(|h| 2.0 * h.seg.r >= 1.6 * widest)
    };
    // The parts a joint holds: those its holes fit, and those it holds a nut in.
    let joint_parts = |hs: &[usize], ts: &[usize]| {
        let mut parts = held_parts(&hs.iter().map(|&h| &holes[h]).collect::<Vec<_>>());
        parts.extend(ts.iter().map(|&t| traps[t].instance));
        parts.sort_unstable();
        parts.dedup();
        parts
    };
    let groups: Vec<Group> = groups.into_values().collect();

    // How many joints each pair of parts meets at. Two parts held by one
    // joint alone can turn about it.
    let mut meetings: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for group in &groups {
        if internal(group) {
            continue;
        }
        let parts = joint_parts(&group.0, &group.2);
        for (n, &a) in parts.iter().enumerate() {
            for &b in &parts[n + 1..] {
                *meetings.entry((a, b)).or_default() += 1;
            }
        }
    }
    // Modelled shoulder screws, as (bore, shoulder, thread): a pivot drawn
    // with the same bore is given the same screw.
    let mut known_shoulders: Vec<(f64, f64, f64)> = Vec::new();
    for (pi, p) in placed.iter().enumerate() {
        let (Some(shoulder), Some(thread)) = (shoulder_of(p), p.f.size) else { continue };
        for &(h, _) in &through[pi] {
            let bore = 2.0 * holes[h].seg.r;
            if bore >= shoulder - 0.02 {
                known_shoulders.push((bore, shoulder, thread));
            }
        }
    }

    // ---- check each joint ---------------------------------------------------
    let name_of = |instance: usize| instances[instance].name.as_str();
    // Each part's box in its own frame, and around that in the world: a
    // longer screw that would have to cut its way into one is no fix.
    let solids: Vec<(Xform, Aabb, Aabb)> = model
        .instances
        .iter()
        .filter(|i| kinds[i.product].is_none())
        .map(|i| {
            let local = model.products[i.product].geom.bbox;
            let mut world = Aabb::EMPTY;
            for n in 0..8 {
                world.grow(i.xf.point([0, 1, 2].map(|k| if n >> k & 1 == 0 { local.min[k] } else { local.max[k] })));
            }
            (i.xf.inverse(), local, world)
        })
        .collect();
    // Whether a screw could be there: in a hole, or in no part at all.
    let open_at = |v: V3| {
        let inside = |b: &Aabb, v: V3| (0..3).all(|k| v[k] > b.min[k] + 1e-6 && v[k] < b.max[k] - 1e-6);
        holes.iter().any(|h| {
            let t = dot(sub(v, h.seg.a), h.seg.d);
            t >= -1e-6 && t <= h.seg.len + 1e-6 && norm(sub(v, add(h.seg.a, mul(h.seg.d, t)))) < h.seg.r
        }) || !solids.iter().any(|(inverse, local, world)| inside(world, v) && inside(local, inverse.point(v)))
    };

    // A screw against what it passes through (holes, with the overlap), what
    // it threads into (hardware, its name, the overlap) and the nut traps it
    // passes: the findings, what has to be proposed to hold it, and how many
    // of the warnings mean the joint does not work at all -- the screw
    // bottoms out, nothing holds it, a pivot is clamped -- rather than that it
    // works less well. A modelled screw and a replacement for one are checked
    // alike, so a replacement is offered only where the same checks find it
    // better (`screw_fixes`).
    let check_screw = |p: &Placed, screw: &str, through: &[(usize, f64)], into: &[(&Placed, &str, f64)], trapped: &[usize]| -> (Vec<Found>, Vec<(Kind, Option<f64>, Ghost)>, usize) {
        let mut found: Vec<Found> = Vec::new();
        let mut items = Vec::new();
        let mut broken = 0;
        let Some(m) = p.f.size.and_then(metric::by_size) else { return (found, items, broken) };
        let label = metric::label(m.d);
        if through.is_empty() && into.is_empty() && trapped.is_empty() {
            found.push((Severity::Info, format!("Fit of {screw} is unverified: no mating hole or threaded hardware was detected."), vec![p.instance]));
            return (found, items, broken);
        }
        let mut threaded = 0.0;
        let mut nominal = false;
        // Holes wide enough for a heat-set insert. Whether that is what
        // they are depends on whether anything else holds the screw.
        let mut insert_holes: Vec<usize> = Vec::new();
        let own_shoulder = shoulder_of(p);
        // Whether the part with hole `h` also has a hole the screw fits:
        // then `h`, wider, is a step in its bore -- a counterbore, or the
        // socket a servo horn takes the output shaft in. The narrow hole
        // locates the part; the wide one only makes room.
        let located = |h: usize| {
            through.iter().any(|&(o, _)| o != h && holes[o].instance == holes[h].instance && matches!(holes[o].role(m), Role::Clearance | Role::Nominal | Role::Thread | Role::Insert))
        };
        for &(h, overlap) in through {
            let hole = &holes[h];
            let d = hole.seg.r * 2.0;
            let who = vec![p.instance, hole.instance];
            let offset = p.seg.relate(&hole.seg).unwrap().0;
            // A hole as wide as a shoulder screw's shoulder is one it
            // turns in: what matters is the play, not the thread's fit.
            if let Some(s) = own_shoulder.filter(|&s| d >= s - 0.02 && d < 1.6 * s) {
                let slack = (hole.seg.r - s / 2.0).max(0.0);
                if offset > slack + 0.05 {
                    found.push((Severity::Error, format!("The axis of {screw} is {} mm off the hole in {}; its Ø{} shoulder has only {} mm of radial clearance.", mm(offset), name_of(hole.instance), mm(s), mm(slack)), who));
                } else if d - s > SHOULDER_PLAY {
                    found.push((Severity::Warning, format!("The Ø{} hole in {} leaves {} mm of play on the Ø{} shoulder of {screw}.", mm(d), name_of(hole.instance), mm(d - s), mm(s)), who));
                }
                continue;
            }
            let slack = (hole.seg.r - m.d / 2.0).max(0.0);
            if hole.role(m) != Role::TooSmall && offset > slack + 0.05 {
                found.push((Severity::Error, format!("The axis of {screw} is {} mm off the hole in {}; the {label} screw has only {} mm of radial clearance.", mm(offset), name_of(hole.instance), mm(slack)), who.clone()));
            }
            match hole.role(m) {
                Role::TooSmall if !hole.can_thread => found.push((Severity::Error, format!("The Ø{} PCB mounting hole in {} does not clear the {label} screw {screw}; no PCB thread is assumed.", mm(d), name_of(hole.instance)), who)),
                Role::TooSmall => found.push((Severity::Error, format!("The Ø{} hole in {} is too small for the {label} screw {screw} (tap drill is Ø{}).", mm(d), name_of(hole.instance), mm(m.tap)), who)),
                Role::Oversize if d <= 2.2 * m.d && !located(h) => found.push((Severity::Warning, format!("The Ø{} hole in {} is oversized for the {label} screw {screw} (normal clearance is Ø{}).", mm(d), name_of(hole.instance), mm(m.clearance[1])), who)),
                Role::Thread => {
                    threaded += overlap;
                    if let Some(past) = past_the_end(model, p, hole, through, &holes) {
                        broken += 1;
                        // The hole of a part to buy is as deep as it comes.
                        let remedy = if hole.buy { "use a shorter screw" } else { "deepen the hole or use a shorter screw" };
                        found.push((Severity::Warning, format!("{screw} runs {} mm past the end of the Ø{} thread-sized hole in {}, and its tip stops inside that part. If the hole is blind, the screw bottoms out: {remedy}.", mm(past), mm(d), name_of(hole.instance)), who));
                    }
                }
                Role::Nominal if hole.can_thread => nominal = true,
                Role::Insert => insert_holes.push(h),
                _ => {}
            }
        }
        // A shoulder that stops short of its stack leaves the nut on too
        // little thread as well; a longer shoulder cures both, so that is
        // said once, as the shoulder's fault.
        let mut clamped = false;
        if let Some(s) = own_shoulder {
            let size = metric::shoulder(s, p.f.size.unwrap_or_default());
            let fixes = |stack: f64, len: f64| {
                let fixes = end_play_fixes(&size, len, stack);
                if fixes.is_empty() { format!("no stocked Ø{} shoulder screw is long enough", mm(s)) } else { fixes.join(", or ") }
            };
            // A shoulder that does not clear the stack still pivots under
            // a lock nut left backed off, if the thread reaches far enough.
            let lock_nut = into.iter().find(|(q, _, _)| q.f.kind == Kind::Nut && q.f.style == Some("lock")).map(|&(q, name, _)| (q, name));
            let backed_off = |len: f64, tip: f64, far: f64| lock_nut.filter(|(nut, _)| backs_off(tip - far, nut.seg.len, far - len));
            let backed_note = |len: f64, nut: &str, ends: String, far: f64| {
                format!("The {} mm shoulder of {screw} {ends}, so {nut} cannot be tightened down: it pivots with the nut backed off to leave about {}–{} mm of end play, held by its insert. To tighten it fully against the shoulder instead, {}.", mm(len), mm(END_PLAY), mm(MAX_END_PLAY), fixes(far, len))
            };
            match shoulder_end(p, s, through, &holes) {
                Some((len, tip, ShoulderEnd::Inside { hole, far, .. })) if backed_off(len, tip, far).is_some() => {
                    let nut = backed_off(len, tip, far).unwrap();
                    found.push((Severity::Info, backed_note(len, nut.1, shoulder_ends(far - len, name_of(holes[hole].instance)), far), vec![p.instance, holes[hole].instance, nut.0.instance]));
                }
                Some((len, _, ShoulderEnd::Inside { hole, start, end, before, far })) => {
                    let name = name_of(holes[hole].instance);
                    let clamp = size
                        .longest_at_most(start)
                        .filter(|&l| before > 0.0 && right_end_play(l - before))
                        .map(|l| format!(" {} {} mm one instead clamps {name} and leaves what is between it and the head free.", if a_or_an(l) == "an" { "An" } else { "A" }, mm(l)))
                        .unwrap_or_default();
                    broken += 1;
                    clamped = true;
                    found.push((Severity::Warning, format!("The {} mm shoulder of {screw} stops {} mm short of the far side of {name}, so the nut clamps the stack instead of letting it turn. To let everything on it turn, {}.{clamp}", mm(len), mm(end - len), fixes(far, len)), vec![p.instance, holes[hole].instance]));
                }
                Some((len, tip, ShoulderEnd::Past { hole, end })) if !right_end_play(len - end) => {
                    let (name, play) = (name_of(holes[hole].instance), len - end);
                    let who = vec![p.instance, holes[hole].instance];
                    if let Some(nut) = backed_off(len, tip, end).filter(|_| play < END_PLAY) {
                        found.push((Severity::Info, backed_note(len, nut.1, shoulder_ends(-play, name), end), vec![p.instance, holes[hole].instance, nut.0.instance]));
                    } else if play < END_PLAY {
                        let ends = if play < AT_FACE { format!("ends flush with the far side of {name}") } else { format!("stands only {} mm past the far side of {name}", mm(play)) };
                        found.push((Severity::Warning, format!("The {} mm shoulder of {screw} {ends}: the nut bears on the parts as well as on the shoulder, so they turn only if they come out no thicker than drawn. To be sure they turn, {}.", mm(len), fixes(end, len)), who));
                    } else {
                        found.push((Severity::Info, format!("The {} mm shoulder of {screw} stands {} mm past the far side of {name}, so the parts on it rattle: {}.", mm(len), mm(play), fixes(end, len)), who));
                    }
                }
                _ => {}
            }
        }
        let mut held = false;
        for &(other, other_name, overlap) in into {
            let who = vec![p.instance, other.instance];
            if let Some(other_size) = other.f.size {
                if (other_size - m.d).abs() > 1e-6 {
                    found.push((Severity::Error, format!("{} is {} but the screw through it, {screw}, is {label}.", other_name, metric::label(other_size)), who.clone()));
                }
            }
            let bore = 2.0 * other.seg.r;
            if (other.f.kind.holds_thread() && m.role(bore) == Role::TooSmall) || (!other.f.kind.holds_thread() && bore < m.d - 0.05) {
                found.push((Severity::Error, format!("The measured Ø{} bore in {} is too small for the {label} screw {screw}.", mm(bore), other_name), who.clone()));
            }
            let offset = p.seg.relate(&other.seg).unwrap().0;
            let slack = if other.f.kind.holds_thread() { 0.05 } else { (other.seg.r - m.d / 2.0).max(0.0) + 0.05 };
            if offset > slack {
                found.push((Severity::Error, format!("The axis of {screw} is {} mm off {}; verify their alignment.", mm(offset), other_name), who.clone()));
            }
            if other.f.kind.holds_thread() {
                held = true;
                let wanted = (0.8 * m.d).min(0.8 * other.seg.len);
                if overlap < wanted - 1e-6 && !(clamped && other.f.kind == Kind::Nut) {
                    found.push((Severity::Warning, format!("{screw} engages only {} mm of {}; it wants a longer screw.", mm(overlap), other_name), who));
                }
            }
        }
        if !insert_holes.is_empty() && (held || threaded > 0.0) {
            for &h in insert_holes.iter().filter(|&&h| !located(h)) {
                found.push((Severity::Warning, format!("The Ø{} hole in {} is oversized for the {label} screw {screw} (normal clearance is Ø{}).", mm(holes[h].seg.r * 2.0), name_of(holes[h].instance), mm(m.clearance[1])), vec![p.instance, holes[h].instance]));
            }
        } else if !insert_holes.is_empty() && !nominal {
            held = true;
            // It goes in from the end of the hole the screw comes in by:
            // away from the tip where that is known, else the end nearer
            // the middle of the screw.
            let hole = &holes[insert_holes[0]].seg;
            let (s, e) = (hole.a, hole.end());
            let s_first = match p.tip {
                Some(tip) => norm(sub(s, tip)) >= norm(sub(e, tip)),
                None => {
                    let mid = add(p.seg.a, mul(p.seg.d, p.seg.len / 2.0));
                    norm(sub(s, mid)) <= norm(sub(e, mid))
                }
            };
            let (near, far) = if s_first { (s, e) } else { (e, s) };
            let dir = unit(sub(far, near)).unwrap_or(hole.d);
            let ghost = Ghost::new(Kind::Insert, m, near, dir, insert_length(m, hole.len));
            items.push((Kind::Insert, None, ghost));
            found.push((Severity::Info, format!("{screw} overlaps a hole that could accept a {label} heat-set insert; one insert proposed in the BOM. Verify the material, insert specification and actual retention."), vec![p.instance]));
        }
        // Through a nut trap with nothing to thread into: the nut that
        // goes in the trap.
        if let Some(&t) = trapped.first().filter(|_| !held && threaded <= 0.0) {
            held = true;
            let t = &traps[t];
            let ghost = Ghost::new(Kind::Nut, m, t.floor(), t.seg.d, m.nut_height);
            items.push((Kind::Nut, None, ghost));
        }
        if !held {
            if nominal {
                found.push((Severity::Info, format!("Retention of {screw} is unverified: a nominal-diameter hole does not establish a thread. Check the intended nut, insert or threaded support."), vec![p.instance]));
            } else if threaded <= 0.0 {
                let pcb_note = if through.iter().any(|&(h, _)| !holes[h].can_thread) { " PCB mounting holes do not establish a thread." } else { "" };
                broken += 1;
                found.push((Severity::Warning, format!("No threaded anchor was detected for {screw} in the holes it overlaps. Check the intended nut, insert or threaded support.{pcb_note}"), vec![p.instance]));
            } else if threaded < 0.8 * m.d - 1e-6 {
                // The hole of a part to buy is as deep as the vendor made it, and
                // so, here, is a modelled thread. Where the next stock length
                // would run past its end, no screw engages more of it and
                // there is nothing to change -- but a thread not modelled is
                // still not taken for granted.
                let threads: Vec<&Hole> = through.iter().map(|&(h, _)| &holes[h]).filter(|h| h.role(m) == Role::Thread).collect();
                let left = p.tip.map(|tip| {
                    let head = if norm(sub(tip, p.seg.a)) < norm(sub(tip, p.seg.end())) { p.seg.end() } else { p.seg.a };
                    let dir = unit(sub(tip, head)).unwrap_or(p.seg.d);
                    let along = |v: V3| dot(sub(v, head), dir);
                    let reach = along(tip);
                    let end = threads.iter().map(|h| along(h.seg.a).max(along(h.seg.end()))).fold(f64::NEG_INFINITY, f64::max);
                    (reach, end - reach)
                });
                let step = |len: f64| metric::LENGTHS.iter().find(|&&l| l > len + 0.25).map(|&l| l - len);
                let deepest = threads.iter().max_by(|a, b| a.seg.len.total_cmp(&b.seg.len));
                match (left, deepest) {
                    (Some((reach, left)), Some(hole)) if threads.iter().all(|h| h.buy || h.thread.is_some()) && step(p.f.length.unwrap_or(reach)).is_none_or(|step| step > left + PAST_THE_END) => {
                        let (what, check) = if hole.thread.is_some() { ("thread", String::new()) } else { ("thread-sized hole", format!(" Its thread is not modelled: check that it comes tapped {label}.")) };
                        found.push((Severity::Info, format!("The {what} in {} is only {} mm deep: {screw} engages {} mm of it, the most a stock length can.{check}", name_of(hole.instance), mm(hole.seg.len), mm(threaded)), vec![p.instance, hole.instance]));
                    }
                    _ => found.push((Severity::Warning, format!("{screw} overlaps only {} mm of thread-sized holes (target {} mm). Verify that those holes are threaded and the engagement is sufficient.", mm(threaded), mm(m.d)), vec![p.instance])),
                }
            } else {
                // A self-tapping screw cuts the thread itself, and a modelled
                // thread is there for certain: neither needs a reminder that
                // the hole must be threaded. One in a part to buy does.
                let self_tapping = p.f.style.is_some_and(|s| s.contains("self-tapping"));
                let modelled = through.iter().any(|&(h, _)| holes[h].thread.is_some() && holes[h].role(m) == Role::Thread);
                if !self_tapping && !modelled {
                    found.push((Severity::Info, format!("{screw} fits a thread-sized hole, but threading and material are unverified. Check the intended threaded anchor."), vec![p.instance]));
                }
            }
        }
        (found, items, broken)
    };

    // Replacements for a modelled screw `p` the checks find fault with
    // (`before`), each checked by `check_screw` as the screw would be and
    // offered only if that leaves fewer warnings and errors and nothing worse:
    // another stock length (too long for a blind thread, too short to
    // engage); a nut where nothing holds it; another stock shoulder, or a lock
    // nut backed off, where a shoulder's end play is wrong. The likeliest
    // first.
    let screw_fixes = |p: &Placed, through_f: &[(usize, f64)], into_f: &[(&Placed, &str, f64)], before: (&[Found], usize)| -> Vec<Fix> {
        let cost = |(notes, broken): (&[Found], usize)| weigh(notes, broken);
        let worst = |notes: &[Found]| notes.iter().map(|n| n.0).max().unwrap_or(Severity::Ok);
        // It still has to join every part the modelled one does: a screw too
        // short to reach the next part raises no warning about that part.
        let parts = |through: &[(usize, f64)]| through.iter().map(|&(h, _)| holes[h].instance).collect::<std::collections::BTreeSet<_>>();
        let joined = parts(through_f);
        let better = |(notes, through, broken): &(Vec<Found>, Vec<(usize, f64)>, usize)| {
            cost((notes, *broken)) < cost(before) && worst(notes) <= worst(before.0) && parts(through).is_superset(&joined)
        };
        let mut fixes: Vec<Fix> = Vec::new();
        let (Some(m), Some(tip)) = (p.f.size.and_then(metric::by_size), p.tip) else { return fixes };
        let head = if norm(sub(tip, p.seg.a)) < norm(sub(tip, p.seg.end())) { p.seg.end() } else { p.seg.a };
        let Some(dir) = unit(sub(tip, head)) else { return fixes };
        let along = |v: V3| dot(sub(v, head), dir);
        let shaft = along(tip);
        // A screw longer than the modelled one has to find room for the rest.
        let room = |len: f64| {
            let steps = ((len - shaft) / 0.5).ceil().max(0.0) as usize;
            (1..=steps).all(|n| open_at(add(head, mul(dir, (shaft + n as f64 * 0.5).min(len) - 1e-3))))
        };
        let label = metric::label(m.d);
        let original = name_of(p.instance);
        let nut_of = |style: Option<&'static str>| Fastener { kind: Kind::Nut, size: Some(m.d), length: None, style, standard: None, shoulder: None, source: Source::Name, axis: None };
        // Where a nut `at` from under the head, `height` thick, sits.
        let nut_seg = |at: f64, height: f64| Seg { a: add(head, mul(dir, at)), d: dir, len: height, r: m.tap / 2.0 };
        // The checks on a screw `f`, `len` from under its head to its tip,
        // with `nut` added and the modelled nuts left out if `moved`.
        let check = |f: &Fastener, len: f64, name: &str, nut: Option<(&Placed, &str)>, moved: bool| {
            let seg = Seg { a: head, d: dir, len, r: p.seg.r };
            let screw = Placed { instance: p.instance, f, seg, tip: Some(seg.end()), socket: seg, ends: [None, None] };
            let through: Vec<(usize, f64)> = holes
                .iter()
                .enumerate()
                .filter_map(|(h, hole)| {
                    let (lateral, gap) = seg.relate(&hole.seg)?;
                    (lateral < hole.seg.r && gap <= -0.2).then_some((h, -gap))
                })
                .collect();
            let into: Vec<(&Placed, &str, f64)> = into_f
                .iter()
                .filter(|(q, _, _)| !(moved && q.f.kind == Kind::Nut))
                .map(|&(q, name, _)| (q, name))
                .chain(nut)
                .filter_map(|(q, name)| {
                    let (lateral, gap) = seg.relate(&q.socket)?;
                    (lateral < q.socket.r.max(0.5) && gap <= -0.2).then_some((q, name, -gap))
                })
                .collect();
            let trapped: Vec<usize> = traps
                .iter()
                .enumerate()
                .filter_map(|(t, trap)| {
                    let (lateral, gap) = trap.seg.relate(&seg)?;
                    (lateral < trap.seg.r && gap <= -0.2).then_some(t)
                })
                .collect();
            let (notes, items, broken) = check_screw(&screw, name, &through, &into, &trapped);
            ((notes, through, broken), items)
        };
        let replacing = |what: &str| format!("{what} (replacing {original})");
        let far_of = |fits: &dyn Fn(f64) -> bool| {
            holes
                .iter()
                .filter(|h| fits(2.0 * h.seg.r) && seg_overlaps(&p.seg, &h.seg))
                .map(|h| along(h.seg.a).max(along(h.seg.end())))
                .fold(f64::NEG_INFINITY, f64::max)
        };

        if let Some(s) = shoulder_of(p) {
            // Only where a nut is modelled on it: it moves with the shoulder's end.
            let (Some(current), Some(&(nut, nut_name, _))) = (p.f.length, into_f.iter().find(|(q, _, _)| q.f.kind == Kind::Nut)) else { return fixes };
            let size = metric::shoulder(s, m.d);
            let thread = shaft - current;
            let far = far_of(&|d| d >= s - 0.02 && d < 1.6 * s);
            if !far.is_finite() {
                return fixes;
            }
            let lock = nut.f.style == Some("lock");
            let height = nut.seg.len;
            // A nut tightened against the shoulder's end, or a lock nut backed
            // off past the stack where the shoulder falls short of it.
            let seat = |len: f64| if len >= far - AT_FACE { len } else { far + END_PLAY };
            let nut_ghost = |at: f64, style: Option<&'static str>| Ghost { style, ..Ghost::new(Kind::Nut, m, add(head, mul(dir, at)), dir, height) };
            for &len in metric::SHOULDER_LENGTHS.iter().filter(|&&l| l >= size.lengths[0] && l <= size.lengths[1] && (l - current).abs() > 1e-6 && room(l + thread)) {
                let f = Fastener { length: Some(len), ..p.f.clone() };
                let what = describe(Kind::Screw, Some(m.d), Some(len), Some("shoulder"), Some(s)).unwrap_or_default();
                let moved_f = nut_of(nut.f.style);
                let seg = nut_seg(seat(len), height);
                let moved = Placed { instance: p.instance, f: &moved_f, seg, tip: None, socket: seg, ends: [None, None] };
                let name = replacing(&what);
                let (checked, extra) = check(&f, len + thread, &name, Some((&moved, nut_name)), true);
                if better(&checked) {
                    let fix_cost = cost((&checked.0, checked.2));
                    let notes = checked.0;
                    let screw = Ghost { length: len + thread, ..Ghost::shoulder_screw(m, &size, len, head, dir) };
                    let mut items = vec![(Kind::Screw, Some(len), Some(s), screw), (Kind::Nut, None, None, nut_ghost(seat(len), nut.f.style))];
                    items.extend(extra.into_iter().map(|(k, l, g)| (k, l, None, g)));
                    fixes.push(Fix { label: format!("{what} instead"), name, replaces: vec![p.instance, nut.instance], items, notes, cost: fix_cost, change: (len - current).abs() });
                }
            }
            if !lock {
                let lock_f = nut_of(Some("lock"));
                let lock_height = metric::lock_nut_height(m);
                let at = far.max(current) + END_PLAY;
                let seg = nut_seg(at, lock_height);
                let backed = Placed { instance: p.instance, f: &lock_f, seg, tip: None, socket: seg, ends: [None, None] };
                let name = format!("the {label} lock nut replacing {nut_name}");
                let (checked, extra) = check(p.f, shaft, original, Some((&backed, &name)), true);
                if better(&checked) {
                    let fix_cost = cost((&checked.0, checked.2));
                    let notes = checked.0;
                    let ghost = Ghost { style: Some("lock"), ..Ghost::new(Kind::Nut, m, add(head, mul(dir, at)), dir, lock_height) };
                    let mut items = vec![(Kind::Nut, None, None, ghost)];
                    items.extend(extra.into_iter().map(|(k, l, g)| (k, l, None, g)));
                    fixes.push(Fix { label: format!("{label} lock nut instead, backed off"), name: original.to_owned(), replaces: vec![nut.instance], items, notes, cost: fix_cost, change: 0.0 });
                }
            }
        } else if matches!(p.f.kind, Kind::Screw | Kind::SetScrew) {
            let current = p.f.length.unwrap_or(shaft);
            let screw_ghost = |len: f64| Ghost { style: p.f.style, ..Ghost::new(p.f.kind, m, head, dir, len) };
            for &len in metric::LENGTHS.iter().filter(|&&l| (l - current).abs() > 0.25 && (l - current).abs() <= 12.0 && room(l)) {
                let f = Fastener { length: Some(len), ..p.f.clone() };
                let what = describe(p.f.kind, Some(m.d), Some(len), p.f.style, None).unwrap_or_default();
                let name = replacing(&what);
                let (checked, extra) = check(&f, len, &name, None, false);
                if better(&checked) {
                    let fix_cost = cost((&checked.0, checked.2));
                    let notes = checked.0;
                    let mut items = vec![(p.f.kind, Some(len), None, screw_ghost(len))];
                    items.extend(extra.into_iter().map(|(k, l, g)| (k, l, None, g)));
                    fixes.push(Fix { label: format!("{what} instead"), name, replaces: vec![p.instance], items, notes, cost: fix_cost, change: (len - current).abs() });
                }
            }
            // Nothing holds it: a nut where it leaves the last hole, on a
            // screw long enough to take it -- unless that hole is blind.
            let held = into_f.iter().any(|(q, _, _)| q.f.kind.holds_thread()) || through_f.iter().any(|&(h, _)| matches!(holes[h].role(m), Role::Thread | Role::Insert));
            let far = far_of(&|_| true);
            let blind = holes.iter().any(|h| seg_overlaps(&p.seg, &h.seg) && (along(h.seg.a).max(along(h.seg.end())) - far).abs() <= AT_FACE && h.closed_toward(dir));
            if !held && far.is_finite() && !blind {
                let nut_f = nut_of(None);
                let name = format!("the {label} nut added");
                let seg = nut_seg(far, m.nut_height);
                let nut = Placed { instance: p.instance, f: &nut_f, seg, tip: None, socket: seg, ends: [None, None] };
                // The modelled screw if a nut goes on it, else the shortest
                // that takes one.
                let others = metric::LENGTHS.iter().copied().filter(|&l| l >= far && l <= far + m.nut_height + 12.0 && (l - current).abs() > 0.25 && room(l));
                for len in std::iter::once(current).chain(others) {
                    let same = (len - current).abs() <= 0.25;
                    let f = Fastener { length: Some(len), ..p.f.clone() };
                    let what = describe(p.f.kind, Some(m.d), Some(len), p.f.style, None).unwrap_or_default();
                    let screw_name = if same { original.to_owned() } else { replacing(&what) };
                    let (checked, extra) = check(&f, if same { shaft } else { len }, &screw_name, Some((&nut, &name)), false);
                    if better(&checked) {
                        let fix_cost = cost((&checked.0, checked.2));
                        let notes = checked.0;
                        let nut_ghost = Ghost::new(Kind::Nut, m, add(head, mul(dir, far)), dir, m.nut_height);
                        let mut items = vec![(Kind::Nut, None, None, nut_ghost)];
                        if !same {
                            items.insert(0, (p.f.kind, Some(len), None, screw_ghost(len)));
                        }
                        items.extend(extra.into_iter().map(|(k, l, g)| (k, l, None, g)));
                        let label = if same { format!("Add an {label} nut") } else { format!("{what} + {label} nut instead") };
                        fixes.push(Fix { label, name: screw_name, replaces: if same { vec![] } else { vec![p.instance] }, items, notes, cost: fix_cost, change: (len - current).abs() });
                        // The shortest that works is the one to offer.
                        break;
                    }
                }
            }
        }
        // Only the least wrong are worth offering, the smallest change first.
        let least = fixes.iter().map(|x| x.cost).min();
        fixes.retain(|x| Some(x.cost) == least);
        fixes.sort_by(|a, b| a.change.total_cmp(&b.change));
        // One that trades the warning for a lesser one says so. Warnings
        // about what it does not change -- an oversized hole -- stay with any
        // screw, so they are not counted: then screws alike but for those
        // are offered alike, and share a choice.
        for fix in &mut fixes {
            let traded = fix.notes.iter().any(|n| n.0 >= Severity::Warning && !before.0.iter().any(|b| b.1 == n.1.replace(&fix.name, original)));
            if traded {
                fix.label += " (a lesser warning remains)";
            }
        }
        fixes.dedup_by(|a, b| a.label == b.label);
        fixes.truncate(3);
        fixes
    };

    // A screw proposed into a thread (`ghost`, of size `m`, into a hole in
    // `part`), checked as a modelled one is: the stock length the checks
    // weigh least wrong, and the warnings still standing against it. That is
    // the length proposed unless it bottoms out in a blind hole or engages
    // too little; then the same lengths a modelled screw would be offered are
    // tried, on the same terms (`screw_fixes`).
    let fit_proposed = |ghost: &Ghost, m: &'static Metric, part: usize| -> (f64, Vec<Found>) {
        let (head, dir, proposed) = (ghost.at, ghost.dir, ghost.length);
        let check = |len: f64| {
            let f = Fastener { kind: Kind::Screw, size: Some(m.d), length: Some(len), style: None, standard: None, shoulder: None, source: Source::Name, axis: None };
            let seg = Seg { a: head, d: dir, len, r: m.d / 2.0 };
            let screw = Placed { instance: part, f: &f, seg, tip: Some(seg.end()), socket: seg, ends: [None, None] };
            let through: Vec<(usize, f64)> = holes
                .iter()
                .enumerate()
                .filter_map(|(h, hole)| {
                    let (lateral, gap) = seg.relate(&hole.seg)?;
                    (lateral < hole.seg.r && gap <= -0.2).then_some((h, -gap))
                })
                .collect();
            let name = format!("the proposed {}", describe(Kind::Screw, Some(m.d), Some(len), None, None).unwrap_or_default());
            let (notes, _, broken) = check_screw(&screw, &name, &through, &[], &[]);
            let parts: std::collections::BTreeSet<usize> = through.iter().map(|&(h, _)| holes[h].instance).collect();
            (weigh(&notes, broken), notes, parts)
        };
        let (cost, notes, joined) = check(proposed);
        if cost == 0 {
            return (proposed, Vec::new());
        }
        // Past the proposed length, it has to find room as a longer modelled
        // screw does.
        let room = |len: f64| {
            let steps = ((len - proposed) / 0.5).ceil().max(0.0) as usize;
            (1..=steps).all(|n| open_at(add(head, mul(dir, (proposed + n as f64 * 0.5).min(len) - 1e-3))))
        };
        let mut best = (cost, 0.0, proposed, notes);
        for &len in metric::LENGTHS.iter().filter(|&&l| (l - proposed).abs() > 0.25 && (l - proposed).abs() <= 12.0 && room(l)) {
            let (cost, notes, parts) = check(len);
            let change = (len - proposed).abs();
            if parts.is_superset(&joined) && (cost, change) < (best.0, best.1) {
                best = (cost, change, len, notes);
            }
        }
        // Said with a capital: the screw's name opens most of these.
        let capital = |text: String| {
            let mut chars = text.chars();
            chars.next().map(|c| c.to_uppercase().chain(chars).collect()).unwrap_or_default()
        };
        (best.2, best.3.into_iter().filter(|n| n.0 >= Severity::Warning).map(|(s, text, who)| (s, capital(text), who)).collect())
    };

    let mut joints: Vec<Joint> = Vec::new();
    let mut issues: Vec<Issue> = Vec::new();
    let mut proposals: Vec<Proposal> = Vec::new();
    let mut stats = Stats { holes: nh, ..Stats::default() };
    let mut included_hardware = vec![false; instances.len()];
    // Modelled hardware a chosen fix replaces: not to buy, not drawn.
    let mut replaced = vec![false; instances.len()];

    for group in groups {
        if internal(&group) {
            let members = members(&group);
            if !group.1.is_empty() || members.iter().any(|&i| i != members[0]) { stats.excluded_internal_joints += 1; }
            continue;
        }
        let (hs, fs, ts) = group;
        for &f in &fs { included_hardware[placed[f].instance] = true; }
        // The parts with holes here, and those with a nut trap.
        let mut hole_owners: Vec<usize> = hs.iter().map(|&h| holes[h].instance).chain(ts.iter().map(|&t| traps[t].instance)).collect();
        hole_owners.sort_unstable();
        hole_owners.dedup();
        if fs.is_empty() && (hole_owners.len() < 2 || hs.is_empty()) {
            stats.open_holes += hs.len();
            continue;
        }
        let id = joints.len();
        let segs: Vec<Seg> = hs.iter().map(|&h| holes[h].seg).chain(fs.iter().map(|&f| placed[f].seg)).chain(ts.iter().map(|&t| traps[t].seg)).collect();
        let mut marker = span_marker(&segs);
        let mut found: Vec<(Severity, String, Vec<usize>)> = Vec::new();

        // The joint's thread size: what its screws say, else its other hardware.
        let size_of = |screws: bool| {
            most_common(fs.iter().filter(|&&f| matches!(placed[f].f.kind, Kind::Screw | Kind::SetScrew) == screws).filter_map(|&f| placed[f].f.size))
        };
        let mut size = size_of(true).or_else(|| size_of(false)).and_then(metric::by_size);
        if let Some(m) = size {
            marker.r = m.d / 2.0;
        }

        // Does it pivot? A modelled shoulder screw says so. Otherwise two
        // parts meeting here and nowhere else, with one plain bore through
        // both, can only be meant to turn -- unless the screw goes into a
        // thread modelled as such (a servo's output), which it clamps onto
        // whatever turns inside. A nut trap clamps too. The hole of a part to buy
        // is not taken to come threaded unless its thread is modelled. A
        // screw into a blind hole may still be a hinge's axle: a printed
        // fork's far leg is often left blind for the screw to cut into.
        let stack: Vec<&Hole> = hs.iter().map(|&h| &holes[h]).collect();
        let blind = !stack.is_empty() && closed_ends(&lay_out(&stack, |_| Role::Clearance), stack[0].seg.d).iter().any(Option::is_some);
        let nests: Vec<&Trap> = ts.iter().map(|&t| &traps[t]).collect();
        let held = joint_parts(&hs, &ts);
        let lone = held.iter().enumerate().find_map(|(n, &a)| held[n + 1..].iter().find(|&&b| meetings.get(&(a, b)) == Some(&1)).map(|&b| (a, b)));
        let bores: Vec<f64> = fitting(&stack).iter().map(|h| 2.0 * h.seg.r).collect();
        let one_bore = bores.iter().copied().fold(0.0, f64::max) - bores.iter().copied().fold(f64::INFINITY, f64::min) <= SAME_BORE;
        let mut shoulder = fs.iter().find_map(|&f| shoulder_of(&placed[f]));
        // Holes spaced like a standoff column's get that column, and stand
        // apart rather than turn.
        let column = if fs.is_empty() { hs.iter().find_map(|&h| column_of[h]) } else { None };
        let pivot = column.is_none() && (shoulder.is_some() || (lone.is_some() && one_bore && nests.is_empty() && !stack.iter().any(|h| h.thread.is_some())));
        let between = hole_owners.iter().map(|&i| name_of(i)).collect::<Vec<_>>().join(" and ");

        // The connection, as the page names it: the parts with holes here.
        let connection = hole_owners.iter().map(usize::to_string).collect::<Vec<_>>().join(",");
        let mut alternatives: Vec<String> = Vec::new();
        let mut choice: Option<String> = None;
        let mut fixes_out: Vec<FixOut> = Vec::new();
        if let Some((c, by)) = column {
            let column = &columns[c];
            let m = column.size;
            size = Some(m);
            marker.r = m.d / 2.0;
            for &p in &column.posts {
                let mut ghost = post_ghost(&placed[p], m);
                ghost.at = add(ghost.at, by);
                proposals.push(Proposal { kind: Kind::Standoff, size: m.d, length: placed[p].f.length, shoulder: None, joint: id, ghost });
            }
            for (p, end) in &column.ends {
                let (items, notes) = open_end(&end.moved(by), m, &stack, name_of(placed[*p].instance), &|i| name_of(i).to_owned());
                for (kind, length, ghost) in items {
                    proposals.push(Proposal { kind, size: m.d, length, shoulder: None, joint: id, ghost });
                }
                found.extend(notes.into_iter().map(|(s, text, who)| (s, text, if who.is_empty() { hole_owners.clone() } else { who })));
            }
            let posts = column.posts.iter().map(|&p| name_of(placed[p].instance)).collect::<Vec<_>>();
            let what = if posts.iter().all(|&n| n == posts[0]) { format!("{} × {}", posts.len(), posts[0]) } else { posts.join(" and ") };
            found.push((Severity::Info, format!("{between} have holes here spaced like the ones {what} stand between elsewhere: the same standoffs, and what fastens their ends, are proposed."), hole_owners.clone()));
        } else if fs.is_empty() {
            // Every way the analysis sees to fill the joint, likeliest first;
            // the page offers them all, and the one chosen for the connection
            // (`Options::choices`) is the one proposed.
            let mut alts: Vec<Alt> = Vec::new();
            // A shoulder screw's nut needs room past both ends.
            let plan = if pivot && !blind { Some(propose_pivot(&stack, &known_shoulders)) } else { None };
            // Why a pivot is offered a plain screw, said after "taken to turn about this axis".
            let why = match &plan {
                Some(Err(NoPivot::TooLong { d, longest, stack })) => format!(", but no stocked Ø{} shoulder screw is long enough for the {} mm stack (they go to {} mm)", mm(*d), mm(*stack), mm(*longest)),
                Some(Err(NoPivot::Bore)) => format!(", but no standard shoulder screw fits the Ø{} holes", mm(bores.iter().copied().fold(f64::INFINITY, f64::min))),
                _ => String::new(),
            };
            if let Some(Ok(plan)) = plan {
                let m = plan.thread;
                let d = plan.size.d;
                let mut notes = Vec::new();
                let (a, b) = lone.expect("a pivot with nothing modelled in it has a lone pair");
                notes.push((Severity::Info, format!("{} and {} meet only here, so they are taken to turn about this axis: a Ø{} shoulder screw is proposed, which runs on its shoulder rather than clamping them. If they are meant to be fixed, they need a second fastener or a key.", name_of(a), name_of(b), mm(d)), vec![a, b]));
                if plan.bore - d < SHOULDER_SNUG {
                    // Something to change, not just to know: a warning.
                    notes.push((Severity::Warning, format!("The holes through {between} are drawn at the Ø{} shoulder's own size; open them up to Ø{} so it turns freely.", mm(plan.bore), mm(d + 0.2)), hole_owners.clone()));
                }
                let fixes = end_play_fixes(&plan.size, plan.length, plan.stack);
                if plan.backed_off {
                    let instead = if fixes.is_empty() { String::new() } else { format!(" To tighten it fully against the shoulder instead, {}.", fixes.join(", or ")) };
                    let ends = shoulder_ends(plan.stack - plan.length, &format!("the {} mm stack through {between}", mm(plan.stack)));
                    notes.push((Severity::Info, format!("The proposed {} mm shoulder {ends}, so its lock nut is not tightened down: run it on until the parts are snug, then back it off to leave about {}–{} mm of end play; its insert holds it there.{instead}", mm(plan.length), mm(END_PLAY), mm(MAX_END_PLAY)), hole_owners.clone()));
                } else if !right_end_play(plan.length - plan.stack) && !fixes.is_empty() {
                    notes.push((Severity::Info, format!("The proposed {} mm shoulder stands {} mm past the {} mm stack through {between}, which rattles: {}.", mm(plan.length), mm(plan.length - plan.stack), mm(plan.stack), fixes.join(", or ")), hole_owners.clone()));
                }
                let label = metric::label(m.d);
                if !plan.lock {
                    notes.push((Severity::Info, format!("The Ø{} shoulder screw's {} mm thread is too short for an {label} lock nut ({} mm) to grip: a plain {label} nut is proposed. Tighten it hard against the end of the shoulder, which takes the load and leaves the parts free, with a drop of threadlocker.", mm(d), mm(plan.size.thread_len), mm(metric::lock_nut_height(m))), hole_owners.clone()));
                }
                let nut = if plan.lock { "lock nut" } else { "nut" };
                alts.push(Alt { label: format!("Ø{} shoulder screw ({label}) + {nut}", mm(d)), size: m, shoulder: Some(d), items: plan.items, notes });
            }
            let (sizes, nominal) = propose_sizes(&stack, &nests);
            for &m in &sizes {
                let label = metric::label(m.d);
                let nut = if pivot { Nut::BackedOff } else { Nut::Plain };
                let Some((items, caveat, hold)) = propose_size(&stack, &nests, m, nominal, nut, false) else { continue };
                // What goes with this size however it is held.
                let mut common = Vec::new();
                if pivot {
                    let (a, b) = lone.expect("a pivot with nothing modelled in it has a lone pair");
                    common.push((Severity::Info, format!("{} and {} meet only here, so they are taken to turn about this axis{why}: a plain {label} screw and lock nut are proposed, long enough to leave {}–{} mm of end play. Back the nut off to leave that much, so it does not clamp them; its insert holds it there.", name_of(a), name_of(b), mm(END_PLAY), mm(MAX_END_PLAY)), vec![a, b]));
                }
                match caveat {
                    Some(Caveat::DrawnNominal(d)) => common.push((Severity::Info, format!("The holes through {between} are all drawn at a nominal Ø{}; open one up to Ø{} if it is meant to clear the proposed {label} screw.", mm(d), mm(m.clearance[1])), hole_owners.clone())),
                    Some(Caveat::Nominal) => common.push((Severity::Info, format!("Some holes through {between} are drawn at the {label} nominal diameter, which does not establish a thread. Verify clearance and the proposed {label} nut."), hole_owners.clone())),
                    _ => {}
                }
                let alt = |label: String, items: Vec<(Kind, Option<f64>, Ghost)>, notes: Vec<(Severity, String, Vec<usize>)>| Alt {
                    label,
                    size: m,
                    shoulder: None,
                    items,
                    notes: common.iter().cloned().chain(notes).collect(),
                };
                let nut_label = if nut == Nut::BackedOff { "lock nut" } else { "nut" };
                match (hold, caveat) {
                    (Hold::Thread, Some(Caveat::Tap { instance, diameter, modelled })) => {
                        // Checked as a modelled screw would be: a shallow
                        // thread takes a shorter screw, and says so.
                        let mut items = items;
                        let mut fit = Vec::new();
                        if let Some(screw) = items.iter_mut().find(|i| i.0 == Kind::Screw) {
                            let (len, notes) = fit_proposed(&screw.2, m, instance);
                            screw.1 = Some(len);
                            screw.2.length = len;
                            fit = notes;
                        }
                        let key = (model.instances[instance].product, (diameter * 100.0).round() as i64);
                        let known = owners[instance].is_some() && self_tapped.contains(&key);
                        // A thread-sized hole in a part of one's own is most
                        // likely printed, and plastic takes a self-tapping
                        // screw rather than a tap. One in a part to buy is no more
                        // certain to be threaded unless its thread is
                        // modelled: whoever buys it has to check.
                        let buy = owners[instance].is_some();
                        let printed = !modelled && !buy && !named_metal(&model.products[model.instances[instance].product].name);
                        let tapped_notes = if modelled {
                            vec![]
                        } else if buy {
                            vec![(Severity::Info, format!("The {label} screw proposed for the holes through {between} threads into the Ø{} hole in {}, whose thread is not modelled. Check that it comes tapped {label}.", mm(diameter), name_of(instance)), vec![instance])]
                        } else {
                            vec![(Severity::Info, format!("The {label} screw proposed for the holes through {between} needs the thread-sized hole in {} tapped. Verify threading and material.", name_of(instance)), vec![instance])]
                        };
                        let tapped = alt(format!("{label} screw into thread"), items.clone(), fit.iter().cloned().chain(tapped_notes).collect());
                        let self_items = items.into_iter().map(|(kind, length, ghost)| (kind, length, if kind == Kind::Screw { Ghost { style: Some("self-tapping"), ..ghost } } else { ghost })).collect();
                        let self_notes = if printed { vec![(Severity::Info, format!("The {label} screw proposed for the holes through {between} is a self-tapping one: {} is taken to be printed, and the screw cuts its own thread in its Ø{} hole. If {0} is metal, tap the hole and use an {label} machine screw instead.", name_of(instance), mm(diameter)), vec![instance])] } else { vec![] };
                        let self_tapping = alt(format!("{label} self-tapping screw"), self_items, fit.into_iter().chain(self_notes).collect());
                        if known || printed {
                            alts.extend([self_tapping, tapped]);
                        } else if modelled {
                            // The thread is there: nothing to cut.
                            alts.push(tapped);
                        } else {
                            alts.extend([tapped, self_tapping]);
                        }
                    }
                    (Hold::Insert, _) => {
                        alts.push(alt(format!("{label} screw + heat-set insert"), items, vec![]));
                        if let Some((items, _, Hold::Nut)) = propose_size(&stack, &nests, m, nominal, nut, true) {
                            let wide = stack.iter().filter(|h| h.role(m) == Role::Insert).map(|h| (h.instance, 2.0 * h.seg.r)).next();
                            let notes = wide.map(|(instance, d)| (Severity::Info, format!("The Ø{} hole in {} is sized for a heat-set insert, wider than the Ø{} clearance for the {label} screw passing through it: a washer spreads the load there.", mm(d), name_of(instance), mm(m.clearance[1])), vec![instance]));
                            alts.push(alt(format!("{label} screw + {nut_label}"), items, notes.into_iter().collect()));
                        }
                    }
                    (Hold::Trap, _) => alts.push(alt(format!("{label} screw + nut in trap"), items, vec![])),
                    _ => {
                        alts.push(alt(format!("{label} screw + {nut_label}"), items, vec![]));
                        if nut == Nut::Plain {
                            if let Some((items, _, Hold::Nut)) = propose_size(&stack, &nests, m, nominal, Nut::Lock, false) {
                                alts.push(alt(format!("{label} screw + lock nut"), items, vec![]));
                            }
                        }
                    }
                }
            }
            let chosen = options.choices.get(&connection).and_then(|picks| picks.iter().find_map(|c| alts.iter().position(|a| &a.label == c))).unwrap_or(0);
            alternatives = alts.iter().map(|a| a.label.clone()).collect();
            match alts.into_iter().nth(chosen) {
                Some(alt) => {
                    choice = Some(alt.label);
                    size = Some(alt.size);
                    shoulder = alt.shoulder;
                    marker.r = alt.shoulder.unwrap_or(alt.size.d) / 2.0;
                    found.extend(alt.notes);
                    for (kind, length, ghost) in alt.items {
                        let shoulder = alt.shoulder.filter(|_| kind == Kind::Screw);
                        proposals.push(Proposal { kind, size: alt.size.d, length, shoulder, joint: id, ghost });
                    }
                }
                None => {
                    let sizes = hs.iter().map(|&h| format!("Ø{}", mm(holes[h].seg.r * 2.0))).collect::<Vec<_>>().join(", ");
                    let narrowest = hs.iter().map(|&h| holes[h].seg.r * 2.0).fold(f64::INFINITY, f64::min);
                    let what = if narrowest < 2.0 { "a small self-tapping screw or a pin" } else { "a pin, a shaft or a bearing" };
                    found.push((Severity::Info, format!("No metric screw fits the holes ({sizes}) through {between}: they may be for {what}."), hole_owners.clone()));
                }
            }
        }

        // Each nut trap against the nut of the joint's size, modelled or not.
        if let Some(m) = size {
            for t in &nests {
                if let Some((severity, text)) = trap_fit(t.across, m, name_of(t.instance)) {
                    found.push((severity, text, vec![t.instance]));
                }
            }
        }

        // Holes that should be coaxial but are drawn apart.
        let mut worst: Option<(f64, usize, usize)> = None;
        for (n, &i) in hs.iter().enumerate() {
            for &j in &hs[n + 1..] {
                if holes[i].instance == holes[j].instance {
                    continue;
                }
                if let Some((lateral, gap)) = holes[i].seg.relate(&holes[j].seg) {
                    if gap <= CONTACT_GAP && lateral > 0.05 && worst.is_none_or(|w| lateral > w.0) {
                        worst = Some((lateral, i, j));
                    }
                }
            }
        }
        if let Some((offset, i, j)) = worst {
            let (a, b) = (&holes[i], &holes[j]);
            let who = vec![a.instance, b.instance];
            let head = format!("Holes in {} and {} are {} mm out of line", name_of(a.instance), name_of(b.instance), mm(offset));
            match size {
                Some(m) => {
                    // A shoulder screw has to pass on its shoulder.
                    let (pin, what) = match shoulder {
                        Some(s) => (s, format!("a Ø{} shoulder", mm(s))),
                        None => (m.d, format!("an {} screw", metric::label(m.d))),
                    };
                    let slack = (a.seg.r - pin / 2.0).max(0.0) + (b.seg.r - pin / 2.0).max(0.0);
                    if offset > slack + 0.02 {
                        found.push((Severity::Error, format!("{head}; {what} has only {} mm of play there and cannot pass.", mm(slack)), who));
                    } else {
                        found.push((Severity::Warning, format!("{head}, within the clearance of {what}."), who));
                    }
                }
                None => found.push((Severity::Warning, format!("{head}."), who)),
            }
        }

        // Each screw against what it passes through and what holds it.
        for &f in &fs {
            let p = &placed[f];
            let screw = name_of(p.instance);
            if p.f.size.is_none() {
                found.push((Severity::Info, format!("Fit of {screw} is unverified: its metric size could not be determined."), vec![p.instance]));
                continue;
            }
            let Some(m) = p.f.size.and_then(metric::by_size) else { continue };
            let label = metric::label(m.d);
            if !matches!(p.f.kind, Kind::Screw | Kind::SetScrew) {
                let bore = p.seg.r * 2.0;
                let too_small = if p.f.kind.holds_thread() { m.role(bore) == Role::TooSmall } else { bore < m.d - 0.05 };
                if threaded_spacer[f] {
                    found.push((Severity::Info, format!("{screw} is drawn with a plain Ø{} bore, but a screw stops inside it, which only a thread could hold: it is taken to be a female-female {label} standoff.", mm(bore)), vec![p.instance]));
                } else if too_small {
                    found.push((Severity::Error, format!("{screw} is labelled {label}, but its measured Ø{} bore is too small for that size.", mm(bore)), vec![p.instance]));
                } else if p.f.kind.holds_thread() && matches!(m.role(bore), Role::Clearance | Role::Insert | Role::Oversize) {
                    found.push((Severity::Warning, format!("{screw} is labelled {label}, but its measured Ø{} bore is wider than a {label} thread; verify the hardware specification.", mm(bore)), vec![p.instance]));
                }
                // A standoff is checked end by end: each wants a screw, a nut,
                // or another standoff. What has nothing gets what it needs.
                let ends: Vec<usize> = (0..2).filter(|&e| p.ends[e].is_some()).collect();
                for &e in &ends {
                    if end_is_mated(f, e, &placed, &into, &stud_into) {
                        continue;
                    }
                    let mut end = p.ends[e].unwrap();
                    // A thread right through is shared with whatever screws
                    // into the other end: a screw from this one stops short
                    // of that one's tip.
                    if let fasten::End::Socket(depth) = end.what {
                        let taken = (0..placed.len())
                            .flat_map(|q| into[q].iter().filter(|&&(t, _)| t == f).map(move |&(_, overlap)| (q, overlap)))
                            .filter(|&(q, _)| side(p, &placed[q].seg) != e)
                            .map(|(_, overlap)| overlap)
                            .fold(0.0, f64::max);
                        if taken > 0.0 {
                            end.what = fasten::End::Socket(depth.min(p.socket.len - taken - TIP_GAP));
                        }
                    }
                    let (items, notes) = open_end(&end, m, &stack, screw, &|i| name_of(i).to_owned());
                    for (kind, length, ghost) in items {
                        proposals.push(Proposal { kind, size: m.d, length, shoulder: None, joint: id, ghost });
                    }
                    found.extend(notes.into_iter().map(|(s, text, who)| (s, text, [p.instance].into_iter().chain(who).collect())));
                }
                let threaded = fs.iter().any(|&q| into[q].iter().any(|&(other, _)| other == f) || stud_into[q].iter().any(|&(_, other, _)| other == f));
                if ends.is_empty() && !threaded {
                    found.push((Severity::Info, format!("Fit of {screw} is unverified: no mating screw overlap was detected."), vec![p.instance]));
                }
                continue;
            }
            // A name is a specification to check against the actual shape,
            // not evidence that the model has the right hardware.
            let product_name = &model.products[model.instances[p.instance].product].name;
            // (Said only while it is what to buy.)
            let mut named: Vec<Found> = Vec::new();
            if fasten::parse_name(product_name).size.is_some() && !product_name.to_lowercase().contains("shoulder") {
                let measured = 2.0 * p.seg.r;
                if measured < m.d - 0.35 || measured > m.d + 0.1 {
                    named.push((Severity::Warning, format!("{screw} is named {label}, but its measured shaft is Ø{}; verify the hardware size.", mm(measured)), vec![p.instance]));
                }
                if let Some(length) = p.f.length {
                    if (length - p.seg.len).abs() > 0.5 {
                        named.push((Severity::Warning, format!("{screw} is named {} mm long, but its measured shaft is {} mm; verify the screw length.", mm(length), mm(p.seg.len)), vec![p.instance]));
                    }
                }
            }
            let into_f: Vec<(&Placed, &str, f64)> = into[f].iter().map(|&(q, overlap)| (&placed[q], name_of(placed[q].instance), overlap)).collect();
            let (notes, items, broken) = check_screw(p, screw, &through[f], &into_f, &trapped[f]);
            let fixes = if notes.iter().any(|n| n.0 >= Severity::Warning) { screw_fixes(p, &through[f], &into_f, (&notes, broken)) } else { Vec::new() };
            let alternatives: Vec<String> = std::iter::once(AS_MODELLED.to_owned()).chain(fixes.iter().map(|x| x.label.clone())).collect();
            let chosen = options.choices.get(&connection).and_then(|picks| picks.iter().find_map(|c| alternatives.iter().position(|a| a == c))).unwrap_or(0);
            let offered = !fixes.is_empty();
            let mut brought = Vec::new();
            match fixes.into_iter().nth(chosen.wrapping_sub(1)) {
                Some(fix) => {
                    found.extend(fix.notes);
                    for r in fix.replaces {
                        replaced[r] = true;
                    }
                    for (kind, length, shoulder, ghost) in fix.items {
                        brought.push(ghost.clone());
                        proposals.push(Proposal { kind, size: m.d, length, shoulder, joint: id, ghost });
                    }
                }
                None => {
                    found.extend(named);
                    found.extend(notes);
                    for (kind, length, ghost) in items {
                        proposals.push(Proposal { kind, size: m.d, length, shoulder: None, joint: id, ghost });
                    }
                }
            }
            if offered {
                fixes_out.push(FixOut { instance: p.instance, choice: Some(alternatives[chosen].clone()), alternatives, hardware: brought });
            }
        }

        // A plain screw the parts can turn about: it either clamps them, or
        // is left loose and works its way out.
        if let (true, None, Some((a, b))) = (pivot, shoulder, lone) {
            if let Some(&f) = fs.iter().find(|&&f| placed[f].f.kind == Kind::Screw) {
                let p = &placed[f];
                let instead = match p.f.size.and_then(metric::by_size).and_then(|m| metric::SHOULDERS.iter().find(|s| (s.thread - m.d).abs() < 1e-6)) {
                    Some(s) => format!("a Ø{} shoulder screw with an {} thread", mm(s.d), metric::label(s.thread)),
                    None => "a shoulder screw".into(),
                };
                found.push((Severity::Info, format!("{} and {} meet only at {}, so they can turn about it. If that is meant, {instead} runs on a smooth shoulder instead of the thread, and the nut on it bears on the end of the shoulder, not on them.", name_of(a), name_of(b), name_of(p.instance)), vec![p.instance, a, b]));
            }
        }

        // Proposed hardware is listed in the BOM rather than as a note, but a
        // joint with nothing modelled in it has not been checked.
        let floor = if fs.is_empty() || proposals.iter().any(|p| p.joint == id) { Severity::Info } else { Severity::Ok };
        let status = found.iter().map(|f| f.0).max().unwrap_or(Severity::Ok).max(floor);
        for (severity, message, who) in found {
            push_issue(&mut issues, Issue { severity, message, joints: vec![id], instances: who, markers: vec![marker.clone()] });
        }
        joints.push(Joint {
            id,
            size: size.map(|m| metric::label(m.d)),
            status,
            motion: if pivot { Motion::Pivot } else { Motion::Fixed },
            holes: hs
                .iter()
                .map(|&h| {
                    let d = holes[h].seg.r * 2.0;
                    let on_shoulder = shoulder.is_some_and(|s| d >= s - 0.02 && d < 1.6 * s);
                    HoleOut {
                        instance: holes[h].instance,
                        diameter: round(d),
                        depth: round(holes[h].seg.len),
                        role: size.map_or("", |m| match holes[h].role(m) {
                            _ if on_shoulder => "shoulder",
                            Role::TooSmall => "too small",
                            Role::Thread if holes[h].thread.is_some() => "thread (modelled)",
                            Role::Thread => "thread-sized (unverified)",
                            Role::Nominal => "nominal (thread unknown)",
                            Role::Clearance => "clearance",
                            Role::Insert => "insert",
                            Role::Oversize => "oversize",
                        }),
                    }
                })
                .chain(nests.iter().map(|t| HoleOut {
                    instance: t.instance,
                    diameter: round(t.across),
                    depth: round(t.seg.len - t.floor),
                    role: "nut trap",
                }))
                .collect(),
            fasteners: fs.iter().map(|&f| placed[f].instance).collect(),
            marker,
            hardware: proposals.iter().filter(|p| p.joint == id).map(|p| p.ghost.clone()).collect(),
            connection,
            alternatives,
            choice,
            fixes: fixes_out,
        });
    }
    // ---- bill of materials --------------------------------------------------
    let mut lines: BTreeMap<(Kind, i64, i64, String, bool), BomLine> = BTreeMap::new();
    let key = |kind: Kind, size: Option<f64>, length: Option<f64>, tail: String, proposed: bool| {
        (kind, (size.unwrap_or(0.0) * 100.0) as i64, (length.unwrap_or(0.0) * 100.0) as i64, tail, proposed)
    };
    // A named fastener without usable geometry still belongs in an external
    // BOM, but must never silently look checked.
    for (id, inst) in model.instances.iter().enumerate() {
        if let Some(f) = &kinds[inst.product] {
            if f.axis.is_none() && (owners[id].is_none() || options.include_buy_internals) {
                included_hardware[id] = true;
                let marker = Marker { a: instances[id].min, b: instances[id].max, r: 1.0 };
                let joint = joints.len();
                push_issue(&mut issues, Issue { severity: Severity::Info, message: format!("Fit of {} is unverified: no usable fastener axis was detected.", name_of(id)), joints: vec![joint], instances: vec![id], markers: vec![marker.clone()] });
                joints.push(Joint { id: joint, size: f.size.map(metric::label), status: Severity::Info, motion: Motion::Fixed, holes: vec![], fasteners: vec![id], marker, hardware: vec![], connection: String::new(), alternatives: vec![], choice: None, fixes: vec![] });
            }
        }
    }
    issues.sort_by(|a, b| b.severity.cmp(&a.severity).then(a.joints[0].cmp(&b.joints[0])));
    let joint_of: BTreeMap<usize, usize> = joints.iter().flat_map(|j| j.fasteners.iter().map(|&i| (i, j.id))).collect();
    for (id, inst) in model.instances.iter().enumerate() {
        let Some(f) = hardware_of[id] else { continue };
        if !included_hardware[id] { stats.excluded_internal_fasteners += 1; continue; }
        if replaced[id] {
            instances[id].replaced = true;
            continue;
        }
        let product = &model.products[inst.product].name;
        // Without a size there is nothing to merge on but the name itself.
        let tail = match f.size {
            Some(_) => format!("{}|{}|{:?}", f.style.unwrap_or(""), f.standard.as_deref().unwrap_or(""), f.shoulder),
            None => product.clone(),
        };
        let line = lines.entry(key(f.kind, f.size, f.length, tail, false)).or_insert_with(|| BomLine {
            kind: f.kind,
            description: describe(f.kind, f.size, f.length, f.style, f.shoulder).unwrap_or_else(|| product.clone()),
            size: f.size.map(metric::label),
            length: f.length,
            standard: f.standard.clone(),
            qty: 0,
            source: match f.source {
                Source::Name => "name",
                Source::Shape => "shape",
            },
            names: Vec::new(),
            instances: Vec::new(),
            hardware: Vec::new(),
            joints: Vec::new(),
        });
        line.qty += 1;
        line.instances.push(id);
        if !line.names.contains(product) {
            line.names.push(product.clone());
        }
        if let Some(&joint) = joint_of.get(&id) {
            line.joints.push(joint);
        }
    }
    for p in proposals {
        let line = lines.entry(key(p.kind, Some(p.size), p.length, format!("{}|{:?}", p.ghost.style.unwrap_or(""), p.shoulder), true)).or_insert_with(|| BomLine {
            kind: p.kind,
            description: describe(p.kind, Some(p.size), p.length, p.ghost.style, p.shoulder).unwrap_or_default(),
            size: Some(metric::label(p.size)),
            length: p.length,
            standard: None,
            qty: 0,
            source: "proposed",
            names: Vec::new(),
            instances: Vec::new(),
            hardware: Vec::new(),
            joints: Vec::new(),
        });
        line.qty += 1;
        line.hardware.push(p.ghost);
        line.joints.push(p.joint);
    }

    // An assembly to buy is one line, however many bodies it was exported as:
    // you buy it whole. Its copies, by name, share the line; its size is
    // the first copy's, as it stands in the world. A body to buy by itself
    // shares its line with its copies by product instead: two bodies called
    // `Top`, of two breadboards of different sizes, are two things to buy.
    let mut to_buy: BTreeMap<(String, Option<usize>), (Vec<usize>, PartLine)> = BTreeMap::new();
    for (id, owner) in owners.iter().enumerate() {
        let Some(a) = *owner else { continue };
        let name = scope::without_copy_count(assemblies[a].path.last().map_or("", String::as_str)).to_owned();
        let body = (instances[id].key.as_deref() == Some(assemblies[a].key.as_str())).then_some(model.instances[id].product);
        let (copies, line) = to_buy.entry((name.clone(), body)).or_insert_with(|| (Vec::new(), PartLine { name, qty: 0, size: [0.0; 3], instances: Vec::new(), buy: true, wire: None }));
        if !copies.contains(&a) {
            copies.push(a);
            line.qty += 1;
        }
        line.instances.push(id);
    }
    let mut lines_to_buy: Vec<PartLine> = Vec::new();
    for (copies, mut line) in to_buy.into_values() {
        let mut bbox = Aabb::EMPTY;
        for &id in line.instances.iter().filter(|&&id| owners[id] == Some(copies[0])) {
            bbox.grow(instances[id].min);
            bbox.grow(instances[id].max);
        }
        // A body to buy by itself has a box of its own, which turning it does not swell.
        if let [id] = assemblies[copies[0]].instances[..] {
            bbox = model.products[model.instances[id].product].geom.bbox;
        }
        line.size = bbox.size().map(round);
        line.size.sort_by(|a, b| b.total_cmp(a));
        lines_to_buy.push(line);
    }
    // Wire you buy by the reel, whatever each piece was named: one line a
    // diameter, after the assemblies.
    let mut wires: BTreeMap<i64, PartLine> = BTreeMap::new();
    let mut parts: BTreeMap<usize, PartLine> = BTreeMap::new();
    for (id, inst) in model.instances.iter().enumerate() {
        if kinds[inst.product].is_some() || owners[id].is_some() {
            continue;
        }
        let product = &model.products[inst.product];
        let line = match product.geom.wire.map(round) {
            Some(d) => wires.entry((d * 100.0).round() as i64).or_insert_with(|| {
                PartLine { name: "Wire".into(), qty: 0, size: [0.0; 3], instances: Vec::new(), buy: true, wire: Some(d) }
            }),
            None => parts.entry(inst.product).or_insert_with(|| {
                let mut size = product.geom.bbox.size().map(round);
                size.sort_by(|a, b| b.total_cmp(a));
                PartLine { name: product.name.clone(), qty: 0, size, instances: Vec::new(), buy: false, wire: None }
            }),
        };
        line.qty += 1;
        line.instances.push(id);
    }
    let parts: Vec<PartLine> = lines_to_buy.into_iter().chain(wires.into_values()).chain(parts.into_values()).collect();

    stats.parts = instances.iter().filter(|i| !i.fastener).count();
    stats.fasteners = instances.len() - stats.parts;
    stats.joints = joints.len();
    Report { instances, bom: lines.into_values().collect(), parts, joints, issues, stats, assemblies }
}

/// A part whose name says it is metal. STEP carries no material, so any other
/// part of the designer's own is taken to be printed.
fn named_metal(name: &str) -> bool {
    let lower = name.to_lowercase();
    ["metal", "steel", "alumin", "brass", "copper", "titanium"].iter().any(|w| lower.contains(w))
}

/// What the designer must check about proposed hardware that its BOM line does
/// not say.
enum Caveat {
    /// The screw threads into this instance's thread-sized hole, of this
    /// diameter. Unless its thread is `modelled`, someone has to tap it, or
    /// check that it comes tapped -- in a part to buy too.
    Tap { instance: usize, diameter: f64, modelled: bool },
    /// Every hole is drawn at this nominal diameter, so none clears the screw.
    DrawnNominal(f64),
    /// Some holes are drawn at the nominal diameter; the nut's fit is unsure.
    Nominal,
}

/// Whether hardware of size `m` would fit holes in at least two of the parts
/// in `stack` -- passing through or threading into them -- and so could hold
/// those parts together. An oversized hole is only room around it. A part
/// with a nut trap on the axis (`trapping`) is held by the nut in it.
fn holds_together(stack: &[&Hole], trapping: &[usize], m: &Metric) -> bool {
    let mut parts: Vec<usize> = stack.iter().filter(|h| !matches!(h.role(m), Role::Oversize | Role::TooSmall)).map(|h| h.instance).collect();
    parts.extend(trapping);
    parts.sort_unstable();
    parts.dedup();
    parts.len() >= 2
}

/// How a proposed screw through a stack is held at its far end.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Nut {
    Plain,
    /// A lock nut tightened down.
    Lock,
    /// A lock nut on a pivot, backed off to leave the parts end play (see
    /// `END_PLAY`); the screw is long enough for its insert still to grip.
    BackedOff,
}

/// What a proposed screw is held by.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Hold {
    /// A nut in a nut trap.
    Trap,
    /// A thread-sized hole at one end of the stack.
    Thread,
    /// A heat-set insert in the hole at one end.
    Insert,
    /// A nut on the far side.
    Nut,
}

/// Hardware for a stack of mating holes with nothing in it: the size, what to
/// buy, and anything to check that the parts alone do not say. With `lock`,
/// a screw through is held by a lock nut backed off for a pivot. A nut trap
/// on the axis (`traps`) takes the nut. The first size that can be held, as
/// the first of a joint's alternatives is.
#[cfg(test)]
fn propose(stack: &[&Hole], traps: &[&Trap], lock: bool) -> Option<(&'static Metric, Vec<(Kind, Option<f64>, Ghost)>, Option<Caveat>)> {
    let (sizes, nominal) = propose_sizes(stack, traps);
    sizes.into_iter().find_map(|m| {
        let (items, caveat, _) = propose_size(stack, traps, m, nominal, if lock { Nut::BackedOff } else { Nut::Plain }, false)?;
        Some((m, items, caveat))
    })
}

/// The sizes of hardware that could fill an empty stack of holes, the likeliest
/// first, and whether every hole is drawn at the one nominal size (then that
/// size is the only one).
fn propose_sizes(stack: &[&Hole], traps: &[&Trap]) -> (Vec<&'static Metric>, bool) {
    let diameters: Vec<f64> = stack.iter().map(|h| h.seg.r * 2.0).collect();
    let (dmin, dmax) = (diameters.iter().copied().fold(f64::INFINITY, f64::min), diameters.iter().copied().fold(0.0, f64::max));

    // Every hole drawn at exactly a nominal size: the designer wrote "M3" as
    // "3.0" everywhere, and which hole is meant to be threaded is not on record.
    if let Some(m) = metric::SIZES.iter().find(|m| (m.d - dmin).abs() <= 0.05 && (m.d - dmax).abs() <= 0.05) {
        return (vec![m], true);
    }

    // Otherwise a size has to pass freely through at least one of the holes,
    // and the likeliest is the one that makes sense of the most of them. A
    // thread modelled as such settles it before any clearance does: Ø3.1
    // over a horn's modelled M3 thread is an M3 into the horn, not an M2.5
    // with a nut behind it. Next to such a thread a hole drawn at the
    // nominal size is the one the screw passes through. A thread-sized hole
    // with no thread modelled settles nothing, in a part to buy or not --
    // unless it is blind at the end of the stack: nothing goes on past it to
    // a nut, so it holds the screw, tapped or self-tapping, or nothing does.
    // A servo case's Ø1.6 under a Ø2.1 takes an M2, not an M1.6 whose head
    // or nut would have to sit inside the servo. A hole with another part
    // right past its end is closed the same way (`room`): Ø3.1 over a horn's
    // plain Ø2.5, with the servo's case behind the horn, is again an M3 into
    // the horn. A blind hole drawn at a
    // size's nominal diameter holds that size the same way, but only where
    // no size finds it thread-sized: Ø1.6 is the M2 tap drill before it is
    // M1.6 drawn at nominal, as `metric::from_thread_bore` reads it.
    // The holes decide which sizes are possible; among those, one whose nut
    // fits the nut trap is preferred. A trap that fits none of them is a
    // finding about the trap, not a reason to pick a screw the holes refuse.
    let blind = |m: &Metric| blind_anchor(stack, m);
    let modelled = |m: &Metric| stack.iter().any(|h| h.thread.is_some() && h.role(m) == Role::Thread);
    let trapping: Vec<usize> = traps.iter().map(|t| t.instance).collect();
    let nests = |m: &Metric| traps.iter().all(|t| trap_fit(t.across, m, "").is_none());
    let fits = |m: &Metric, anchored: bool| {
        let roles: Vec<Role> = stack.iter().map(|h| h.role(m)).collect();
        (roles.contains(&Role::Clearance) || (anchored && roles.contains(&Role::Nominal)))
            && !roles.contains(&Role::TooSmall)
            && diameters.iter().zip(&roles).all(|(&d, &r)| r != Role::Oversize || d >= 1.6 * m.d)
            && holds_together(stack, &trapping, m)
    };
    // Where a blind hole holds one of the sizes that fit, it is that one.
    let surest = metric::SIZES.iter().filter(|m| fits(m, modelled(m) || blind(m) > 0)).map(blind).max().unwrap_or(0);
    let anchored = |m: &Metric| modelled(m) || (blind(m) > 0 && blind(m) == surest);
    let mut sizes: Vec<&'static Metric> = metric::SIZES.iter().filter(|m| fits(m, anchored(m)) && blind(m) == surest).collect();
    let error = |m: &Metric| diameters.iter().filter(|&&d| m.role(d) == Role::Clearance).map(|&d| m.clearance_error(d)).fold(0.0, f64::max);
    // Stable: of two equally likely sizes, the table's order decides.
    sizes.sort_by(|a, b| (!anchored(a)).cmp(&!anchored(b)).then((!nests(a)).cmp(&!nests(b))).then(error(a).total_cmp(&error(b))));
    (sizes, false)
}

/// Hardware of size `m` (one of `propose_sizes`) for an empty stack of holes:
/// what to buy, where it goes, anything to check that the parts alone do not
/// say, and what holds the screw. A nut trap on the axis takes the nut; else
/// a thread-sized hole or insert-sized hole at one end holds it; else `nut`
/// on the far side. With `through`, an insert-sized hole is passed through
/// and a nut used instead.
fn propose_size(stack: &[&Hole], traps: &[&Trap], m: &'static Metric, nominal: bool, nut: Nut, through: bool) -> Option<(Vec<(Kind, Option<f64>, Ghost)>, Option<Caveat>, Hold)> {
    let diameters: Vec<f64> = stack.iter().map(|h| h.seg.r * 2.0).collect();
    let dmin = diameters.iter().copied().fold(f64::INFINITY, f64::min);
    let lock = nut != Nut::Plain;

    // Lay the working holes out along the axis.
    let reference = stack[0].seg;
    let mut spans = lay_out(stack, |h| if nominal && h.thread.is_none() { Role::Clearance } else { h.role(m) });
    let (lo, hi) = (spans.first()?.0, spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max));
    // Whether the low and the high end are blind: nothing goes in or out
    // there. A blind hole drawn at the nominal size can only be the thread.
    let closed = closed_ends(&spans, reference.d);
    for &i in closed.iter().flatten() {
        if spans[i].3.role(m) == Role::Nominal {
            spans[i].2 = Role::Thread;
        }
    }
    let shut = closed.map(|c| c.is_some());
    let total = hi - lo;
    let along = |p: V3| dot(sub(p, reference.a), reference.d);
    let at = |t: f64| add(reference.a, mul(reference.d, t));
    let nut_height = if lock { metric::lock_nut_height(m) } else { m.nut_height };
    let caveat = || {
        if nominal {
            Some(Caveat::DrawnNominal(dmin))
        } else if diameters.iter().any(|&d| m.role(d) == Role::Nominal) {
            Some(Caveat::Nominal)
        } else {
            None
        }
    };

    // A nut trap with every hole on the side of its floor: the screw comes in
    // from the far end, through them and the floor, into a nut on the floor
    // -- if the far end is not blind.
    let beyond = |t: &Trap, s: f64| dot(t.seg.d, reference.d) * (s - along(t.floor()));
    let far_open = |t: &Trap| !shut[usize::from(dot(t.seg.d, reference.d) < 0.0)];
    if let Some(t) = traps.iter().find(|t| far_open(t) && spans.iter().all(|s| beyond(t, s.0) <= 0.2 && beyond(t, s.1) <= 0.2)) {
        let way = dot(t.seg.d, reference.d).signum();
        let floor = along(t.floor());
        // The far end of the holes, or of the part under the floor.
        let head = if way > 0.0 { lo.min(along(t.seg.a)) } else { hi.max(along(t.seg.a)) };
        let dir = mul(reference.d, way);
        let length = metric::shortest_at_least((floor - head).abs() + nut_height);
        let screw = Ghost::new(Kind::Screw, m, at(head), dir, length);
        let nut = Ghost { style: lock.then_some("lock"), ..Ghost::new(Kind::Nut, m, t.floor(), dir, nut_height) };
        return Some((vec![(Kind::Screw, Some(length), screw), (Kind::Nut, None, nut)], caveat(), Hold::Trap));
    }

    let anchored = |s: &Span| s.2 == Role::Thread || (s.2 == Role::Insert && !through);
    // The screw goes in at the far end from a threaded hole or insert, which
    // must not be blind.
    let (first, last) = (spans[0], spans[spans.len() - 1]);
    let anchor = match (anchored(&first) && !shut[1], anchored(&last) && !shut[0]) {
        (_, true) => Some(last),
        (true, false) => Some(first),
        // A nut past a blind end, or a head: neither has room.
        _ if shut.contains(&true) => return None,
        _ => None,
    };
    let (up, down) = (reference.d, mul(reference.d, -1.0));
    Some(match anchor {
        Some((s0, s1, role, hole)) => {
            let depth = s1 - s0;
            let free = total - depth;
            let length = metric::longest_at_most(free + depth).filter(|&l| l >= free + 0.8 * m.d.min(depth)).unwrap_or_else(|| metric::shortest_at_least(free + m.d));
            // In at the end that is not blind; with both open, away from the anchor.
            let from_lo = !shut[0] && (shut[1] || s1 >= hi);
            let (head, entry, dir) = if from_lo { (lo, s0, up) } else { (hi, s1, down) };
            let screw = (Kind::Screw, Some(length), Ghost::new(Kind::Screw, m, at(head), dir, length));
            if role == Role::Insert {
                let insert = Ghost::new(Kind::Insert, m, at(entry), dir, insert_length(m, depth));
                (vec![screw, (Kind::Insert, None, insert)], None, Hold::Insert)
            } else {
                let tap = Caveat::Tap { instance: hole.instance, diameter: hole.seg.r * 2.0, modelled: hole.thread.is_some() };
                (vec![screw], Some(tap), Hold::Thread)
            }
        }
        None => {
            // A lock nut on a pivot is backed off to leave the parts end play
            // (see `END_PLAY`), and its insert still has to be on the thread.
            let (play, slack) = if nut == Nut::BackedOff { (END_PLAY, MAX_END_PLAY) } else { (0.0, 0.0) };
            let length = metric::shortest_at_least(total + slack + nut_height + 2.0 * m.pitch);
            // Either end would do: put the head on top (CAD is Z-up), so the
            // drawing does not depend on which way a hole's axis happens to run.
            let (head, tail, dir) = if reference.d[2] > 1e-9 { (hi, lo, down) } else { (lo, hi, up) };
            let screw = Ghost::new(Kind::Screw, m, at(head), dir, length);
            let nut = Ghost { style: lock.then_some("lock"), ..Ghost::new(Kind::Nut, m, add(at(tail), mul(dir, play)), dir, nut_height) };
            (vec![(Kind::Screw, Some(length), screw), (Kind::Nut, None, nut)], caveat(), Hold::Nut)
        }
    })
}

/// One way to fill an empty joint, as offered to the user.
struct Alt {
    /// What it is, without lengths, so the same choice reads the same across
    /// a connection's joints: "M3 screw + lock nut". Also its key.
    label: String,
    size: &'static Metric,
    /// A shoulder screw's shoulder diameter.
    shoulder: Option<f64>,
    items: Vec<(Kind, Option<f64>, Ghost)>,
    /// Findings that come with choosing it.
    notes: Vec<(Severity, String, Vec<usize>)>,
}

/// A shoulder screw and lock nut for a stack of holes meant to turn about
/// their axis.
struct PivotPlan {
    size: metric::Shoulder,
    thread: &'static Metric,
    /// The shoulder's length, a stock one.
    length: f64,
    /// The narrowest hole the shoulder turns in.
    bore: f64,
    /// The length of the stack the shoulder spans.
    stack: f64,
    /// Whether the nut is a lock nut: the thread may be too short for one.
    lock: bool,
    /// The shoulder does not clear the stack, so the lock nut is backed off
    /// rather than tightened against it (`backs_off`).
    backed_off: bool,
    items: Vec<(Kind, Option<f64>, Ghost)>,
}

/// Why a pivot gets no shoulder screw.
enum NoPivot {
    /// No standard shoulder turns in its holes.
    Bore,
    /// One does, but none stocked spans the stack.
    TooLong { d: f64, longest: f64, stack: f64 },
}

/// The shoulder screw for a pivot: the one a modelled shoulder screw already
/// uses in a hole of this size, else the widest standard shoulder that turns
/// in the narrowest hole. `known` is (bore, shoulder, thread) for the
/// modelled ones.
///
/// Its length, in order of preference: a stock shoulder standing the right
/// end play past the stack, so the nut tightens against its end and leaves
/// the parts free; else the longest one that falls short of that, with a
/// lock nut backed off, if its thread reaches far enough past the stack;
/// else the shortest that clears the stack, packed out with washers.
fn propose_pivot(stack: &[&Hole], known: &[(f64, f64, f64)]) -> Result<PivotPlan, NoPivot> {
    let holes = fitting(stack);
    let bore = holes.iter().map(|h| 2.0 * h.seg.r).fold(f64::INFINITY, f64::min);
    let turns = |shoulder: f64| (-0.02..=SHOULDER_PLAY).contains(&(bore - shoulder));
    let size = known
        .iter()
        .find(|k| (k.0 - bore).abs() <= 0.05 && turns(k.1))
        .map(|k| metric::shoulder(k.1, k.2))
        .or_else(|| metric::SHOULDERS.iter().rev().find(|s| turns(s.d)).copied())
        .ok_or(NoPivot::Bore)?;
    let m = metric::by_size(size.thread).ok_or(NoPivot::Bore)?;

    let reference = stack[0].seg;
    let along = |p: V3| dot(sub(p, reference.a), reference.d);
    let (lo, hi) = holes.iter().flat_map(|h| [along(h.seg.a), along(h.seg.end())]).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), t| (lo.min(t), hi.max(t)));
    let stack_len = hi - lo;
    let clear = size.shortest_at_least(stack_len + END_PLAY);
    let backed = size.longest_at_most(stack_len + END_PLAY - 1e-6).filter(|&l| backs_off(l + size.thread_len - stack_len, metric::lock_nut_height(m), stack_len - l));
    let (length, backed_off) = match (clear, backed) {
        (Some(l), _) if right_end_play(l - stack_len) => (l, false),
        (_, Some(l)) => (l, true),
        (Some(l), None) => (l, false),
        (None, None) => return Err(NoPivot::TooLong { d: size.d, longest: size.lengths[1], stack: stack_len }),
    };
    let at = |t: f64| add(reference.a, mul(reference.d, t));
    // Head on top (CAD is Z-up), whichever way the holes' axes run; the nut
    // sits where the shoulder ends, or backed off just past the stack.
    let (head, dir) = if reference.d[2] > 1e-9 { (hi, mul(reference.d, -1.0)) } else { (lo, reference.d) };
    let start = at(head);
    let screw = Ghost::shoulder_screw(m, &size, length, start, dir);
    let lock = backed_off || size.takes_lock_nut(m);
    let end = add(start, mul(dir, if backed_off { stack_len + END_PLAY } else { length }));
    let nut = if lock { Ghost { style: Some("lock"), ..Ghost::new(Kind::Nut, m, end, dir, metric::lock_nut_height(m)) } } else { Ghost::new(Kind::Nut, m, end, dir, m.nut_height) };
    Ok(PivotPlan { size, thread: m, length, bore, stack: stack_len, lock, backed_off, items: vec![(Kind::Screw, Some(length), screw), (Kind::Nut, None, nut)] })
}

/// Can a lock nut `nut` tall be left backed off on a shoulder screw, rather
/// than tightened against the shoulder's end? It can if the thread reaches
/// `exposed` past the far side of the stack, far enough for the whole nut,
/// insert and all, with end play left under it; and if the shoulder falls
/// `short` of that side by no more than `MAX_ON_THREAD` (negative if it stands
/// past it), so the parts still ride on the shoulder. It then holds by its
/// insert alone, set by feel.
fn backs_off(exposed: f64, nut: f64, short: f64) -> bool {
    short <= MAX_ON_THREAD + 1e-9 && exposed + 1e-9 >= nut + END_PLAY
}

/// How a shoulder ending `short` of the far side of `what` reads in a
/// sentence (negative: standing past it).
fn shoulder_ends(short: f64, what: &str) -> String {
    if short.abs() < AT_FACE {
        format!("ends flush with the far side of {what}")
    } else if short > 0.0 {
        format!("ends {} mm short of the far side of {what}", mm(short))
    } else {
        format!("stands only {} mm past the far side of {what}", mm(-short))
    }
}

/// Is `play` the end play a pivot wants: enough that the nut does not bear
/// on the parts, not so much that they rattle?
fn right_end_play(play: f64) -> bool {
    (END_PLAY - 1e-9..=MAX_END_PLAY + 1e-9).contains(&play)
}

/// How to get the right end play on a stack `stack` long that a shoulder
/// `length` long gets wrong, as clauses for a sentence: a stock shoulder that
/// is right outright; else thinning the stack under the longest one that is
/// too short, and washers on the shortest one that is long enough. A shoulder
/// that leaves too little play lists the thinning first, one that leaves too
/// much the washers.
fn end_play_fixes(size: &metric::Shoulder, length: f64, stack: f64) -> Vec<String> {
    let enough = size.shortest_at_least(stack + END_PLAY);
    if let Some(l) = enough.filter(|&l| right_end_play(l - stack) && (l - length).abs() > 1e-6) {
        return vec![format!("{} {} mm shoulder leaves {} mm of end play", a_or_an(l), mm(l), mm(l - stack))];
    }
    // Thinning the stack by t leaves t more play.
    let thin = size.longest_at_most(stack + END_PLAY - 1e-6).and_then(|l| {
        let least = stack + END_PLAY - l;
        let same = if (l - length).abs() < 1e-6 { "this".to_owned() } else { format!("{} {} mm", a_or_an(l), mm(l)) };
        (least <= MAX_TRIM).then(|| format!("thin the stack by {}–{} mm so {same} shoulder turns in it", mm(least), mm(stack + MAX_END_PLAY - l)))
    });
    let washers = enough.map(|l| {
        let fill = format!("{}–{} mm", mm(l - stack - MAX_END_PLAY), mm(l - stack - END_PLAY));
        if (l - length).abs() < 1e-6 { format!("take up {fill} of it with washers on the shoulder") } else { format!("use {} {} mm shoulder with {fill} of washers on it", a_or_an(l), mm(l)) }
    });
    let mut fixes: Vec<String> = if length - stack < END_PLAY { [thin, washers] } else { [washers, thin] }.into_iter().flatten().collect();
    fixes.dedup();
    fixes
}

/// Which end of `post`'s socket something threaded into it comes in by: 0 at
/// `socket.a`, 1 at the far end.
fn side(post: &Placed, entering: &Seg) -> usize {
    let s = &post.socket;
    let (a, b) = (dot(sub(entering.a, s.a), s.d), dot(sub(entering.end(), s.a), s.d));
    let mid = (a.min(b).max(0.0) + a.max(b).min(s.len)) / 2.0;
    usize::from(mid > s.len / 2.0)
}

/// Is end `e` of standoff `p` fastened to anything: its stud threaded into
/// something, or something threaded into it?
fn end_is_mated(p: usize, e: usize, placed: &[Placed], into: &[Vec<(usize, f64)>], stud_into: &[Vec<(usize, usize, f64)>]) -> bool {
    let Some(end) = &placed[p].ends[e] else { return true };
    if end.stud().is_some() {
        return stud_into[p].iter().any(|&(se, _, _)| se == e);
    }
    let screwed = (0..placed.len()).any(|q| into[q].iter().any(|&(t, _)| t == p) && side(&placed[p], &placed[q].seg) == e);
    let studded = (0..placed.len()).any(|q| {
        stud_into[q].iter().any(|&(se, t, _)| t == p && placed[q].ends[se].and_then(|end| end.stud()).is_some_and(|stud| side(&placed[p], &stud) == e))
    });
    screwed || studded
}

/// Standoffs threaded one into the next, standing between holes in two
/// different parts.
fn find_columns(placed: &[Placed], stud_into: &[Vec<(usize, usize, f64)>], holes: &[Hole]) -> Vec<Column> {
    let posts: Vec<usize> = (0..placed.len()).filter(|&i| placed[i].f.kind == Kind::Standoff && placed[i].ends.iter().any(Option::is_some)).collect();
    let mut uf = UnionFind::new(placed.len());
    for &p in &posts {
        for &(_, q, _) in &stud_into[p] {
            if placed[q].f.kind == Kind::Standoff {
                uf.union(p, q);
            }
        }
    }
    let mut chains: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for &p in &posts {
        chains.entry(uf.find(p)).or_default().push(p);
    }
    let mut out = Vec::new();
    for chain in chains.into_values() {
        let size = placed[chain[0]].f.size;
        let Some(m) = size.and_then(metric::by_size) else { continue };
        if chain.iter().any(|&p| placed[p].f.size != size) {
            continue;
        }
        let reference = placed[chain[0]].seg;
        let along = |p: V3| dot(sub(p, reference.a), reference.d);
        let (lo, hi) = chain
            .iter()
            .flat_map(|&p| [along(placed[p].seg.a), along(placed[p].seg.end())])
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), t| (lo.min(t), hi.max(t)));
        let line = Seg { a: add(reference.a, mul(reference.d, lo)), d: reference.d, len: hi - lo, r: reference.r };
        // The holes it stands in or on, in order along it.
        let mut on: Vec<(f64, usize)> = holes
            .iter()
            .enumerate()
            .filter_map(|(h, hole)| {
                let (lateral, gap) = line.relate(&hole.seg)?;
                (lateral < hole.seg.r.min(0.5) && gap <= CONTACT_GAP).then(|| (along(hole.seg.mid()), h))
            })
            .collect();
        on.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (Some(&(_, first)), Some(&(_, last))) = (on.first(), on.last()) else { continue };
        if holes[first].instance == holes[last].instance {
            continue;
        }
        // Its outer ends: those not threaded into, or by, another of its posts.
        let mut ends = Vec::new();
        for &p in &chain {
            for (e, end) in placed[p].ends.iter().enumerate() {
                let Some(end) = end else { continue };
                let inner = match end.stud() {
                    Some(_) => stud_into[p].iter().any(|&(se, q, _)| se == e && chain.contains(&q)),
                    None => chain.iter().any(|&q| {
                        stud_into[q].iter().any(|&(se, t, _)| t == p && placed[q].ends[se].and_then(|end| end.stud()).is_some_and(|stud| side(&placed[p], &stud) == e))
                    }),
                };
                if !inner {
                    ends.push((p, *end));
                }
            }
        }
        out.push(Column { holes: [first, last], posts: chain, ends, size: m });
    }
    out
}

/// A standoff's ends in world space, from its axis in the part's own frame.
fn post_ends(xf: &Xform, ax: &fasten::Axis) -> [Option<PostEnd>; 2] {
    let end = |i: usize| {
        let (t, out) = if i == 0 { (ax.t0, mul(ax.d, -1.0)) } else { (ax.t1, ax.d) };
        (ax.ends[i] != fasten::End::Plain).then(|| PostEnd { face: xf.point(add(ax.o, mul(ax.d, t))), out: xf.dir(out), what: ax.ends[i] })
    };
    [end(0), end(1)]
}

/// A standoff drawn where it would go: from its female end, its stud (if it
/// has one) running on past the body.
fn post_ghost(p: &Placed, m: &Metric) -> Ghost {
    let [e0, e1] = p.ends;
    let stud = |e: Option<PostEnd>| e.and_then(|e| e.stud()).map_or(0.0, |s| s.len);
    // Start at the end without a stud.
    let (at, dir, stud) = if stud(e0) > 0.0 { (p.socket.end(), mul(p.socket.d, -1.0), stud(e0)) } else { (p.socket.a, p.socket.d, stud(e1)) };
    let width = p.f.axis.as_ref().map_or(m.nut_width, |a| a.width);
    Ghost { kind: Kind::Standoff, d: m.d, at, dir, length: p.socket.len, width, head: 0.0, style: p.f.style, shoulder: None, stud }
}

/// What fastens a standoff's end that nothing is fitted to.
struct EndFit<'a> {
    items: Vec<(Kind, Option<f64>, Ghost)>,
    /// The holes the screw or stud passes through.
    holes: Vec<&'a Hole>,
    /// How far a stud comes out past them.
    proud: Option<f64>,
    /// The stud threads straight into this thread-sized hole.
    threaded: Option<&'a Hole>,
}

/// A screw in through the holes beyond a female end, or a nut where a stud
/// comes out of the holes it passes. `None` when there are no holes there to
/// fasten through.
fn fit_end<'a>(end: &PostEnd, m: &Metric, stack: &[&'a Hole]) -> Option<EndFit<'a>> {
    // Holes on the end's axis, as spans out from its face.
    let spans = |stack: &[&'a Hole]| -> Vec<(f64, f64, &'a Hole)> {
        let mut spans: Vec<(f64, f64, &'a Hole)> = stack
            .iter()
            .filter(|h| dot(h.seg.d, end.out).abs() > 0.9994 && line_dist(end.face, h.seg.a, h.seg.d) < h.seg.r)
            .map(|&h| {
                let (a, b) = (dot(sub(h.seg.a, end.face), end.out), dot(sub(h.seg.end(), end.face), end.out));
                (a.min(b), a.max(b), h)
            })
            .collect();
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        spans
    };
    match end.what {
        fasten::End::Plain => None,
        fasten::End::Socket(depth) => {
            // The plate it stands on, and anything stacked on beyond.
            let mut reach = 0.0;
            let mut holes = Vec::new();
            for (a, b, h) in spans(stack) {
                if b <= 0.2 {
                    continue;
                }
                if a > reach + CONTACT_GAP {
                    break;
                }
                reach = f64::max(reach, b);
                holes.push(h);
            }
            if holes.is_empty() {
                return None;
            }
            let engage = (0.8 * m.d).min(depth);
            let length = metric::longest_at_most(reach + depth).filter(|&l| l >= reach + engage).unwrap_or_else(|| metric::shortest_at_least(reach + engage));
            let screw = Ghost::new(Kind::Screw, m, add(end.face, mul(end.out, reach)), mul(end.out, -1.0), length);
            Some(EndFit { items: vec![(Kind::Screw, Some(length), screw)], holes, proud: None, threaded: None })
        }
        fasten::End::Stud(length, _) => {
            let through: Vec<(f64, f64, &Hole)> = spans(stack).into_iter().filter(|s| s.1 > -length + 0.2 && s.0 < -0.2).collect();
            let holes: Vec<&Hole> = through.iter().map(|s| s.2).collect();
            // Into a thread-sized hole, it holds by itself.
            if let Some(threaded) = holes.iter().copied().find(|h| h.role(m) == Role::Thread) {
                return Some(EndFit { items: vec![], holes, proud: None, threaded: Some(threaded) });
            }
            let out = through.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max).min(0.0);
            if !out.is_finite() {
                return None;
            }
            let nut = Ghost::new(Kind::Nut, m, add(end.face, mul(end.out, out)), end.out, m.nut_height);
            Some(EndFit { items: vec![(Kind::Nut, None, nut)], holes, proud: Some(-out), threaded: None })
        }
    }
}

/// The findings and proposals for a standoff end with nothing fitted to it.
/// `post` names the standoff.
fn open_end(end: &PostEnd, m: &'static Metric, stack: &[&Hole], post: &str, name_of: &dyn Fn(usize) -> String) -> (Vec<(Kind, Option<f64>, Ghost)>, Vec<(Severity, String, Vec<usize>)>) {
    let label = metric::label(m.d);
    let stud = end.stud().is_some();
    let Some(fit) = fit_end(end, m, stack) else {
        let what = if stud { "its male stud goes into nothing".to_owned() } else { "nothing threads into its female end, and no hole lies beyond it for a screw".to_owned() };
        return (vec![], vec![(Severity::Info, format!("Fit of {post} is unverified: {what}."), vec![])]);
    };
    let mut notes = Vec::new();
    if let Some(hole) = fit.threaded {
        if hole.thread.is_none() {
            notes.push((Severity::Info, format!("The male stud of {post} threads into the Ø{} hole in {}; check that it is tapped {label}.", mm(2.0 * hole.seg.r), name_of(hole.instance)), vec![hole.instance]));
        }
    }
    if let Some(proud) = fit.proud.filter(|&p| p < m.nut_height - 0.05) {
        let last = fit.holes.last().map(|h| name_of(h.instance)).unwrap_or_default();
        notes.push((Severity::Warning, format!("The male stud of {post} stands only {} mm proud of {last}, short of the {} mm an {label} nut needs.", mm(proud), mm(m.nut_height)), fit.holes.iter().map(|h| h.instance).collect()));
    }
    if !stud {
        for hole in fit.holes.iter().filter(|h| h.role(m) == Role::Oversize) {
            notes.push((Severity::Info, format!("The Ø{} hole in {} is wider than the Ø{} normal clearance for the {label} screw proposed into {post}; a washer under its head spreads the load.", mm(2.0 * hole.seg.r), name_of(hole.instance), mm(m.clearance[1])), vec![hole.instance]));
        }
    }
    (fit.items, notes)
}

fn describe(kind: Kind, size: Option<f64>, length: Option<f64>, style: Option<&str>, shoulder: Option<f64>) -> Option<String> {
    // You buy a shoulder screw by its shoulder; the thread comes with it.
    if let (Kind::Screw, Some("shoulder"), Some(shoulder)) = (kind, style, shoulder) {
        let length = length.map(|l| format!(" × {}", mm(l))).unwrap_or_default();
        return Some(format!("Ø{}{length} shoulder screw, {} thread", mm(shoulder), metric::label(size?)));
    }
    let mut text = metric::label(size?);
    let has_length = matches!(kind, Kind::Screw | Kind::SetScrew | Kind::Standoff | Kind::Spacer);
    if let Some(length) = length.filter(|_| has_length) {
        text += &format!(" × {}", mm(length));
    }
    let noun = match kind {
        Kind::Screw => "screw",
        Kind::SetScrew => "set screw",
        Kind::Nut => "nut",
        Kind::Washer => "washer",
        Kind::Standoff => "standoff",
        Kind::Spacer => "spacer",
        Kind::Insert => "threaded insert",
    };
    Some(match style {
        Some(style) => format!("{text} {style} {noun}"),
        None => format!("{text} {noun}"),
    })
}

/// Adds a finding, or folds it into an earlier one with the same severity and
/// wording.
fn push_issue(issues: &mut Vec<Issue>, issue: Issue) {
    let Some(same) = issues.iter_mut().find(|i| i.severity == issue.severity && i.message == issue.message) else {
        issues.push(issue);
        return;
    };
    for (joint, marker) in issue.joints.into_iter().zip(issue.markers) {
        if !same.joints.contains(&joint) {
            same.joints.push(joint);
            same.markers.push(marker);
        }
    }
    for instance in issue.instances {
        if !same.instances.contains(&instance) {
            same.instances.push(instance);
        }
    }
}

/// How far a screw's tip runs past the far end of a thread-sized hole it is
/// in, when that looks like it could hit the bottom: nothing else the screw
/// passes through lies beyond the hole, and the tip stops inside the part
/// holding it. Whether the hole is really blind is not known -- a hole tapped
/// all the way through into a pocket looks the same -- so this is something to
/// check, not a certain interference.
fn past_the_end(model: &Model, screw: &Placed, hole: &Hole, through: &[(usize, f64)], holes: &[Hole]) -> Option<f64> {
    let tip = screw.tip?;
    // Along the hole, the tip end of the screw is the end further from its head.
    let head = if norm(sub(tip, screw.seg.a)) < norm(sub(tip, screw.seg.end())) { screw.seg.end() } else { screw.seg.a };
    let along = |p: V3| dot(sub(p, hole.seg.a), hole.seg.d);
    let (head_t, tip_t) = (along(head), along(tip));
    let (far, past) = if tip_t >= head_t { (hole.seg.len, tip_t - hole.seg.len) } else { (0.0, -tip_t) };
    if past <= PAST_THE_END {
        return None;
    }
    // Anything the screw goes on into beyond this hole: the hole carries on.
    let beyond = |&&(h, _): &&(usize, f64)| {
        let other = &holes[h].seg;
        let (s0, s1) = (along(other.a), along(other.end()));
        let (lo, hi) = (s0.min(s1), s0.max(s1));
        if tip_t >= head_t { hi > far + PAST_THE_END } else { lo < far - PAST_THE_END }
    };
    if through.iter().filter(|(h, _)| !std::ptr::eq(&holes[*h], hole)).any(|e| beyond(&e)) {
        return None;
    }
    let inst = &model.instances[hole.instance];
    let local = inst.xf.inverse().point(tip);
    let bbox = &model.products[inst.product].geom.bbox;
    (0..3).all(|i| local[i] > bbox.min[i] && local[i] < bbox.max[i]).then_some(past)
}

/// Where a modelled shoulder screw's shoulder ends, against the holes along
/// it that it turns in. Lengths run from under the head.
enum ShoulderEnd {
    /// Part-way through `hole`, which runs from `start` to `end`: the nut
    /// clamps the stack. `before` is where the holes before that one end (0
    /// if none do), `far` where the last of them all ends.
    Inside { hole: usize, start: f64, end: f64, before: f64, far: f64 },
    /// At or past the far side of the last hole it enters, `hole`, at `end`.
    Past { hole: usize, end: f64 },
}

/// Where a named shoulder screw's shoulder ends, with the shoulder's length
/// and how far its tip is (both from under the head).
/// It should stand a little past the far side of what turns on it: the nut
/// then bears on the shoulder's end alone.
fn shoulder_end(screw: &Placed, shoulder: f64, through: &[(usize, f64)], holes: &[Hole]) -> Option<(f64, f64, ShoulderEnd)> {
    let (len, tip) = (screw.f.length?, screw.tip?);
    let head = if norm(sub(tip, screw.seg.a)) < norm(sub(tip, screw.seg.end())) { screw.seg.end() } else { screw.seg.a };
    let dir = unit(sub(tip, head))?;
    let along = |p: V3| dot(sub(p, head), dir);
    let spans: Vec<(usize, f64, f64)> = through
        .iter()
        .map(|&(h, _)| h)
        .filter(|&h| {
            let d = 2.0 * holes[h].seg.r;
            d >= shoulder - 0.02 && d < 1.6 * shoulder
        })
        .map(|h| {
            let (a, b) = (along(holes[h].seg.a), along(holes[h].seg.end()));
            (h, a.min(b), a.max(b))
        })
        .collect();
    let far = spans.iter().map(|s| s.2).fold(0.0, f64::max);
    if let Some(&(hole, start, end)) = spans.iter().find(|s| s.1 + AT_FACE < len && len < s.2 - AT_FACE) {
        let before = spans.iter().filter(|s| s.2 <= start + AT_FACE).map(|s| s.2).fold(0.0, f64::max);
        return Some((len, along(tip), ShoulderEnd::Inside { hole, start, end, before, far }));
    }
    let &(hole, _, end) = spans.iter().filter(|s| s.1 < len - AT_FACE).max_by(|a, b| a.2.total_cmp(&b.2))?;
    Some((len, along(tip), ShoulderEnd::Past { hole, end }))
}

/// A capsule along a joint's axis, spanning everything in it. Its radius is the
/// narrowest bore's, so a wide access hole or counterbore on the same axis does
/// not blow it up; once the joint's thread size is known, the caller sets it to
/// that size's instead.
fn span_marker(segs: &[Seg]) -> Marker {
    let reference = segs[0];
    let (mut lo, mut hi, mut r) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY);
    for s in segs {
        for p in [s.a, s.end()] {
            let t = dot(sub(p, reference.a), reference.d);
            lo = lo.min(t);
            hi = hi.max(t);
        }
        r = r.min(s.r);
    }
    Marker { a: add(reference.a, mul(reference.d, lo)), b: add(reference.a, mul(reference.d, hi)), r }
}

fn most_common(values: impl Iterator<Item = f64>) -> Option<f64> {
    let mut counts: BTreeMap<i64, usize> = BTreeMap::new();
    for v in values {
        *counts.entry((v * 100.0).round() as i64).or_default() += 1;
    }
    counts.into_iter().max_by_key(|&(_, n)| n).map(|(v, _)| v as f64 / 100.0)
}

fn round(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// The article for a length read aloud: "an 8 mm", "an 18 mm", "a 12 mm".
fn a_or_an(v: f64) -> &'static str {
    let s = mm(v);
    let whole = s.split('.').next().unwrap_or_default();
    if s.starts_with('8') || whole == "11" || whole == "18" { "an" } else { "a" }
}

/// A length for a sentence: "3.4", "12", "0.6".
fn mm(v: f64) -> String {
    let r = (v * 100.0).round() / 100.0;
    format!("{r}")
}

struct UnionFind(Vec<usize>);

impl UnionFind {
    fn new(n: usize) -> Self {
        UnionFind((0..n).collect())
    }
    fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    fn union(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a.max(b)] = a.min(b);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture() -> Model {
        model::load(&step::parse(include_bytes!("../tests/fixtures/demo.step")).unwrap())
    }

    fn buy_all(model: &mut Model) {
        for inst in &mut model.instances {
            inst.path.insert(1, "Servo".into());
            inst.occurrence.insert(1, 4242);
        }
    }

    #[test]
    fn buy_internals_are_optional_but_external_mounts_stay_checked() {
        let mut model = fixture();
        buy_all(&mut model);
        let r = build(&model, &Options::default());
        assert!(r.bom.is_empty());
        assert_eq!(r.stats.excluded_internal_fasteners, 18);
        assert!(r.joints.is_empty());
        let r = build(&model, &Options { include_buy_internals: true, ..Default::default() });
        assert_eq!(r.stats.fasteners, 18);
        assert!(r.issues.iter().any(|i| i.severity == Severity::Error));
        // Move the top plate outside the component to buy. All corner
        // hardware must re-enter the BOM and its misalignment must survive.
        for inst in &mut model.instances {
            if model.products[inst.product].name == "Top plate" {
                inst.path.remove(1);
                inst.occurrence.remove(1);
            }
        }
        let r = build(&model, &Options::default());
        assert!(r.bom.iter().any(|b| b.source != "proposed"));
        assert!(r.issues.iter().any(|i| i.severity == Severity::Error && i.message.contains("out of line")));
        assert!(r.bom.iter().any(|b| b.source == "proposed"));
    }

    #[test]
    fn buy_overrides_apply_to_occurrences_not_shared_names() {
        let mut model = fixture();
        buy_all(&mut model);
        let keys: Vec<String> = scope::assemblies(&model, &Options::default(), &vec![false; model.products.len()]).into_iter().filter(|a| a.buy).map(|a| a.key).collect();
        assert_eq!(keys.len(), 1);
        let options = Options { buy_overrides: [(keys[0].clone(), false)].into(), ..Default::default() };
        assert_eq!(build(&model, &options).stats.excluded_internal_fasteners, 0);
        // Same display name, independent occurrence.
        model.instances[0].occurrence[1] = 4243;
        let r = build(&model, &options);
        assert_eq!(r.assemblies.iter().filter(|a| a.buy).count(), 1);
        assert_eq!(r.assemblies.iter().find(|a| a.buy).unwrap().instances, vec![0]);
    }

    #[test]
    fn a_loose_body_is_marked_to_buy_by_its_own_key() {
        let mut model = fixture();
        let plates: Vec<usize> = model.instances.iter().enumerate()
            .filter(|(_, i)| model.products[i.product].name.ends_with(" plate")).map(|(n, _)| n).collect();
        assert_eq!(plates.len(), 2);
        let r = build(&model, &Options::default());
        let key = |r: &Report, id: usize| r.instances[id].key.clone().unwrap();
        // The fixture has parts to buy of its own; only the plates' lines count.
        fn to_buy<'a>(r: &'a Report, plates: &[usize]) -> Vec<&'a PartLine> {
            r.parts.iter().filter(|p| p.buy && p.instances.iter().any(|i| plates.contains(i))).collect()
        }
        assert!(to_buy(&r, &plates).is_empty());
        let options = Options { buy_overrides: [(key(&r, plates[0]), true)].into(), ..Default::default() };
        let r = build(&model, &options);
        let [line] = to_buy(&r, &plates)[..] else { panic!("{:#?}", to_buy(&r, &plates)) };
        assert_eq!((line.qty, line.instances.clone()), (1, vec![plates[0]]));
        assert!(r.parts.iter().any(|p| !p.buy && p.instances == [plates[1]]));
        // Two bodies of different products that go by one name -- the tops
        // of two breadboards of different sizes -- are two lines.
        for &id in &plates {
            model.instances[id].name = "Top".into();
        }
        let options = Options { buy_overrides: plates.iter().map(|&id| (key(&r, id), true)).collect(), ..Default::default() };
        let r = build(&model, &options);
        let lines = to_buy(&r, &plates);
        assert_eq!(lines.len(), 2, "{lines:#?}");
        assert!(lines.iter().all(|p| p.name == "Top" && p.qty == 1));
    }

    #[test]
    fn a_solid_on_an_assembly_node_has_no_key_of_its_own() {
        let mut model = fixture();
        buy_all(&mut model);
        model.instances[0].path.remove(1);
        model.instances[0].occurrence.remove(2);
        let r = build(&model, &Options::default());
        assert_eq!(r.instances[0].key, None);
        assert!(r.instances[1..].iter().all(|i| i.key.is_some()));
    }

    #[test]
    fn solids_on_the_node_of_an_assembly_to_buy_are_owned_too() {
        let mut model = fixture();
        buy_all(&mut model);
        // The base plate represents geometry attached to the assembly node,
        // rather than one of its child occurrences.
        model.instances[0].path.remove(1);
        model.instances[0].occurrence.remove(2);
        let r = build(&model, &Options::default());
        assert!(r.bom.is_empty());
        assert!(r.joints.is_empty());
        assert_eq!(r.stats.excluded_internal_fasteners, 18);
    }

    #[test]
    fn missing_holes_do_not_prove_missing_threads_or_generate_duplicate_notes() {
        let mut model = fixture();
        for p in &mut model.products {
            if fasten::classify(&p.name, &p.geom).is_none() { p.geom.cyls.clear(); }
        }
        let r = build(&model, &Options::default());
        let id = r.instances.iter().find(|i| i.product.contains("M3x8")).unwrap().id;
        let issues: Vec<_> = r.issues.iter().filter(|i| i.instances.contains(&id)).collect();
        assert_eq!(issues.len(), 1, "{issues:#?}");
        // Both M3x8 screws raise it; it is said once, pointing at both.
        assert_eq!(issues[0].joints.len(), 2);
        assert_eq!(issues[0].markers.len(), 2);
        assert_eq!(issues[0].severity, Severity::Info);
        assert!(issues[0].message.contains("no mating hole"));
    }

    #[test]
    fn nominal_holes_do_not_count_as_thread_engagement() {
        let mut model = fixture();
        for p in &mut model.products {
            if p.name == "Base plate" {
                for c in &mut p.geom.cyls {
                    if c.concave && (c.r - 1.25).abs() < 1e-6 { c.r = 1.5; }
                }
            }
        }
        let r = build(&model, &Options::default());
        let nominal: Vec<_> = r.issues.iter().filter(|i| i.message.contains("nominal-diameter hole does not establish a thread")).collect();
        assert_eq!(nominal.len(), 1, "{nominal:#?}");
        assert_eq!(nominal[0].joints.len(), 2);
        assert!(!r.issues.iter().any(|i| i.message.contains("thread engagement")));
    }

    #[test]
    fn screws_running_past_a_tapped_hole_are_flagged_only_inside_the_part() {
        // The M3x8 screws go down through the 4 mm base plate's tapped holes
        // and out 1 mm below it. Make those holes only the top 2 mm deep.
        let shallow = |model: &mut Model, floor: Option<f64>| {
            for p in &mut model.products {
                if p.name != "Base plate" { continue; }
                for c in &mut p.geom.cyls {
                    if c.concave && (c.r - 1.25).abs() < 1e-6 {
                        let (a, b) = ((2.0 - c.o[2]) / c.d[2], (4.0 - c.o[2]) / c.d[2]);
                        (c.t0, c.t1) = (a.min(b), a.max(b));
                    }
                }
                if let Some(z) = floor { p.geom.bbox.min[2] = z; }
            }
        };
        let past = |r: &Report| r.issues.iter().filter(|i| i.message.contains("past the end")).map(|i| (i.severity, i.message.clone(), i.joints.len())).collect::<Vec<_>>();

        // The tips come out of the plate's underside: nothing to hit.
        let mut model = fixture();
        shallow(&mut model, None);
        assert!(past(&build(&model, &Options::default())).is_empty());

        // A thicker block, so the tips stop inside it, 3 mm past the holes.
        let mut model = fixture();
        shallow(&mut model, Some(-3.0));
        let found = past(&build(&model, &Options::default()));
        assert_eq!(found.len(), 1, "{found:#?}");
        assert_eq!(found[0].0, Severity::Warning);
        assert!(found[0].1.contains("runs 3 mm past the end of the Ø2.5 thread-sized hole in Base plate"), "{}", found[0].1);
        assert_eq!(found[0].2, 2);
    }

    #[test]
    fn no_hardware_is_proposed_when_only_one_part_has_a_hole_to_fit() {
        // The empty corner, with the base plate's hole opened up to Ø8: the
        // top plate's Ø3.4 is all an M3 would fit, and nothing holds the two.
        let mut model = fixture();
        for p in &mut model.products {
            if p.name != "Base plate" { continue; }
            for c in &mut p.geom.cyls {
                if c.concave && (c.r - 1.7).abs() < 1e-6 && (c.o[0] - 24.0).abs() < 1e-6 && (c.o[1] + 14.0).abs() < 1e-6 { c.r = 4.0; }
            }
        }
        let r = build(&model, &Options::default());
        // Only the linkage's pivot gets anything.
        let proposed: Vec<_> = r.bom.iter().filter(|l| l.source == "proposed" && l.size.as_deref() != Some("M2")).map(|l| &l.description).collect();
        assert!(proposed.is_empty(), "{proposed:#?}");
        assert!(r.issues.iter().any(|i| i.message.contains("No metric screw fits the holes (Ø3.4, Ø8)") || i.message.contains("No metric screw fits the holes (Ø8, Ø3.4)")));
    }

    #[test]
    fn a_wide_step_in_a_bore_the_screw_fits_is_not_oversized() {
        // The top plate's wide hole at (8, 8), narrowed to Ø3.4 over half its
        // depth: what is left of the wide one is a counterbore (or the socket
        // a servo horn takes its shaft in), not a loose clearance hole. As
        // Ø4.5 it is insert-sized for M3, as Ø6.2 plainly oversized: the two
        // are warned about in different places.
        for (wide_r, text) in [(2.25, "Ø4.5 hole in Top plate is oversized"), (3.1, "Ø6.2 hole in Top plate is oversized")] {
            let oversized = |r: &Report| r.issues.iter().any(|i| i.message.contains(text));
            let mut model = fixture();
            let top = model.products.iter().position(|p| p.name == "Top plate").unwrap();
            let wide = model.products[top].geom.cyls.iter().position(|c| c.concave && (c.r - 2.25).abs() < 1e-6).expect("the Ø4.5 hole");
            model.products[top].geom.cyls[wide].r = wide_r;
            assert!(oversized(&build(&model, &Options::default())), "{text}");
            let cyls = &mut model.products[top].geom.cyls;
            let mut narrow = cyls[wide].clone();
            let mid = (narrow.t0 + narrow.t1) / 2.0;
            (cyls[wide].t1, narrow.t0, narrow.r) = (mid, mid, 1.7);
            cyls.push(narrow);
            assert!(!oversized(&build(&model, &Options::default())), "{text}");
        }
    }

    #[test]
    fn pcb_holes_are_not_used_as_threaded_anchors() {
        let mut model = fixture();
        for p in &mut model.products {
            if p.name == "Base plate" { p.name = "Mounting PCB".into(); }
        }
        let r = build(&model, &Options::default());
        let pcb: Vec<_> = r.issues.iter().filter(|i| i.message.contains("no PCB thread is assumed")).collect();
        assert_eq!(pcb.len(), 1, "{pcb:#?}");
        assert_eq!(pcb[0].joints.len(), 2);
        assert!(r.issues.iter().any(|i| i.message.contains("No threaded anchor was detected")));
        assert!(!r.issues.iter().any(|i| i.message.contains("threading and material are unverified")));
        assert!(r.bom.iter().all(|b| !b.joints.is_empty()));
    }

    #[test]
    fn named_hardware_is_checked_against_its_shape_and_mating_holes() {
        let mut model = fixture();
        for p in &mut model.products {
            if p.name.contains("M3x8") { p.name = "M4x16 SHCS".into(); }
            if p.name.contains("7089") { p.name = "M4 washer".into(); }
        }
        let r = build(&model, &Options::default());
        for message in ["measured shaft is Ø3", "measured shaft is 8 mm", "too small for the M4", "measured Ø3.2 bore is too small"] {
            assert!(r.issues.iter().any(|i| i.message.contains(message)), "missing {message}: {:#?}", r.issues);
        }
    }

    #[test]
    fn hardware_without_an_axis_stays_in_bom_as_unverified() {
        let mut model = fixture();
        for p in &mut model.products { if p.name.contains("M3x8") { p.geom.cyls.clear(); } }
        let r = build(&model, &Options::default());
        let line = r.bom.iter().find(|b| b.names.iter().any(|n| n.contains("M3x8"))).unwrap();
        assert_eq!(line.qty, 2);
        assert_eq!(line.joints.len(), 2);
        assert!(line.joints.iter().all(|&j| r.joints[j].status == Severity::Info));
        assert!(r.issues.iter().any(|i| i.message.contains("no usable fastener axis")));
    }

    #[test]
    fn a_nearby_washer_does_not_count_as_mated_without_shaft_overlap() {
        let mut model = fixture();
        let inst = model.instances.iter_mut().find(|i| model.products[i.product].name.contains("7089")).unwrap();
        inst.xf.t[2] += 0.6;
        let r = build(&model, &Options::default());
        assert!(r.issues.iter().any(|i| i.message.contains("washer") && i.message.contains("no mating screw overlap")));
    }

    #[test]
    fn proposals_carry_only_the_caveats_their_parts_do_not_show() {
        // Two plates stacked along z: (instance, diameter, z of the bottom face, thickness).
        let stack = |holes: &[(usize, f64, f64, f64)]| -> Vec<Hole> {
            holes.iter().map(|&(instance, d, z, len)| Hole { instance, seg: Seg { a: [0.0, 0.0, z], d: [0.0, 0.0, 1.0], len, r: d / 2.0 }, can_thread: true, thread: None, buy: false, closed: [false; 2] }).collect()
        };
        let caveat = |holes: &[(usize, f64, f64, f64)]| {
            let holes = stack(holes);
            let (m, items, caveat) = propose(&holes.iter().collect::<Vec<_>>(), &[], false).unwrap();
            assert_eq!(m.d, 3.0);
            (items.iter().map(|i| i.0).collect::<Vec<_>>(), caveat)
        };
        // Clearance through both, nut below: nothing to add.
        assert!(matches!(caveat(&[(0, 3.4, 0.0, 4.0), (1, 3.4, 4.0, 3.0)]), (_, None)));
        // A heat-set insert is in the BOM itself.
        assert!(matches!(caveat(&[(0, 4.0, 0.0, 4.0), (1, 3.4, 4.0, 3.0)]), (k, None) if k.contains(&Kind::Insert)));
        // A screw into a thread-sized hole relies on that hole being tapped.
        assert!(matches!(caveat(&[(0, 2.5, 0.0, 4.0), (1, 3.4, 4.0, 3.0)]), (k, Some(Caveat::Tap { instance: 0, modelled: false, .. })) if k == [Kind::Screw]));
        // Every hole at the nominal size: none of them clears the screw.
        assert!(matches!(caveat(&[(0, 3.0, 0.0, 4.0), (1, 3.0, 4.0, 3.0)]), (_, Some(Caveat::DrawnNominal(d))) if d == 3.0));
        // One at the nominal size under a clearance hole: the nut's fit is unsure.
        assert!(matches!(caveat(&[(0, 3.0, 0.0, 4.0), (1, 3.4, 4.0, 3.0)]), (k, Some(Caveat::Nominal)) if k.contains(&Kind::Nut)));
    }

    #[test]
    fn proposed_hardware_is_drawn_where_it_goes() {
        // Two plates along z, the bottom one from 0 to 4 and the top from 4 to 7.
        let place_with = |bottom: f64, axis: f64, lock: bool| {
            let hole = |instance, d: f64, z0: f64, len: f64| {
                let a = if axis > 0.0 { [0.0, 0.0, z0] } else { [0.0, 0.0, z0 + len] };
                Hole { instance, seg: Seg { a, d: [0.0, 0.0, axis], len, r: d / 2.0 }, can_thread: true, thread: None, buy: false, closed: [false; 2] }
            };
            let holes = [hole(0, bottom, 0.0, 4.0), hole(1, 3.4, 4.0, 3.0)];
            let (_, items, _) = propose(&holes.iter().collect::<Vec<_>>(), &[], lock).unwrap();
            items.into_iter().map(|(kind, _, g)| (kind, g.at[2], g.dir[2], g.length)).collect::<Vec<_>>()
        };
        let place = |bottom: f64, axis: f64| place_with(bottom, axis, false);
        for axis in [1.0, -1.0] {
            // Through both: head on top, nut under the bottom plate, either
            // way the holes' axes run.
            assert_eq!(place(3.4, axis), [(Kind::Screw, 7.0, -1.0, 12.0), (Kind::Nut, 0.0, -1.0, 2.4)]);
            // Into a tapped bottom plate: head on the top plate.
            assert_eq!(place(2.5, axis), [(Kind::Screw, 7.0, -1.0, 6.0)]);
            // Into an insert, which goes in from the top of the bottom plate.
            assert_eq!(place(4.2, axis), [(Kind::Screw, 7.0, -1.0, 6.0), (Kind::Insert, 4.0, -1.0, 4.0)]);
        }
        // A lock nut on a pivot is taller than a plain one, and is backed off
        // to leave end play: the screw is sized to reach through its nylon
        // with the most end play left, 7 + 0.5 + 4.05 + 2 pitches, so 14
        // rather than 12, and the nut is drawn with the least.
        assert_eq!(place_with(3.4, 1.0, true), [(Kind::Screw, 7.0, -1.0, 14.0), (Kind::Nut, -END_PLAY, -1.0, 1.35 * 3.0)]);
    }

    #[test]
    fn only_a_modelled_thread_settles_the_size() {
        // (diameter, to buy, modelled thread size): the first hole at the
        // bottom, 2 mm deep, the second on top of it.
        let propose_for = |a: (f64, bool, Option<f64>), b: (f64, bool, Option<f64>)| {
            let holes: Vec<Hole> = [a, b]
                .iter()
                .enumerate()
                .map(|(i, &(d, buy, thread))| Hole { instance: i, seg: Seg { a: [0.0, 0.0, 2.0 * i as f64], d: [0.0, 0.0, 1.0], len: 2.0, r: d / 2.0 }, can_thread: true, thread, buy, closed: [false; 2] })
                .collect();
            propose(&holes.iter().collect::<Vec<_>>(), &[], false).map(|(m, items, caveat)| (m.d, items.iter().any(|i| i.0 == Kind::Nut), caveat))
        };
        // A servo horn's M3 thread modelled under a Ø3.1: an M3 into the
        // horn, not an M2.5 with a nut behind it.
        assert!(matches!(propose_for((2.5, true, Some(3.0)), (3.1, false, None)), Some((3.0, false, Some(Caveat::Tap { instance: 0, modelled: true, .. })))));
        // Its Ø2.5 with no thread modelled is not taken to come threaded
        // because the horn is to buy: as in parts of your own, the closer
        // clearance decides.
        assert!(matches!(propose_for((2.5, false, None), (3.1, false, None)), Some((2.5, true, _))));
        assert!(matches!(propose_for((2.5, true, None), (3.1, false, None)), Some((2.5, true, _))));
        // Over the modelled M2 thread of a part to buy, a Ø2.0 drawn at M2 nominal
        // is what the M2 passes through; with no thread modelled it is not.
        assert!(matches!(propose_for((1.6, true, Some(2.0)), (2.0, false, None)), Some((2.0, false, Some(Caveat::Tap { modelled: true, .. })))));
        assert!(!matches!(propose_for((1.6, true, None), (2.0, false, None)), Some((2.0, false, Some(Caveat::Tap { .. })))));
        // A thread modelled as such settles it wherever it is.
        assert!(matches!(propose_for((2.013, false, Some(2.5)), (2.7, false, None)), Some((2.5, false, Some(Caveat::Tap { modelled: true, .. })))));
    }

    #[test]
    fn a_blind_hole_at_the_end_of_a_stack_holds_its_screw() {
        // The hole of a part to buy, `d` across at the bottom, from z = 0 to 2.8 and
        // `blind` at z = 0, under a hole `over` across from z = 3.3 to 5.3:
        // a servo case's pilot hole under a bracket.
        let stack = |d: f64, blind: bool, over: f64| {
            vec![
                Hole { instance: 0, seg: Seg { a: [0.0; 3], d: [0.0, 0.0, 1.0], len: 2.8, r: d / 2.0 }, can_thread: true, thread: None, buy: true, closed: [blind, false] },
                Hole { instance: 1, seg: Seg { a: [0.0, 0.0, 3.3], d: [0.0, 0.0, 1.0], len: 2.0, r: over / 2.0 }, can_thread: true, thread: None, buy: false, closed: [false; 2] },
            ]
        };
        let propose_for = |holes: Vec<Hole>| propose(&holes.iter().collect::<Vec<_>>(), &[], false).map(|(m, items, caveat)| (m.d, items.into_iter().map(|(kind, _, g)| (kind, g.at[2], g.dir[2])).collect::<Vec<_>>(), caveat));
        // Open, the Ø1.6 settles nothing: the closer clearance under the
        // Ø2.1 is an M1.6's, with a nut beyond the Ø1.6.
        assert!(matches!(propose_for(stack(1.6, false, 2.1)), Some((1.6, items, _)) if items.iter().any(|i| i.0 == Kind::Nut)));
        // Blind, nothing goes on past it, and an M1.6 has nothing to hold it:
        // an M2 from the open end, into the Ø1.6. Whether it comes tapped or
        // takes a self-tapping screw is still to check.
        let Some((d, items, caveat)) = propose_for(stack(1.6, true, 2.1)) else { panic!("no proposal") };
        assert_eq!((d, items), (2.0, vec![(Kind::Screw, 5.3, -1.0)]));
        assert!(matches!(caveat, Some(Caveat::Tap { instance: 0, modelled: false, .. })));
        // So it does under a Ø2.0 drawn at M2 nominal, which the M2 passes.
        assert!(matches!(propose_for(stack(1.6, true, 2.0)), Some((2.0, _, Some(Caveat::Tap { instance: 0, .. })))));
        // Blind and drawn at M2 nominal, under a servo tab's Ø2.2 or another
        // Ø2.0, it can only be the M2's thread.
        assert!(matches!(propose_for(stack(2.0, true, 2.2)), Some((2.0, _, Some(Caveat::Tap { instance: 0, .. })))));
        assert!(matches!(propose_for(stack(2.0, true, 2.0)), Some((2.0, _, Some(Caveat::Tap { instance: 0, .. })))));
        // Blind holes that only clear a screw hold nothing.
        assert!(propose_for(stack(3.4, true, 3.4)).is_none());
    }

    #[test]
    fn a_hole_with_a_part_right_behind_it_is_closed_like_a_blind_one() {
        use crate::model::{Cyl, Instance, PartGeom, Product};
        // A printed bracket's Ø3.1 (z 2.2..4.2) on the Ø2.5 (z 0..2.2)
        // of a servo horn to buy, no thread modelled.
        let part = |name: &str, r: f64, t0: f64, t1: f64| {
            let mut bbox = Aabb::EMPTY;
            let points = vec![[-10.0, -10.0, t0], [10.0, 10.0, t1]];
            points.iter().for_each(|&p| bbox.grow(p));
            let hole = Cyl { o: [0.0; 3], d: [0.0, 0.0, 1.0], r, t0, t1, concave: true, pitch: None, closed: [false; 2] };
            Product { name: name.into(), geom: PartGeom { faces: Vec::new(), cyls: vec![hole], traps: Vec::new(), points, bbox, solids: 1, wire: None } }
        };
        let products = vec![part("Bracket", 1.55, 2.2, 4.2), part("Horn", 1.25, 0.0, 2.2)];
        let instances = (0..2).map(|n| Instance { product: n, name: products[n].name.clone(), path: vec!["Robot".into()], occurrence: vec![1, 100 + n as u64], xf: Xform::IDENTITY }).collect();
        let mut model = Model { products, instances, scale: 1.0 };
        buy(&mut model, |m, i| m.products[i.product].name == "Horn");
        // With room under the horn, the closer clearance decides: an M2.5
        // with a nut under the horn.
        let r = build(&model, &Options::default());
        let open = r.joints.iter().find(|j| j.holes.len() == 2).expect("the joint");
        assert_eq!(open.choice.as_deref(), Some("M2.5 screw + nut"), "{:?}", open.alternatives);
        // With the servo's case right under it, nothing goes there: the Ø2.5
        // holds the screw, an M3 from the bracket's side.
        let crowded = vec![vec![[false; 2]], vec![[true, false]]];
        let r = build_with(&model, &crowded, &Options::default());
        let closed = r.joints.iter().find(|j| j.holes.len() == 2).expect("the joint");
        assert_eq!(closed.alternatives, ["M3 screw into thread", "M3 self-tapping screw"]);
        let screw = &closed.hardware[..];
        assert!(matches!(screw, [g] if g.kind == Kind::Screw && g.at[2] == 4.2 && g.dir[2] == -1.0 && g.length == 4.0), "{screw:#?}");
    }

    #[test]
    fn a_nut_trap_takes_the_nut_of_an_empty_stack() {
        // The N20 motor mount on its base plate: a Ø2.4 hole through the 2 mm
        // plate, and over it the mount's 1 mm floor, its bore not seen, under
        // a trap 3 deep.
        let plate = Hole { instance: 0, seg: Seg { a: [0.0, 0.0, 0.0], d: [0.0, 0.0, 1.0], len: 2.0, r: 1.2 }, can_thread: true, thread: None, buy: false, closed: [false; 2] };
        let trap = |across: f64| Trap { instance: 1, seg: Seg { a: [0.0, 0.0, 2.0], d: [0.0, 0.0, 1.0], len: 4.0, r: across / 2.0 }, floor: 1.0, across };
        let placed = |across: f64| {
            let (m, items, _) = propose(&[&plate], &[&trap(across)], false).unwrap();
            (m.d, items.into_iter().map(|(kind, length, g)| (kind, length, g.at[2], g.dir[2], g.length)).collect::<Vec<_>>())
        };
        // Up through the plate and the floor into a nut on the floor: 3 + 1.6.
        let expected = vec![(Kind::Screw, Some(5.0), 0.0, 1.0, 5.0), (Kind::Nut, None, 3.0, 1.0, 1.6)];
        assert_eq!(placed(4.2), (2.0, expected.clone()));
        // A trap too small for the nut does not change the screw the hole takes.
        assert_eq!(placed(3.46), (2.0, expected));
    }

    #[test]
    fn a_nut_trap_is_checked_against_its_nut() {
        let m2 = metric::by_size(2.0).unwrap();
        assert!(trap_fit(4.2, m2, "Mount").is_none());
        assert!(trap_fit(4.0, m2, "Mount").is_none(), "line to line still takes the nut");
        let (severity, text) = trap_fit(3.46, m2, "Mount").unwrap();
        assert_eq!(severity, Severity::Warning);
        assert_eq!(text, "The nut trap in Mount is 3.46 mm across flats, too small for the 4 mm of an M2 nut: open it to about 4.2 mm. As drawn it takes an M1.6 nut (3.2 mm).");
        // An M2 nut is 4.62 across corners: in a wider trap it turns.
        let (severity, text) = trap_fit(4.7, m2, "Mount").unwrap();
        assert_eq!(severity, Severity::Warning);
        assert!(text.contains("4.62 mm across corners: it turns in the trap"), "{text}");
        // Too small for anything: no other nut to name.
        assert!(!trap_fit(2.9, metric::by_size(1.6).unwrap(), "Mount").unwrap().1.contains("As drawn"));
    }

    /// The fixture with the hole in the base plate at (x, y) replaced by a
    /// nut trap from below: floor 2 mm up, the plate's 2 mm above it.
    fn trapped_fixture(x: f64, y: f64, across: f64) -> Model {
        let mut model = fixture();
        let p = model.products.iter_mut().find(|p| p.name == "Base plate").unwrap();
        p.geom.cyls.retain(|c| !(c.concave && (c.o[0] - x).abs() < 1e-6 && (c.o[1] - y).abs() < 1e-6));
        p.geom.traps.push(model::Trap { o: [x, y, 2.0], d: [0.0, 0.0, -1.0], across, depth: 2.0, under: 2.0 });
        model
    }

    #[test]
    fn a_nut_trap_joins_the_stack_over_it() {
        // The empty corner: the top plate's Ø3.4 over a trap in the base plate.
        let r = build(&trapped_fixture(24.0, -14.0, 5.7), &Options::default());
        let joint = r.joints.iter().find(|j| j.holes.iter().any(|h| h.role == "nut trap")).unwrap();
        assert_eq!(joint.size.as_deref(), Some("M3"));
        assert_eq!(joint.motion, Motion::Fixed);
        let hardware: Vec<_> = joint.hardware.iter().map(|g| (g.kind, g.at[2], g.dir[2], g.length)).collect();
        // Down from the top plate, 5 mm to the floor and 2.4 of nut.
        assert_eq!(hardware, [(Kind::Screw, 7.0, -1.0, 8.0), (Kind::Nut, 2.0, -1.0, 2.4)]);
        assert!(!r.issues.iter().any(|i| i.message.contains("nut trap")), "{:#?}", r.issues);

        // Drawn for an M2.5 nut instead: the screw is still the M3 the hole
        // takes, and the trap is the finding.
        let r = build(&trapped_fixture(24.0, -14.0, 5.2), &Options::default());
        let found: Vec<_> = r.issues.iter().filter(|i| i.message.contains("nut trap")).collect();
        assert_eq!(found.len(), 1, "{found:#?}");
        assert_eq!(found[0].severity, Severity::Warning);
        assert!(found[0].message.contains("too small for the 5.5 mm of an M3 nut") && found[0].message.contains("takes an M2.5 nut (5 mm)"), "{}", found[0].message);
    }

    #[test]
    fn a_modelled_screw_through_a_nut_trap_is_given_its_nut() {
        // The corner with a screw, washer and nut, its nut taken away and a
        // trap where it would have gone.
        let mut model = trapped_fixture(-24.0, -14.0, 5.7);
        let nut = model.instances.iter().position(|i| i.name == "ISO 4032 M3 nut" && i.xf.t[1] < 0.0).unwrap();
        model.instances[nut].xf.t[2] -= 100.0;
        let r = build(&model, &Options::default());
        let screw = r.instances.iter().find(|i| i.name == "ISO 4762 M3x12" && i.min[1] < 0.0).unwrap().id;
        let joint = r.joints.iter().find(|j| j.fasteners.contains(&screw)).unwrap();
        assert!(joint.holes.iter().any(|h| h.role == "nut trap"));
        assert_eq!(joint.hardware.iter().map(|g| (g.kind, g.at[2], g.dir[2])).collect::<Vec<_>>(), [(Kind::Nut, 2.0, -1.0)]);
        assert!(!r.issues.iter().any(|i| i.instances.contains(&screw) && i.message.contains("No threaded anchor")), "{:#?}", r.issues);
    }

    fn rename(model: &mut Model, from: &str, to: &str) {
        for p in &mut model.products {
            if p.name == from { p.name = to.into(); }
        }
        for i in &mut model.instances {
            if i.name == from { i.name = to.into(); }
        }
    }

    #[test]
    fn a_shoulder_short_of_its_stack_pivots_under_a_backed_off_lock_nut() {
        // The fixture's bolt ends flush with its 8 mm stack, and 3.5 mm of
        // thread runs on past it, enough for the 2.7 mm lock nut: it pivots
        // with the nut backed off.
        let r = build(&fixture(), &Options::default());
        let found: Vec<_> = r.issues.iter().filter(|i| i.message.contains("8 mm shoulder of D2.5xM2x8")).collect();
        assert_eq!(found.len(), 1, "{:#?}", r.issues);
        assert_eq!(found[0].severity, Severity::Info);
        assert!(found[0].message.contains("ends flush with the far side of Pivot bracket, so M2 lock nut cannot be tightened down: it pivots with the nut backed off"), "{}", found[0].message);
        // A plain nut has no insert to hold it backed off: that clamps.
        let mut model = fixture();
        rename(&mut model, "M2 lock nut", "M2 hex nut");
        let r = build(&model, &Options::default());
        let found: Vec<_> = r.issues.iter().filter(|i| i.message.contains("8 mm shoulder of D2.5xM2x8")).collect();
        assert_eq!(found.len(), 1, "{:#?}", r.issues);
        assert_eq!(found[0].severity, Severity::Warning);
        assert!(found[0].message.contains("the nut bears on the parts"), "{}", found[0].message);
    }

    #[test]
    fn a_shoulder_far_past_its_stack_rattles() {
        // The linkage's bolt named with a 12 mm shoulder, on the 8 mm stack.
        let mut model = fixture();
        rename(&mut model, "D2.5xM2x8 shoulder screw", "D2.5xM2x12 shoulder screw");
        let r = build(&model, &Options::default());
        let found: Vec<_> = r.issues.iter().filter(|i| i.message.contains("12 mm shoulder of D2.5xM2x12")).collect();
        assert_eq!(found.len(), 1, "{:#?}", r.issues);
        assert_eq!(found[0].severity, Severity::Info);
        assert!(found[0].message.contains("stands 4 mm past the far side of Pivot bracket, so the parts on it rattle: use a 10 mm shoulder with 1.5–1.9 mm of washers on it, or thin the stack by 0.1–0.5 mm so an 8 mm shoulder turns in it"), "{}", found[0].message);
    }

    #[test]
    fn a_shoulder_that_stops_inside_a_part_clamps_the_pivot() {
        // The linkage's bolt with a 6 mm shoulder, through the 3 mm link and
        // the 5 mm bracket: it ends 2 mm short of the bracket's far side.
        let mut model = fixture();
        rename(&mut model, "D2.5xM2x8 shoulder screw", "D2.5xM2x6 shoulder screw");
        let r = build(&model, &Options::default());
        let found: Vec<_> = r.issues.iter().filter(|i| i.message.contains("6 mm shoulder of D2.5xM2x6")).collect();
        assert_eq!(found.len(), 1, "{:#?}", r.issues);
        assert_eq!(found[0].severity, Severity::Warning);
        assert!(found[0].message.contains("stops 2 mm short of the far side of Pivot bracket"), "{}", found[0].message);
        assert!(found[0].message.contains("To let everything on it turn, thin the stack by 0.1–0.5 mm so an 8 mm shoulder turns in it, or use a 10 mm shoulder"), "{}", found[0].message);
        // A 3 mm shoulder would end flush with the 3 mm link, so the nut
        // would clamp the link too: no point offering it.
        assert!(!found[0].message.contains("clamps Pivot bracket and leaves"), "{}", found[0].message);
        // The 8 mm one the fixture has spans the stack (if only just).
        let r = build(&fixture(), &Options::default());
        assert!(!r.issues.iter().any(|i| i.message.contains("short of the far side")));
    }

    #[test]
    fn a_plain_screw_in_a_pivot_is_pointed_at_a_shoulder_screw() {
        let mut model = fixture();
        rename(&mut model, "D2.5xM2x8 shoulder screw", "M2x8 SHCS");
        let r = build(&model, &Options::default());
        let joint = r.joints.iter().find(|j| j.fasteners.iter().any(|&f| r.instances[f].product == "M2x8 SHCS")).unwrap();
        assert_eq!(joint.motion, Motion::Pivot);
        assert!(joint.holes.iter().all(|h| h.role == "clearance"));
        assert!(r.issues.iter().any(|i| i.message.starts_with("Pivot bracket and Link meet only at M2x8 SHCS") && i.message.contains("a Ø2.5 shoulder screw with an M2 thread")), "{:#?}", r.issues);
    }

    #[test]
    fn parts_that_meet_twice_are_fixed() {
        // A second pair of holes through the link and the rocker, beside the
        // pivot: two pins stop them turning, so the empty pivot gets a plain
        // screw and nut like any other stack.
        let mut model = fixture();
        for p in &mut model.products {
            let x = match p.name.as_str() { "Link" => 15.0, "Rocker" => -9.0, _ => continue };
            p.geom.cyls.push(model::Cyl { o: [x, 2.5, 0.0], d: [0.0, 0.0, 1.0], r: 1.35, t0: 0.0, t1: 3.0, concave: true, pitch: None, closed: [false; 2] });
        }
        let r = build(&model, &Options::default());
        let between: Vec<_> = r.joints.iter().filter(|j| j.holes.iter().any(|h| r.instances[h.instance].product == "Rocker")).collect();
        assert_eq!(between.len(), 2);
        assert!(between.iter().all(|j| j.motion == Motion::Fixed && j.size.as_deref() == Some("M2.5")));
        assert!(r.bom.iter().all(|l| l.source != "proposed" || !l.description.contains("shoulder")), "{:#?}", r.bom);
        // The bracket and link still meet at their bolt alone.
        assert_eq!(r.joints.iter().filter(|j| j.motion == Motion::Pivot).count(), 1);
    }

    /// Two links of thickness `t` on one axis, with holes of diameter `d`.
    fn pivot_holes(d: f64, t: f64) -> Vec<Hole> {
        (0..2).map(|i| Hole { instance: i, seg: Seg { a: [0.0, 0.0, t * i as f64], d: [0.0, 0.0, 1.0], len: t, r: d / 2.0 }, can_thread: true, thread: None, buy: false, closed: [false; 2] }).collect()
    }

    #[test]
    fn a_pivot_gets_the_shoulder_that_turns_in_its_bore() {
        let plan = |d: f64, known: &[(f64, f64, f64)]| {
            let holes = pivot_holes(d, 2.9);
            propose_pivot(&holes.iter().collect::<Vec<_>>(), known).ok().map(|p| (p.size.d, p.thread.d, p.length))
        };
        assert_eq!(plan(2.7, &[]), Some((2.5, 2.0, 6.0)));
        assert_eq!(plan(3.2, &[]), Some((3.0, 2.5, 6.0)));
        // Line-to-line still turns (with a note to open it up).
        assert_eq!(plan(4.0, &[]), Some((4.0, 3.0, 6.0)));
        // Ø3.5 is too loose on a Ø3 shoulder and too tight for a Ø4.
        assert_eq!(plan(3.5, &[]), None);
        // A shoulder screw modelled elsewhere in a bore this size wins.
        assert_eq!(plan(3.2, &[(3.2, 3.0, 2.0)]), Some((3.0, 2.0, 6.0)));
        assert_eq!(plan(3.2, &[(2.7, 2.5, 2.0)]), Some((3.0, 2.5, 6.0)));
    }

    #[test]
    fn a_pivots_shoulder_stands_past_its_stack() {
        let plan = |d: f64, t: f64| propose_pivot(&pivot_holes(d, t).iter().collect::<Vec<_>>(), &[]);
        // A 5.8 mm stack: a 6 mm shoulder leaves it 0.2 mm, and the nut sits
        // on the shoulder's end, clear of the parts.
        let p = plan(2.7, 2.9).ok().unwrap();
        assert_eq!((p.length, p.lock), (6.0, true));
        let [(_, _, screw), (_, _, nut)] = &p.items[..] else { panic!() };
        assert!((screw.at[2] - 5.8).abs() < 1e-9 && (nut.at[2] - -0.2).abs() < 1e-9, "{screw:?} {nut:?}");
        // A 6 mm stack is not a 6 mm shoulder's: the nut would bear on the
        // parts if tightened. But the shoulder screw's 3 mm of thread takes
        // the whole 2.7 mm lock nut past the stack, so a 6 mm one it is, with
        // the nut backed off, rather than an 8 mm one packed out with washers.
        let p = plan(2.7, 3.0).ok().unwrap();
        assert_eq!((p.length, p.lock, p.backed_off), (6.0, true, true));
        let nut = &p.items[1].2;
        assert!((nut.at[2] - -END_PLAY).abs() < 1e-9 && nut.style == Some("lock"), "{nut:?}");
        let fixes = end_play_fixes(&p.size, p.length, p.stack);
        assert_eq!(fixes, ["thin the stack by 0.1–0.5 mm so this shoulder turns in it", "use an 8 mm shoulder with 1.5–1.9 mm of washers on it"]);
        // Short of the stack, by a little: still backed off.
        let p = plan(2.7, 8.05).ok().unwrap();
        assert_eq!((p.length, p.backed_off), (16.0, true));
        // An M3 lock nut is taller than a Ø4 shoulder screw's thread: where
        // the end play is right, a plain nut tightened against the shoulder.
        let p = plan(4.1, 2.9).ok().unwrap();
        assert_eq!((p.size.d, p.lock, p.backed_off), (4.0, false, false));
        assert!((p.items[1].2.length - metric::by_size(3.0).unwrap().nut_height).abs() < 1e-9);
        // Nor can it be left backed off: an 8 mm one with washers.
        let p = plan(4.1, 3.0).ok().unwrap();
        assert_eq!((p.length, p.lock, p.backed_off), (8.0, false, false));
        // Past the longest Ø2.5 shoulder stocked, and 1 mm past the 20 mm
        // one: too little thread left for a lock nut.
        assert!(matches!(plan(2.7, 10.5), Err(NoPivot::TooLong { d: 2.5, longest: 20.0, .. })));
    }

    #[test]
    fn end_play_fixes_say_how_to_get_it_right() {
        let s = metric::shoulder(2.5, 2.0);
        // Right already.
        assert!(right_end_play(6.0 - 5.8) && !right_end_play(0.0) && !right_end_play(0.6));
        // Flush: thin the stack under this shoulder, or go longer with washers.
        assert_eq!(end_play_fixes(&s, 16.0, 16.0), ["thin the stack by 0.1–0.5 mm so this shoulder turns in it", "use an 18 mm shoulder with 1.5–1.9 mm of washers on it"]);
        // Too short by more than is worth thinning.
        assert_eq!(end_play_fixes(&s, 16.0, 17.45), ["use an 18 mm shoulder with 0.05–0.45 mm of washers on it"]);
        // Too long, where a stocked one is right.
        assert_eq!(end_play_fixes(&s, 20.0, 15.8), ["a 16 mm shoulder leaves 0.2 mm of end play"]);
        // Nothing stocked is long enough.
        assert!(end_play_fixes(&s, 20.0, 20.0).len() == 1 && end_play_fixes(&s, 20.0, 21.0).is_empty());
    }

    #[test]
    fn self_tapping_screws_in_a_part_to_buy_are_followed() {
        let mut model = fixture();
        // The base plate is a part to buy; the screws in its tapped holes cut
        // their own thread. Take one of them out, leaving its holes empty.
        let base = model.instances.iter().position(|i| model.products[i.product].name == "Base plate").unwrap();
        model.instances[base].path.insert(1, "Servo".into());
        model.instances[base].occurrence.insert(1, 4242);
        for p in &mut model.products {
            if p.name == "M3x8 SHCS" { p.name = "M3x8 Self-Tapping Screw".into(); }
        }
        let gone = model.instances.iter().position(|i| model.products[i.product].name.contains("Self-Tapping") && i.xf.t[0] < 0.0).unwrap();
        model.instances.remove(gone);
        let r = build(&model, &Options::default());
        let line = |source: &str| r.bom.iter().find(|l| l.source == source && l.description.contains("self-tapping")).map(|l| l.description.as_str());
        assert_eq!(line("name"), Some("M3 × 8 self-tapping screw"));
        assert!(line("proposed").is_some(), "{:#?}", r.bom);
        // The page tells them apart from machine screws by their style.
        let tapping = |s: Option<&str>| s.is_some_and(|s| s.contains("self-tapping"));
        for l in &r.bom {
            let st = l.description.contains("self-tapping");
            assert!(l.instances.iter().all(|&i| tapping(r.instances[i].style) == st), "{}", l.description);
            assert!(l.hardware.iter().all(|g| tapping(g.style) == st), "{}", l.description);
        }
        assert!(!r.issues.iter().any(|i| i.message.contains("tapped")), "{:#?}", r.issues);
        assert!(!r.issues.iter().any(|i| i.message.contains("threading and material are unverified")), "{:#?}", r.issues);
    }

    #[test]
    fn a_part_to_buy_is_not_taken_to_come_threaded() {
        // The base plate to buy, its M3 tap-drill holes drawn plain, with no
        // thread modelled. Take out the screw at (-8, 8), leaving its holes
        // empty.
        let mut model = fixture();
        let gone = model.instances.iter().position(|i| model.products[i.product].name == "M3x8 SHCS" && i.xf.t[0] < 0.0 && i.xf.t[1] > 0.0).unwrap();
        model.instances.remove(gone);
        buy(&mut model, |m, i| m.products[i.product].name == "Base plate");
        let r = build(&model, &Options::default());
        // An M3 still goes into the plate -- it is to buy, so not printed for
        // a self-tapping screw -- but whoever buys it checks that the thread
        // is there.
        let joint = r.joints.iter().find(|j| j.choice.as_deref() == Some("M3 screw into thread")).expect("the emptied joint");
        let said: Vec<_> = r.issues.iter().filter(|i| i.joints.contains(&joint.id)).map(|i| (i.severity, i.message.as_str())).collect();
        assert!(said.iter().any(|(s, m)| *s == Severity::Info && m.contains("Ø2.5 hole in Base plate, whose thread is not modelled. Check that it comes tapped M3.")), "{said:#?}");
        assert!(said.iter().all(|(s, _)| *s < Severity::Warning), "{said:#?}");
        // So do the modelled screws beside it.
        assert!(r.issues.iter().any(|i| i.message.contains("threading and material are unverified")), "{:#?}", r.issues);
    }

    #[test]
    fn a_thread_sized_hole_in_a_printed_part_takes_a_self_tapping_screw() {
        // Take out the screw into the base plate's tapped hole at (-8, 8).
        let emptied = |plate: &str| {
            let mut model = fixture();
            rename(&mut model, "Base plate", plate);
            let gone = model.instances.iter().position(|i| model.products[i.product].name == "M3x8 SHCS" && i.xf.t[0] < 0.0 && i.xf.t[1] > 0.0).unwrap();
            model.instances.remove(gone);
            build(&model, &Options::default())
        };
        let r = emptied("Base plate");
        let line = r.bom.iter().find(|l| l.source == "proposed" && l.description.contains("M3") && l.description.contains("self-tapping"));
        assert!(line.is_some_and(|l| l.hardware.iter().all(|g| g.style == Some("self-tapping"))), "{:#?}", r.bom);
        assert!(r.issues.iter().any(|i| i.message.contains("is a self-tapping one: Base plate is taken to be printed") && i.message.contains("tap the hole and use an M3 machine screw")), "{:#?}", r.issues);
        assert!(!r.issues.iter().any(|i| i.message.contains("needs the thread-sized hole in Base plate tapped")));
        // A plate named as metal is tapped for a machine screw.
        let r = emptied("Base plate (Aluminium)");
        assert!(!r.bom.iter().any(|l| l.source == "proposed" && l.description.contains("M3") && l.description.contains("self-tapping")), "{:#?}", r.bom);
        assert!(r.issues.iter().any(|i| i.message.contains("needs the thread-sized hole in Base plate (Aluminium) tapped")), "{:#?}", r.issues);
    }

    #[test]
    fn a_printed_thread_can_be_chosen_tapped_instead() {
        let mut model = fixture();
        let gone = model.instances.iter().position(|i| model.products[i.product].name == "M3x8 SHCS" && i.xf.t[0] < 0.0 && i.xf.t[1] > 0.0).unwrap();
        model.instances.remove(gone);
        let r = build(&model, &Options::default());
        let joint = r.joints.iter().find(|j| j.choice.as_deref() == Some("M3 self-tapping screw")).expect("the emptied joint");
        assert_eq!(joint.alternatives[..2], ["M3 self-tapping screw", "M3 screw into thread"], "{:?}", joint.alternatives);

        // The plates also meet at the empty corner, which takes a nut: a pick
        // for each kind of stack in the connection.
        let corner = r.joints.iter().find(|j| j.connection == joint.connection && j.choice.as_deref() == Some("M3 screw + nut")).expect("the corner");
        let picks = vec!["M3 screw into thread".to_owned(), "M3 screw + lock nut".to_owned()];
        let options = Options { choices: [(joint.connection.clone(), picks)].into(), ..Default::default() };
        let r = build(&model, &options);
        assert_eq!(r.joints[corner.id].choice.as_deref(), Some("M3 screw + lock nut"));
        let joint = &r.joints[joint.id];
        assert_eq!(joint.choice.as_deref(), Some("M3 screw into thread"));
        assert!(joint.hardware.iter().all(|g| g.style.is_none()), "{:?}", joint.hardware);
        // The notes follow the choice: a tap, not a printed part.
        assert!(r.issues.iter().any(|i| i.message.contains("needs the thread-sized hole in Base plate tapped")), "{:#?}", r.issues);
        assert!(!r.issues.iter().any(|i| i.message.contains("taken to be printed")));
    }

    /// Picks `fix` for the connection of the joint whose fixes offer it.
    fn choosing(r: &Report, fix: &str) -> Options {
        let joint = r.joints.iter().find(|j| j.fixes.iter().any(|f| f.alternatives.iter().any(|a| a == fix))).unwrap_or_else(|| panic!("no joint offers {fix}: {:#?}", r.joints.iter().map(|j| &j.fixes).collect::<Vec<_>>()));
        Options { choices: [(joint.connection.clone(), vec![fix.to_owned()])].into(), ..Default::default() }
    }

    #[test]
    fn a_screw_too_long_for_its_blind_thread_can_be_swapped_for_a_shorter_one() {
        // The M3x8 screws into the base plate's tapped holes, made 3 mm deep
        // in a block that carries on below them: the tips stop 2 mm past.
        let mut model = fixture();
        for p in model.products.iter_mut().filter(|p| p.name == "Base plate") {
            for c in p.geom.cyls.iter_mut().filter(|c| c.concave && (c.r - 1.25).abs() < 1e-6) {
                let (a, b) = ((1.0 - c.o[2]) / c.d[2], (4.0 - c.o[2]) / c.d[2]);
                (c.t0, c.t1) = (a.min(b), a.max(b));
            }
            p.geom.bbox.min[2] = -3.0;
        }
        let r = build(&model, &Options::default());
        assert_eq!(r.issues.iter().filter(|i| i.message.contains("past the end")).count(), 1);
        let fixes: Vec<_> = r.joints.iter().flat_map(|j| &j.fixes).collect();
        assert_eq!(fixes.len(), 2, "{fixes:#?}");
        // Shorter only: a longer one would have to cut on into the block.
        assert_eq!(fixes[0].alternatives, ["As modelled", "M3 × 6 socket head cap screw instead"]);
        assert_eq!(fixes[0].choice.as_deref(), Some(AS_MODELLED));
        assert!(fixes.iter().all(|f| f.hardware.is_empty()), "{fixes:#?}");

        let r = build(&model, &choosing(&r, "M3 × 6 socket head cap screw instead"));
        // Each fix says what it brings, so the page can show it under the choice.
        for joint in r.joints.iter().filter(|j| !j.fixes.is_empty()) {
            let brought: Vec<_> = joint.fixes.iter().flat_map(|f| &f.hardware).collect();
            assert_eq!(brought.len(), joint.fixes.len(), "{:#?}", joint.fixes);
            assert!(brought.iter().all(|g| joint.hardware.iter().any(|h| h.at == g.at && h.kind == g.kind)), "{:#?}", joint);
        }
        assert!(!r.issues.iter().any(|i| i.message.contains("past the end")), "{:#?}", r.issues);
        // The other warning there is about the hole, which no screw fixes.
        assert!(r.issues.iter().any(|i| i.message.contains("Ø4.5 hole in Top plate is oversized")));
        // Both screws are swapped, in the BOM and in the model.
        let screws: Vec<_> = r.instances.iter().filter(|i| i.name == "M3x8 SHCS").collect();
        assert!(screws.iter().all(|i| i.replaced), "{screws:#?}");
        assert!(!r.bom.iter().any(|l| l.names.iter().any(|n| n == "M3x8 SHCS")), "{:#?}", r.bom);
        let line = r.bom.iter().find(|l| l.source == "proposed" && l.description == "M3 × 6 socket head cap screw").expect("the replacement");
        assert_eq!((line.qty, line.hardware.len()), (2, 2));
    }

    #[test]
    fn a_thread_too_shallow_for_any_stock_screw_trades_bottoming_out_for_less_engagement() {
        // The tapped holes only 2 mm deep, in a block that carries on below:
        // the M3x8 bottoms out 3 mm past, a 6 mm one still 1 mm past, and a 5
        // mm one engages 2 mm, short of the 2.4 mm wanted -- but it clamps.
        let mut model = fixture();
        for p in model.products.iter_mut().filter(|p| p.name == "Base plate") {
            for c in p.geom.cyls.iter_mut().filter(|c| c.concave && (c.r - 1.25).abs() < 1e-6) {
                let (a, b) = ((2.0 - c.o[2]) / c.d[2], (4.0 - c.o[2]) / c.d[2]);
                (c.t0, c.t1) = (a.min(b), a.max(b));
            }
            p.geom.bbox.min[2] = -3.0;
        }
        let r = build(&model, &Options::default());
        let fixes: Vec<_> = r.joints.iter().flat_map(|j| &j.fixes).collect();
        assert_eq!(fixes.len(), 2, "{fixes:#?}");
        let fix = "M3 × 5 socket head cap screw instead (a lesser warning remains)";
        assert_eq!(fixes[0].alternatives[1], fix, "{:?}", fixes[0].alternatives);
        // Alike but for the oversized hole one of them is in: one choice.
        assert_eq!(fixes[0].alternatives, fixes[1].alternatives);

        let r = build(&model, &choosing(&r, fix));
        assert!(!r.issues.iter().any(|i| i.message.contains("past the end")), "{:#?}", r.issues);
        let left: Vec<_> = r.issues.iter().filter(|i| i.message.contains("overlaps only 2 mm of thread-sized holes")).collect();
        assert_eq!((left.len(), left[0].severity, left[0].joints.len()), (1, Severity::Warning, 2), "{left:#?}");
    }

    #[test]
    fn a_screw_proposed_into_a_shallow_thread_is_checked_like_a_modelled_one() {
        // The tapped hole at (-8, 8) only 1.5 mm deep in a block that carries
        // on below, under the 3 mm top plate, with its screw taken out. The
        // rule of thumb gives an M3 × 6, which would bottom out 1.5 mm past
        // the thread; an M3 × 5 still 0.5 mm. The M3 × 4 clamps on 1 mm.
        let mut model = fixture();
        for p in model.products.iter_mut().filter(|p| p.name == "Base plate") {
            for c in p.geom.cyls.iter_mut().filter(|c| c.concave && (c.r - 1.25).abs() < 1e-6) {
                let (a, b) = ((2.5 - c.o[2]) / c.d[2], (4.0 - c.o[2]) / c.d[2]);
                (c.t0, c.t1) = (a.min(b), a.max(b));
            }
            p.geom.bbox.min[2] = -3.0;
        }
        let gone = model.instances.iter().position(|i| model.products[i.product].name == "M3x8 SHCS" && i.xf.t[0] < 0.0).unwrap();
        model.instances.remove(gone);
        let r = build(&model, &Options::default());
        let joint = r.joints.iter().find(|j| j.choice.as_deref() == Some("M3 self-tapping screw")).expect("the emptied joint");
        let screw = joint.hardware.iter().find(|g| g.kind == Kind::Screw).unwrap();
        assert_eq!(screw.length, 4.0, "{:?}", joint.hardware);
        assert!(r.bom.iter().any(|l| l.source == "proposed" && l.description == "M3 × 4 self-tapping screw"), "{:#?}", r.bom);
        let said: Vec<_> = r.issues.iter().filter(|i| i.joints.contains(&joint.id) && i.severity == Severity::Warning).map(|i| i.message.as_str()).collect();
        assert_eq!(said, ["The proposed M3 × 4 screw overlaps only 1 mm of thread-sized holes (target 3 mm). Verify that those holes are threaded and the engagement is sufficient."]);
        // The modelled one beside it is offered the same screw.
        let fix = r.joints.iter().flat_map(|j| &j.fixes).next().expect("a fix for the modelled one");
        assert_eq!(fix.alternatives[1], "M3 × 4 socket head cap screw instead (a lesser warning remains)", "{:?}", fix.alternatives);
    }

    /// Moves the instances `which` picks into a servo to buy of their own.
    fn buy(model: &mut Model, which: impl Fn(&Model, &model::Instance) -> bool) {
        let picked: Vec<bool> = model.instances.iter().map(|i| which(model, i)).collect();
        for (inst, _) in model.instances.iter_mut().zip(&picked).filter(|(_, p)| **p) {
            inst.path.insert(1, "Servo <1>".into());
            inst.occurrence.insert(1, 4242);
        }
    }

    #[test]
    fn inserts_go_only_into_parts_of_ones_own() {
        // Ø3.2 is the hole an M2 heat-set insert takes.
        let hole = |can_thread, buy| Hole { instance: 0, seg: Seg { a: [0.0; 3], d: [0.0, 0.0, 1.0], len: 3.0, r: 1.6 }, can_thread, thread: None, buy, closed: [false; 2] };
        let m2 = metric::by_size(2.0).unwrap();
        assert_eq!(hole(true, false).role(m2), Role::Insert);
        assert_eq!(hole(false, false).role(m2), Role::Oversize, "a circuit board");
        assert_eq!(hole(true, true).role(m2), Role::Oversize, "a part to buy");
    }

    #[test]
    fn a_wide_hole_over_a_screw_inside_a_part_to_buy_only_makes_room() {
        // The base plate and the M3x8 at (-8, 8) to buy together, as a servo
        // and its horn screw are; the top plate over them is one's own.
        let setup = |top_hole: f64| {
            let mut model = fixture();
            buy(&mut model, |m, i| {
                let name = &m.products[i.product].name;
                name == "Base plate" || (name == "M3x8 SHCS" && i.xf.t[0] < 0.0)
            });
            for p in model.products.iter_mut().filter(|p| p.name == "Top plate") {
                for c in p.geom.cyls.iter_mut().filter(|c| c.concave && (c.o[0] + 8.0).abs() < 1e-6 && (c.o[1] - 8.0).abs() < 1e-6) {
                    c.r = top_hole / 2.0;
                }
            }
            build(&model, &Options::default())
        };
        // Through a Ø3.4 clearance hole the screw holds the top plate on.
        let r = setup(3.4);
        assert_eq!(r.stats.excluded_internal_fasteners, 0);
        // Under a Ø8 hole it holds only the part to buy together.
        let r = setup(8.0);
        assert_eq!(r.stats.excluded_internal_fasteners, 1);
        let screws = r.bom.iter().find(|l| l.names.iter().any(|n| n == "M3x8 SHCS")).expect("the other M3x8");
        assert_eq!(screws.qty, 1);
    }

    #[test]
    fn a_thread_in_a_part_to_buy_too_shallow_for_a_longer_screw_is_only_noted() {
        // As `a_screw_proposed_into_a_shallow_thread_is_checked_like_a_modelled_one`,
        // but the base plate is to buy: its 1.5 mm thread is as the vendor
        // made it, and the M3 × 4 engages all a stock length can.
        let mut model = fixture();
        for p in model.products.iter_mut().filter(|p| p.name == "Base plate") {
            for c in p.geom.cyls.iter_mut().filter(|c| c.concave && (c.r - 1.25).abs() < 1e-6) {
                let (a, b) = ((2.5 - c.o[2]) / c.d[2], (4.0 - c.o[2]) / c.d[2]);
                (c.t0, c.t1) = (a.min(b), a.max(b));
            }
            p.geom.bbox.min[2] = -3.0;
        }
        let gone = model.instances.iter().position(|i| model.products[i.product].name == "M3x8 SHCS" && i.xf.t[0] < 0.0).unwrap();
        model.instances.remove(gone);
        buy(&mut model, |m, i| m.products[i.product].name == "Base plate");
        let r = build(&model, &Options::default());
        let joint = r.joints.iter().find(|j| j.choice.as_deref() == Some("M3 screw into thread")).expect("the emptied joint");
        assert_eq!(joint.hardware.iter().find(|g| g.kind == Kind::Screw).unwrap().length, 4.0);
        let said: Vec<_> = r.issues.iter().filter(|i| i.joints.contains(&joint.id)).map(|i| (i.severity, i.message.as_str())).collect();
        assert!(said.iter().all(|(s, _)| *s < Severity::Warning), "{said:#?}");
        // The modelled one beside it bottoms out; the shorter one it is
        // offered leaves nothing to warn about.
        let fix = r.joints.iter().flat_map(|j| &j.fixes).next().expect("a fix for the modelled one");
        assert_eq!(fix.alternatives[1], "M3 × 4 socket head cap screw instead", "{:?}", fix.alternatives);
        let r = build(&model, &choosing(&r, "M3 × 4 socket head cap screw instead"));
        assert!(!r.issues.iter().any(|i| i.message.contains("past the end") || i.message.contains("overlaps only")), "{:#?}", r.issues);
        assert!(r.issues.iter().any(|i| i.severity == Severity::Info && i.message.contains("the most a stock length can")), "{:#?}", r.issues);
        // Its depth is the vendor's, but its thread is not modelled.
        assert!(r.issues.iter().any(|i| i.message.contains("The thread-sized hole in Base plate is only") && i.message.contains("Its thread is not modelled: check that it comes tapped M3.")), "{:#?}", r.issues);
    }

    #[test]
    fn an_assembly_to_buy_is_one_part_line() {
        let mut model = fixture();
        buy(&mut model, |m, i| matches!(m.products[i.product].name.as_str(), "Base plate" | "Controller PCB"));
        let r = build(&model, &Options::default());
        let first = &r.parts[0];
        assert_eq!((first.name.as_str(), first.qty, first.buy), ("Servo", 1, true));
        assert_eq!(first.instances.len(), 2);
        let rest: Vec<_> = r.parts[1..].iter().map(|p| (p.name.as_str(), p.buy)).collect();
        assert_eq!(rest, [("Top plate", false), ("Pivot bracket", false), ("Link", false), ("Rocker", false)]);
    }

    #[test]
    fn a_shoulder_short_of_its_stack_can_be_swapped_for_one_that_clears_it() {
        let mut model = fixture();
        rename(&mut model, "D2.5xM2x8 shoulder screw", "D2.5xM2x6 shoulder screw");
        let r = build(&model, &Options::default());
        let fix = &r.joints.iter().flat_map(|j| &j.fixes).next().expect("a fix").alternatives;
        assert_eq!(fix[1], "Ø2.5 × 8 shoulder screw, M2 thread instead", "{fix:?}");

        let r = build(&model, &choosing(&r, "Ø2.5 × 8 shoulder screw, M2 thread instead"));
        assert!(!r.issues.iter().any(|i| i.severity >= Severity::Warning && i.message.contains("shoulder")), "{:#?}", r.issues);
        // It ends flush, so the lock nut moves with it and is backed off.
        assert!(r.issues.iter().any(|i| i.message.contains("Ø2.5 × 8 shoulder screw, M2 thread (replacing D2.5xM2x6 shoulder screw)") && i.message.contains("backed off")), "{:#?}", r.issues);
        for name in ["D2.5xM2x6 shoulder screw", "M2 lock nut"] {
            assert!(r.instances.iter().find(|i| i.name == name).unwrap().replaced, "{name}");
        }
        let proposed: Vec<_> = r.bom.iter().filter(|l| l.source == "proposed" && l.joints.contains(&8)).map(|l| l.description.as_str()).collect();
        assert_eq!(proposed, ["Ø2.5 × 8 shoulder screw, M2 thread", "M2 lock nut"], "{:#?}", r.bom);
    }

    #[test]
    fn a_plain_nut_that_would_clamp_a_pivot_can_be_swapped_for_a_lock_nut() {
        let mut model = fixture();
        rename(&mut model, "M2 lock nut", "M2 hex nut");
        let r = build(&model, &Options::default());
        let r = build(&model, &choosing(&r, "M2 lock nut instead, backed off"));
        assert!(!r.issues.iter().any(|i| i.severity >= Severity::Warning && i.message.contains("shoulder")), "{:#?}", r.issues);
        assert!(r.issues.iter().any(|i| i.message.contains("the M2 lock nut replacing M2 hex nut cannot be tightened down")), "{:#?}", r.issues);
        // The screw stays as modelled.
        assert!(!r.instances.iter().find(|i| i.name == "D2.5xM2x8 shoulder screw").unwrap().replaced);
        assert!(r.instances.iter().find(|i| i.name == "M2 hex nut").unwrap().replaced);
    }

    #[test]
    fn a_screw_with_nothing_to_hold_it_can_be_given_a_nut() {
        let mut model = fixture();
        let gone = model.instances.iter().position(|i| model.products[i.product].name == "ISO 4032 M3 nut" && i.xf.t[1] < 0.0).unwrap();
        model.instances.remove(gone);
        let r = build(&model, &Options::default());
        assert!(r.issues.iter().any(|i| i.message.contains("No threaded anchor")));
        let r = build(&model, &choosing(&r, "Add an M3 nut"));
        assert!(!r.issues.iter().any(|i| i.message.contains("No threaded anchor")), "{:#?}", r.issues);
        assert!(!r.instances.iter().any(|i| i.replaced));
        // On the same line as the nut proposed for the empty corner.
        let line = r.bom.iter().find(|l| l.source == "proposed" && l.description == "M3 nut").expect("a proposed nut");
        assert_eq!(line.qty, 2, "{:#?}", r.bom);
        // Where the screw leaves a blind hole, no nut goes on past it.
        for c in model.products.iter_mut().flat_map(|p| &mut p.geom.cyls) {
            c.closed = [true; 2];
        }
        let r = build(&model, &Options::default());
        assert!(r.issues.iter().any(|i| i.message.contains("No threaded anchor")));
        assert!(!r.joints.iter().flat_map(|j| &j.fixes).flat_map(|f| &f.alternatives).any(|a| a.contains("M3 nut")), "{:#?}", r.joints.iter().map(|j| &j.fixes).collect::<Vec<_>>());
    }

    #[test]
    fn a_choice_replaces_the_proposed_hardware_of_its_connection() {
        let r = build(&fixture(), &Options::default());
        let pivot = r.joints.iter().find(|j| j.motion == Motion::Pivot && !j.alternatives.is_empty()).expect("the empty pivot");
        assert!(pivot.alternatives[0].contains("shoulder screw"), "{:?}", pivot.alternatives);
        let plain = pivot.alternatives.iter().find(|a| a.ends_with("screw + lock nut") && !a.contains("shoulder")).expect("a plain screw and lock nut");

        let options = Options { choices: [(pivot.connection.clone(), vec![plain.clone()])].into(), ..Default::default() };
        let r = build(&fixture(), &options);
        let joint = &r.joints[pivot.id];
        assert_eq!(joint.choice.as_ref(), Some(plain));
        assert!(joint.hardware.iter().all(|g| g.shoulder.is_none()), "{:?}", joint.hardware);
        assert!(joint.hardware.iter().any(|g| g.kind == Kind::Nut && g.style == Some("lock")));
        assert!(!r.bom.iter().any(|l| l.source == "proposed" && l.description.contains("shoulder")), "{:#?}", r.bom);
        // The pivot is still a pivot, said without a shoulder screw to excuse.
        assert!(r.issues.iter().any(|i| i.message.contains("taken to turn about this axis: a plain")), "{:#?}", r.issues);

        // An unknown choice falls back to the likeliest.
        let options = Options { choices: [(pivot.connection.clone(), vec!["M9 nonsense".to_owned()])].into(), ..Default::default() };
        assert_eq!(build(&fixture(), &options).joints[pivot.id].choice, pivot.choice);

        // A fixed stack with a nut can take a lock nut instead.
        let corner = r.joints.iter().find(|j| j.choice.as_deref() == Some("M3 screw + nut")).expect("the empty corner");
        let options = Options { choices: [(corner.connection.clone(), vec!["M3 screw + lock nut".to_owned()])].into(), ..Default::default() };
        let r = build(&fixture(), &options);
        assert!(r.bom.iter().any(|l| l.source == "proposed" && l.description == "M3 lock nut"), "{:#?}", r.bom);
    }

    /// Two plates `gap` apart with Ø3.4 holes at the corners of 80 x 40, and
    /// a column of two stacked 20 mm male-female M2.5 standoffs at (0, 0) and
    /// (80, 0), stud up, female end down on the lower plate. The holes at
    /// y = 40 are empty. `nut` puts an M2.5 nut on the stud at (80, 0).
    fn bench(upper_thickness: f64, nut: bool) -> Model {
        use crate::model::{Cyl, Instance, PartGeom, Product};
        let geom = |cyls: Vec<Cyl>, points: Vec<V3>| {
            let mut bbox = Aabb::EMPTY;
            points.iter().for_each(|&p| bbox.grow(p));
            PartGeom { faces: Vec::new(), cyls, traps: Vec::new(), points, bbox, solids: 1, wire: None }
        };
        let cyl = |o: V3, r: f64, t0: f64, t1: f64, concave: bool| Cyl { o, d: [0.0, 0.0, 1.0], r, t0, t1, concave, pitch: None, closed: [false; 2] };
        let ring = |n: usize, r: f64, z: f64| -> Vec<V3> {
            (0..n).map(|k| std::f64::consts::TAU * k as f64 / n as f64).map(|a| [r * a.cos(), r * a.sin(), z]).collect()
        };
        let corners = [(0.0, 0.0), (80.0, 0.0), (0.0, 40.0), (80.0, 40.0)];
        let plate = |t: f64| {
            let holes = corners.iter().map(|&(x, y)| cyl([x, y, 0.0], 1.7, 0.0, t, true)).collect();
            geom(holes, vec![[-10.0, -10.0, 0.0], [90.0, 50.0, t]])
        };
        // Body z 0..20, its female thread at the top; the stud z -6..0.
        let standoff = geom(
            vec![cyl([0.0; 3], 1.25, -6.0, 0.0, false), cyl([0.0; 3], 1.0, 15.0, 20.0, true)],
            [ring(6, 2.598, 0.0), ring(6, 2.598, 20.0), ring(12, 1.25, -6.0), ring(12, 1.0, 20.0)].concat(),
        );
        let hex_nut = geom(vec![cyl([0.0; 3], 1.025, 0.0, 2.0, true)], [ring(6, 2.887, 0.0), ring(6, 2.887, 2.0), ring(12, 1.025, 0.0)].concat());
        let products = vec![
            Product { name: "Lower plate".into(), geom: plate(2.0) },
            Product { name: "Upper plate".into(), geom: plate(upper_thickness) },
            Product { name: "Hex Standoff - Male-Female - M2.5 20mm".into(), geom: standoff },
            Product { name: "ISO 4032 M2.5 nut".into(), geom: hex_nut },
        ];
        let upright = |at: V3| Xform::from_axes(at, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        // Turned over, so the female end is at the bottom.
        let over = |at: V3| Xform::from_axes(at, [1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]);
        let mut instances = Vec::new();
        let mut place = |product: usize, xf: Xform| {
            let n = instances.len() as u64;
            instances.push(Instance { product, name: products[product].name.clone(), path: vec!["Bench".into()], occurrence: vec![1, 100 + n], xf });
        };
        place(0, upright([0.0, 0.0, -2.0]));
        place(1, upright([0.0, 0.0, 40.0]));
        for (x, y) in &corners[..2] {
            place(2, over([*x, *y, 20.0]));
            place(2, over([*x, *y, 40.0]));
        }
        if nut {
            place(3, upright([80.0, 0.0, 40.0 + upper_thickness]));
        }
        Model { products, instances, scale: 1.0 }
    }

    #[test]
    fn standoff_ends_get_what_fastens_them() {
        let r = build(&bench(2.0, true), &Options::default());
        let qty = |description: &str, source: &str| r.bom.iter().find(|l| l.description == description && l.source == source).map(|l| l.qty);
        assert_eq!(qty("M2.5 × 20 male-female hex standoff", "name"), Some(4));
        // A stud in a standoff mates the two, so each column is one joint: a
        // screw up through the lower plate into it, a nut on its stud where
        // that comes out of the upper plate -- unless one is there already.
        let modelled: Vec<_> = r.joints.iter().filter(|j| !j.fasteners.is_empty()).collect();
        assert_eq!(modelled.len(), 2, "{:#?}", r.joints);
        assert!(modelled.iter().all(|j| j.holes.len() == 2));
        let kinds = |j: &Joint| {
            let mut k: Vec<Kind> = j.hardware.iter().map(|g| g.kind).collect();
            k.sort();
            k
        };
        assert_eq!(kinds(modelled[0]), [Kind::Screw, Kind::Nut]);
        assert_eq!(kinds(modelled[1]), [Kind::Screw]);
        let screw = modelled[0].hardware.iter().find(|g| g.kind == Kind::Screw).unwrap();
        assert_eq!((screw.at, screw.dir, screw.length), ([0.0, 0.0, -2.0], [0.0, 0.0, 1.0], 6.0));
        let nut = modelled[0].hardware.iter().find(|g| g.kind == Kind::Nut).unwrap();
        assert_eq!(nut.at, [0.0, 0.0, 42.0]);
        assert!(!r.issues.iter().any(|i| i.message.contains("is unverified")), "{:#?}", r.issues);
    }

    #[test]
    fn holes_spaced_like_a_standoff_column_get_one() {
        let r = build(&bench(2.0, true), &Options::default());
        let qty = |description: &str, source: &str| r.bom.iter().find(|l| l.description == description && l.source == source).map(|l| l.qty);
        assert_eq!(qty("M2.5 × 20 male-female hex standoff", "proposed"), Some(4));
        // Two modelled columns and two copies take a screw each; the copies
        // take a nut each as well, even where the original has one modelled.
        assert_eq!(qty("M2.5 × 6 screw", "proposed"), Some(4));
        assert_eq!(qty("M2.5 nut", "proposed"), Some(3));
        let copies: Vec<_> = r.joints.iter().filter(|j| j.fasteners.is_empty()).collect();
        assert_eq!(copies.len(), 2);
        for j in &copies {
            assert_eq!(j.motion, Motion::Fixed);
            let posts: Vec<&Ghost> = j.hardware.iter().filter(|g| g.kind == Kind::Standoff).collect();
            assert_eq!(posts.len(), 2);
            assert!(posts.iter().all(|g| g.length == 20.0 && g.stud == 6.0 && g.at[1] == 40.0 && g.dir == [0.0, 0.0, 1.0]));
        }
        assert_eq!(r.stats.open_holes, 0);
        // Holes that differ from the column's are left to the usual proposal.
        let mut model = bench(2.0, true);
        for c in &mut model.products[1].geom.cyls[2..] {
            c.r = 1.45;
        }
        let r = build(&model, &Options::default());
        assert!(!r.bom.iter().any(|l| l.kind == Kind::Standoff && l.source == "proposed"), "{:#?}", r.bom);
    }

    #[test]
    fn a_stud_too_short_for_its_nut_is_flagged() {
        let r = build(&bench(5.0, false), &Options::default());
        assert!(r.issues.iter().any(|i| i.severity == Severity::Warning && i.message.contains("stands only 1 mm proud of Upper plate")), "{:#?}", r.issues);
    }

    /// A board on four hex spacers over a plate, as a board's mounting kit
    /// draws it: a short screw down through the board into each spacer, whose
    /// bore is drawn at clearance size. `screw` is the screw's length; the
    /// spacers are 6.3 mm, the board 1.6 and the plate 2.
    fn board_on_spacers(screw: f64) -> Model {
        use crate::model::{Cyl, Instance, PartGeom, Product};
        let geom = |cyls: Vec<Cyl>, points: Vec<V3>| {
            let mut bbox = Aabb::EMPTY;
            points.iter().for_each(|&p| bbox.grow(p));
            PartGeom { faces: Vec::new(), cyls, traps: Vec::new(), points, bbox, solids: 1, wire: None }
        };
        let cyl = |o: V3, r: f64, t0: f64, t1: f64, concave: bool| Cyl { o, d: [0.0, 0.0, 1.0], r, t0, t1, concave, pitch: None, closed: [false; 2] };
        let ring = |n: usize, r: f64, z: f64| -> Vec<V3> {
            (0..n).map(|k| std::f64::consts::TAU * k as f64 / n as f64).map(|a| [r * a.cos(), r * a.sin(), z]).collect()
        };
        let corners = [(0.0, 0.0), (37.0, 0.0), (0.0, 28.0), (37.0, 28.0)];
        let sheet = |d: f64, t: f64| geom(corners.iter().map(|&(x, y)| cyl([x, y, 0.0], d / 2.0, 0.0, t, true)).collect(), vec![[-10.0, -10.0, 0.0], [60.0, 40.0, t]]);
        let spacer = geom(vec![cyl([0.0; 3], 1.45, 0.0, 6.3, true)], [ring(6, 2.829, 0.0), ring(6, 2.829, 6.3), ring(12, 1.45, 0.0)].concat());
        // Tip at z 0, head on top.
        let screw_geom = geom(
            vec![cyl([0.0; 3], 1.25, 0.0, screw, false), cyl([0.0; 3], 2.25, screw, screw + 2.5, false)],
            [ring(12, 1.25, 0.0), ring(12, 2.25, screw), ring(12, 2.25, screw + 2.5)].concat(),
        );
        let products = vec![
            Product { name: "Base Plate".into(), geom: sheet(2.9, 2.0) },
            Product { name: "PCB".into(), geom: sheet(2.5, 1.6) },
            Product { name: "Corps001".into(), geom: spacer },
            Product { name: format!("M2.5x{screw}-Vis"), geom: screw_geom },
        ];
        let at = |p: V3| Xform::from_axes(p, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        let mut instances = Vec::new();
        let mut place = |product: usize, xf: Xform| {
            let n = instances.len() as u64;
            instances.push(Instance { product, name: products[product].name.clone(), path: vec!["Robot".into()], occurrence: vec![1, 100 + n], xf });
        };
        // Plate z -2..0, spacers 0..6.3, board 6.3..7.9, screw heads on the board.
        place(0, at([0.0, 0.0, -2.0]));
        place(1, at([0.0, 0.0, 6.3]));
        for &(x, y) in &corners {
            place(2, at([x, y, 0.0]));
            place(3, at([x, y, 7.9 - screw]));
        }
        Model { products, instances, scale: 1.0 }
    }

    #[test]
    fn a_spacer_a_screw_stops_in_is_a_standoff_fastened_from_below() {
        let r = build(&board_on_spacers(4.0), &Options::default());
        let post = r.bom.iter().find(|l| l.names.contains(&"Corps001".to_owned())).expect("Corps001 in the BOM");
        assert_eq!((post.kind, post.qty, post.description.as_str()), (Kind::Standoff, 4, "M2.5 × 6 female-female hex standoff"));
        assert!(!r.issues.iter().any(|i| i.message.contains("No threaded anchor")), "{:#?}", r.issues);
        assert!(r.issues.iter().any(|i| i.message.contains("taken to be a female-female M2.5 standoff") && i.joints.len() == 4));
        // Each spacer's bottom end gets a screw up through the plate: 2 mm of
        // plate, then short of the 2.4 mm the top screw takes of the 6.3.
        let proposed: Vec<_> = r.bom.iter().filter(|l| l.source == "proposed").collect();
        assert_eq!(proposed.len(), 1, "{proposed:#?}");
        assert_eq!((proposed[0].kind, proposed[0].qty, proposed[0].length), (Kind::Screw, 4, Some(5.0)));
        for g in &proposed[0].hardware {
            assert!((g.at[2] + 2.0).abs() < 1e-6 && g.dir[2] > 0.999, "{g:#?}");
        }
    }

    #[test]
    fn a_spacer_a_screw_passes_right_through_stays_a_spacer() {
        // M2.5x12: through board, spacer and plate, and out 2.1 mm below.
        let r = build(&board_on_spacers(12.0), &Options::default());
        let post = r.bom.iter().find(|l| l.names.contains(&"Corps001".to_owned())).expect("Corps001 in the BOM");
        assert_eq!(post.kind, Kind::Spacer);
        assert!(!r.bom.iter().any(|l| l.source == "proposed" && l.kind == Kind::Screw), "{:#?}", r.bom);
    }
}

