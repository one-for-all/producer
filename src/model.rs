//! From STEP records to the two things the analysis works on: the **assembly
//! tree** (which part sits where) and, per part, the **cylinders** of its
//! boundary -- every hole and every shaft is one.
//!
//! Only analytic geometry is read. A hole is a `CYLINDRICAL_SURFACE` whose face
//! looks inward, and its extent comes from the vertices and circles bounding
//! it; nothing is tessellated here. The splines read are helices, which mark
//! a modelled thread: bounding such a face, its crest or root, and between
//! spline flanks, a sharp crest no face lies on (`Ctx::sharp_threads`).

use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;

use crate::geom::*;
use crate::mesh::SplineCurve;
use crate::step::{Param, StepFile};

/// A full (360 degree) cylindrical face of a part, in the part's own frame.
/// The surface runs from `o + d*t0` to `o + d*t1`.
#[derive(Clone, Debug)]
pub struct Cyl {
    pub o: V3,
    pub d: V3,
    pub r: f64,
    pub t0: f64,
    pub t1: f64,
    /// Material is outside: a hole. Otherwise a shaft or boss.
    pub concave: bool,
    /// The pitch, when this is the crest or root of a thread modelled as real
    /// helical geometry; `None` for a plain hole or shaft.
    pub pitch: Option<f64>,
    /// For a hole: whether it is closed at `t0` and at `t1` by a face bounded
    /// by its rim alone -- a flat floor, a drill point. That end is blind:
    /// nothing goes on past it.
    pub closed: [bool; 2],
}

impl Cyl {
    pub fn len(&self) -> f64 {
        self.t1 - self.t0
    }
}

/// A hexagonal pocket a nut sits captive in, in the part's own frame: a blind
/// pocket of flat sides, whose floor the screw comes up through. Seen from its
/// flat faces alone, so it is found even where the bore under it is not (a
/// bore opened into a neighbouring cut-out is no hole).
#[derive(Clone, Debug)]
pub struct Trap {
    /// On the axis, at the floor.
    pub o: V3,
    /// Unit, out of the pocket: from the floor toward the mouth.
    pub d: V3,
    /// Width across flats.
    pub across: f64,
    /// From the floor to the mouth.
    pub depth: f64,
    /// How far the part goes on past the floor, round the axis: what a screw
    /// passes through on its way to the nut.
    pub under: f64,
}

/// A face of a part and the items above it that may carry its colour.
#[derive(Clone, Copy)]
pub struct FaceRef {
    pub face: u64,
    pub shell: u64,
    pub solid: u64,
}

pub struct PartGeom {
    /// Every boundary face, for `mesh` to triangulate.
    pub faces: Vec<FaceRef>,
    pub cyls: Vec<Cyl>,
    pub traps: Vec<Trap>,
    /// Boundary samples: every vertex, plus points along every circular edge.
    /// Enough to bound the part in any orientation.
    pub points: Vec<V3>,
    pub bbox: Aabb,
    pub solids: usize,
    /// A round section swept along a curve -- one curved side between two
    /// flat circular ends -- is a wire, and this is its diameter. A straight
    /// one is a plain cylinder, as much a rod or a pin, and is not taken for one.
    pub wire: Option<f64>,
}

pub struct Product {
    pub name: String,
    pub geom: PartGeom,
}

/// One placed occurrence of a product.
pub struct Instance {
    pub product: usize,
    pub name: String,
    /// Names of the sub-assemblies it sits in, outermost first.
    pub path: Vec<String>,
    /// Definition at the root, then usage IDs. Names alone cannot distinguish
    /// repeated occurrences of the same subassembly.
    pub occurrence: Vec<u64>,
    pub xf: Xform,
}

pub struct Model {
    pub products: Vec<Product>,
    pub instances: Vec<Instance>,
    /// Millimetres per file unit.
    pub scale: f64,
}

pub fn load(file: &StepFile) -> Model {
    let scale = length_scale(file);
    let ctx = Ctx { file, scale };

    // What each PRODUCT_DEFINITION_SHAPE describes (a product definition, or
    // one usage of it inside an assembly), and the representations hung on it.
    let mut shapes_of: HashMap<u64, Vec<u64>> = HashMap::new();
    for &pds in file.ids("PRODUCT_DEFINITION_SHAPE") {
        if let Some(target) = file.first(pds).and_then(|r| r.r(2)) {
            shapes_of.entry(target).or_default().push(pds);
        }
    }
    let mut reps_of_shape: HashMap<u64, Vec<u64>> = HashMap::new();
    for &sdr in file.ids("SHAPE_DEFINITION_REPRESENTATION") {
        if let Some(r) = file.first(sdr) {
            if let (Some(pds), Some(rep)) = (r.r(0), r.r(1)) {
                reps_of_shape.entry(pds).or_default().push(rep);
            }
        }
    }
    let reps_of = |target: u64| -> Vec<u64> {
        shapes_of
            .get(&target)
            .into_iter()
            .flatten()
            .flat_map(|pds| reps_of_shape.get(pds).into_iter().flatten().copied())
            .collect()
    };

    // A part's solids often hang off a second representation tied to the first
    // by a plain SHAPE_REPRESENTATION_RELATIONSHIP.
    let mut linked: HashMap<u64, Vec<u64>> = HashMap::new();
    for &rel in file.ids("SHAPE_REPRESENTATION_RELATIONSHIP") {
        let Some(entity) = file.get(rel) else { continue };
        if entity.records.len() != 1 {
            continue; // the complex form places a child; handled below
        }
        if let (Some(a), Some(b)) = (entity.records[0].r(2), entity.records[0].r(3)) {
            linked.entry(a).or_default().push(b);
            linked.entry(b).or_default().push(a);
        }
    }

    // Placement of each assembly usage.
    let mut placement_of: HashMap<u64, u64> = HashMap::new();
    for &cdsr in file.ids("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") {
        let Some(r) = file.first(cdsr) else { continue };
        let (Some(rel), Some(pds)) = (r.r(0), r.r(1)) else { continue };
        if let Some(usage) = file.first(pds).and_then(|r| r.r(2)) {
            placement_of.insert(usage, rel);
        }
    }

    let mut children: HashMap<u64, Vec<(u64, Xform, String, u64)>> = HashMap::new();
    let mut is_child: HashSet<u64> = HashSet::new();
    for &usage in file.ids("NEXT_ASSEMBLY_USAGE_OCCURRENCE") {
        let Some(r) = file.first(usage) else { continue };
        let (Some(parent), Some(child)) = (r.r(3), r.r(4)) else { continue };
        let xf = placement_of
            .get(&usage)
            .and_then(|&rel| ctx.usage_xform(rel, &reps_of(parent), &reps_of(child)))
            .unwrap_or(Xform::IDENTITY);
        let name = r.s(1).unwrap_or("").to_owned();
        children.entry(parent).or_default().push((child, xf, name, usage));
        is_child.insert(child);
    }

    let mut definitions: Vec<u64> = file.ids("PRODUCT_DEFINITION").to_vec();
    definitions.extend_from_slice(file.ids("PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS"));
    definitions.sort_unstable();

    let mut model = Model { products: Vec::new(), instances: Vec::new(), scale };
    let mut product_of: HashMap<u64, Option<usize>> = HashMap::new();

    // Depth-first from each root, carrying the accumulated placement.
    let mut stack: Vec<(u64, Xform, Vec<String>, String, Vec<u64>)> = definitions
        .iter()
        .rev()
        .filter(|pd| !is_child.contains(pd))
        .map(|&pd| (pd, Xform::IDENTITY, Vec::new(), String::new(), vec![pd]))
        .collect();
    while let Some((pd, xf, path, usage_name, occurrence)) = stack.pop() {
        if path.len() > 64 {
            continue; // a reference cycle, which a valid file cannot have
        }
        let product = *product_of.entry(pd).or_insert_with(|| {
            let mut reps = reps_of(pd);
            let mut seen: HashSet<u64> = reps.iter().copied().collect();
            let mut at = 0;
            while at < reps.len() {
                for &other in linked.get(&reps[at]).into_iter().flatten() {
                    if seen.insert(other) {
                        reps.push(other);
                    }
                }
                at += 1;
            }
            let geom = ctx.part_geom(&reps)?;
            model.products.push(Product { name: ctx.product_name(pd), geom });
            Some(model.products.len() - 1)
        });
        let product_name = match product {
            Some(index) => model.products[index].name.clone(),
            None => ctx.product_name(pd),
        };
        if let Some(index) = product {
            let name = if is_real_name(&usage_name) { strip_suffix(&usage_name) } else { product_name.clone() };
            model.instances.push(Instance { product: index, name, path: path.clone(), occurrence: occurrence.clone(), xf });
        }
        for (child, child_xf, name, usage) in children.get(&pd).into_iter().flatten().rev() {
            let mut child_path = path.clone();
            child_path.push(product_name.clone());
            let mut child_occurrence = occurrence.clone();
            child_occurrence.push(*usage);
            stack.push((*child, xf.then(child_xf), child_path, name.clone(), child_occurrence));
        }
    }
    model
}

/// A usage name worth showing: exporters that have nothing to say write an
/// empty string or a bare counter.
fn is_real_name(name: &str) -> bool {
    !name.is_empty() && !name.chars().all(|c| c.is_ascii_digit())
}

/// `Bracket:2` and `Bracket` are the same part; the suffix is the CAD
/// system numbering its occurrences.
pub fn strip_suffix(name: &str) -> String {
    match name.rsplit_once(':') {
        Some((head, tail)) if !head.is_empty() && !tail.is_empty() && tail.chars().all(|c| c.is_ascii_digit()) => {
            head.trim().to_owned()
        }
        _ => name.trim().to_owned(),
    }
}

fn length_scale(file: &StepFile) -> f64 {
    let Some(&unit) = file.ids("LENGTH_UNIT").first() else { return 1.0 };
    if let Some(conv) = file.rec(unit, "CONVERSION_BASED_UNIT") {
        let name = conv.s(0).unwrap_or("").to_ascii_uppercase();
        return if name.contains("INCH") {
            25.4
        } else if name.contains("FOOT") {
            304.8
        } else {
            1.0
        };
    }
    match file.rec(unit, "SI_UNIT").map(|si| si.s(0)) {
        Some(Some("MILLI")) => 1.0,
        Some(Some("CENTI")) => 10.0,
        Some(Some("DECI")) => 100.0,
        Some(Some("MICRO")) => 1e-3,
        Some(None) => 1000.0, // bare metres
        _ => 1.0,
    }
}

pub(crate) struct Ctx<'a> {
    pub(crate) file: &'a StepFile,
    pub(crate) scale: f64,
}

/// One cylindrical face as found, before faces of the same cylinder are merged.
struct CylFace {
    o: V3,
    d: V3,
    r: f64,
    t0: f64,
    t1: f64,
    sweep: f64,
    concave: bool,
    pitch: Option<f64>,
}

/// A stretch of helix: an edge winding round an axis at a steady distance
/// `r` from it, climbing from `lo` to `hi` along it.
struct Helix {
    r: f64,
    turns: f64,
    lo: f64,
    hi: f64,
}

/// A spline edge of a part, with the surfaces of the faces either side of
/// it and whether each face runs with its surface's normal (`same_sense`).
struct CurvedEdge {
    spline: SplineCurve,
    /// Its two ends, and a point of the curve between them.
    at: [V3; 3],
    faces: Vec<(u64, bool)>,
    /// One of its faces is flat, so it is no helix.
    flat: bool,
}

/// Helices round one axis at one radius: a thread's crest or its root.
struct Band {
    axis: usize,
    r: f64,
    turns: f64,
    rise: f64,
    lo: f64,
    hi: f64,
    edges: Vec<usize>,
}

impl Band {
    fn pitch(&self) -> f64 {
        self.rise / self.turns
    }
}

struct Circle {
    frame: Xform,
    r: f64,
}

/// A face bounded by one circle and nothing else -- a disc, a drill point's
/// cone, a dome: it closes a hole whose rim is that circle.
struct Cap {
    /// The circle's centre and axis.
    c: V3,
    n: V3,
    r: f64,
}

impl Cap {
    fn same(&self, other: &Cap) -> bool {
        let tol = 1e-4 * self.r.max(1.0);
        norm(sub(self.c, other.c)) < tol && dot(self.n, other.n).abs() > 1.0 - 1e-9 && (self.r - other.r).abs() < tol
    }
}

/// Mark each end of a hole that a cap closes: a blind hole's floor.
fn close_blind_ends(cyls: &mut [Cyl], caps: &[Cap]) {
    for c in cyls.iter_mut().filter(|c| c.concave) {
        for (end, t) in [c.t0, c.t1].into_iter().enumerate() {
            let rim = Cap { c: add(c.o, mul(c.d, t)), n: c.d, r: c.r };
            c.closed[end] = caps.iter().any(|cap| cap.same(&rim));
        }
    }
}

impl Ctx<'_> {
    fn product_name(&self, pd: u64) -> String {
        let f = self.file;
        let name = f
            .first(pd)
            .and_then(|r| r.r(2))
            .and_then(|formation| f.first(formation)?.r(2))
            .and_then(|product| {
                let r = f.first(product)?;
                [r.s(1), r.s(0)].into_iter().flatten().find(|s| !s.is_empty()).map(str::to_owned)
            });
        strip_suffix(&name.unwrap_or_else(|| "unnamed".into()))
    }

    pub(crate) fn point(&self, id: u64) -> Option<V3> {
        let c = self.file.first(id)?.l(1);
        let get = |i: usize| c.get(i).and_then(Param::as_f64).unwrap_or(0.0) * self.scale;
        (!c.is_empty()).then(|| [get(0), get(1), get(2)])
    }

    pub(crate) fn direction(&self, id: u64) -> Option<V3> {
        let c = self.file.first(id)?.l(1);
        let get = |i: usize| c.get(i).and_then(Param::as_f64).unwrap_or(0.0);
        unit([get(0), get(1), get(2)])
    }

    /// An AXIS2_PLACEMENT_3D as the map out of the frame it defines.
    pub(crate) fn placement(&self, id: u64) -> Option<Xform> {
        let r = self.file.rec(id, "AXIS2_PLACEMENT_3D")?;
        let origin = self.point(r.r(1)?)?;
        let z = r.r(2).and_then(|d| self.direction(d)).unwrap_or([0.0, 0.0, 1.0]);
        let hint = r.r(3).and_then(|d| self.direction(d)).unwrap_or([1.0, 0.0, 0.0]);
        let x = unit(sub(hint, mul(z, dot(hint, z))))
            .or_else(|| unit(cross([0.0, 1.0, 0.0], z)))
            .or_else(|| unit(cross([1.0, 0.0, 0.0], z)))?;
        Some(Xform::from_axes(origin, x, cross(z, x), z))
    }

    fn rep_items(&self, rep: u64) -> Vec<u64> {
        self.file
            .get(rep)
            .into_iter()
            .flat_map(|e| e.records.iter())
            .find(|r| r.kind.ends_with("REPRESENTATION") && r.args.len() >= 2)
            .map(|r| r.refs(1).collect())
            .unwrap_or_default()
    }

    /// Where a child sits in its parent, from the relationship a
    /// CONTEXT_DEPENDENT_SHAPE_REPRESENTATION points at.
    ///
    /// The transformation names two placements and the standard leaves the
    /// direction to convention. The usual one (OpenCascade, and what most CAD
    /// systems write) is that the second is where the first lands, giving
    /// `P2 * P1^-1`; some writers list the parent's placement first, which
    /// shows as the first item belonging to the parent's representation and
    /// the second to the child's.
    fn usage_xform(&self, rel: u64, parent_reps: &[u64], child_reps: &[u64]) -> Option<Xform> {
        let op = self.file.rec(rel, "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")?.r(0)?;
        let idt = self.file.rec(op, "ITEM_DEFINED_TRANSFORMATION")?;
        let (i1, i2) = (idt.r(2)?, idt.r(3)?);
        let (p1, p2) = (self.placement(i1)?, self.placement(i2)?);
        let within = |reps: &[u64], item: u64| reps.iter().any(|&rep| self.rep_items(rep).contains(&item));
        let swapped = within(parent_reps, i1)
            && !within(parent_reps, i2)
            && within(child_reps, i2)
            && !within(child_reps, i1);
        Some(if swapped { p1.then(&p2.inverse()) } else { p2.then(&p1.inverse()) })
    }

    /// The boundary geometry of the solids in these representations, or `None`
    /// when there are none (a pure sub-assembly).
    fn part_geom(&self, reps: &[u64]) -> Option<PartGeom> {
        let f = self.file;
        let mut faces: Vec<FaceRef> = Vec::new();
        let mut solids = 0;
        for &rep in reps {
            for item in self.rep_items(rep) {
                let Some(r) = f.first(item) else { continue };
                let shells: Vec<u64> = match r.kind {
                    "MANIFOLD_SOLID_BREP" | "FACETED_BREP" => r.r(1).into_iter().collect(),
                    "BREP_WITH_VOIDS" => r.r(1).into_iter().chain(r.refs(2)).collect(),
                    "SHELL_BASED_SURFACE_MODEL" => r.refs(1).collect(),
                    _ => continue,
                };
                solids += 1;
                for mut shell in shells {
                    if let Some(oriented) = f.rec(shell, "ORIENTED_CLOSED_SHELL") {
                        shell = oriented.r(2).unwrap_or(shell);
                    }
                    if let Some(r) = f.first(shell) {
                        faces.extend(r.refs(1).map(|face| FaceRef { face, shell, solid: item }));
                    }
                }
            }
        }
        if solids == 0 {
            return None;
        }

        let mut points: Vec<V3> = Vec::new();
        let mut seen_vertices: HashSet<u64> = HashSet::new();
        let mut seen_edges: HashSet<u64> = HashSet::new();
        let mut cyl_faces: Vec<CylFace> = Vec::new();
        let mut caps: Vec<Cap> = Vec::new();
        let mut planes: Vec<PlaneFace> = Vec::new();
        for face in &faces {
            self.face(face.face, &mut points, &mut seen_vertices, &mut seen_edges, &mut cyl_faces, &mut caps);
            planes.extend(self.plane_face(face.face));
        }
        let mut bbox = Aabb::EMPTY;
        for &p in &points {
            bbox.grow(p);
        }
        if bbox.is_empty() {
            return None;
        }
        let traps = find_traps(&planes, &points);
        let wire = if solids == 1 { self.wire(&faces) } else { None };
        let threads = self.sharp_threads(&faces, &cyl_faces);
        cyl_faces.extend(threads);
        let mut cyls = merge_cylinders(cyl_faces);
        close_blind_ends(&mut cyls, &caps);
        Some(PartGeom { faces, cyls, traps, points, bbox, solids, wire })
    }

    /// The diameter of a wire: three faces, two of them flat ends each bounded
    /// by one whole circle of the same radius, the third the side between
    /// them -- one surface with a loop at each end, and not a cylinder or cone.
    fn wire(&self, faces: &[FaceRef]) -> Option<f64> {
        let f = self.file;
        if faces.len() != 3 {
            return None;
        }
        let (mut ends, mut sides) = (Vec::new(), 0);
        for face in faces {
            let fr = f.first(face.face).filter(|r| matches!(r.kind, "ADVANCED_FACE" | "FACE_SURFACE"))?;
            let bounds: Vec<u64> = fr.refs(1).collect();
            match f.kind(fr.r(2)?) {
                "PLANE" => {
                    let [bound] = bounds[..] else { return None };
                    let edges: Vec<u64> = f.first(f.first(bound)?.r(1)?)?.refs(1).collect();
                    let [oriented] = edges[..] else { return None };
                    let er = f.first(f.first(oriented)?.r(3)?)?;
                    if er.r(1) != er.r(2) {
                        return None;
                    }
                    ends.push(self.circle(self.curve(er.r(3)?))?.r);
                }
                "CYLINDRICAL_SURFACE" | "CONICAL_SURFACE" => return None,
                _ if bounds.len() == 2 => sides += 1,
                _ => return None,
            }
        }
        let [a, b] = ends[..] else { return None };
        (sides == 1 && (a - b).abs() <= 1e-3 * a.max(1.0)).then_some(2.0 * a)
    }

    /// A flat face: its outward normal, and the corners of its loops.
    fn plane_face(&self, face: u64) -> Option<PlaneFace> {
        let f = self.file;
        let fr = f.first(face).filter(|r| matches!(r.kind, "ADVANCED_FACE" | "FACE_SURFACE"))?;
        let frame = self.placement(f.rec(fr.r(2)?, "PLANE")?.r(1)?)?;
        let normal = frame.dir([0.0, 0.0, 1.0]);
        let n = if fr.s(3) == Some("F") { mul(normal, -1.0) } else { normal };
        let mut verts = Vec::new();
        for bound in fr.refs(1) {
            let Some(lr) = f.first(bound).and_then(|b| b.r(1)).and_then(|l| f.first(l)) else { continue };
            if lr.kind == "VERTEX_LOOP" {
                verts.extend(lr.r(1).and_then(|v| self.vertex(v)));
                continue;
            }
            for oriented in lr.refs(1) {
                let Some(er) = f.first(oriented).and_then(|o| o.r(3)).and_then(|e| f.first(e)) else { continue };
                verts.extend([er.r(1), er.r(2)].into_iter().flatten().filter_map(|v| self.vertex(v)));
            }
        }
        (!verts.is_empty()).then(|| PlaneFace { n, c: dot(n, frame.t), verts })
    }

    /// The 3D curve under an edge, through the wrappers that pair it with its
    /// parameter-space twins.
    pub(crate) fn curve(&self, mut id: u64) -> u64 {
        for _ in 0..4 {
            match self.file.kind(id) {
                "SURFACE_CURVE" | "SEAM_CURVE" | "INTERSECTION_CURVE" | "TRIMMED_CURVE" => {
                    match self.file.first(id).and_then(|r| r.r(1)) {
                        Some(inner) => id = inner,
                        None => break,
                    }
                }
                _ => break,
            }
        }
        id
    }

    fn circle(&self, id: u64) -> Option<Circle> {
        let r = self.file.rec(id, "CIRCLE")?;
        Some(Circle { frame: self.placement(r.r(1)?)?, r: r.f(2)? * self.scale })
    }

    fn face(
        &self,
        face: u64,
        points: &mut Vec<V3>,
        seen_vertices: &mut HashSet<u64>,
        seen_edges: &mut HashSet<u64>,
        out: &mut Vec<CylFace>,
        caps: &mut Vec<Cap>,
    ) {
        let f = self.file;
        let Some(fr) = f.first(face) else { return };
        if !matches!(fr.kind, "ADVANCED_FACE" | "FACE_SURFACE") {
            return;
        }
        // The circle the face is bounded by, and whether anything else
        // bounds it: one circle alone makes it a cap (`Cap`).
        let mut rim: Option<Cap> = None;
        let mut bounded_otherwise = false;
        let cylinder = fr.r(2).and_then(|s| f.rec(s, "CYLINDRICAL_SURFACE")).and_then(|s| {
            Some((self.placement(s.r(1)?)?, s.f(2)? * self.scale))
        });
        let concave = fr.s(3) == Some("F");

        // For a cylinder: where its boundary sits along the axis, and how far
        // round the circles at each level go.
        let mut ts: Vec<f64> = Vec::new();
        let mut arcs: Vec<(f64, f64)> = Vec::new();
        let mut angles: Vec<f64> = Vec::new();
        // Helical edges on the cylinder: turns made and distance risen.
        let (mut helix_turns, mut helix_rise) = (0.0, 0.0);
        let mut edged = false;

        for bound in fr.refs(1) {
            let Some(lp) = f.first(bound).and_then(|b| b.r(1)) else { continue };
            let Some(lr) = f.first(lp) else { continue };
            if lr.kind == "VERTEX_LOOP" {
                if let Some(p) = lr.r(1).and_then(|v| self.vertex(v)) {
                    points.push(p);
                }
                continue;
            }
            for oriented in lr.refs(1) {
                let Some(edge) = f.first(oriented).and_then(|o| o.r(3)) else {
                    bounded_otherwise = true;
                    continue;
                };
                let Some(er) = f.first(edge) else {
                    bounded_otherwise = true;
                    continue;
                };
                let (Some(v1), Some(v2)) = (er.r(1), er.r(2)) else {
                    bounded_otherwise = true;
                    continue;
                };
                edged = true;
                let (p1, p2) = (self.vertex(v1), self.vertex(v2));
                for (v, p) in [(v1, p1), (v2, p2)] {
                    if let Some(p) = p {
                        if seen_vertices.insert(v) {
                            points.push(p);
                        }
                        if let Some((frame, _)) = &cylinder {
                            let local = frame.inverse().point(p);
                            ts.push(local[2]);
                            angles.push(local[1].atan2(local[0]));
                        }
                    }
                }
                let curve = er.r(3).map(|c| self.curve(c));
                let Some(circle) = curve.and_then(|c| self.circle(c)) else {
                    bounded_otherwise = true;
                    if let (Some((frame, radius)), Some(curve)) = (&cylinder, curve) {
                        if let Some(h) = SplineCurve::read(self, curve).and_then(|s| helix(&s, frame, Some(*radius))) {
                            helix_turns += h.turns;
                            helix_rise += h.hi - h.lo;
                        }
                    }
                    continue;
                };
                // Arcs of one circle may each have a circle record of their own.
                let this = Cap { c: circle.frame.t, n: circle.frame.dir([0.0, 0.0, 1.0]), r: circle.r };
                match &rim {
                    None => rim = Some(this),
                    Some(first) => bounded_otherwise |= !first.same(&this),
                }
                if seen_edges.insert(edge) {
                    // A short arc can belong to an enormous circle. Bounding
                    // the entire circle makes the camera fit empty space.
                    // Cache by edge: separate arcs may share the same curve.
                    let (start, sweep) = match (p1, p2) {
                        (Some(a), Some(b)) => {
                            let to_circle = circle.frame.inverse();
                            let (a, b) = if er.s(4) != Some("F") { (a, b) } else { (b, a) };
                            let (a, b) = (to_circle.point(a), to_circle.point(b));
                            let start = a[1].atan2(a[0]);
                            let sweep = if v1 == v2 || norm(sub(a, b)) < 1e-7 {
                                TAU
                            } else {
                                (b[1].atan2(b[0]) - start).rem_euclid(TAU)
                            };
                            (start, sweep)
                        }
                        _ => (0.0, TAU),
                    };
                    let steps = (12.0 * sweep / TAU).ceil().max(2.0) as usize;
                    for k in 0..=steps {
                        let a = start + sweep * k as f64 / steps as f64;
                        points.push(circle.frame.point([circle.r * a.cos(), circle.r * a.sin(), 0.0]));
                    }
                }
                let Some((frame, radius)) = &cylinder else { continue };
                // Only a rim of this cylinder says how far round the face goes.
                let axis = frame.dir([0.0, 0.0, 1.0]);
                let circle_axis = circle.frame.dir([0.0, 0.0, 1.0]);
                let tol = 1e-4 * radius.max(1.0);
                if dot(axis, circle_axis).abs() < 1.0 - 1e-9
                    || line_dist(circle.frame.t, frame.t, axis) > tol
                    || (circle.r - radius).abs() > tol
                {
                    continue;
                }
                let t = dot(sub(circle.frame.t, frame.t), axis);
                ts.push(t);
                let sweep = match (p1, p2) {
                    (Some(a), Some(b)) if v1 != v2 && norm(sub(a, b)) > tol => {
                        let to_circle = circle.frame.inverse();
                        let (a, b) = (to_circle.point(a), to_circle.point(b));
                        let delta = b[1].atan2(b[0]) - a[1].atan2(a[0]);
                        let forward = er.s(4) != Some("F");
                        (if forward { delta } else { -delta }).rem_euclid(TAU)
                    }
                    _ => TAU,
                };
                arcs.push((t, sweep));
            }
        }
        // A whole sphere (a bearing's ball) has no edge, at most a vertex at
        // a pole: without its surface it would bound to a point.
        if !edged {
            let sphere = fr.r(2).and_then(|s| f.rec(s, "SPHERICAL_SURFACE"));
            if let Some((c, r)) = sphere.and_then(|s| Some((self.placement(s.r(1)?)?.t, s.f(2)? * self.scale))) {
                for d in [-1.0, 0.0, 1.0].into_iter().flat_map(|x| [-1.0, 0.0, 1.0].map(|y| [x, y])) {
                    for z in [-1.0, 0.0, 1.0] {
                        if let Some(u) = unit([d[0], d[1], z]) {
                            points.push(add(c, mul(u, r)));
                        }
                    }
                }
            }
        }

        if cylinder.is_none() && !bounded_otherwise {
            caps.extend(rim);
        }
        let Some((frame, radius)) = cylinder else { return };
        let (Some(t0), Some(t1)) = (
            ts.iter().copied().reduce(f64::min),
            ts.iter().copied().reduce(f64::max),
        ) else {
            return;
        };
        // A face between two helices of a turn or more each is the crest or
        // root of a modelled thread: a band that goes all the way round,
        // although no rim of it does. A single helix is only where a thread
        // starts or runs out on an otherwise plain face.
        let pitch = (helix_turns >= 1.9).then(|| helix_rise / helix_turns);
        // Otherwise the face goes as far round as its fullest rim. With no
        // circular rim at all (a hole through a curved wall) fall back on
        // where its vertices sit: all at one angle means a seam and a full turn.
        let sweep = if pitch.is_some() {
            TAU
        } else if arcs.is_empty() {
            angles.sort_by(f64::total_cmp);
            let mut widest_gap = angles.first().map_or(TAU, |first| first + TAU - angles[angles.len() - 1]);
            for pair in angles.windows(2) {
                widest_gap = widest_gap.max(pair[1] - pair[0]);
            }
            if widest_gap > TAU - 1e-3 { TAU } else { TAU - widest_gap }
        } else {
            let mut levels: HashMap<i64, f64> = HashMap::new();
            for (t, sweep) in arcs {
                *levels.entry((t * 1e3).round() as i64).or_default() += sweep;
            }
            levels.values().copied().fold(0.0, f64::max).min(TAU)
        };
        out.push(CylFace {
            o: frame.t,
            d: frame.dir([0.0, 0.0, 1.0]),
            r: radius,
            t0,
            t1,
            sweep,
            concave,
            pitch,
        });
    }

    /// Threads drawn with a sharp crest -- two spline flanks meeting in an
    /// edge, as some vendors' screws come -- have no face at the crest for
    /// `face` to read, and the shaft seems to stop where the thread starts.
    /// Their edges still show them: helices round one of the part's axes at
    /// two radii, crest and root, of one pitch and a thread's depth apart.
    /// For each such thread this returns the cylinder it is measured by -- a
    /// screw's crest, its major diameter; a tapped hole's, its minor -- as a
    /// face would have given it, unless a face already does. Which it is
    /// comes from the way the faces along the helices look: away from the
    /// axis on a screw, towards it in a hole.
    ///
    /// Deliberately narrow, as a false thread is worse than a missed one: a
    /// lone helix (a spring, a cam groove) or a lead far longer than a thread's
    /// (a knurl, a multi-start lead screw) is no thread.
    fn sharp_threads(&self, faces: &[FaceRef], drawn: &[CylFace]) -> Vec<CylFace> {
        let f = self.file;
        // The part's axes, from its cylinders and its circles, each once:
        // keyed by direction, either way along it, and the point nearest the
        // origin. A line that rounds two ways is tried twice, which is harmless.
        let mut axes: Vec<(V3, V3)> = Vec::new();
        let mut keys: HashSet<[i64; 6]> = HashSet::new();
        let mut add_axis = |o: V3, d: V3| {
            let d = if d.iter().find(|c| c.abs() > 1e-6).is_some_and(|&c| c < 0.0) { mul(d, -1.0) } else { d };
            let foot = sub(o, mul(d, dot(o, d)));
            let [a, b, c] = d.map(|x| (x * 1e6).round() as i64);
            let [x, y, z] = foot.map(|x| (x * 1e3).round() as i64);
            if keys.insert([a, b, c, x, y, z]) {
                axes.push((o, d));
            }
        };
        for c in drawn {
            add_axis(c.o, c.d);
        }
        // Its spline edges, each once, with the faces either side.
        let mut edges: Vec<CurvedEdge> = Vec::new();
        let mut index: HashMap<u64, Option<usize>> = HashMap::new();
        for face in faces {
            let Some(fr) = f.first(face.face).filter(|r| matches!(r.kind, "ADVANCED_FACE" | "FACE_SURFACE")) else { continue };
            let Some(surface) = fr.r(2) else { continue };
            let same_sense = fr.s(3) != Some("F");
            for bound in fr.refs(1) {
                let Some(lr) = f.first(bound).and_then(|b| b.r(1)).and_then(|l| f.first(l)) else { continue };
                if lr.kind != "EDGE_LOOP" {
                    continue;
                }
                for oriented in lr.refs(1) {
                    let Some(edge) = f.first(oriented).and_then(|o| o.r(3)) else { continue };
                    let n = *index.entry(edge).or_insert_with(|| {
                        let er = f.first(edge)?;
                        let curve = self.curve(er.r(3)?);
                        if let Some(circle) = self.circle(curve) {
                            add_axis(circle.frame.t, circle.frame.dir([0.0, 0.0, 1.0]));
                            return None;
                        }
                        f.rec(curve, "B_SPLINE_CURVE_WITH_KNOTS")?;
                        let spline = SplineCurve::read(self, curve)?;
                        let (a, b) = (self.vertex(er.r(1)?)?, self.vertex(er.r(2)?)?);
                        // A point between the ends, at no simple fraction of the curve.
                        let between = spline.eval(0.37);
                        edges.push(CurvedEdge { spline, at: [a, between, b], faces: Vec::new(), flat: false });
                        Some(edges.len() - 1)
                    });
                    if let Some(n) = n {
                        edges[n].faces.push((surface, same_sense));
                        // No helix lies in a plane.
                        edges[n].flat |= f.kind(surface) == "PLANE";
                    }
                }
            }
        }
        if edges.is_empty() || axes.is_empty() {
            return Vec::new();
        }

        // Each edge as a helix round every axis it keeps its distance from,
        // gathered into bands of one radius. Most edges and axes are ruled out
        // from three points: both ends and one between have to be the same
        // distance from the axis, at different heights along it and turned
        // round it -- a straight edge alongside an axis is no helix.
        let mut helices: Vec<(usize, Helix, usize)> = Vec::new();
        for (n, e) in edges.iter().enumerate().filter(|(_, e)| !e.flat) {
            for (k, &(o, d)) in axes.iter().enumerate() {
                if dot(sub(e.at[2], e.at[0]), d).abs() < 0.01 {
                    continue;
                }
                let [a, q, b] = e.at.map(|p| {
                    let v = sub(p, o);
                    sub(v, mul(d, dot(v, d)))
                });
                let (ra, rq, rb) = (norm(a), norm(q), norm(b));
                let tol = 0.02 + 0.02 * ra;
                if ra < 0.1 || (rq - ra).abs() > tol || (rb - ra).abs() > tol {
                    continue;
                }
                let turned = |u: V3, ru: f64, v: V3, rv: f64| norm(sub(mul(u, 1.0 / ru), mul(v, 1.0 / rv))) > 0.01;
                if !turned(a, ra, q, rq) && !turned(q, rq, b, rb) {
                    continue;
                }
                // A piece that barely turns says little about the pitch.
                if let Some(h) = helix(&e.spline, &axis_frame(o, d), None).filter(|h| h.turns >= 0.1) {
                    helices.push((k, h, n));
                }
            }
        }
        helices.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.r.total_cmp(&b.1.r)));
        let mut bands: Vec<Band> = Vec::new();
        for (axis, h, edge) in helices {
            match bands.last_mut() {
                Some(b) if b.axis == axis && h.r - b.r <= 0.01 + 0.01 * b.r => {
                    b.r = (b.r * b.turns + h.r * h.turns) / (b.turns + h.turns);
                    b.turns += h.turns;
                    b.rise += h.hi - h.lo;
                    b.lo = b.lo.min(h.lo);
                    b.hi = b.hi.max(h.hi);
                    b.edges.push(edge);
                }
                _ => bands.push(Band { axis, r: h.r, turns: h.turns, rise: h.hi - h.lo, lo: h.lo, hi: h.hi, edges: vec![edge] }),
            }
        }
        // Two turns at least, as for a crest drawn as a face.
        bands.retain(|b| b.turns >= 1.9);

        let mut out: Vec<CylFace> = Vec::new();
        let mut taken: HashSet<usize> = HashSet::new();
        for (i, inner) in bands.iter().enumerate() {
            for (j, outer) in bands.iter().enumerate().skip(i + 1) {
                let p = inner.pitch();
                let depth = outer.r - inner.r;
                let thread = outer.axis == inner.axis
                    && (outer.pitch() - p).abs() <= 0.05 * p
                    && p <= inner.r
                    && (0.3 * p..=p).contains(&depth)
                    && inner.lo < outer.hi
                    && outer.lo < inner.hi;
                if !thread {
                    continue;
                }
                let (o, d) = axes[inner.axis];
                let Some(concave) = self.thread_sense(&edges, [inner, outer], o, d) else { continue };
                let (k, band) = if concave { (i, inner) } else { (j, outer) };
                let shown = drawn.iter().any(|c| {
                    if dot(c.d, d).abs() < 1.0 - 1e-9 || line_dist(c.o, o, d) > 1e-3 || (c.r - band.r).abs() > 0.01 + 0.01 * band.r {
                        return false;
                    }
                    let shift = dot(sub(c.o, o), d);
                    let (lo, hi) = if dot(c.d, d) > 0.0 { (shift + c.t0, shift + c.t1) } else { (shift - c.t1, shift - c.t0) };
                    hi.min(band.hi) - lo.max(band.lo) > 0.5 * (band.hi - band.lo)
                });
                if !shown && taken.insert(k) {
                    out.push(CylFace { o, d, r: band.r, t0: band.lo, t1: band.hi, sweep: TAU, concave, pitch: Some(p) });
                }
            }
        }
        out
    }

    /// Whether the faces along these helices look towards the axis (a
    /// thread in a hole) or away from it (a screw's), from their outward
    /// normals at the middle of a few of the edges; `None` if they disagree
    /// or none can be read.
    fn thread_sense(&self, edges: &[CurvedEdge], bands: [&Band; 2], o: V3, d: V3) -> Option<bool> {
        let (mut inward, mut outward) = (0, 0);
        for band in bands {
            for &n in band.edges.iter().take(4) {
                let e = &edges[n];
                let p = e.spline.eval(0.5);
                let Some(away) = unit(sub(p, add(o, mul(d, dot(sub(p, o), d))))) else { continue };
                for &(surface, same_sense) in &e.faces {
                    let Some(normal) = crate::mesh::spline_normal(self, surface, p) else { continue };
                    let look = dot(normal, away) * if same_sense { 1.0 } else { -1.0 };
                    if look > 0.2 {
                        outward += 1;
                    } else if look < -0.2 {
                        inward += 1;
                    }
                }
            }
        }
        match (inward, outward) {
            (0, 0) => None,
            (0, _) => Some(false),
            (_, 0) => Some(true),
            _ => None,
        }
    }

    pub(crate) fn vertex(&self, id: u64) -> Option<V3> {
        self.point(self.file.rec(id, "VERTEX_POINT")?.r(1)?)
    }
}

/// An edge that winds round the axis of `frame` as it climbs, keeping to
/// `radius` from it -- or, if none is given, to the distance it starts at.
/// A spline edge that stays at one level -- a rim drawn as a spline -- is
/// not a helix.
fn helix(spline: &SplineCurve, frame: &Xform, radius: Option<f64>) -> Option<Helix> {
    // Enough samples that consecutive ones are well under half a turn apart.
    let n = (spline.ctrl.len() * 4).clamp(16, 2000);
    let to_local = frame.inverse();
    let (mut travel, mut lo, mut hi, mut sum) = (0.0, f64::INFINITY, f64::NEG_INFINITY, 0.0);
    let mut keep = radius;
    let mut last: Option<f64> = None;
    for i in 0..=n {
        let q = to_local.point(spline.eval(i as f64 / n as f64));
        let off = (q[0] * q[0] + q[1] * q[1]).sqrt();
        let keep = *keep.get_or_insert(off);
        if (off - keep).abs() > 0.02 + 0.02 * keep {
            return None;
        }
        sum += off;
        let angle = q[1].atan2(q[0]);
        if let Some(last) = last {
            travel += (angle - last + TAU / 2.0).rem_euclid(TAU) - TAU / 2.0;
        }
        last = Some(angle);
        lo = lo.min(q[2]);
        hi = hi.max(q[2]);
    }
    let r = radius.unwrap_or(sum / (n + 1) as f64);
    (hi - lo > 0.01).then_some(Helix { r, turns: travel.abs() / TAU, lo, hi })
}

/// A frame whose z runs along the axis through `o` in direction `d`.
fn axis_frame(o: V3, d: V3) -> Xform {
    let x = unit(cross(d, [1.0, 0.0, 0.0])).or_else(|| unit(cross(d, [0.0, 1.0, 0.0]))).unwrap_or([1.0, 0.0, 0.0]);
    Xform::from_axes(o, x, cross(d, x), d)
}

/// CAD kernels split a cylinder along a seam or into halves, so one hole is
/// often two or more faces. Put the faces of one cylinder back together and
/// keep the stretches that go all the way round.
fn merge_cylinders(faces: Vec<CylFace>) -> Vec<Cyl> {
    struct Group {
        o: V3,
        d: V3,
        r: f64,
        concave: bool,
        /// (t0, t1, sweep, pitch) in the group's frame.
        parts: Vec<(f64, f64, f64, Option<f64>)>,
    }
    let mut groups: Vec<Group> = Vec::new();
    for face in faces {
        let tol = 1e-4 * face.r.max(1.0);
        let found = groups.iter_mut().find(|g| {
            g.concave == face.concave
                && (g.r - face.r).abs() < tol
                && dot(g.d, face.d).abs() > 1.0 - 1e-9
                && line_dist(face.o, g.o, g.d) < tol
        });
        match found {
            Some(g) => {
                let shift = dot(sub(face.o, g.o), g.d);
                let (a, b) = if dot(g.d, face.d) > 0.0 {
                    (shift + face.t0, shift + face.t1)
                } else {
                    (shift - face.t1, shift - face.t0)
                };
                g.parts.push((a, b, face.sweep, face.pitch));
            }
            None => groups.push(Group {
                o: face.o,
                d: face.d,
                r: face.r,
                concave: face.concave,
                parts: vec![(face.t0, face.t1, face.sweep, face.pitch)],
            }),
        }
    }

    let mut out = Vec::new();
    for mut g in groups {
        g.parts.sort_by(|a, b| a.0.total_cmp(&b.0));
        // Runs of faces that touch end to end; two holes on one axis through
        // opposite walls of a channel stay two holes.
        let mut run: Option<(f64, f64, f64, Option<f64>)> = None; // t0, t1, sweep * length, pitch
        let flush = |run: Option<(f64, f64, f64, Option<f64>)>, out: &mut Vec<Cyl>| {
            let Some((t0, t1, swept, pitch)) = run else { return };
            let len = t1 - t0;
            // A hole may be split open to an edge by a slit narrower than
            // itself -- a servo's mounting tab, a clamp -- and still hold a
            // screw: three quarters of a turn leaves a gap of 0.71 of the
            // diameter, narrower than any shank in it. Fillets (a quarter)
            // and slot ends (a half) stay out. A shaft must be whole, since
            // shape recognition of fasteners reads it.
            let full = if g.concave { TAU * 0.75 } else { TAU * 0.97 };
            if len > 1e-6 && swept / len >= full {
                out.push(Cyl { o: g.o, d: g.d, r: g.r, t0, t1, concave: g.concave, pitch, closed: [false; 2] });
            }
        };
        for &(a, b, sweep, pitch) in &g.parts {
            match run {
                Some((t0, t1, swept, p)) if a <= t1 + 1e-3 => {
                    run = Some((t0, t1.max(b), swept + sweep * (b - a), p.or(pitch)));
                }
                _ => {
                    flush(run, &mut out);
                    run = Some((a, b, sweep * (b - a), pitch));
                }
            }
        }
        flush(run, &mut out);
    }

    // A modelled thread can show both its crest and its root as cylinders.
    // Keep the one a drawn thread is measured by -- the minor diameter of a
    // tapped hole, the major diameter of a screw -- so the pair is not read as
    // a counterbore, or a shank above a thread.
    let overlaps = |a: &Cyl, b: &Cyl| {
        let shift = dot(sub(b.o, a.o), a.d);
        let (lo, hi) = if dot(a.d, b.d) > 0.0 { (shift + b.t0, shift + b.t1) } else { (shift - b.t1, shift - b.t0) };
        dot(a.d, b.d).abs() > 1.0 - 1e-6 && line_dist(b.o, a.o, a.d) < 1e-3 * a.r.max(1.0) && lo < a.t1 && hi > a.t0
    };
    let keep: Vec<bool> = out
        .iter()
        .map(|c| {
            c.pitch.is_none()
                || !out.iter().any(|o| {
                    o.pitch.is_some()
                        && o.concave == c.concave
                        && (o.r - c.r).abs() > 1e-6
                        && (o.r < c.r) == c.concave
                        && overlaps(c, o)
                })
        })
        .collect();
    out.into_iter().zip(keep).filter_map(|(c, k)| k.then_some(c)).collect()
}

/// A flat face: `n · x = c` with `n` its outward normal, and its corners.
struct PlaneFace {
    n: V3,
    c: f64,
    verts: Vec<V3>,
}

/// Nut traps from M1.6 (3.2 across flats, drawn a little under) to M12 (18,
/// drawn a little over).
const TRAP_ACROSS: std::ops::RangeInclusive<f64> = 2.8..=19.0;

/// Hexagonal pockets among a part's flat faces (`find_traps` on `Trap`).
///
/// A side of a pocket faces into it: its outward normal points at the axis.
/// Two sides facing each other across a nut's width, and a third at 60
/// degrees, fix the axis and the centre; the others are then looked for. Four
/// of the six sides, running all three ways, make a hexagon -- a side may be
/// cut away where the pocket breaks into something else. The pocket must have
/// a floor: a hexagon open at both ends is a hex shaft's bore, not a trap.
fn find_traps(planes: &[PlaneFace], points: &[V3]) -> Vec<Trap> {
    const PARALLEL: f64 = 1e-4;
    const ON: f64 = 0.02;
    let mut out: Vec<Trap> = Vec::new();
    for (i, a) in planes.iter().enumerate() {
        for b in &planes[i + 1..] {
            if dot(a.n, b.n) > -1.0 + PARALLEL {
                continue;
            }
            // Facing each other: the gap between them is in front of both.
            let across = -(a.c + b.c);
            if !TRAP_ACROSS.contains(&across) {
                continue;
            }
            for k in planes {
                if (dot(a.n, k.n).abs() - 0.5).abs() > PARALLEL {
                    continue;
                }
                let Some(trap) = hexagon(planes, a, k, across, points) else { continue };
                let same = |t: &Trap| (t.across - across).abs() < ON && dot(t.d, trap.d) > 1.0 - PARALLEL && norm(sub(t.o, trap.o)) < ON;
                if !out.iter().any(same) {
                    out.push(trap);
                }
                break;
            }
        }
    }
    out
}

/// The pocket whose sides include `a` and `k` (60 or 120 degrees apart), and
/// `across` wide, if enough of it is there and it has a floor.
fn hexagon(planes: &[PlaneFace], a: &PlaneFace, k: &PlaneFace, across: f64, points: &[V3]) -> Option<Trap> {
    const PARALLEL: f64 = 1e-4;
    const ON: f64 = 0.02;
    let d = unit(cross(a.n, k.n))?;
    // The centre, level with a corner of `a`: in front of `a` and of `k` by
    // half the width. With x = d (d . v) + p a.n + q k.n, and a.n . k.n = c:
    // p + q c = ha and p c + q = hk.
    let level = dot(d, a.verts[0]);
    let cos = dot(a.n, k.n);
    let (ha, hk) = (a.c + across / 2.0, k.c + across / 2.0);
    let q = (hk - cos * ha) / (1.0 - cos * cos);
    let p = ha - q * cos;
    let centre = add(mul(d, level), add(mul(a.n, p), mul(k.n, q)));
    let corner = across / 3f64.sqrt();
    let lateral = |v: V3| line_dist(v, centre, d);
    let along = |v: V3| dot(sub(v, centre), d);

    // The six sides' normals, 60 degrees apart round `d`.
    let side_normal = |m: usize| {
        let angle = m as f64 * std::f64::consts::PI / 3.0;
        add(mul(a.n, angle.cos()), mul(cross(d, a.n), angle.sin()))
    };
    let mut sides = [false; 6];
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for face in planes {
        if dot(face.n, d).abs() > PARALLEL || face.verts.iter().any(|&v| lateral(v) > corner + ON) {
            continue;
        }
        let Some(m) = (0..6).find(|&m| dot(face.n, side_normal(m)) > 1.0 - PARALLEL) else { continue };
        if (dot(face.n, centre) - face.c - across / 2.0).abs() > ON {
            continue;
        }
        sides[m] = true;
        for &v in &face.verts {
            lo = lo.min(along(v));
            hi = hi.max(along(v));
        }
    }
    let found = sides.iter().filter(|&&s| s).count();
    if found < 4 || !(0..3).all(|m| sides[m] || sides[m + 3]) || hi - lo < 0.2 {
        return None;
    }

    // The floor: a face across the axis at one end, facing into the pocket,
    // with the hexagon's corners on it. Another face merely touching the
    // mouth (where the pocket breaks into a wall) has one or two.
    let corners_at = |t: f64, up: f64| {
        planes
            .iter()
            .filter(|face| dot(face.n, d) * up > 1.0 - PARALLEL)
            .map(|face| face.verts.iter().filter(|&&v| (along(v) - t).abs() < ON && (lateral(v) - corner).abs() < ON).count())
            .max()
            .unwrap_or(0)
    };
    let (at_lo, at_hi) = (corners_at(lo, 1.0), corners_at(hi, -1.0));
    let (floor, dir) = match at_lo.max(at_hi) {
        n if n < 3 => return None,
        n if n == at_lo => (lo, d),
        _ => (hi, mul(d, -1.0)),
    };
    let depth = hi - lo;
    // The part beyond the floor, round the axis, as far as the screw that
    // comes up through it could reach: no further than the pocket is wide.
    let o = add(centre, mul(d, floor));
    let under = points
        .iter()
        .filter(|&&v| lateral(v) < across / 2.0)
        .map(|&v| -dot(sub(v, o), dir))
        .filter(|&t| t > ON && t <= across)
        .fold(0.0, f64::max);
    Some(Trap { o, d: dir, across, depth, under })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Minimal face records with edges sharing a 1000 mm circle. The edge
    /// bounds reader only needs the loop, edge, curve, and vertex records.
    fn arc_bounds(arcs: &[(f64, f64, bool)]) -> Aabb {
        let mut text = String::from("ISO-10303-21; DATA;\n\
            #1=CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2=AXIS2_PLACEMENT_3D('',#1,$,$);\n\
            #3=CIRCLE('',#2,1000.);\n\
            #4=PLANE('',#2);\n");
        for (i, &(start, sweep, forward)) in arcs.iter().enumerate() {
            let base = 10 + i * 10;
            let (a, b) = if forward { (start, start + sweep) } else { (start + sweep, start) };
            let end = if sweep == TAU { base + 2 } else { base + 3 };
            text.push_str(&format!("\
                #{base}=CARTESIAN_POINT('',({},{},0.));\n\
                #{}=CARTESIAN_POINT('',({},{},0.));\n\
                #{}=VERTEX_POINT('',#{base});\n\
                #{}=VERTEX_POINT('',#{});\n\
                #{}=EDGE_CURVE('',#{},#{end},#3,.{}.);\n\
                #{}=ORIENTED_EDGE('',*,*,#{},.T.);\n\
                #{}=EDGE_LOOP('',(#{}));\n\
                #{}=FACE_OUTER_BOUND('',#{},.T.);\n\
                #{}=ADVANCED_FACE('',(#{}),#4,.T.);\n",
                1000.0 * a.cos(), 1000.0 * a.sin(),
                base + 1, 1000.0 * b.cos(), 1000.0 * b.sin(),
                base + 2, base + 3, base + 1,
                base + 4, base + 2, if forward { "T" } else { "F" },
                base + 5, base + 4, base + 6, base + 5,
                base + 7, base + 6, base + 8, base + 7,
            ));
        }
        let file = crate::step::parse(text.as_bytes()).unwrap();
        let ctx = Ctx { file: &file, scale: 1.0 };
        let (mut points, mut vertices, mut edges, mut cyls) = (Vec::new(), HashSet::new(), HashSet::new(), Vec::new());
        for &face in file.ids("ADVANCED_FACE") {
            ctx.face(face, &mut points, &mut vertices, &mut edges, &mut cyls, &mut Vec::new());
        }
        let mut bbox = Aabb::EMPTY;
        points.into_iter().for_each(|p| bbox.grow(p));
        bbox
    }

    #[test]
    fn a_ball_bounds_to_its_size_not_its_pole() {
        let text = "ISO-10303-21; DATA;\n\
            #1=CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2=AXIS2_PLACEMENT_3D('',#1,$,$);\n\
            #3=SPHERICAL_SURFACE('',#2,1.5);\n\
            #4=CARTESIAN_POINT('',(0.,0.,1.5));\n\
            #5=VERTEX_POINT('',#4);\n\
            #6=VERTEX_LOOP('',#5);\n\
            #7=FACE_OUTER_BOUND('',#6,.T.);\n\
            #8=ADVANCED_FACE('',(#7),#3,.T.);\n";
        let file = crate::step::parse(text.as_bytes()).unwrap();
        let ctx = Ctx { file: &file, scale: 1.0 };
        let (mut points, mut vertices, mut edges, mut cyls) = (Vec::new(), HashSet::new(), HashSet::new(), Vec::new());
        ctx.face(8, &mut points, &mut vertices, &mut edges, &mut cyls, &mut Vec::new());
        let mut bbox = Aabb::EMPTY;
        points.into_iter().for_each(|p| bbox.grow(p));
        assert!(bbox.size().iter().all(|&s| (s - 3.0).abs() < 1e-9), "{:?}", bbox.size());
    }

    #[test]
    fn a_round_section_swept_along_a_curve_is_a_wire() {
        // Two flat ends on one Ø1 circle, and a side bent round a torus (a
        // wire) or running straight along a cylinder (a rod or a pin).
        let text = "ISO-10303-21; DATA;\n\
            #1=CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2=AXIS2_PLACEMENT_3D('',#1,$,$);\n\
            #3=PLANE('',#2);\n\
            #4=CIRCLE('',#2,0.5);\n\
            #5=TOROIDAL_SURFACE('',#2,10.,0.5);\n\
            #6=CYLINDRICAL_SURFACE('',#2,0.5);\n\
            #7=CARTESIAN_POINT('',(0.5,0.,0.));\n\
            #8=VERTEX_POINT('',#7);\n\
            #9=EDGE_CURVE('',#8,#8,#4,.T.);\n\
            #10=ORIENTED_EDGE('',*,*,#9,.T.);\n\
            #11=EDGE_LOOP('',(#10));\n\
            #12=FACE_OUTER_BOUND('',#11,.T.);\n\
            #13=FACE_BOUND('',#11,.T.);\n\
            #14=ADVANCED_FACE('',(#12),#3,.T.);\n\
            #15=ADVANCED_FACE('',(#12),#3,.F.);\n\
            #16=ADVANCED_FACE('',(#12,#13),#5,.T.);\n\
            #17=ADVANCED_FACE('',(#12,#13),#6,.T.);\n";
        let file = crate::step::parse(text.as_bytes()).unwrap();
        let ctx = Ctx { file: &file, scale: 1.0 };
        let faces = |ids: &[u64]| ids.iter().map(|&face| FaceRef { face, shell: 0, solid: 0 }).collect::<Vec<_>>();
        assert_eq!(ctx.wire(&faces(&[14, 15, 16])), Some(1.0));
        assert_eq!(ctx.wire(&faces(&[14, 15, 17])), None);
        assert_eq!(ctx.wire(&faces(&[14, 16])), None);
        assert_eq!(ctx.wire(&faces(&[14, 14, 15, 16])), None);
    }

    #[test]
    fn short_arcs_do_not_bound_their_entire_circle() {
        // Crosses the angular seam; reversing EDGE_CURVE's same_sense must
        // still bound the short arc, rather than its almost-full complement.
        for forward in [true, false] {
            let b = arc_bounds(&[(-0.01, 0.02, forward)]);
            assert!(b.min[0] > 999.9 && b.max[0] <= 1000.0);
            assert!(b.size()[0] < 0.1 && b.size()[1] < 20.0);
            assert!((b.max[0] - 1000.0).abs() < 1e-9, "include the arc's bulge");
        }
    }

    #[test]
    fn separate_arcs_on_one_circle_each_contribute_their_bulge() {
        let b = arc_bounds(&[(-0.01, 0.02, true), (TAU / 4.0 - 0.01, 0.02, false)]);
        assert!((b.max[0] - 1000.0).abs() < 1e-9);
        assert!((b.max[1] - 1000.0).abs() < 1e-9);
        assert!(b.min[0] > -10.0 && b.min[1] > -10.0);
    }

    /// A cylinder of radius 1 about z, with one concave face bounded by
    /// polyline helices: (start height, start angle, turns, pitch) each.
    fn helical_face(helices: &[(f64, f64, f64, f64)]) -> Vec<Cyl> {
        let mut text = String::from("ISO-10303-21; DATA;\n\
            #1=CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2=DIRECTION('',(0.,0.,1.));\n\
            #3=DIRECTION('',(1.,0.,0.));\n\
            #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
            #5=CYLINDRICAL_SURFACE('',#4,1.);\n");
        let mut next = 10;
        let mut edges = Vec::new();
        for &(z, a, turns, pitch) in helices {
            let n = (turns * 32.0).ceil() as usize;
            let first = next;
            for i in 0..=n {
                let s = turns * i as f64 / n as f64;
                let angle = a + std::f64::consts::TAU * s;
                text.push_str(&format!("#{next}=CARTESIAN_POINT('',({},{},{}));\n", angle.cos(), angle.sin(), z + pitch * s));
                next += 1;
            }
            let ctrl = (first..next).map(|i| format!("#{i}")).collect::<Vec<_>>().join(",");
            let mults = std::iter::once("2".to_owned()).chain((0..n - 1).map(|_| "1".to_owned())).chain(std::iter::once("2".to_owned())).collect::<Vec<_>>().join(",");
            let knots = (0..=n).map(|k| format!("{k}.")).collect::<Vec<_>>().join(",");
            let (c, v1, v2, e, o) = (next, next + 1, next + 2, next + 3, next + 4);
            text.push_str(&format!("#{c}=B_SPLINE_CURVE_WITH_KNOTS('',1,({ctrl}),.UNSPECIFIED.,.F.,.F.,({mults}),({knots}),.UNSPECIFIED.);\n"));
            text.push_str(&format!("#{v1}=VERTEX_POINT('',#{first});\n#{v2}=VERTEX_POINT('',#{});\n", next - 1));
            text.push_str(&format!("#{e}=EDGE_CURVE('',#{v1},#{v2},#{c},.T.);\n#{o}=ORIENTED_EDGE('',*,*,#{e},.T.);\n"));
            edges.push(format!("#{o}"));
            next += 5;
        }
        text.push_str(&format!("#{}=EDGE_LOOP('',({}));\n", next, edges.join(",")));
        text.push_str(&format!("#{}=FACE_OUTER_BOUND('',#{},.T.);\n", next + 1, next));
        text.push_str(&format!("#{}=ADVANCED_FACE('',(#{}),#5,.F.);\n", next + 2, next + 1));
        let file = crate::step::parse(text.as_bytes()).unwrap();
        let ctx = Ctx { file: &file, scale: 1.0 };
        let (mut points, mut vertices, mut edges, mut faces) = (Vec::new(), HashSet::new(), HashSet::new(), Vec::new());
        ctx.face(next as u64 + 2, &mut points, &mut vertices, &mut edges, &mut faces, &mut Vec::new());
        merge_cylinders(faces)
    }

    #[test]
    fn a_band_between_helices_is_a_modelled_thread() {
        // The crest of a tapped M2.5 hole: no rim goes round, but the band does.
        let cyls = helical_face(&[(0.0, 0.0, 6.0, 0.45), (0.2, 0.0, 6.0, 0.45)]);
        assert_eq!(cyls.len(), 1);
        assert!(cyls[0].concave);
        assert!((cyls[0].pitch.unwrap() - 0.45).abs() < 1e-6);
        assert!((cyls[0].len() - (0.2 + 6.0 * 0.45)).abs() < 1e-6);
        // Where a thread merely runs out on a face, the face is still partial.
        assert!(helical_face(&[(0.0, 0.0, 1.13, 0.45)]).is_empty());
    }

    /// A cylindrical face of radius 1 about z, 2 high, going `sweep` round:
    /// two rim arcs joined by straight edges at the opening.
    fn open_cylinder(sweep: f64, concave: bool) -> Vec<Cyl> {
        let (a0, a1) = (-sweep / 2.0, sweep / 2.0);
        let text = format!("ISO-10303-21; DATA;\n\
            #1=CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2=DIRECTION('',(0.,0.,1.));\n\
            #3=DIRECTION('',(1.,0.,0.));\n\
            #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
            #5=CYLINDRICAL_SURFACE('',#4,1.);\n\
            #6=CARTESIAN_POINT('',(0.,0.,2.));\n\
            #7=AXIS2_PLACEMENT_3D('',#6,#2,#3);\n\
            #8=CIRCLE('',#4,1.);\n\
            #9=CIRCLE('',#7,1.);\n\
            #10=CARTESIAN_POINT('',({c0},{s0},0.));\n\
            #11=CARTESIAN_POINT('',({c1},{s1},0.));\n\
            #12=CARTESIAN_POINT('',({c0},{s0},2.));\n\
            #13=CARTESIAN_POINT('',({c1},{s1},2.));\n\
            #20=VERTEX_POINT('',#10);\n\
            #21=VERTEX_POINT('',#11);\n\
            #22=VERTEX_POINT('',#12);\n\
            #23=VERTEX_POINT('',#13);\n\
            #24=VECTOR('',#2,1.);\n\
            #25=LINE('',#10,#24);\n\
            #26=LINE('',#11,#24);\n\
            #30=EDGE_CURVE('',#20,#21,#8,.T.);\n\
            #31=EDGE_CURVE('',#21,#23,#26,.T.);\n\
            #32=EDGE_CURVE('',#22,#23,#9,.T.);\n\
            #33=EDGE_CURVE('',#20,#22,#25,.T.);\n\
            #40=ORIENTED_EDGE('',*,*,#30,.T.);\n\
            #41=ORIENTED_EDGE('',*,*,#31,.T.);\n\
            #42=ORIENTED_EDGE('',*,*,#32,.F.);\n\
            #43=ORIENTED_EDGE('',*,*,#33,.F.);\n\
            #50=EDGE_LOOP('',(#40,#41,#42,#43));\n\
            #51=FACE_OUTER_BOUND('',#50,.T.);\n\
            #52=ADVANCED_FACE('',(#51),#5,.{sense}.);\n",
            c0 = a0.cos(), s0 = a0.sin(), c1 = a1.cos(), s1 = a1.sin(),
            sense = if concave { "F" } else { "T" });
        let file = crate::step::parse(text.as_bytes()).unwrap();
        let ctx = Ctx { file: &file, scale: 1.0 };
        let (mut points, mut vertices, mut edges, mut faces) = (Vec::new(), HashSet::new(), HashSet::new(), Vec::new());
        ctx.face(52, &mut points, &mut vertices, &mut edges, &mut faces, &mut Vec::new());
        merge_cylinders(faces)
    }

    #[test]
    fn a_hole_slit_open_to_an_edge_still_holds_a_screw() {
        // A servo's mounting tab: a Ø2.5 hole with a 1.17 slit, ~305 degrees.
        let slit = TAU - 2.0 * (0.583_f64 / 1.25).asin();
        let cyls = open_cylinder(slit, true);
        assert_eq!(cyls.len(), 1);
        assert!(cyls[0].concave && (cyls[0].len() - 2.0).abs() < 1e-9);
        // Slot ends and fillets are not holes; a shaft must be whole.
        assert!(open_cylinder(TAU / 2.0, true).is_empty());
        assert!(open_cylinder(TAU / 4.0, true).is_empty());
        assert!(open_cylinder(slit, false).is_empty());
    }

    /// A Ø2 hole from z = 0 to z = 2, its mouth in an annulus out to Ø6 at
    /// z = 0, and with `floor` a disc bounded by its rim at z = 2.
    fn hole_with_floor(floor: bool) -> Vec<Cyl> {
        let mut text = String::from("ISO-10303-21; DATA;\n\
            #1=CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2=DIRECTION('',(0.,0.,1.));\n\
            #3=DIRECTION('',(1.,0.,0.));\n\
            #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
            #5=CYLINDRICAL_SURFACE('',#4,1.);\n\
            #6=CARTESIAN_POINT('',(0.,0.,2.));\n\
            #7=AXIS2_PLACEMENT_3D('',#6,#2,#3);\n\
            #8=CIRCLE('',#4,1.);\n\
            #9=CIRCLE('',#7,1.);\n\
            #10=CARTESIAN_POINT('',(1.,0.,0.));\n\
            #12=CARTESIAN_POINT('',(1.,0.,2.));\n\
            #20=VERTEX_POINT('',#10);\n\
            #22=VERTEX_POINT('',#12);\n\
            #24=VECTOR('',#2,1.);\n\
            #25=LINE('',#10,#24);\n\
            #30=EDGE_CURVE('',#20,#20,#8,.T.);\n\
            #32=EDGE_CURVE('',#22,#22,#9,.T.);\n\
            #33=EDGE_CURVE('',#20,#22,#25,.T.);\n\
            #40=ORIENTED_EDGE('',*,*,#30,.T.);\n\
            #41=ORIENTED_EDGE('',*,*,#33,.T.);\n\
            #42=ORIENTED_EDGE('',*,*,#32,.F.);\n\
            #43=ORIENTED_EDGE('',*,*,#33,.F.);\n\
            #50=EDGE_LOOP('',(#40,#41,#42,#43));\n\
            #51=FACE_OUTER_BOUND('',#50,.T.);\n\
            #52=ADVANCED_FACE('',(#51),#5,.F.);\n\
            #60=PLANE('',#4);\n\
            #61=CIRCLE('',#4,3.);\n\
            #62=CARTESIAN_POINT('',(3.,0.,0.));\n\
            #63=VERTEX_POINT('',#62);\n\
            #64=EDGE_CURVE('',#63,#63,#61,.T.);\n\
            #65=ORIENTED_EDGE('',*,*,#64,.T.);\n\
            #66=EDGE_LOOP('',(#65));\n\
            #67=FACE_OUTER_BOUND('',#66,.T.);\n\
            #68=ORIENTED_EDGE('',*,*,#30,.F.);\n\
            #69=EDGE_LOOP('',(#68));\n\
            #70=FACE_BOUND('',#69,.T.);\n\
            #71=ADVANCED_FACE('',(#67,#70),#60,.F.);\n");
        if floor {
            text.push_str("\
                #80=PLANE('',#7);\n\
                #81=ORIENTED_EDGE('',*,*,#32,.T.);\n\
                #82=EDGE_LOOP('',(#81));\n\
                #83=FACE_OUTER_BOUND('',#82,.T.);\n\
                #84=ADVANCED_FACE('',(#83),#80,.F.);\n");
        }
        let file = crate::step::parse(text.as_bytes()).unwrap();
        let ctx = Ctx { file: &file, scale: 1.0 };
        let (mut points, mut vertices, mut edges, mut faces, mut caps) = (Vec::new(), HashSet::new(), HashSet::new(), Vec::new(), Vec::new());
        for &face in file.ids("ADVANCED_FACE") {
            ctx.face(face, &mut points, &mut vertices, &mut edges, &mut faces, &mut caps);
        }
        let mut cyls = merge_cylinders(faces);
        close_blind_ends(&mut cyls, &caps);
        cyls
    }

    #[test]
    fn a_face_bounded_by_a_holes_rim_alone_closes_it() {
        // The floor closes the far end; the face round the mouth, bounded by
        // another circle too, leaves the near end open.
        let blind = hole_with_floor(true);
        assert_eq!(blind.len(), 1);
        assert_eq!(blind[0].closed, [false, true]);
        assert_eq!(hole_with_floor(false)[0].closed, [false, false]);
    }

    /// A hexagonal pocket `across` wide about z, from a floor at z = 0 up to
    /// z = 3, with only the sides in `sides` (0 to 5, round the axis), and a
    /// Ø2 bore 1 deep under the floor.
    fn pocket(across: f64, sides: &[usize], floor: bool) -> Vec<Trap> {
        let corner = |k: f64, z: f64| {
            let angle = (k * 60.0 + 30.0).to_radians();
            [across / 3f64.sqrt() * angle.cos(), across / 3f64.sqrt() * angle.sin(), z]
        };
        let mut planes: Vec<PlaneFace> = sides
            .iter()
            .map(|&m| {
                let angle = (m as f64 * 60.0).to_radians();
                // Material outside: the outward normal faces the axis.
                let n = [-angle.cos(), -angle.sin(), 0.0];
                let (k0, k1) = (m as f64 - 1.0, m as f64);
                PlaneFace { n, c: -across / 2.0, verts: vec![corner(k0, 0.0), corner(k1, 0.0), corner(k1, 3.0), corner(k0, 3.0)] }
            })
            .collect();
        if floor {
            planes.push(PlaneFace { n: [0.0, 0.0, 1.0], c: 0.0, verts: (0..6).map(|k| corner(k as f64, 0.0)).collect() });
        }
        let points: Vec<V3> = (0..6).map(|k| corner(k as f64, 0.0)).chain([[1.0, 0.0, -1.0], [-1.0, 0.0, -1.0]]).collect();
        find_traps(&planes, &points)
    }

    #[test]
    fn a_blind_hexagonal_pocket_is_a_nut_trap() {
        let traps = pocket(5.7, &[0, 1, 2, 3, 4, 5], true);
        assert_eq!(traps.len(), 1, "{traps:#?}");
        let t = &traps[0];
        assert!((t.across - 5.7).abs() < 1e-9 && (t.depth - 3.0).abs() < 1e-9 && (t.under - 1.0).abs() < 1e-9);
        assert!(norm(t.o) < 1e-9 && (t.d[2] - 1.0).abs() < 1e-9, "on the floor, facing out: {t:?}");
        // Two sides cut away where it breaks into something else: still a
        // hexagon, as long as the sides left run all three ways.
        assert_eq!(pocket(5.7, &[2, 3, 4, 5], true).len(), 1);
        assert!(pocket(5.7, &[0, 3, 1, 4], true).is_empty(), "two pairs of sides run only two ways");
        assert!(pocket(5.7, &[0, 2, 4], true).is_empty());
        // Open at both ends: a hex shaft's bore. Too small for any nut: a hex key socket.
        assert!(pocket(5.7, &[0, 1, 2, 3, 4, 5], false).is_empty());
        assert!(pocket(2.5, &[0, 1, 2, 3, 4, 5], true).is_empty());
    }

    #[test]
    fn closed_edges_still_bound_the_full_circle() {
        let b = arc_bounds(&[(0.0, TAU, true)]);
        assert_eq!(b.min, [-1000.0, -1000.0, 0.0]);
        assert_eq!(b.max, [1000.0, 1000.0, 0.0]);
    }
}
