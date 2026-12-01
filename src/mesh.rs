//! Triangles to draw: the display mesh of each part, made from the same STEP
//! records the analysis reads.
//!
//! A B-rep face is a surface plus the loops of edges that trim it. Every face
//! is meshed the same way: sample the edges into polylines, carry the loops
//! into the surface's own (u, v) parameters, triangulate that flat polygon,
//! split triangles that span too much curvature, and put the points back on
//! the surface. For a plane the parameters are just its 2D coordinates and
//! nothing needs splitting.
//!
//! The awkward part is surfaces that close on themselves. A loop running once
//! round a cylinder is not a closed polygon in (u, v) -- it starts at u and
//! ends at u + 360 degrees -- so such loops are paired into a band (or, on a
//! sphere or cone, closed over the pole) before triangulating. See `polygon`.
//!
//! This is a viewer mesh, not a kernel: a face it cannot make sense of is
//! left out rather than guessed at.

use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, TAU};

use crate::geom::*;
use crate::model::{Ctx, Model};
use crate::step::{Param, StepFile};

/// Chord error allowed when a curve is cut into segments, in mm.
const CHORD_TOLERANCE: f64 = 0.03;
/// Linear RGB for faces the file gives no colour.
const DEFAULT_COLOR: [u8; 3] = [140, 146, 156];

#[derive(Default)]
pub struct Mesh {
    /// xyz per vertex, in the part's own frame, mm.
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    /// Linear RGB per vertex.
    pub colors: Vec<u8>,
    pub indices: Vec<u32>,
    /// The part's edges as line segments, xyz per endpoint: the real B-rep
    /// edges, which outline a part far better than anything inferred from
    /// its triangles.
    pub lines: Vec<f32>,
    /// Faces left out because they could not be meshed.
    pub skipped: usize,
}

/// One mesh per product, in `model.products` order.
pub fn build(file: &StepFile, model: &Model) -> Vec<Mesh> {
    let ctx = Ctx { file, scale: model.scale };
    let colors = colors(file);
    model
        .products
        .iter()
        .map(|product| {
            let mut builder = Builder { ctx: &ctx, edges: HashMap::new(), mesh: Mesh::default() };
            for f in &product.geom.faces {
                let color = [f.face, f.shell, f.solid].iter().find_map(|id| colors.get(id)).copied().unwrap_or(DEFAULT_COLOR);
                if builder.face(f.face, color).is_none() {
                    builder.mesh.skipped += 1;
                }
            }
            for polyline in builder.edges.values() {
                for pair in polyline.windows(2) {
                    builder.mesh.lines.extend(pair.iter().flatten().map(|&v| v as f32));
                }
            }
            builder.mesh
        })
        .collect()
}

// ----------------------------------------------------------------- colour --

/// What each styled item (a solid, a shell or a single face) is coloured.
fn colors(file: &StepFile) -> HashMap<u64, [u8; 3]> {
    let mut out = HashMap::new();
    let mut memo: HashMap<u64, Option<[u8; 3]>> = HashMap::new();
    // Plain items first so that an OVER_RIDING one, which is what recolours a
    // single face, has the last word.
    for kind in ["STYLED_ITEM", "OVER_RIDING_STYLED_ITEM"] {
        for &id in file.ids(kind) {
            let Some(r) = file.first(id) else { continue };
            let Some(item) = r.r(2) else { continue };
            if let Some(color) = r.refs(1).find_map(|style| find_color(file, style, 0, &mut memo)) {
                out.insert(item, color);
            }
        }
    }
    out
}

/// Follow a presentation style down to the COLOUR_RGB at the bottom of it.
fn find_color(file: &StepFile, id: u64, depth: usize, memo: &mut HashMap<u64, Option<[u8; 3]>>) -> Option<[u8; 3]> {
    if let Some(known) = memo.get(&id) {
        return *known;
    }
    let found = (|| {
        let entity = file.get(id)?;
        for r in &entity.records {
            match r.kind {
                "COLOUR_RGB" => return Some([to_linear(r.f(1)?), to_linear(r.f(2)?), to_linear(r.f(3)?)]),
                "DRAUGHTING_PRE_DEFINED_COLOUR" => {
                    let (red, green, blue) = match r.s(0)? {
                        "black" => (0.0, 0.0, 0.0),
                        "white" => (1.0, 1.0, 1.0),
                        "red" => (1.0, 0.0, 0.0),
                        "green" => (0.0, 1.0, 0.0),
                        "blue" => (0.0, 0.0, 1.0),
                        "yellow" => (1.0, 1.0, 0.0),
                        "cyan" => (0.0, 1.0, 1.0),
                        "magenta" => (1.0, 0.0, 1.0),
                        _ => return None,
                    };
                    return Some([to_linear(red), to_linear(green), to_linear(blue)]);
                }
                _ => {}
            }
        }
        if depth >= 8 {
            return None;
        }
        fn refs(p: &Param, out: &mut Vec<u64>) {
            match p {
                Param::Ref(id) => out.push(*id),
                Param::List(items) | Param::Typed(_, items) => items.iter().for_each(|p| refs(p, out)),
                _ => {}
            }
        }
        let mut next = Vec::new();
        entity.records.iter().flat_map(|r| &r.args).for_each(|p| refs(p, &mut next));
        next.into_iter().find_map(|id| find_color(file, id, depth + 1, memo))
    })();
    memo.insert(id, found);
    found
}

/// STEP colours are sRGB; the renderer wants linear.
fn to_linear(c: f64) -> u8 {
    let c = c.clamp(0.0, 1.0);
    let linear = if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) };
    (linear * 255.0).round() as u8
}

// ---------------------------------------------------------------- surface --

enum Surf {
    Plane,
    Cylinder { r: f64 },
    Cone { r: f64, tan: f64 },
    Sphere { r: f64 },
    /// `inner` picks the spindle of a torus whose tube is wider than its
    /// ring (STEP's degenerate torus): the part where the tube has crossed
    /// the axis, so that the radius there counts as negative.
    Torus { major: f64, minor: f64, inner: bool },
    Spline(Box<SplineSurface>),
}

/// How many radians a segment may span on a circle of this radius.
fn angle_step(r: f64) -> f64 {
    let ideal = if r > CHORD_TOLERANCE { 2.0 * (1.0 - CHORD_TOLERANCE / r).acos() } else { 1.0 };
    ideal.clamp(6f64.to_radians(), 20f64.to_radians())
}

impl Surf {
    /// (u, v) of a point given in the surface's frame. `u` is `None` on the
    /// axis, where every angle is equally right.
    fn params(&self, p: V3) -> (Option<f64>, f64) {
        let radial = p[0].hypot(p[1]);
        let angle = (radial > 1e-7).then(|| p[1].atan2(p[0]));
        if let Surf::Torus { major, inner: true, .. } = self {
            return ((radial > 1e-7).then(|| (-p[1]).atan2(-p[0])), p[2].atan2(-radial - major));
        }
        match self {
            Surf::Plane => (Some(p[0]), p[1]),
            Surf::Cylinder { .. } | Surf::Cone { .. } => (angle, p[2]),
            Surf::Sphere { .. } => (angle, p[2].atan2(radial)),
            Surf::Torus { major, .. } => (angle, p[2].atan2(radial - major)),
            Surf::Spline(s) => {
                let (u, v) = s.invert(p);
                (Some(u), v)
            }
        }
    }

    /// Point and outward normal at (u, v), in the surface's frame. The normal
    /// is `None` where the surface is too pinched to have one; such a vertex
    /// takes it from its triangles afterwards.
    fn eval(&self, u: f64, v: f64) -> (V3, Option<V3>) {
        let (s, c) = u.sin_cos();
        match self {
            Surf::Plane => ([u, v, 0.0], Some([0.0, 0.0, 1.0])),
            Surf::Cylinder { r } => ([r * c, r * s, v], Some([c, s, 0.0])),
            Surf::Cone { r, tan } => {
                let radius = r + v * tan;
                ([radius * c, radius * s, v], unit([c, s, -tan]))
            }
            Surf::Sphere { r } => {
                let (sv, cv) = v.sin_cos();
                ([r * cv * c, r * cv * s, r * sv], Some([cv * c, cv * s, sv]))
            }
            Surf::Torus { major, minor, .. } => {
                let (sv, cv) = v.sin_cos();
                let radius = major + minor * cv;
                // On the spindle the radius is negative, which turns the
                // surface inside out relative to this formula.
                let flip = if radius < 0.0 { -1.0 } else { 1.0 };
                ([radius * c, radius * s, minor * sv], Some([flip * cv * c, flip * cv * s, flip * sv]))
            }
            Surf::Spline(spline) => {
                let (hu, hv) = ((spline.u1 - spline.u0) * 1e-4, (spline.v1 - spline.v0) * 1e-4);
                let du = sub(spline.eval(u + hu, v), spline.eval(u - hu, v));
                let dv = sub(spline.eval(u, v + hv), spline.eval(u, v - hv));
                (spline.eval(u, v), unit(cross(du, dv)))
            }
        }
    }

    /// How far each parameter runs before the surface comes back round to
    /// where it started; 0 for one that does not.
    fn periods(&self) -> [f64; 2] {
        match self {
            Surf::Plane => [0.0, 0.0],
            Surf::Torus { .. } => [TAU, TAU],
            Surf::Spline(s) => s.periods,
            _ => [TAU, 0.0],
        }
    }

    /// Where triangles must be cut, along u and along v, for no flat
    /// triangle to stray visibly from the surface.
    fn cuts(&self) -> [Cuts; 2] {
        match self {
            Surf::Plane => [Cuts::Every(f64::INFINITY), Cuts::Every(f64::INFINITY)],
            Surf::Cylinder { r } | Surf::Cone { r, .. } => [Cuts::Every(angle_step(r.abs().max(0.5))), Cuts::Every(f64::INFINITY)],
            Surf::Sphere { r } => [Cuts::Every(angle_step(*r)), Cuts::Every(angle_step(*r))],
            Surf::Torus { major, minor, .. } => [Cuts::Every(angle_step(major + minor)), Cuts::Every(angle_step(*minor))],
            Surf::Spline(s) => [0, 1].map(|axis| s.cuts(axis)),
        }
    }

    /// Where the surface closes to a point in the direction `towards` (+1 or
    /// -1 along v): a sphere's pole, a cone's apex.
    fn pole(&self, towards: f64) -> Option<f64> {
        match self {
            Surf::Sphere { .. } => Some(FRAC_PI_2 * towards),
            Surf::Cone { r, tan } if tan.abs() > 1e-9 => Some(-r / tan),
            _ => None,
        }
    }
}

/// A point of the polygon in parameter space, with its exact position when it
/// came from an edge (so neighbouring faces meet without gaps).
#[derive(Clone, Copy)]
struct P {
    uv: [f64; 2],
    pos: Option<V3>,
}

struct Builder<'a> {
    ctx: &'a Ctx<'a>,
    /// Sampled EDGE_CURVEs, start vertex to end vertex. Shared so the two
    /// faces either side of an edge use the very same points.
    edges: HashMap<u64, Vec<V3>>,
    mesh: Mesh,
}

impl Builder<'_> {
    fn face(&mut self, id: u64, color: [u8; 3]) -> Option<()> {
        let f = self.ctx.file;
        let fr = f.first(id)?;
        let same_sense = fr.s(3) != Some("F");

        let mut loops: Vec<Vec<V3>> = Vec::new();
        for bound in fr.refs(1) {
            let Some(br) = f.first(bound) else { continue };
            let Some(lr) = br.r(1).and_then(|l| f.first(l)) else { continue };
            if lr.kind != "EDGE_LOOP" {
                continue;
            }
            let mut pts: Vec<V3> = Vec::new();
            for oriented in lr.refs(1) {
                self.oriented_edge(oriented, &mut pts);
            }
            if br.s(2) == Some("F") {
                pts.reverse();
            }
            pts.dedup_by(|a, b| norm(sub(*a, *b)) < 1e-7);
            while pts.len() > 1 && norm(sub(pts[0], pts[pts.len() - 1])) < 1e-7 {
                pts.pop();
            }
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }

        let (surf, frame) = self.surface(fr.r(2)?, &loops)?;
        let to_local = frame.inverse();
        let mut rings: Vec<(Vec<P>, [i32; 2])> = loops.iter().filter_map(|l| ring(&surf, &to_local, l)).collect();
        let mut rings = polygon(&surf, &mut rings, same_sense)?;
        if !matches!(surf, Surf::Plane) {
            rings.iter_mut().for_each(straighten);
        }

        // Triangulate the flat polygon.
        let mut pts: Vec<P> = Vec::new();
        let mut flat: Vec<f64> = Vec::new();
        let mut holes: Vec<usize> = Vec::new();
        for (n, ring) in rings.iter().enumerate() {
            if n > 0 {
                holes.push(pts.len());
            }
            for p in ring {
                flat.extend(p.uv);
                pts.push(*p);
            }
        }
        let indices = earcutr::earcut(&flat, &holes, 2).ok()?;
        let mut tris: Vec<[u32; 3]> = indices.chunks_exact(3).map(|t| [t[0] as u32, t[1] as u32, t[2] as u32]).collect();
        refine(&mut pts, &mut tris, &surf.cuts());

        // Back onto the surface.
        let base = (self.mesh.positions.len() / 3) as u32;
        let sign = if same_sense { 1.0 } else { -1.0 };
        let mut world: Vec<V3> = Vec::with_capacity(pts.len());
        let mut normals: Vec<Option<V3>> = Vec::with_capacity(pts.len());
        for p in &pts {
            let (local, normal) = surf.eval(p.uv[0], p.uv[1]);
            world.push(p.pos.unwrap_or_else(|| frame.point(local)));
            normals.push(normal.map(|n| mul(frame.dir(n), sign)));
        }
        // A last line of defence: a face cannot reach far beyond its own
        // edges. If the mesh does, the parameter polygon came out wrong, and
        // a missing face reads better than a flap across the model.
        let mut bounds = Aabb::EMPTY;
        loops.iter().flatten().for_each(|&p| bounds.grow(p));
        let reach = norm(bounds.size()) + 1e-6;
        let strays = world.iter().any(|p| (0..3).any(|k| p[k] < bounds.min[k] - reach || p[k] > bounds.max[k] + reach));
        if strays && !loops.is_empty() {
            return None;
        }
        let mut smooth: Vec<V3> = vec![[0.0; 3]; pts.len()];
        for t in &mut tris {
            let [a, b, c] = t.map(|i| world[i as usize]);
            let facing = cross(sub(b, a), sub(c, a));
            match t.iter().find_map(|&i| normals[i as usize]) {
                // Wind every triangle to face the way the surface does.
                Some(n) if dot(facing, n) < 0.0 => t.swap(1, 2),
                Some(_) => {}
                None => t.iter().for_each(|&i| smooth[i as usize] = add(smooth[i as usize], facing)),
            }
        }
        for i in 0..pts.len() {
            let normal = normals[i].or_else(|| unit(smooth[i])).unwrap_or([0.0, 0.0, 1.0]);
            self.mesh.positions.extend(world[i].map(|v| v as f32));
            self.mesh.normals.extend(normal.map(|v| v as f32));
            self.mesh.colors.extend(color);
        }
        self.mesh.indices.extend(tris.iter().flatten().map(|i| base + i));
        Some(())
    }

    fn surface(&self, id: u64, loops: &[Vec<V3>]) -> Option<(Surf, Xform)> {
        let f = self.ctx.file;
        let scale = self.ctx.scale;
        let r = f.first(id)?;
        let frame = || r.r(1).and_then(|p| self.ctx.placement(p));
        Some(match r.kind {
            "PLANE" => (Surf::Plane, frame()?),
            "CYLINDRICAL_SURFACE" => (Surf::Cylinder { r: r.f(2)? * scale }, frame()?),
            "CONICAL_SURFACE" => (Surf::Cone { r: r.f(2)? * scale, tan: r.f(3)?.tan() }, frame()?),
            "SPHERICAL_SURFACE" => (Surf::Sphere { r: r.f(2)? * scale }, frame()?),
            "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" => {
                let (major, minor) = (r.f(2)? * scale, r.f(3)? * scale);
                let inner = r.kind == "DEGENERATE_TOROIDAL_SURFACE" && minor > major && r.s(4) == Some("F");
                (Surf::Torus { major, minor, inner }, frame()?)
            }
            _ => match SplineSurface::read(self.ctx, id) {
                Some(spline) => (Surf::Spline(Box::new(spline)), Xform::IDENTITY),
                // A surface type not handled yet (revolved, extruded, offset):
                // flatten the face onto the plane its outline best fits. Right
                // for a flat face, a rough patch for a curved one.
                None => (Surf::Plane, best_fit_plane(loops.iter().max_by_key(|l| l.len())?)?),
            },
        })
    }

    /// Append the points of an edge as its loop travels it, leaving off the
    /// last (the next edge starts there).
    fn oriented_edge(&mut self, id: u64, out: &mut Vec<V3>) -> Option<()> {
        let oriented = self.ctx.file.first(id)?;
        let edge = oriented.r(3)?;
        let forward = oriented.s(4) != Some("F");
        if !self.edges.contains_key(&edge) {
            let sampled = self.sample_edge(edge).unwrap_or_default();
            self.edges.insert(edge, sampled);
        }
        let pts = &self.edges[&edge];
        if pts.len() < 2 {
            return None;
        }
        if forward {
            out.extend(&pts[..pts.len() - 1]);
        } else {
            out.extend(pts[1..].iter().rev());
        }
        Some(())
    }

    /// An EDGE_CURVE as a polyline from its first vertex to its second.
    fn sample_edge(&self, id: u64) -> Option<Vec<V3>> {
        let f = self.ctx.file;
        let er = f.first(id)?;
        let (v1, v2) = (er.r(1)?, er.r(2)?);
        let (p1, p2) = (self.ctx.vertex(v1)?, self.ctx.vertex(v2)?);
        let closed = v1 == v2 || norm(sub(p1, p2)) < 1e-7;
        let along = er.s(4) != Some("F");
        // Curves are sampled in their own direction; an edge that runs
        // against its curve covers the stretch from its end back to its start.
        let (a, b) = if along { (p1, p2) } else { (p2, p1) };
        let curve = self.ctx.curve(er.r(3)?);
        let cr = f.first(curve)?;
        let scale = self.ctx.scale;

        let arc = |frame: Xform, rx: f64, ry: f64| -> Vec<V3> {
            let to_local = frame.inverse();
            let angle = |p: V3| {
                let q = to_local.point(p);
                (q[1] / ry).atan2(q[0] / rx)
            };
            let start = angle(a);
            let mut sweep = (angle(b) - start).rem_euclid(TAU);
            if closed || sweep < 1e-9 {
                sweep = TAU;
            }
            let n = ((sweep / angle_step(rx.max(ry))).ceil() as usize).max(2);
            let mut pts: Vec<V3> = (0..=n)
                .map(|i| {
                    let t = start + sweep * i as f64 / n as f64;
                    frame.point([rx * t.cos(), ry * t.sin(), 0.0])
                })
                .collect();
            pts[0] = a;
            pts[n] = b;
            pts
        };

        let mut pts = match cr.kind {
            "CIRCLE" => {
                let r = cr.f(2)? * scale;
                arc(self.ctx.placement(cr.r(1)?)?, r, r)
            }
            "ELLIPSE" => arc(self.ctx.placement(cr.r(1)?)?, cr.f(2)? * scale, cr.f(3)? * scale),
            "LINE" => vec![a, b],
            _ => match SplineCurve::read(self.ctx, curve) {
                Some(spline) => {
                    let n = (spline.ctrl.len() * 2).clamp(4, 32);
                    let mut pts: Vec<V3> = (0..=n).map(|i| spline.eval(i as f64 / n as f64)).collect();
                    // Trust the vertices over the curve's own ends, and its
                    // direction only as far as they agree with it.
                    if !closed && norm(sub(pts[0], b)) < norm(sub(pts[0], a)) {
                        pts.reverse();
                    }
                    pts[0] = a;
                    pts[n] = b;
                    pts
                }
                None => vec![a, b],
            },
        };
        if !along {
            pts.reverse();
        }
        Some(pts)
    }
}

/// Carry one loop into parameter space, unwrapping angles so the ring is
/// continuous. Returns how many whole turns it makes in u and in v.
fn ring(surf: &Surf, to_local: &Xform, pts: &[V3]) -> Option<(Vec<P>, [i32; 2])> {
    let raw: Vec<(Option<f64>, f64)> = pts.iter().map(|&p| surf.params(to_local.point(p))).collect();
    // Start somewhere the angle means something.
    let start = raw.iter().position(|p| p.0.is_some())?;
    let periods = surf.periods();
    let near = |value: f64, reference: f64, axis: usize| {
        let period = periods[axis];
        if period > 0.0 { value + ((reference - value) / period).round() * period } else { value }
    };

    let mut out: Vec<P> = Vec::with_capacity(pts.len() + 2);
    let (mut u, mut v) = (raw[start].0?, raw[start].1);
    let first = [u, v];
    // A point on the axis (a pole, an apex) is a whole edge in parameter
    // space: arrive at the angle travelled so far, leave at the next one.
    let mut at_pole: Option<f64> = None;
    for k in 0..pts.len() {
        let i = (start + k) % pts.len();
        let v_here = near(raw[i].1, v, 1);
        match raw[i].0 {
            Some(angle) => {
                u = if k == 0 { angle } else { near(angle, u, 0) };
                if let Some(pole_v) = at_pole.take() {
                    out.push(P { uv: [u, pole_v], pos: None });
                }
                v = v_here;
                out.push(P { uv: [u, v], pos: Some(pts[i]) });
            }
            None => {
                v = v_here;
                out.push(P { uv: [u, v], pos: Some(pts[i]) });
                at_pole = Some(v);
            }
        }
    }
    let close = [near(first[0], u, 0), near(first[1], v, 1)];
    if let Some(pole_v) = at_pole {
        out.push(P { uv: [close[0], pole_v], pos: None });
    }
    let turns = [0, 1].map(|axis| if periods[axis] > 0.0 { ((close[axis] - first[axis]) / periods[axis]).round() as i32 } else { 0 });
    Some((out, turns))
}

fn signed_area(ring: &[P]) -> f64 {
    let mut sum = 0.0;
    for i in 0..ring.len() {
        let (a, b) = (ring[i].uv, ring[(i + 1) % ring.len()].uv);
        sum += a[0] * b[1] - b[0] * a[1];
    }
    sum / 2.0
}

fn mean(ring: &[P], axis: usize) -> f64 {
    ring.iter().map(|p| p.uv[axis]).sum::<f64>() / ring.len() as f64
}

fn shift(ring: &mut [P], axis: usize, by: f64) {
    ring.iter_mut().for_each(|p| p.uv[axis] += by);
}

/// Turn the rings of a face into one outer polygon followed by its holes.
///
/// Rings that close in parameter space are used as they are. Rings that run
/// once round the surface are open there: two of them bound a band between
/// them (a hole through a plate), one alone bounds a cap that closes over a
/// pole or an apex (a dome, a countersink's cone tip).
fn polygon(surf: &Surf, rings: &mut Vec<(Vec<P>, [i32; 2])>, same_sense: bool) -> Option<Vec<Vec<P>>> {
    let periods = surf.periods();
    if rings.is_empty() {
        // Nothing trims it: the whole of a closed surface.
        return match surf {
            Surf::Sphere { .. } => Some(vec![rect([0.0, -FRAC_PI_2], [TAU, FRAC_PI_2])]),
            Surf::Torus { .. } => Some(vec![rect([0.0, 0.0], [TAU, TAU])]),
            _ => None,
        };
    }
    if rings.iter().any(|r| r.1[0] != 0 && r.1[1] != 0) {
        return None;
    }
    // Which parameter, if either, the open rings run along.
    let axis = if rings.iter().any(|r| r.1[0] != 0) {
        0
    } else if rings.iter().any(|r| r.1[1] != 0) {
        1
    } else {
        let outer = (0..rings.len()).max_by(|&a, &b| signed_area(&rings[a].0).abs().total_cmp(&signed_area(&rings[b].0).abs()))?;
        rings.swap(0, outer);
        // Holes may have been unwrapped a turn away from the outline.
        for a in 0..2 {
            if periods[a] > 0.0 {
                let target = mean(&rings[0].0, a);
                for ring in rings[1..].iter_mut() {
                    let by = ((target - mean(&ring.0, a)) / periods[a]).round() * periods[a];
                    shift(&mut ring.0, a, by);
                }
            }
        }
        return Some(rings.drain(..).map(|r| r.0).collect());
    };
    let other = 1 - axis;
    // One whole turn along the axis the open rings run on.
    let turn = periods[axis];

    let (mut open, closed): (Vec<_>, Vec<_>) = rings.drain(..).partition(|r| r.1[axis] != 0);
    // The first open ring runs forwards and sets where the band starts.
    let (mut a, turns) = open.remove(0);
    let forwards = turns[axis] > 0;
    if !forwards {
        a.reverse();
    }
    // The band is cut open where this ring starts, and a hole lying across
    // the cut would end up half outside the polygon. Start the ring at a
    // point no hole reaches.
    let spans: Vec<(f64, f64)> = closed
        .iter()
        .map(|(ring, _)| {
            let values = ring.iter().map(|p| p.uv[axis]);
            (values.clone().fold(f64::INFINITY, f64::min), values.fold(f64::NEG_INFINITY, f64::max))
        })
        .collect();
    let margin = turn / 180.0;
    let clear = |value: f64| {
        spans.iter().all(|&(lo, hi)| {
            let width = hi - lo + 2.0 * margin;
            width < turn && (value - (lo - margin)).rem_euclid(turn) > width
        })
    };
    if let Some(begin) = (0..a.len()).find(|&i| clear(a[i].uv[axis])) {
        for p in &mut a[..begin] {
            p.uv[axis] += turn;
        }
        a.rotate_left(begin);
    }
    let start = a[0].uv[axis];
    let mut outer = a.clone();
    outer.push(P { uv: with(a[0].uv, axis, start + turn), pos: a[0].pos });

    match open.len() {
        1 => {
            // The far edge of the band, travelled backwards so the two
            // together go once round the polygon.
            let (mut b, turns) = open.remove(0);
            if turns[axis] > 0 {
                b.reverse();
            }
            // Begin with the point nearest the band's end, a turn on.
            let offset = |p: &P| (start + turn - p.uv[axis]).rem_euclid(turn);
            let begin = (0..b.len()).min_by(|&i, &j| offset(&b[i]).total_cmp(&offset(&b[j])))?;
            b.rotate_left(begin);
            let mut at = start + turn - offset(&b[0]);
            let first = P { uv: with(b[0].uv, axis, at), pos: b[0].pos };
            // The ring was unwrapped from its own first point, so rotated it
            // jumps a whole turn where it used to close: step by the short way.
            let mut previous = b[0].uv[axis];
            for p in &b {
                let step = p.uv[axis] - previous;
                at += step - (step / turn).round() * turn;
                previous = p.uv[axis];
                outer.push(P { uv: with(p.uv, axis, at), pos: p.pos });
            }
            outer.push(P { uv: with(first.uv, axis, first.uv[axis] - turn), pos: first.pos });
        }
        0 if axis == 0 => {
            // Material lies to the left of a loop seen from outside, which in
            // (u, v) is towards +v for a loop running in +u.
            let towards = if forwards == same_sense { 1.0 } else { -1.0 };
            let pole = surf.pole(towards)?;
            outer.push(P { uv: [start + turn, pole], pos: None });
            outer.push(P { uv: [start, pole], pos: None });
        }
        _ => return None,
    }

    let mut out = vec![outer];
    for (mut ring, _) in closed {
        let by = ((start + turn / 2.0 - mean(&ring, axis)) / turn).round() * turn;
        shift(&mut ring, axis, by);
        if periods[other] > 0.0 {
            let by = ((mean(&out[0], other) - mean(&ring, other)) / periods[other]).round() * periods[other];
            shift(&mut ring, other, by);
        }
        out.push(ring);
    }
    Some(out)
}

/// Drop the points along the straight runs of a ring. A rim circle is a
/// straight line in (u, v), and left in, its points make the triangulation a
/// fan of slivers that each wrap half the surface; `refine` puts points back
/// where the surface actually needs them.
fn straighten(ring: &mut Vec<P>) {
    let n = ring.len();
    if n < 4 {
        return;
    }
    let keep: Vec<bool> = (0..n)
        .map(|i| {
            let (a, b, c) = (ring[(i + n - 1) % n].uv, ring[i].uv, ring[(i + 1) % n].uv);
            let (ab, bc) = ([b[0] - a[0], b[1] - a[1]], [c[0] - b[0], c[1] - b[1]]);
            let turn = ab[0] * bc[1] - ab[1] * bc[0];
            let along = ab[0] * bc[0] + ab[1] * bc[1];
            turn.abs() > 1e-7 * (ab[0].hypot(ab[1]) * bc[0].hypot(bc[1])).max(1e-12) || along <= 0.0
        })
        .collect();
    if keep.iter().filter(|k| **k).count() >= 3 {
        let mut i = 0;
        ring.retain(|_| {
            i += 1;
            keep[i - 1]
        });
    }
}

fn with(mut uv: [f64; 2], axis: usize, value: f64) -> [f64; 2] {
    uv[axis] = value;
    uv
}

fn rect(lo: [f64; 2], hi: [f64; 2]) -> Vec<P> {
    [[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]].map(|uv| P { uv, pos: None }).to_vec()
}

/// Where triangles are cut along one parameter.
enum Cuts {
    /// At every whole multiple of this step; nowhere if it is infinite.
    Every(f64),
    /// At these values, in order, and again every `period` if that is not 0.
    At { values: Vec<f64>, period: f64 },
}

impl Cuts {
    /// The cuts strictly between `lo` and `hi`, in order; none if there would
    /// be absurdly many.
    fn between(&self, lo: f64, hi: f64) -> Vec<f64> {
        let (lo, hi) = (lo + 1e-9, hi - 1e-9);
        match self {
            Cuts::Every(step) => {
                if !step.is_finite() || *step <= 0.0 {
                    return Vec::new();
                }
                let (first, last) = ((lo / step).floor() as i64 + 1, (hi / step).ceil() as i64 - 1);
                if last - first > 4096 {
                    return Vec::new();
                }
                (first..=last).map(|k| k as f64 * step).collect()
            }
            Cuts::At { values, period } => {
                let Some(&base) = values.first() else { return Vec::new() };
                let turns = if *period > 0.0 { ((lo - base) / period).floor() as i64..=((hi - base) / period).floor() as i64 } else { 0..=0 };
                if turns.end() - turns.start() > 64 {
                    return Vec::new();
                }
                let mut out: Vec<f64> = turns.flat_map(|n| values.iter().map(move |v| v + n as f64 * period)).filter(|v| *v > lo && *v < hi).collect();
                out.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
                out
            }
        }
    }
}

/// Cut triangles along lines of constant u (and v) at `cuts`, so that no
/// flat triangle spans more of a curved surface than it can follow.
///
/// The cuts sit at fixed values rather than relative to the face (whole
/// multiples of a step, places picked along a spline's knots), so two faces of the same surface
/// cut their shared rim at the same places. New points are shared within the
/// face, keeping it closed.
fn refine(pts: &mut Vec<P>, tris: &mut Vec<[u32; 3]>, cuts: &[Cuts; 2]) {
    let mut made: HashMap<(i64, i64), u32> = HashMap::new();
    for axis in 0..2 {
        let mut next: Vec<[u32; 3]> = Vec::with_capacity(tris.len() * 2);
        for &t in tris.iter() {
            let values = t.map(|i| pts[i as usize].uv[axis]);
            let lo = values.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let inside = cuts[axis].between(lo, hi);
            if inside.is_empty() {
                next.push(t);
                continue;
            }
            // Slices between consecutive cuts, the outer two open-ended.
            let bounds: Vec<f64> = std::iter::once(lo - 1.0).chain(inside).chain(std::iter::once(hi + 1.0)).collect();
            for pair in bounds.windows(2) {
                let above = clip(pts, &mut made, &t, axis, pair[0], 1.0);
                let piece = clip(pts, &mut made, &above, axis, pair[1], -1.0);
                for i in 1..piece.len().saturating_sub(1) {
                    next.push([piece[0], piece[i], piece[i + 1]]);
                }
            }
        }
        *tris = next;
    }
}

/// The part of a convex polygon on one side of the line `uv[axis] = bound`
/// (`side` +1 keeps what is above it, -1 what is below).
fn clip(pts: &mut Vec<P>, made: &mut HashMap<(i64, i64), u32>, poly: &[u32], axis: usize, bound: f64, side: f64) -> Vec<u32> {
    let mut out = Vec::with_capacity(poly.len() + 2);
    let depth = |p: &P| (p.uv[axis] - bound) * side;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        let (da, db) = (depth(&pts[a as usize]), depth(&pts[b as usize]));
        if da >= -1e-9 {
            out.push(a);
        }
        if (da < -1e-9 && db > 1e-9) || (da > 1e-9 && db < -1e-9) {
            let (pa, pb) = (pts[a as usize].uv, pts[b as usize].uv);
            let s = da / (da - db);
            let mut uv = [pa[0] + (pb[0] - pa[0]) * s, pa[1] + (pb[1] - pa[1]) * s];
            uv[axis] = bound;
            let key = ((uv[0] * 1e7).round() as i64, (uv[1] * 1e7).round() as i64);
            out.push(*made.entry(key).or_insert_with(|| {
                pts.push(P { uv, pos: None });
                pts.len() as u32 - 1
            }));
        }
    }
    out.dedup();
    out
}

/// A frame whose z is the normal of the plane a loop best fits (Newell).
fn best_fit_plane(pts: &[V3]) -> Option<Xform> {
    let mut normal = [0.0; 3];
    let mut center = [0.0; 3];
    for i in 0..pts.len() {
        let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
        normal = add(normal, [(a[1] - b[1]) * (a[2] + b[2]), (a[2] - b[2]) * (a[0] + b[0]), (a[0] - b[0]) * (a[1] + b[1])]);
        center = add(center, a);
    }
    let z = unit(normal)?;
    let x = unit(cross([0.0, 1.0, 0.0], z)).or_else(|| unit(cross([1.0, 0.0, 0.0], z)))?;
    Some(Xform::from_axes(mul(center, 1.0 / pts.len() as f64), x, cross(z, x), z))
}

// ---------------------------------------------------------------- splines --

/// Knots with their multiplicities written out.
fn knot_vector(mults: &[Param], knots: &[Param]) -> Vec<f64> {
    let mut out = Vec::new();
    for (m, k) in mults.iter().zip(knots) {
        let (Some(m), Some(k)) = (m.as_f64(), k.as_f64()) else { continue };
        out.extend(std::iter::repeat_n(k, m as usize));
    }
    out
}

/// The `degree + 1` basis functions that are non-zero at `t`, and the index of
/// the first control point they weigh (Piegl & Tiller, A2.1 and A2.2).
fn basis(knots: &[f64], degree: usize, count: usize, t: f64) -> (usize, Vec<f64>) {
    let n = count - 1;
    let mut span = degree;
    if t >= knots[n + 1] {
        span = n;
    } else {
        while span < n && t >= knots[span + 1] {
            span += 1;
        }
    }
    let mut values = vec![0.0; degree + 1];
    let mut left = vec![0.0; degree + 1];
    let mut right = vec![0.0; degree + 1];
    values[0] = 1.0;
    for j in 1..=degree {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            let denominator = right[r + 1] + left[j - r];
            let temp = if denominator.abs() > 1e-14 { values[r] / denominator } else { 0.0 };
            values[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        values[j] = saved;
    }
    (span - degree, values)
}

/// The arguments of a B-spline entity, which come either as one record with a
/// leading name or spread over the records of a complex instance.
struct SplineArgs<'a> {
    head: &'a [Param],
    knots: &'a [Param],
    weights: Option<&'a [Param]>,
}

fn spline_args<'a>(file: &'a StepFile, id: u64, what: &str) -> Option<SplineArgs<'a>> {
    let entity = file.get(id)?;
    let find = |kind: String| entity.records.iter().find(|r| r.kind == kind);
    let with_knots = find(format!("B_SPLINE_{what}_WITH_KNOTS"))?;
    let head_len = if what == "CURVE" { 5 } else { 7 };
    Some(match find(format!("B_SPLINE_{what}")) {
        Some(head) => SplineArgs {
            head: &head.args,
            knots: &with_knots.args,
            weights: find(format!("RATIONAL_B_SPLINE_{what}")).map(|r| r.l(0)),
        },
        None => SplineArgs {
            head: with_knots.args.get(1..1 + head_len)?,
            knots: with_knots.args.get(1 + head_len..)?,
            weights: None,
        },
    })
}

pub(crate) struct SplineCurve {
    degree: usize,
    /// Homogeneous: (w*x, w*y, w*z, w).
    pub(crate) ctrl: Vec<[f64; 4]>,
    knots: Vec<f64>,
}

impl SplineCurve {
    pub(crate) fn read(ctx: &Ctx, id: u64) -> Option<SplineCurve> {
        let args = spline_args(ctx.file, id, "CURVE")?;
        let degree = args.head.first()?.as_f64()? as usize;
        let ctrl: Vec<[f64; 4]> = args
            .head
            .get(1)?
            .as_list()
            .iter()
            .enumerate()
            .filter_map(|(i, p)| {
                let p = ctx.point(p.as_ref()?)?;
                let w = args.weights.and_then(|w| w.get(i)?.as_f64()).unwrap_or(1.0);
                Some([p[0] * w, p[1] * w, p[2] * w, w])
            })
            .collect();
        let knots = knot_vector(args.knots.first()?.as_list(), args.knots.get(1)?.as_list());
        (ctrl.len() > degree && knots.len() == ctrl.len() + degree + 1).then_some(SplineCurve { degree, ctrl, knots })
    }

    /// The point `s` of the way along, 0..1.
    pub(crate) fn eval(&self, s: f64) -> V3 {
        let (lo, hi) = (self.knots[self.degree], self.knots[self.ctrl.len()]);
        let (first, weights) = basis(&self.knots, self.degree, self.ctrl.len(), lo + (hi - lo) * s);
        let mut sum = [0.0; 4];
        for (k, w) in weights.iter().enumerate() {
            for c in 0..4 {
                sum[c] += self.ctrl[first + k][c] * w;
            }
        }
        [sum[0] / sum[3], sum[1] / sum[3], sum[2] / sum[3]]
    }
}

/// The normal of the spline surface `id` at the point of it nearest `p`, the
/// way its parameters run (u across v): a face's `same_sense` says whether
/// that is out of the part. `None` for any other surface, or where `p` is not
/// on it.
pub(crate) fn spline_normal(ctx: &Ctx, id: u64, p: V3) -> Option<V3> {
    let spline = SplineSurface::read(ctx, id)?;
    let (u, v) = spline.invert(p);
    let surface = Surf::Spline(Box::new(spline));
    let (on, normal) = surface.eval(u, v);
    (norm(sub(on, p)) < 0.01).then_some(normal)?
}

struct SplineSurface {
    degree: [usize; 2],
    /// Control points per row: `ctrl[i * count[1] + j]`.
    count: [usize; 2],
    ctrl: Vec<[f64; 4]>,
    knots: [Vec<f64>; 2],
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    /// The parameter range in each direction the surface closes on itself
    /// over (a revolved shape exported as a spline), else 0.
    periods: [f64; 2],
    /// A coarse grid of (u, v, point) to start point inversion from.
    grid: Vec<(f64, f64, V3)>,
}

impl SplineSurface {
    fn read(ctx: &Ctx, id: u64) -> Option<SplineSurface> {
        let args = spline_args(ctx.file, id, "SURFACE")?;
        let degree = [args.head.first()?.as_f64()? as usize, args.head.get(1)?.as_f64()? as usize];
        let rows = args.head.get(2)?.as_list();
        let count = [rows.len(), rows.first()?.as_list().len()];
        let mut ctrl = Vec::with_capacity(count[0] * count[1]);
        for (i, row) in rows.iter().enumerate() {
            for (j, p) in row.as_list().iter().enumerate() {
                let p = ctx.point(p.as_ref()?)?;
                let w = args.weights.and_then(|w| w.get(i)?.as_list().get(j)?.as_f64()).unwrap_or(1.0);
                ctrl.push([p[0] * w, p[1] * w, p[2] * w, w]);
            }
        }
        let knots = [
            knot_vector(args.knots.first()?.as_list(), args.knots.get(2)?.as_list()),
            knot_vector(args.knots.get(1)?.as_list(), args.knots.get(3)?.as_list()),
        ];
        let valid = (0..2).all(|a| count[a] > degree[a] && knots[a].len() == count[a] + degree[a] + 1);
        if !valid || ctrl.len() != count[0] * count[1] {
            return None;
        }
        let mut surface = SplineSurface {
            u0: knots[0][degree[0]],
            u1: knots[0][count[0]],
            v0: knots[1][degree[1]],
            v1: knots[1][count[1]],
            degree,
            count,
            ctrl,
            knots,
            periods: [0.0; 2],
            grid: Vec::new(),
        };
        // Closed if the two ends of the range trace the same curve.
        let (du, dv) = (surface.u1 - surface.u0, surface.v1 - surface.v0);
        let same = |a: V3, b: V3| norm(sub(a, b)) < 1e-5;
        let at = |k: usize| k as f64 / 6.0;
        if (0..=6).all(|k| same(surface.eval(surface.u0, surface.v0 + dv * at(k)), surface.eval(surface.u1, surface.v0 + dv * at(k)))) {
            surface.periods[0] = du;
        }
        if (0..=6).all(|k| same(surface.eval(surface.u0 + du * at(k), surface.v0), surface.eval(surface.u0 + du * at(k), surface.v1))) {
            surface.periods[1] = dv;
        }
        const N: usize = 12;
        for i in 0..=N {
            for j in 0..=N {
                let u = surface.u0 + (surface.u1 - surface.u0) * i as f64 / N as f64;
                let v = surface.v0 + (surface.v1 - surface.v0) * j as f64 / N as f64;
                surface.grid.push((u, v, surface.eval(u, v)));
            }
        }
        Some(surface)
    }

    /// Where to cut along one parameter: as few places as keep every line of
    /// the other parameter within `CHORD_TOLERANCE` of its chords. Candidates
    /// split each knot span eight ways, so a bend inside one (a wire's,
    /// where it turns into its connector) is found, and runs that are
    /// near-straight across many spans merge into one.
    fn cuts(&self, axis: usize) -> Cuts {
        const SPLIT: usize = 8;
        const LINES: usize = 5;
        let range = |a: usize| if a == 0 { (self.u0, self.u1) } else { (self.v0, self.v1) };
        let ((lo, hi), (across_lo, across_hi)) = (range(axis), range(1 - axis));
        let mut knots: Vec<f64> = self.knots[axis].iter().copied().filter(|k| *k >= lo && *k <= hi).collect();
        knots.dedup();
        let mut candidates: Vec<f64> = knots.windows(2).flat_map(|span| (0..SPLIT).map(move |i| span[0] + (span[1] - span[0]) * i as f64 / SPLIT as f64)).collect();
        candidates.push(hi);
        let points: Vec<[V3; LINES]> = candidates
            .iter()
            .map(|&t| {
                std::array::from_fn(|k| {
                    let across = across_lo + (across_hi - across_lo) * k as f64 / (LINES - 1) as f64;
                    if axis == 0 { self.eval(t, across) } else { self.eval(across, t) }
                })
            })
            .collect();
        // Whether a point lies close enough to the chord between two others:
        // within the tolerance, and, as on a cylinder (`angle_step`), as an
        // arc of no more than 20 degrees would, which sags tan(5 deg) / 2 of
        // its chord.
        let sag = 5f64.to_radians().tan() / 2.0;
        let near = |p: V3, a: V3, b: V3| {
            let (ab, ap) = (sub(b, a), sub(p, a));
            let along = (dot(ap, ab) / dot(ab, ab).max(1e-18)).clamp(0.0, 1.0);
            norm(sub(p, add(a, mul(ab, along)))) <= CHORD_TOLERANCE.min(sag * norm(ab))
        };
        // A stretch spans at most eight knot spans, which keeps a flat
        // surface of many knots from costing the square of their number.
        let mut values = vec![candidates[0]];
        let mut from = 0;
        for to in 2..candidates.len() {
            let fits = to - from <= 8 * SPLIT && (from + 1..to).all(|m| (0..LINES).all(|k| near(points[m][k], points[from][k], points[to][k])));
            if !fits {
                from = to - 1;
                values.push(candidates[from]);
            }
        }
        values.push(hi);
        Cuts::At { values, period: self.periods[axis] }
    }

    /// The point at (u, v). A closed direction takes any value, a band round
    /// it being unwrapped to wherever its loops start; an open one is
    /// clamped to its range.
    fn eval(&self, u: f64, v: f64) -> V3 {
        let into = |t: f64, lo: f64, hi: f64, period: f64| if period > 0.0 { lo + (t - lo).rem_euclid(period) } else { t.clamp(lo, hi) };
        let (u, v) = (into(u, self.u0, self.u1, self.periods[0]), into(v, self.v0, self.v1, self.periods[1]));
        let (fu, wu) = basis(&self.knots[0], self.degree[0], self.count[0], u);
        let (fv, wv) = basis(&self.knots[1], self.degree[1], self.count[1], v);
        let mut sum = [0.0; 4];
        for (a, wa) in wu.iter().enumerate() {
            for (b, wb) in wv.iter().enumerate() {
                let p = self.ctrl[(fu + a) * self.count[1] + fv + b];
                for c in 0..4 {
                    sum[c] += p[c] * wa * wb;
                }
            }
        }
        [sum[0] / sum[3], sum[1] / sum[3], sum[2] / sum[3]]
    }

    /// The (u, v) whose point is nearest `p`: the best grid sample, polished
    /// with a few Gauss-Newton steps.
    fn invert(&self, p: V3) -> (f64, f64) {
        let nearest = self.grid.iter().min_by(|a, b| norm(sub(a.2, p)).total_cmp(&norm(sub(b.2, p)))).unwrap();
        let (mut u, mut v) = (nearest.0, nearest.1);
        let (hu, hv) = ((self.u1 - self.u0) * 1e-5, (self.v1 - self.v0) * 1e-5);
        for _ in 0..8 {
            let here = self.eval(u, v);
            let miss = sub(p, here);
            let du = mul(sub(self.eval(u + hu, v), self.eval(u - hu, v)), 0.5 / hu);
            let dv = mul(sub(self.eval(u, v + hv), self.eval(u, v - hv)), 0.5 / hv);
            let (a, b, c) = (dot(du, du), dot(du, dv), dot(dv, dv));
            let det = a * c - b * b;
            if det.abs() < 1e-18 {
                break;
            }
            let (ru, rv) = (dot(du, miss), dot(dv, miss));
            let (step_u, step_v) = ((c * ru - b * rv) / det, (a * rv - b * ru) / det);
            u = (u + step_u).clamp(self.u0, self.u1);
            v = (v + step_v).clamp(self.v0, self.v1);
            if step_u.abs() < hu && step_v.abs() < hv {
                break;
            }
        }
        (u, v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_band_whose_far_rim_wanders_closes_without_overlap() {
        // A hole's two rims, one running backwards round the cylinder and
        // the far one wavy in v. The band starts where the first ends, which
        // falls part way round the far one: walked from there, the far rim
        // crosses the point it was unwrapped from and must not jump a turn.
        let n = 12;
        let at = |k: usize| TAU * k as f64 / n as f64;
        let near: Vec<P> = (0..n).map(|k| P { uv: [-at(k), 1.0], pos: None }).collect();
        let far: Vec<P> = (0..n).map(|k| P { uv: [at(k), 0.1 * at(k).sin()], pos: None }).collect();
        let mut rings = vec![(near, [-1, 0]), (far, [1, 0])];
        let out = polygon(&Surf::Cylinder { r: 1.0 }, &mut rings, true).expect("a band");
        assert_eq!(out.len(), 1);
        // Height 1 less a sine that averages out over the turn.
        let area = signed_area(&out[0]).abs();
        assert!((area - TAU).abs() < 0.05, "area {area}, not {TAU}");
        let (lo, hi) = out[0].iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p.uv[0]), hi.max(p.uv[0])));
        assert!((hi - lo - TAU).abs() < 1e-9, "spans {} of a turn", (hi - lo) / TAU);
    }
}
