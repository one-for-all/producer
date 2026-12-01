//! Whether there is room past the ends of each hole for a nut or a head.
//!
//! A hole whose end opens onto another solid a millimetre or two away -- a
//! servo horn's, with the servo's case right behind it -- is as closed to
//! hardware as a blind one: no nut or head fits there, let alone a hand to
//! hold it. That is seen from the display triangles, since the analysis has
//! no solids: rays on the hole's axis, and round it inside its bore, from the
//! end outward.
//!
//! Only other parts count. A part's own triangles are no guide inside its
//! bores: a modelled thread is meshed with flanks that cut across the bore
//! (an MG90S's output shaft is full of them), and a blind floor is
//! `model::Cyl::closed`'s business.

use crate::geom::*;
use crate::mesh::Mesh;
use crate::model::Model;

/// Less than this clear on a hole's axis past its end, and nothing goes on
/// past it: an M3 nut and the thread through it take 3.4 mm, and something
/// has to get it there.
pub const ROOM: f64 = 4.0;

/// How far round the axis, as a fraction of the hole's radius, the rays run
/// besides the one on it: inside the bore, so a coaxial hole beyond it in the
/// next part lets them all through.
const RING: f64 = 0.7;

/// For each instance, for each cylinder of its product (`PartGeom::cyls`),
/// whether a hole there is crowded at `t0` and at `t1`: another part, not
/// hardware (`hardware`, per product), crosses its bore within `ROOM` past
/// that end. An end already blind (`Cyl::closed`) is taken as closed without
/// looking. Not worked out for shafts, or for parts that are hardware.
pub fn crowded_ends(model: &Model, meshes: &[Mesh], hardware: &[bool]) -> Vec<Vec<[bool; 2]>> {
    // Each product's mesh box, and each solid instance's box in the world.
    let local: Vec<Aabb> = meshes
        .iter()
        .map(|m| {
            let mut b = Aabb::EMPTY;
            for p in m.positions.chunks_exact(3) {
                b.grow([p[0] as f64, p[1] as f64, p[2] as f64]);
            }
            b
        })
        .collect();
    let solids: Vec<(usize, Xform, Aabb)> = model
        .instances
        .iter()
        .enumerate()
        .filter(|(_, i)| !hardware[i.product] && local.get(i.product).is_some_and(|b| !b.is_empty()))
        .map(|(n, i)| {
            let b = local[i.product];
            let mut world = Aabb::EMPTY;
            for k in 0..8 {
                world.grow(i.xf.point([0, 1, 2].map(|a| if k >> a & 1 == 0 { b.min[a] } else { b.max[a] })));
            }
            (n, i.xf.inverse(), world)
        })
        .collect();

    model
        .instances
        .iter()
        .enumerate()
        .map(|(own, inst)| {
            let cyls = &model.products[inst.product].geom.cyls;
            if hardware[inst.product] {
                return vec![[false; 2]; cyls.len()];
            }
            cyls.iter()
                .map(|c| {
                    if !c.concave {
                        return [false; 2];
                    }
                    let end = |t: f64, out: V3| {
                        let (o, out) = (inst.xf.point(add(c.o, mul(c.d, t))), inst.xf.dir(out));
                        blocked(o, out, c.r, own, &solids, model, meshes)
                    };
                    [c.closed[0] || end(c.t0, mul(c.d, -1.0)), c.closed[1] || end(c.t1, c.d)]
                })
                .collect()
        })
        .collect()
}

/// Whether a triangle of one of `solids` other than instance `own` lies
/// within `ROOM` of `o` along unit `out`, on the axis or `RING` of the way out
/// to radius `r`.
fn blocked(o: V3, out: V3, r: f64, own: usize, solids: &[(usize, Xform, Aabb)], model: &Model, meshes: &[Mesh]) -> bool {
    let across = unit(cross(out, if out[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] })).expect("not parallel");
    let up = cross(out, across);
    let starts: Vec<V3> = std::iter::once(o)
        .chain((0..6).map(|k| {
            let a = k as f64 * std::f64::consts::FRAC_PI_3;
            add(o, add(mul(across, RING * r * a.cos()), mul(up, RING * r * a.sin())))
        }))
        .collect();
    let mut reach = Aabb::EMPTY;
    for &s in &starts {
        reach.grow(add(s, mul(out, -0.05)));
        reach.grow(add(s, mul(out, ROOM)));
    }
    let overlaps = |a: &Aabb, b: &Aabb| (0..3).all(|k| a.min[k] <= b.max[k] && b.min[k] <= a.max[k]);
    solids.iter().filter(|(n, _, world)| *n != own && overlaps(world, &reach)).any(|(n, inverse, _)| {
        let mesh = &meshes[model.instances[*n].product];
        let (rays, dir): (Vec<V3>, V3) = (starts.iter().map(|&s| inverse.point(s)).collect(), inverse.dir(out));
        let mut near = Aabb::EMPTY;
        for &s in &rays {
            near.grow(add(s, mul(dir, -0.05)));
            near.grow(add(s, mul(dir, ROOM)));
        }
        let p = |i: u32| {
            let i = i as usize * 3;
            [mesh.positions[i] as f64, mesh.positions[i + 1] as f64, mesh.positions[i + 2] as f64]
        };
        mesh.indices.chunks_exact(3).any(|t| {
            let tri = [p(t[0]), p(t[1]), p(t[2])];
            let mut b = Aabb::EMPTY;
            tri.iter().for_each(|&v| b.grow(v));
            // A face lying flush on the end crowds it as much as one past it.
            overlaps(&b, &near) && rays.iter().any(|&s| hit(s, dir, &tri).is_some_and(|t| (-0.02..=ROOM).contains(&t)))
        })
    })
}

/// Where the ray from `o` along unit `d` meets the triangle, as the distance
/// along it (Möller–Trumbore).
fn hit(o: V3, d: V3, tri: &[V3; 3]) -> Option<f64> {
    let (e1, e2) = (sub(tri[1], tri[0]), sub(tri[2], tri[0]));
    let p = cross(d, e2);
    let det = dot(e1, p);
    if det.abs() < 1e-12 {
        return None;
    }
    let s = sub(o, tri[0]);
    let u = dot(s, p) / det;
    let q = cross(s, e1);
    let v = dot(d, q) / det;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0).then(|| dot(e2, q) / det)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Cyl, PartGeom, Product};

    /// A plate with a hole through z 0..2, and a block `gap` past its top end.
    fn plate_and_block(gap: f64) -> (Model, Vec<Mesh>) {
        let geom = |cyls: Vec<Cyl>| PartGeom { faces: Vec::new(), cyls, traps: Vec::new(), points: Vec::new(), bbox: Aabb::EMPTY, solids: 1, wire: None };
        let hole = Cyl { o: [0.0; 3], d: [0.0, 0.0, 1.0], r: 1.6, t0: 0.0, t1: 2.0, concave: true, pitch: None, closed: [false; 2] };
        let products = vec![Product { name: "Plate".into(), geom: geom(vec![hole]) }, Product { name: "Block".into(), geom: geom(Vec::new()) }];
        let instances = (0..2)
            .map(|n| crate::model::Instance { product: n, name: products[n].name.clone(), path: vec![], occurrence: vec![n as u64], xf: Xform::IDENTITY })
            .collect();
        // Each part drawn as one square across the axis: the plate's well
        // below the hole, the block's `gap` past its top end.
        let square = |z: f64| {
            let z = z as f32;
            Mesh { positions: vec![-10.0, -10.0, z, 10.0, -10.0, z, 10.0, 10.0, z, -10.0, 10.0, z], indices: vec![0, 1, 2, 0, 2, 3], ..Default::default() }
        };
        (Model { products, instances, scale: 1.0 }, vec![square(-5.0), square(2.0 + gap)])
    }

    #[test]
    fn a_solid_just_past_a_holes_end_crowds_it() {
        let (model, meshes) = plate_and_block(1.4);
        assert_eq!(crowded_ends(&model, &meshes, &[false, false])[0], [[false, true]]);
        // Lying right on it.
        let (model, meshes) = plate_and_block(0.0);
        assert_eq!(crowded_ends(&model, &meshes, &[false, false])[0], [[false, true]]);
        // Far enough off, there is room for a nut.
        let (model, meshes) = plate_and_block(ROOM + 0.5);
        assert_eq!(crowded_ends(&model, &meshes, &[false, false])[0], [[false, false]]);
        // Hardware is not in the way: it is what goes there.
        let (model, meshes) = plate_and_block(1.4);
        assert_eq!(crowded_ends(&model, &meshes, &[false, true])[0], [[false, false]]);
    }
}
