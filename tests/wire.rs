//! A Ø1 mm wire cut from a real Onshape export (tests/fixtures/wire.step):
//! its side one rational B-spline swept round a bent path, closed in u (a
//! circle in two arcs) and bounded by its two end circles. Its band in (u, v)
//! is unwrapped to where its loops start, which ran past the spline's own
//! parameter range; clamped there, the side drew as a flat ribbon.

use producer::geom::{cross, dot, norm, sub, V3};
use producer::{mesh, model, step};

#[test]
fn a_bent_wire_is_drawn_round() {
    let file = step::parse(include_bytes!("fixtures/wire.step")).expect("the fixture parses");
    let m = model::load(&file);
    assert_eq!(m.products.len(), 1);
    let r = m.products[0].geom.wire.expect("a wire") / 2.0;
    assert!((r - 0.5).abs() < 1e-6, "radius {r}");

    let meshes = mesh::build(&file, &m);
    let mesh = &meshes[0];
    assert_eq!(mesh.skipped, 0);
    let p = |i: u32| -> V3 { [0, 1, 2].map(|k| mesh.positions[i as usize * 3 + k] as f64) };
    let (mut volume, mut area) = (0.0, 0.0);
    for t in mesh.indices.chunks_exact(3) {
        let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
        volume += dot(a, cross(b, c)) / 6.0;
        area += norm(cross(sub(b, a), sub(c, a))) / 2.0;
    }
    // A tube of radius r and length L: its side is 2 pi r L, its volume pi
    // r^2 L, so the volume is r / 2 times the side's area. The ends are two
    // discs. This sweep is not quite a tube -- meshed far finer it still
    // holds 5% less -- but the ribbon held four times as much: its side had
    // next to no area, and what volume it had came from the ends.
    let side = area - 2.0 * std::f64::consts::PI * r * r;
    let expected = r / 2.0 * side;
    assert!(volume > 0.0, "inside out: {volume} mm3");
    assert!((volume - expected).abs() < 0.1 * expected, "{volume:.1} mm3 in a skin of {area:.1} mm2: a tube that size holds {expected:.1}");
    // Its centre line runs 139 mm.
    let length = side / (2.0 * std::f64::consts::PI * r);
    assert!(length > 125.0 && length < 145.0, "{length:.1} mm of wire");
}
