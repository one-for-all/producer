//! Sanity numbers for the display mesh, and optionally a Wavefront OBJ of the
//! whole assembly: `cargo run --release --example meshcheck -- file.step [out.obj]`.

use std::io::Write;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let bytes = std::fs::read(&args[0]).expect("cannot read the file");
    let started = std::time::Instant::now();
    let options = producer::scope::Options { include_buy_internals: args.iter().any(|a| a == "--include-internals"), ..Default::default() };
    let (mut report, meshes) = producer::analyze::analyze_with_options(&bytes, &options).unwrap();
    // Isolate a connection, keeping all of its participating parts.
    if let Some(at) = args.iter().position(|a| a == "--joint") {
        let id: usize = args[at + 1].parse().expect("--joint needs an integer");
        let joint = &report.joints[id];
        let ids: Vec<usize> = joint.fasteners.iter().copied().chain(joint.holes.iter().map(|h| h.instance)).collect();
        report.instances.retain(|i| ids.contains(&i.id));
    }
    // `--only NAME`: keep just the parts so named (the largest first), for a
    // close look at one of them.
    if let Some(at) = args.iter().position(|a| a == "--only") {
        let name = &args[at + 1];
        report.instances.retain(|i| &i.product == name);
        report.instances.sort_by_key(|i| std::cmp::Reverse(meshes[i.mesh].indices.len()));
        report.instances.truncate(1);
    }
    let seconds = started.elapsed().as_secs_f64();
    let tris: usize = meshes.iter().map(|m| m.indices.len() / 3).sum();
    println!("{seconds:.2} s, {} meshes, {} instances, {tris} triangles, {} faces skipped", meshes.len(), report.instances.len(), report.stats.skipped_faces);

    // A closed, consistently wound mesh has a positive volume; a part whose
    // triangles stray outside its own bounds has gone wrong somewhere.
    let mut seen = vec![false; meshes.len()];
    for inst in &report.instances {
        if std::mem::replace(&mut seen[inst.mesh], true) {
            continue;
        }
        let m = &meshes[inst.mesh];
        let p = |i: u32| [0, 1, 2].map(|k| m.positions[i as usize * 3 + k] as f64);
        let mut volume = 0.0;
        for t in m.indices.chunks_exact(3) {
            let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
            volume += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
        }
        if args.iter().any(|a| a == "--volumes") {
            println!("  {:<28} {:>7} tris  volume {:>10.2} mm3  skipped {}", inst.product, m.indices.len() / 3, volume / 6.0, m.skipped);
        }
    }

    if args.iter().any(|a| a == "--heavy") {
        let mut order: Vec<usize> = (0..meshes.len()).collect();
        order.sort_by_key(|&i| std::cmp::Reverse(meshes[i].indices.len()));
        for &i in order.iter().take(12) {
            let name = report.instances.iter().find(|inst| inst.mesh == i).map_or("?", |inst| inst.product.as_str());
            println!("  {:<40} {:>8} tris", name, meshes[i].indices.len() / 3);
        }
    }

    // A z-buffered picture from a three-quarter view, to look the mesh over
    // without a browser.
    if let Some(path) = args.iter().skip(1).find(|a| a.ends_with(".bmp")) {
        const W: usize = 1400;
        const H: usize = 1000;
        let norm = |v: [f64; 3]| { let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt(); [v[0] / n, v[1] / n, v[2] / n] };
        let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let flip = if args.iter().any(|a| a == "--back") { -1.0 } else { 1.0 };
        let toward = norm([1.0 * flip, -1.25 * flip, 0.8]);
        let right = norm(cross([0.0, 0.0, 1.0], toward));
        let up = cross(toward, right);
        let mut verts: Vec<([f64; 3], [f64; 3], [u8; 3])> = Vec::new();
        let mut tris: Vec<[usize; 3]> = Vec::new();
        for inst in &report.instances {
            let (m, x) = (&meshes[inst.mesh], &inst.matrix);
            let base = verts.len();
            for i in 0..m.positions.len() / 3 {
                let v = [0, 1, 2].map(|k| m.positions[i * 3 + k] as f64);
                let n = [0, 1, 2].map(|k| m.normals[i * 3 + k] as f64);
                let w = [0, 1, 2].map(|r| x[r] * v[0] + x[4 + r] * v[1] + x[8 + r] * v[2] + x[12 + r]);
                let wn = [0, 1, 2].map(|r| x[r] * n[0] + x[4 + r] * n[1] + x[8 + r] * n[2]);
                verts.push(([dot(w, right), dot(w, up), dot(w, toward)], wn, [m.colors[i * 3], m.colors[i * 3 + 1], m.colors[i * 3 + 2]]));
            }
            tris.extend(m.indices.chunks_exact(3).map(|t| [base + t[0] as usize, base + t[1] as usize, base + t[2] as usize]));
        }
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for v in &verts {
            for a in 0..2 { lo[a] = lo[a].min(v.0[a]); hi[a] = hi[a].max(v.0[a]); }
        }
        let scale = ((W as f64 - 40.0) / (hi[0] - lo[0])).min((H as f64 - 40.0) / (hi[1] - lo[1]));
        let px = |v: [f64; 3]| [(v[0] - (lo[0] + hi[0]) / 2.0) * scale + W as f64 / 2.0, H as f64 / 2.0 - (v[1] - (lo[1] + hi[1]) / 2.0) * scale];
        let mut depth = vec![f64::NEG_INFINITY; W * H];
        let mut image = vec![[235u8, 237, 240]; W * H];
        let light = norm([0.3, -0.5, 0.8]);
        for t in &tris {
            let p = t.map(|i| px(verts[i].0));
            let area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
            if area.abs() < 1e-12 { continue; }
            let (x0, x1) = (p.iter().map(|q| q[0]).fold(f64::INFINITY, f64::min).floor().max(0.0) as usize, p.iter().map(|q| q[0]).fold(0.0, f64::max).ceil().min(W as f64 - 1.0) as usize);
            let (y0, y1) = (p.iter().map(|q| q[1]).fold(f64::INFINITY, f64::min).floor().max(0.0) as usize, p.iter().map(|q| q[1]).fold(0.0, f64::max).ceil().min(H as f64 - 1.0) as usize);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let q = [x as f64 + 0.5, y as f64 + 0.5];
                    let w0 = ((p[1][0] - q[0]) * (p[2][1] - q[1]) - (p[2][0] - q[0]) * (p[1][1] - q[1])) / area;
                    let w1 = ((p[2][0] - q[0]) * (p[0][1] - q[1]) - (p[0][0] - q[0]) * (p[2][1] - q[1])) / area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 { continue; }
                    let z = w0 * verts[t[0]].0[2] + w1 * verts[t[1]].0[2] + w2 * verts[t[2]].0[2];
                    if z <= depth[y * W + x] { continue; }
                    depth[y * W + x] = z;
                    let n = norm([0, 1, 2].map(|k| w0 * verts[t[0]].1[k] + w1 * verts[t[1]].1[k] + w2 * verts[t[2]].1[k]));
                    // Back faces show in red: a face wound or oriented wrongly.
                    let facing = dot(n, toward);
                    let shade = 0.35 + 0.65 * dot(n, light).abs();
                    let c = verts[t[0]].2;
                    image[y * W + x] = if facing < -0.05 { [220, 40, 40] } else { c.map(|v| ((v as f64 / 255.0).powf(1.0 / 2.2) * shade * 255.0) as u8) };
                }
            }
        }
        let mut out = std::io::BufWriter::new(std::fs::File::create(path).unwrap());
        let row = (W * 3 + 3) / 4 * 4;
        let size = 54 + row * H;
        out.write_all(b"BM").unwrap();
        for v in [size as u32, 0, 54, 40, W as u32, H as u32] { out.write_all(&v.to_le_bytes()).unwrap(); }
        out.write_all(&[1, 0, 24, 0]).unwrap();
        for v in [0u32, (row * H) as u32, 2835, 2835, 0, 0] { out.write_all(&v.to_le_bytes()).unwrap(); }
        for y in (0..H).rev() {
            for x in 0..W { let c = image[y * W + x]; out.write_all(&[c[2], c[1], c[0]]).unwrap(); }
            out.write_all(&vec![0u8; row - W * 3]).unwrap();
        }
    }

    if let Some(path) = args.iter().skip(1).find(|a| a.ends_with(".obj")) {
        let mut out = std::io::BufWriter::new(std::fs::File::create(path).unwrap());
        let mut base = 1;
        for inst in &report.instances {
            let m = &meshes[inst.mesh];
            let x = &inst.matrix;
            for (v, c) in m.positions.chunks_exact(3).zip(m.colors.chunks_exact(3)) {
                let v = [v[0] as f64, v[1] as f64, v[2] as f64];
                let w = [0, 1, 2].map(|r| x[r] * v[0] + x[4 + r] * v[1] + x[8 + r] * v[2] + x[12 + r]);
                writeln!(out, "v {} {} {} {} {} {}", w[0], w[1], w[2], c[0], c[1], c[2]).unwrap();
            }
            for t in m.indices.chunks_exact(3) {
                writeln!(out, "f {} {} {}", base + t[0], base + t[1], base + t[2]).unwrap();
            }
            base += m.positions.len() as u32 / 3;
        }
    }
}
