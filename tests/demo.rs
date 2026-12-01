//! The pipeline end to end on tests/fixtures/demo.step, whose mistakes are
//! listed at the top of tools/make_fixture.py.

use producer::analyze::{analyze, Motion, Report, Severity};
use producer::fasten::Kind;

fn report() -> Report {
    analyze(include_bytes!("fixtures/demo.step")).expect("the fixture analyses")
}

#[test]
fn sorts_parts_from_fasteners() {
    let r = report();
    assert_eq!(r.stats.parts, 6);
    assert_eq!(r.stats.fasteners, 18);
    let names: Vec<&str> = r.parts.iter().map(|p| p.name.as_str()).collect();
    // The PCB is one solid, to buy by itself: first, with the things to buy.
    assert_eq!(names, ["Controller PCB", "Base plate", "Top plate", "Pivot bracket", "Link", "Rocker"]);
    assert!(r.parts[0].buy && !r.parts[1].buy);
    assert_eq!(r.parts[0].size, [30.0, 16.0, 1.6]);
    assert_eq!(r.parts[1].size, [60.0, 40.0, 4.0]);
}

#[test]
fn builds_the_bom() {
    let r = report();
    let qty = |description: &str, source: &str| {
        r.bom.iter().find(|l| l.description == description && l.source == source).map(|l| l.qty)
    };
    assert_eq!(qty("M3 × 12 socket head cap screw", "name"), Some(2));
    assert_eq!(qty("M3 × 8 socket head cap screw", "name"), Some(2));
    assert_eq!(qty("M3 × 6 socket head cap screw", "name"), Some(4));
    assert_eq!(qty("M3 hex nut", "name"), Some(2));
    assert_eq!(qty("M3 washer", "name"), Some(2));
    assert_eq!(qty("M3 × 10 hex standoff", "name"), Some(2));
    // The McMaster-numbered pair, recognised from geometry alone.
    assert_eq!(qty("M3 × 12 screw", "shape"), Some(1));
    assert_eq!(qty("M3 nut", "shape"), Some(1));
    // The empty corner.
    assert_eq!(qty("M3 × 12 screw", "proposed"), Some(1));
    assert_eq!(qty("M3 nut", "proposed"), Some(1));
    // The linkage: the shoulder screw it has, and the one its empty pivot gets.
    assert_eq!(qty("Ø2.5 × 8 shoulder screw, M2 thread", "name"), Some(1));
    assert_eq!(qty("M2 lock nut", "name"), Some(1));
    // The pivot's stack is 6 mm: a 6 mm shoulder ends flush with it, under a
    // lock nut left backed off.
    assert_eq!(qty("Ø2.5 × 6 shoulder screw, M2 thread", "proposed"), Some(1));
    assert_eq!(qty("M2 lock nut", "proposed"), Some(1));
    // Every line can be pointed at in the model.
    assert!(r.bom.iter().all(|l| l.instances.len() + l.hardware.len() == l.qty));
    // The page draws a piece by its style, so the lock nut and the plain nut
    // proposed beside it must not carry the same one.
    let styles = |description: &str| {
        let line = r.bom.iter().find(|l| l.description == description && l.source == "proposed").unwrap();
        line.hardware.iter().map(|g| g.style).collect::<Vec<_>>()
    };
    assert_eq!(styles("M2 lock nut"), [Some("lock")]);
    assert_eq!(styles("M3 nut"), [None]);
    assert_eq!(styles("Ø2.5 × 6 shoulder screw, M2 thread"), [Some("shoulder")]);
    let lock = r.bom.iter().find(|l| l.description == "M2 lock nut" && l.source == "name").unwrap();
    assert!(lock.instances.iter().all(|&i| r.instances[i].style == Some("lock")));
    assert_eq!(r.bom.iter().filter(|l| l.kind == Kind::Screw).map(|l| l.qty).sum::<usize>(), 12);
}

#[test]
fn checks_the_joints() {
    let r = report();
    assert_eq!(r.stats.joints, 10);
    assert_eq!(r.stats.open_holes, 0);
    let count = |s: Severity| r.joints.iter().filter(|j| j.status == s).count();
    assert_eq!((count(Severity::Ok), count(Severity::Info), count(Severity::Warning), count(Severity::Error)), (4, 4, 1, 1));

    let messages: Vec<(Severity, &str)> = r.issues.iter().map(|i| (i.severity, i.message.as_str())).collect();
    // The two M3x8 screws share one note rather than raising it twice; of the
    // other three, one says why the empty pivot gets a shoulder screw and two
    // that the linkage's lock nuts are left backed off.
    assert_eq!(messages.len(), 7, "{messages:#?}");
    assert!(messages.iter().any(|(s, m)| *s == Severity::Error && m.contains("0.6 mm out of line")));
    assert!(messages.iter().any(|(s, m)| *s == Severity::Warning && m.contains("Ø4.5 hole in Top plate is oversized")));
    // The empty hole stack gets hardware in the BOM and, as its plain screw and
    // nut need no caveat, no note; it stays unchecked all the same.
    let empty: Vec<_> = r.joints.iter().filter(|j| j.fasteners.is_empty() && j.motion == Motion::Fixed).collect();
    assert!(!empty.is_empty() && empty.iter().all(|j| j.status == Severity::Info && !r.issues.iter().any(|i| i.joints.contains(&j.id))));
    assert!(r.bom.iter().any(|l| empty.iter().any(|j| l.joints.contains(&j.id))));
    let unverified: Vec<_> = r.issues.iter().filter(|i| i.severity == Severity::Info && i.message.contains("threading and material are unverified")).collect();
    assert_eq!(unverified.len(), 1);
    assert_eq!(unverified[0].joints.len(), 2);
    // A joint's marker is as thick as its thread, not as its widest hole: every
    // joint on the plates is M3, the oversized Ø4.5 one included.
    let plates: Vec<_> = r.joints.iter().filter(|j| j.motion == Motion::Fixed).collect();
    assert_eq!(plates.len(), 8);
    assert!(plates.iter().all(|j| j.size.as_deref() == Some("M3") && j.marker.r == 1.5), "{:?}", plates.iter().map(|j| (&j.size, j.marker.r)).collect::<Vec<_>>());
}

#[test]
fn finds_the_pivots() {
    let r = report();
    let name = |i: usize| r.instances[i].product.as_str();
    let parts = |j: &producer::analyze::Joint| {
        let mut p: Vec<&str> = j.holes.iter().map(|h| name(h.instance)).collect();
        p.sort();
        p
    };
    let pivots: Vec<_> = r.joints.iter().filter(|j| j.motion == Motion::Pivot).collect();
    assert_eq!(pivots.len(), 2);
    // The modelled shoulder bolt: its holes are judged against the shoulder,
    // which fits them, but its 8 mm shoulder ends flush with the 8 mm stack,
    // so its lock nut has to be left backed off.
    let modelled = pivots.iter().find(|j| !j.fasteners.is_empty()).unwrap();
    assert_eq!(parts(modelled), ["Link", "Pivot bracket"]);
    assert_eq!(modelled.status, Severity::Info);
    assert!(modelled.holes.iter().all(|h| h.role == "shoulder"));
    let flush: Vec<_> = r.issues.iter().filter(|i| i.joints.contains(&modelled.id)).map(|i| i.message.as_str()).collect();
    assert_eq!(flush.len(), 1, "{flush:#?}");
    assert!(flush[0].contains("ends flush with the far side of Pivot bracket") && flush[0].contains("backed off"), "{}", flush[0]);
    // The empty one gets a shoulder screw as long as its 6 mm stack, and a
    // lock nut backed off just past it, rather than an M2.5 screw and nut.
    let empty = pivots.iter().find(|j| j.fasteners.is_empty()).unwrap();
    assert_eq!(parts(empty), ["Link", "Rocker"]);
    assert_eq!(empty.size.as_deref(), Some("M2"));
    let [screw, nut] = &empty.hardware[..] else { panic!("{:#?}", empty.hardware) };
    assert_eq!((screw.kind, screw.shoulder), (Kind::Screw, Some([2.5, 6.0])));
    assert_eq!((nut.kind, nut.style), (Kind::Nut, Some("lock")));
    // Head on top of the rocker (z 11), the nut 0.1 mm under the link (z 5).
    assert!((screw.at[2] - 11.0).abs() < 1e-6 && (nut.at[2] - 4.9).abs() < 1e-6, "{screw:?} {nut:?}");
    let why: Vec<_> = r.issues.iter().filter(|i| i.joints.contains(&empty.id)).map(|i| i.message.as_str()).collect();
    assert_eq!(why.len(), 2, "{why:#?}");
    assert!(why[0].starts_with("Link and Rocker meet only here"), "{}", why[0]);
    assert!(why[1].contains("lock nut is not tightened down") && why[1].contains("use an 8 mm shoulder with 1.5–1.9 mm of washers"), "{}", why[1]);
}

#[test]
fn meshes_every_part_closed_and_the_right_size() {
    let (r, meshes) = producer::analyze::analyze_with_meshes(include_bytes!("fixtures/demo.step")).unwrap();
    assert_eq!(r.stats.skipped_faces, 0);
    // The volume enclosed by a mesh is only right if every face is there,
    // wound outwards, and meets its neighbours.
    let volume = |name: &str| {
        let m = &meshes[r.instances.iter().find(|i| i.product == name).unwrap().mesh];
        let p = |i: u32| [0, 1, 2].map(|k| m.positions[i as usize * 3 + k] as f64);
        m.indices
            .chunks_exact(3)
            .map(|t| {
                let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
                (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
            })
            .sum::<f64>()
    };
    let pi = std::f64::consts::PI;
    // 60 x 40 x 4 less four O3.4, two O2.5 and two O6.5 holes.
    let base = 60.0 * 40.0 * 4.0 - pi * 4.0 * (4.0 * 1.7f64.powi(2) + 2.0 * 1.25f64.powi(2) + 2.0 * 3.25f64.powi(2));
    assert!((volume("Base plate") / base - 1.0).abs() < 0.002, "{} vs {base}", volume("Base plate"));
    let washer = pi * (3.5f64.powi(2) - 1.6f64.powi(2)) * 0.5;
    assert!((volume("ISO 7089 M3 washer") / washer - 1.0).abs() < 0.02);
    // Edges for the outline come with it.
    assert!(meshes.iter().all(|m| !m.lines.is_empty() && m.lines.len() % 6 == 0));
}
