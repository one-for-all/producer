//! Threads drawn with and without a face at their crest, on two solids cut
//! from a real Onshape export (tests/fixtures/sharp-thread.step): a D2.5 ×
//! M2 × 16 shoulder bolt whose thread is spline flanks meeting in a sharp
//! edge, so no face lies at its crest, and an M2 lock nut whose thread has a
//! cylinder at its crest, bounded by helices.

use producer::fasten::{self, Kind};
use producer::model::{self, Model, Product};
use producer::step;

fn model() -> Model {
    model::load(&step::parse(include_bytes!("fixtures/sharp-thread.step")).expect("the fixture parses"))
}

fn part<'a>(m: &'a Model, name: &str) -> &'a Product {
    m.products.iter().find(|p| p.name == name).expect("the part is in the fixture")
}

#[test]
fn a_sharp_crest_is_read_from_its_helices() {
    let m = model();
    let bolt = part(&m, "D2.5xM2x16mm_Shoulder_Bolt_T4mm");
    let threads: Vec<_> = bolt.geom.cyls.iter().filter(|c| c.pitch.is_some()).collect();
    assert_eq!(threads.len(), 1, "one thread: its crest, not its root as well");
    let thread = threads[0];
    assert!(!thread.concave, "a screw's thread, not a tapped hole's");
    // M2 × 0.4, its crest drawn a touch over the 2 mm major diameter.
    assert!((thread.r - 1.02).abs() < 0.01, "crest radius {}", thread.r);
    assert!((thread.pitch.unwrap() - 0.4).abs() < 0.005, "pitch {:?}", thread.pitch);
    assert!(thread.len() > 2.5, "the thread runs {} mm", thread.len());
}

#[test]
fn a_screw_with_a_sharp_thread_reaches_its_tip() {
    // Without its thread the shaft stopped at the shoulder, 4.4 mm short of
    // the end, and the bolt had no axis to mate with holes along.
    let m = model();
    let bolt = part(&m, "D2.5xM2x16mm_Shoulder_Bolt_T4mm");
    let screw = fasten::classify(&bolt.name, &bolt.geom).expect("a fastener");
    assert_eq!((screw.kind, screw.size, screw.length, screw.shoulder), (Kind::Screw, Some(2.0), Some(16.0), Some(2.5)));
    let axis = screw.axis.expect("an axis");
    assert_eq!(axis.tip, Some(axis.t1), "the shaft runs out to the end of the bolt");
    assert!(axis.t1 - axis.t0 > 19.5, "shoulder and thread: {} mm", axis.t1 - axis.t0);
}

#[test]
fn a_thread_with_a_face_at_its_crest_keeps_it() {
    // The nut's helices pair up as a hole's thread, and its crest is already
    // a cylinder: nothing is added beside it.
    let m = model();
    let nut = part(&m, "M2 Locknut");
    let threads: Vec<_> = nut.geom.cyls.iter().filter(|c| c.pitch.is_some()).collect();
    assert_eq!(threads.len(), 1);
    assert!(threads[0].concave);
    assert!((threads[0].r - 0.74).abs() < 0.005, "minor radius {}", threads[0].r);
    assert!(nut.geom.cyls.iter().all(|c| c.concave), "no shaft in a nut");
    assert_eq!(fasten::classify(&nut.name, &nut.geom).map(|f| f.kind), Some(Kind::Nut));
}
