//! ISO metric coarse-thread sizes and the hole diameters that go with them.

pub struct Metric {
    /// Nominal thread diameter: 3.0 for M3.
    pub d: f64,
    pub pitch: f64,
    /// Tap drill, which is also how a tapped hole is usually drawn.
    pub tap: f64,
    /// ISO 273 clearance holes: close, normal, loose.
    pub clearance: [f64; 3],
    /// Height of a regular hex nut (ISO 4032).
    pub nut_height: f64,
    /// Typical hole for a brass heat-set insert, 0 where they are not common.
    pub insert: f64,
    /// Socket head cap screw (ISO 4762): head diameter and height.
    pub head: [f64; 2],
    /// Regular hex nut (ISO 4032): width across flats.
    pub nut_width: f64,
}

const fn m(d: f64, pitch: f64, tap: f64, clearance: [f64; 3], nut_height: f64, insert: f64, head_d: f64, nut_width: f64) -> Metric {
    Metric { d, pitch, tap, clearance, nut_height, insert, head: [head_d, d], nut_width }
}

pub static SIZES: [Metric; 10] = [
    m(1.6, 0.35, 1.25, [1.7, 1.8, 2.0], 1.3, 0.0, 3.0, 3.2),
    m(2.0, 0.4, 1.6, [2.2, 2.4, 2.6], 1.6, 3.2, 3.8, 4.0),
    m(2.5, 0.45, 2.05, [2.7, 2.9, 3.1], 2.0, 4.0, 4.5, 5.0),
    m(3.0, 0.5, 2.5, [3.2, 3.4, 3.6], 2.4, 4.2, 5.5, 5.5),
    m(4.0, 0.7, 3.3, [4.3, 4.5, 4.8], 3.2, 5.6, 7.0, 7.0),
    m(5.0, 0.8, 4.2, [5.3, 5.5, 5.8], 4.7, 6.4, 8.5, 8.0),
    m(6.0, 1.0, 5.0, [6.4, 6.6, 7.0], 5.2, 8.0, 10.0, 10.0),
    m(8.0, 1.25, 6.8, [8.4, 9.0, 10.0], 6.8, 0.0, 13.0, 13.0),
    m(10.0, 1.5, 8.5, [10.5, 11.0, 12.0], 8.4, 0.0, 16.0, 16.0),
    m(12.0, 1.75, 10.2, [13.0, 13.5, 14.5], 10.8, 0.0, 18.0, 18.0),
];

/// Lengths screws are commonly stocked in.
pub static LENGTHS: [f64; 23] = [
    3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0,
    50.0, 55.0, 60.0, 70.0, 80.0, 90.0, 100.0,
];

/// A shoulder screw size. Its thread length is fixed; the shoulder's length
/// is what one chooses.
#[derive(Clone, Copy, Debug)]
pub struct Shoulder {
    /// Shoulder diameter.
    pub d: f64,
    /// Nominal thread diameter.
    pub thread: f64,
    /// Length of the thread past the shoulder: the shortest commonly sold, so
    /// a nut that fits on it fits on any.
    pub thread_len: f64,
    /// The shortest and longest shoulder stocked, from `SHOULDER_LENGTHS`.
    pub lengths: [f64; 2],
}

const fn sh(d: f64, thread: f64, thread_len: f64, lengths: [f64; 2]) -> Shoulder {
    Shoulder { d, thread, thread_len, lengths }
}

/// Shoulder screws: ISO 7379's thread lengths from Ø6 (shoulder diameters as
/// catalogues sell them for each thread), Ganter's Ø4 × M3 and Ø5 × M4, and
/// the hobby sizes below (Ø2.5 × M2, Ø3 × M2.5). The length ranges are
/// typical catalogue spans, not a standard.
pub static SHOULDERS: [Shoulder; 9] = [
    sh(2.5, 2.0, 3.0, [3.0, 20.0]),
    sh(3.0, 2.5, 4.0, [4.0, 25.0]),
    sh(4.0, 3.0, 4.0, [3.0, 30.0]),
    sh(5.0, 4.0, 5.0, [4.0, 40.0]),
    sh(6.0, 5.0, 9.5, [6.0, 60.0]),
    sh(8.0, 6.0, 11.0, [8.0, 80.0]),
    sh(10.0, 8.0, 13.0, [10.0, 100.0]),
    sh(12.0, 10.0, 16.0, [12.0, 120.0]),
    sh(16.0, 12.0, 18.0, [16.0, 120.0]),
];

/// Shoulder lengths commonly stocked, for every diameter within its range.
/// The series is a union across sellers (18 is sold in hobby D2.5 × M2, for
/// one): a length here is not promised in every size.
pub static SHOULDER_LENGTHS: [f64; 26] = [
    3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0,
    50.0, 55.0, 60.0, 65.0, 70.0, 80.0, 90.0, 100.0, 110.0, 120.0,
];

/// The shoulder screw with this shoulder and thread: a stocked size, else one
/// drawn like it (thread enough for a lock nut, any stocked length).
pub fn shoulder(d: f64, thread: f64) -> Shoulder {
    SHOULDERS.iter().find(|s| (s.d - d).abs() < 1e-6 && (s.thread - thread).abs() < 1e-6).copied().unwrap_or_else(|| {
        let thread_len = by_size(thread).map_or(2.0 * thread, |m| lock_nut_height(m) + 2.0 * m.pitch);
        sh(d, thread, thread_len, [SHOULDER_LENGTHS[0], SHOULDER_LENGTHS[SHOULDER_LENGTHS.len() - 1]])
    })
}

impl Shoulder {
    fn stocked(&self) -> impl DoubleEndedIterator<Item = f64> + '_ {
        SHOULDER_LENGTHS.iter().copied().filter(|&l| l >= self.lengths[0] && l <= self.lengths[1])
    }

    /// The shortest stocked shoulder at least `len` long, if one is.
    pub fn shortest_at_least(&self, len: f64) -> Option<f64> {
        self.stocked().find(|&l| l >= len - 1e-9)
    }

    /// The longest stocked shoulder at most `len` long, if one is.
    pub fn longest_at_most(&self, len: f64) -> Option<f64> {
        self.stocked().rev().find(|&l| l <= len + 1e-9)
    }

    /// Does a nylon-insert lock nut go all the way onto the thread? Where it
    /// does not, its insert never grips.
    pub fn takes_lock_nut(&self, m: &Metric) -> bool {
        self.thread_len >= lock_nut_height(m) - 1e-9
    }
}

/// Height of a nylon-insert lock nut (DIN 985, near enough).
pub fn lock_nut_height(m: &Metric) -> f64 {
    if m.d <= 3.0 { 1.35 * m.d } else { m.d }
}

pub fn by_size(d: f64) -> Option<&'static Metric> {
    SIZES.iter().find(|m| (m.d - d).abs() < 1e-6)
}

/// "M3", "M2.5".
pub fn label(d: f64) -> String {
    if (d - d.round()).abs() < 1e-6 { format!("M{}", d.round() as i64) } else { format!("M{d}") }
}

/// What a hole of diameter `hole` is to a screw of this size.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Role {
    /// The screw cannot enter, even to cut a thread.
    TooSmall,
    /// Below nominal, compatible with a thread. Geometry does not prove one.
    Thread,
    /// Drawn at nominal diameter: clearance versus thread is unknown.
    Nominal,
    /// The screw passes freely.
    Clearance,
    /// Sized for a heat-set insert.
    Insert,
    /// Wider than any clearance: a counterbore, an access hole, or a mistake.
    Oversize,
}

impl Metric {
    pub fn role(&self, hole: f64) -> Role {
        if hole < self.tap - 0.15 {
            Role::TooSmall
        } else if hole < self.d - 0.05 {
            Role::Thread
        } else if hole <= self.d + 0.05 {
            Role::Nominal
        } else if hole <= self.clearance[2] + 0.15 {
            Role::Clearance
        } else if self.insert > 0.0 && (hole - self.insert).abs() <= 0.3 {
            Role::Insert
        } else {
            Role::Oversize
        }
    }

    /// How far `hole` is from the nearest standard clearance diameter.
    pub fn clearance_error(&self, hole: f64) -> f64 {
        self.clearance.iter().map(|c| (c - hole).abs()).fold(f64::INFINITY, f64::min)
    }
}

/// The size whose threaded shaft measures `d` across (a modelled thread is
/// drawn at the nominal diameter or a little under).
pub fn from_shaft(d: f64) -> Option<&'static Metric> {
    SIZES
        .iter()
        .filter(|m| d >= m.d - 0.35 && d <= m.d + 0.05)
        .min_by(|a, b| (a.d - d).abs().total_cmp(&(b.d - d).abs()))
}

/// The size a threaded bore of diameter `d` belongs to: drawn at the tap
/// drill or at nominal.
pub fn from_thread_bore(d: f64) -> Option<&'static Metric> {
    // Ø2.5 is both an M3 tap drill and an M2.5 drawn at nominal. Nuts and
    // standoffs from parts libraries are drawn at the tap drill, so that
    // reading wins a tie.
    let error = |m: &Metric| (m.tap - d).abs().min((m.d - d).abs() + 0.01);
    SIZES.iter().filter(|m| error(m) <= 0.11).min_by(|a, b| error(a).total_cmp(&error(b)))
}

/// The size a plain bore of diameter `d` clears.
pub fn from_clearance_bore(d: f64) -> Option<&'static Metric> {
    SIZES
        .iter()
        .filter(|m| m.role(d) == Role::Clearance)
        .min_by(|a, b| a.clearance_error(d).total_cmp(&b.clearance_error(d)))
}

/// The size of a thread modelled as real helical geometry, from the diameter
/// of one of its cylinders and the helix's pitch. The cylinder is either the
/// crest or the root, so anything between the minor diameter and the nominal
/// one qualifies; the pitch is what tells sizes apart where those overlap
/// (Ø2.01 is an M2.5 minor and an M2 nominal).
pub fn from_modelled_thread(d: f64, pitch: f64, internal: bool) -> Option<&'static Metric> {
    SIZES
        .iter()
        .filter(|m| (pitch - m.pitch).abs() <= 0.06 * m.pitch)
        .filter(|m| {
            // ISO 68-1: D1 = D - 1.0825 P inside a nut, d3 = d - 1.2269 P on a screw.
            let minor = m.d - if internal { 1.0825 } else { 1.2269 } * m.pitch;
            d >= minor - 0.1 && d <= m.d + 0.1
        })
        .min_by(|a, b| (a.pitch - pitch).abs().total_cmp(&(b.pitch - pitch).abs()))
}

/// A measured length as the stock length it almost certainly is.
pub fn snap_length(len: f64) -> f64 {
    let nearest = LENGTHS.iter().copied().min_by(|a, b| (a - len).abs().total_cmp(&(b - len).abs())).unwrap();
    if (nearest - len).abs() <= 0.35 { nearest } else { (len * 10.0).round() / 10.0 }
}

pub fn shortest_at_least(len: f64) -> f64 {
    LENGTHS.iter().copied().find(|&l| l >= len - 1e-9).unwrap_or(len.ceil())
}

pub fn longest_at_most(len: f64) -> Option<f64> {
    LENGTHS.iter().copied().rev().find(|&l| l <= len + 1e-9)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn modelled_threads_are_sized_by_their_pitch() {
        let size = |d, pitch, internal| from_modelled_thread(d, pitch, internal).map(|m| m.d);
        // The MG90S output shaft: an M2.5 minor diameter that is also M2's nominal.
        assert_eq!(size(2.013, 0.45, true), Some(2.5));
        // A nyloc nut's minor and major cylinders agree.
        assert_eq!(size(1.48, 0.4, true), Some(2.0));
        assert_eq!(size(2.0, 0.4, true), Some(2.0));
        // A screw's crest and root.
        assert_eq!(size(3.0, 0.5, false), Some(3.0));
        assert_eq!(size(2.39, 0.5, false), Some(3.0));
        // A self-tapping thread's pitch is no metric one.
        assert_eq!(size(2.0, 0.89, false), None);
    }

    #[test]
    fn a_shoulder_screws_lengths_depend_on_its_size() {
        let small = shoulder(2.5, 2.0);
        assert_eq!(small.shortest_at_least(14.1), Some(16.0));
        assert_eq!(small.shortest_at_least(20.5), None);
        let big = shoulder(8.0, 6.0);
        assert_eq!(big.shortest_at_least(5.0), Some(8.0));
        assert_eq!(big.longest_at_most(7.0), None);
        // Every stocked size takes at least a plain nut; the small ones are
        // too short in the thread for a lock nut's insert to grip.
        for s in &SHOULDERS {
            let m = by_size(s.thread).unwrap();
            assert!(s.thread_len >= m.nut_height, "{s:?}");
            assert!(s.shortest_at_least(s.lengths[0]).is_some() && s.longest_at_most(s.lengths[1]) == Some(s.lengths[1]), "{s:?}");
        }
        assert!(small.takes_lock_nut(by_size(2.0).unwrap()));
        assert!(!shoulder(4.0, 3.0).takes_lock_nut(by_size(3.0).unwrap()));
        // A size not in the table is drawn with thread enough for a lock nut.
        let odd = shoulder(7.0, 5.0);
        assert!(odd.takes_lock_nut(by_size(5.0).unwrap()));
    }
}
