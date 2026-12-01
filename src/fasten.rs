//! Deciding which parts are fasteners, and of what kind and size.
//!
//! Two sources, in this order of trust. The **name** -- `ISO 4762 M3x12`,
//! `M3 nyloc nut` -- says it outright when the designer or the parts library
//! bothered. The **shape** covers the rest (a McMaster download is named
//! `91290A117` and nothing else): a fastener is a small body of revolution,
//! near enough, and the cylinders on its axis give it away -- a shaft at a
//! metric diameter under a wider head, a threaded bore through a hex.
//!
//! Whatever the source, the shape also supplies what the joint check needs and
//! a name cannot: where the axis is and how far along it the shaft runs.

use serde::Serialize;

use crate::geom::*;
use crate::metric;
use crate::model::PartGeom;

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Serialize, PartialOrd, Ord)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    Screw,
    SetScrew,
    Nut,
    Washer,
    Standoff,
    Spacer,
    Insert,
}

impl Kind {
    /// Does a screw thread into this?
    pub fn holds_thread(self) -> bool {
        matches!(self, Kind::Nut | Kind::Standoff | Kind::Insert)
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Source {
    Name,
    Shape,
}

/// The fastener's axis in the part's own frame, and the stretch of it that
/// matters for mating: a screw's shaft from under the head to the tip, the
/// whole body of a nut, washer or standoff.
#[derive(Clone, Debug)]
pub struct Axis {
    pub o: V3,
    pub d: V3,
    pub t0: f64,
    pub t1: f64,
    /// Shaft radius of a screw, bore radius of anything else.
    pub r: f64,
    /// Which end of a screw's shaft is its tip, as `t0` or `t1`; `None` where
    /// that is not known (no head was found) or there is no tip.
    pub tip: Option<f64>,
    /// A standoff's ends, at `t0` then `t1`: what has to be fastened to each.
    /// `Plain` for everything else.
    pub ends: [End; 2],
    /// Across the body: flats of a hex, else the outside diameter.
    pub width: f64,
    /// Is the body a hex?
    pub hex: bool,
}

/// One end of a standoff.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum End {
    Plain,
    /// A female thread this deep.
    Socket(f64),
    /// A male stud this long, of this radius.
    Stud(f64, f64),
}

#[derive(Clone, Debug)]
pub struct Fastener {
    pub kind: Kind,
    /// Nominal thread diameter in mm.
    pub size: Option<f64>,
    pub length: Option<f64>,
    /// "socket head cap", "lock", ...
    pub style: Option<&'static str>,
    pub standard: Option<String>,
    /// A shoulder screw's shoulder diameter; `size` is its thread.
    pub shoulder: Option<f64>,
    pub source: Source,
    pub axis: Option<Axis>,
}

pub fn classify(name: &str, geom: &PartGeom) -> Option<Fastener> {
    if is_electrical_component(name) {
        return None;
    }
    let named = parse_name(name);
    let profile = Profile::of(geom);
    let shaped = profile.as_ref().and_then(|p| p.classify());

    let (kind, source) = match (named.kind, &shaped) {
        (Some(kind), _) => (kind, Source::Name),
        (None, Some(shaped)) if geom.solids == 1 && !is_other_hardware(name) => (shaped.kind, Source::Shape),
        _ => return None,
    };
    // Shape-derived numbers only count when the shape agrees about what the
    // part is; a name's own numbers always win.
    let shaped = shaped.filter(|s| family(s.kind) == family(kind));
    let axis = profile.as_ref().and_then(|p| p.axis_for(kind));
    let has_length = matches!(kind, Kind::Screw | Kind::SetScrew | Kind::Standoff | Kind::Spacer);
    Some(Fastener {
        kind,
        size: named.size.or(shaped.as_ref().and_then(|s| s.size)),
        length: if has_length { named.length.or(shaped.as_ref().and_then(|s| s.length)) } else { None },
        style: named.style,
        standard: named.standard,
        shoulder: named.shoulder,
        source,
        axis,
    })
}

impl Fastener {
    /// The same spacer as a female-female standoff: what it is when a screw
    /// is found stopping inside it, which only a thread could hold. Its bore
    /// is then a thread drawn at clearance size, running the whole length, so
    /// each end is a socket that deep. `None` for anything but a spacer with
    /// an axis.
    pub fn as_female_standoff(&self) -> Option<Fastener> {
        let axis = self.axis.as_ref().filter(|_| self.kind == Kind::Spacer)?;
        Some(Fastener {
            kind: Kind::Standoff,
            style: Some(if axis.hex { "female-female hex" } else { "female-female" }),
            axis: Some(Axis { ends: [End::Socket(axis.t1 - axis.t0); 2], ..axis.clone() }),
            ..self.clone()
        })
    }
}

/// Kinds a shape cannot tell apart are one family.
fn family(kind: Kind) -> u8 {
    match kind {
        Kind::Screw | Kind::SetScrew => 0,
        Kind::Nut | Kind::Insert | Kind::Standoff | Kind::Spacer => 1,
        Kind::Washer => 2,
    }
}

/// Small round things with a hole through them that are not fasteners.
fn is_other_hardware(name: &str) -> bool {
    let lower = name.to_lowercase();
    [
        "bearing", "pulley", "gear", "wheel", "motor", "servo", "shaft", "bushing", "magnet",
        "spring", "coupler", "coupling", "encoder", "horn", "roller", "idler", "sprocket",
    ]
    .iter()
    .any(|word| lower.contains(word))
}

/// These phrases name the complete electrical component, not a loose screw.
fn is_electrical_component(name: &str) -> bool {
    let lower = name.to_lowercase().replace(['_', '-'], " ");
    ["screw terminal", "terminal block", "screw connector"].iter().any(|s| lower.contains(s))
}

// ---------------------------------------------------------------- by name --

#[derive(Default, Debug, PartialEq)]
pub struct Named {
    pub kind: Option<Kind>,
    pub size: Option<f64>,
    pub length: Option<f64>,
    pub style: Option<&'static str>,
    pub standard: Option<String>,
    pub shoulder: Option<f64>,
}

/// (number, kind, style) for the ISO and DIN standards fasteners are sold by.
static STANDARDS: &[(u32, Kind, &str)] = &[
    (4762, Kind::Screw, "socket head cap"),
    (912, Kind::Screw, "socket head cap"),
    (7380, Kind::Screw, "button head"),
    (10642, Kind::Screw, "countersunk"),
    (7991, Kind::Screw, "countersunk"),
    (7046, Kind::Screw, "countersunk"),
    (965, Kind::Screw, "countersunk"),
    (4014, Kind::Screw, "hex head"),
    (4017, Kind::Screw, "hex head"),
    (931, Kind::Screw, "hex head"),
    (933, Kind::Screw, "hex head"),
    (7045, Kind::Screw, "pan head"),
    (7985, Kind::Screw, "pan head"),
    (14580, Kind::Screw, "pan head"),
    (4026, Kind::SetScrew, ""),
    (4027, Kind::SetScrew, ""),
    (4028, Kind::SetScrew, ""),
    (4029, Kind::SetScrew, ""),
    (913, Kind::SetScrew, ""),
    (914, Kind::SetScrew, ""),
    (915, Kind::SetScrew, ""),
    (916, Kind::SetScrew, ""),
    (4032, Kind::Nut, "hex"),
    (934, Kind::Nut, "hex"),
    (4035, Kind::Nut, "thin hex"),
    (439, Kind::Nut, "thin hex"),
    (10511, Kind::Nut, "lock"),
    (7040, Kind::Nut, "lock"),
    (985, Kind::Nut, "lock"),
    (982, Kind::Nut, "lock"),
    (7089, Kind::Washer, ""),
    (7090, Kind::Washer, ""),
    (7092, Kind::Washer, ""),
    (125, Kind::Washer, ""),
    (433, Kind::Washer, ""),
    (9021, Kind::Washer, "large"),
    (7093, Kind::Washer, "large"),
    (127, Kind::Washer, "spring"),
];

pub fn parse_name(name: &str) -> Named {
    if is_electrical_component(name) {
        return Named::default();
    }
    let lower = name.to_lowercase();
    let chars: Vec<char> = lower.chars().collect();
    let mut out = Named::default();
    let has = |word: &str| lower.contains(word);

    // A standard number settles kind and style at once.
    for prefix in ["iso", "din"] {
        let Some(at) = lower.find(prefix) else { continue };
        let digits: String = lower[at + 3..]
            .chars()
            .skip_while(|c| matches!(c, ' ' | '_' | '-'))
            .take_while(char::is_ascii_digit)
            .collect();
        let Ok(number) = digits.parse::<u32>() else { continue };
        if let Some(&(_, kind, style)) = STANDARDS.iter().find(|s| s.0 == number) {
            out.kind = Some(kind);
            out.style = (!style.is_empty()).then_some(style);
            out.standard = Some(format!("{} {number}", prefix.to_uppercase()));
            break;
        }
    }

    if out.kind.is_none() {
        out.kind = if has("set screw") || has("setscrew") || has("grub") {
            Some(Kind::SetScrew)
        } else if has("washer") {
            Some(Kind::Washer)
        } else if has("insert") {
            Some(Kind::Insert)
        } else if has("standoff") || has("stand-off") {
            Some(Kind::Standoff)
        } else if has("spacer") {
            Some(Kind::Spacer)
        } else if has("nut") && !has("minut") {
            Some(Kind::Nut)
        } else if has("screw") || has("bolt") || has("shcs") || has("bhcs") || has("fhcs") {
            Some(Kind::Screw)
        } else {
            None
        };
    }

    if out.style.is_none() {
        out.style = match out.kind {
            Some(Kind::Screw) if has("shoulder") => Some("shoulder"),
            Some(Kind::Screw) => {
                if has("shcs") || has("socket head") || has("socket cap") || has("cap screw") {
                    Some("socket head cap")
                } else if has("bhcs") || has("button") {
                    Some("button head")
                } else if has("fhcs") || has("countersunk") || has("flat head") || has("csk") {
                    Some("countersunk")
                } else if has("pan head") {
                    Some("pan head")
                } else if has("hex") {
                    Some("hex head")
                } else {
                    None
                }
            }
            Some(Kind::Nut) => {
                if has("lock") || has("nyloc") || has("nylon") {
                    Some("lock")
                } else if has("square") {
                    Some("square")
                } else if has("hex") {
                    Some("hex")
                } else {
                    None
                }
            }
            Some(Kind::Standoff) => {
                // Which ends are threaded which way is what to buy.
                let spaced = lower.replace(['-', '_', '/'], " ");
                let gender = ["male female", "female male", "male male", "female female"].into_iter().find(|g| spaced.contains(g));
                match (gender, has("hex")) {
                    (Some("male female" | "female male"), true) => Some("male-female hex"),
                    (Some("male female" | "female male"), false) => Some("male-female"),
                    (Some("male male"), true) => Some("male-male hex"),
                    (Some("male male"), false) => Some("male-male"),
                    (Some(_), true) => Some("female-female hex"),
                    (Some(_), false) => Some("female-female"),
                    (None, true) => Some("hex"),
                    (None, false) => None,
                }
            }
            Some(Kind::Insert) if has("heat") => Some("heat-set"),
            _ => None,
        };
    }
    // A self-tapping screw is a different thing to buy from a machine screw
    // of the same size, so it stays in the description.
    if out.kind == Some(Kind::Screw) && ["self-tap", "self tap", "selftap", "self_tap"].iter().any(|w| has(w)) {
        out.style = Some(match out.style {
            Some("pan head") => "pan head self-tapping",
            Some("countersunk") => "countersunk self-tapping",
            Some("button head") => "button head self-tapping",
            Some("hex head") => "hex head self-tapping",
            Some("socket head cap") => "socket head cap self-tapping",
            _ => "self-tapping",
        });
    }

    // "M3", "M2.5x8", "m3 x 0.5 x 10": an M that does not continue a word,
    // then a number, then optionally more numbers joined by x.
    let number_at = |mut i: usize| -> Option<(f64, usize)> {
        let start = i;
        while i < chars.len() && (chars[i].is_ascii_digit() || (chars[i] == '.' && chars.get(i + 1).is_some_and(char::is_ascii_digit))) {
            i += 1;
        }
        let text: String = chars[start..i].iter().collect();
        text.parse().ok().map(|v| (v, i))
    };
    // "D2.5xM2x16" puts the thread after the shoulder diameter: an x between
    // two numbers is a separator, not part of a word.
    let after_x = |at: usize| at >= 2 && matches!(chars[at - 1], 'x' | '×') && chars[at - 2].is_ascii_digit();
    for at in 0..chars.len() {
        if chars[at] != 'm' || (at > 0 && chars[at - 1].is_alphanumeric() && !after_x(at)) {
            continue;
        }
        let Some((size, mut i)) = number_at(at + 1) else { continue };
        if metric::by_size(size).is_none() {
            continue;
        }
        out.size = Some(size);
        let mut numbers = Vec::new();
        loop {
            let mut j = i;
            while chars.get(j) == Some(&' ') {
                j += 1;
            }
            if !matches!(chars.get(j), Some('x' | '×' | '*')) {
                break;
            }
            j += 1;
            while chars.get(j) == Some(&' ') {
                j += 1;
            }
            let Some((value, next)) = number_at(j) else { break };
            numbers.push(value);
            i = next;
        }
        // A leading number smaller than any screw is the thread pitch.
        let is_pitch = |v: f64| v < 2.0 && v <= size * 0.3;
        out.length = numbers.iter().copied().find(|&v| !is_pitch(v));
        // A standoff's length often follows on its own: "M2.5 20mm".
        if out.length.is_none() && matches!(out.kind, Some(Kind::Standoff | Kind::Spacer)) {
            let mut j = i;
            while chars.get(j).is_some_and(|c| matches!(c, ' ' | '-' | '_')) {
                j += 1;
            }
            if let Some((value, _)) = number_at(j).filter(|&(_, next)| chars.get(next..next + 2) == Some(&['m', 'm'])) {
                out.length = Some(value);
            }
        }
        break;
    }
    // The shoulder of a shoulder screw: "D2.5xM2x16", "Ø8 shoulder".
    if out.style == Some("shoulder") {
        out.shoulder = (0..chars.len())
            .filter(|&at| matches!(chars[at], 'd' | 'ø') && (at == 0 || !chars[at - 1].is_alphanumeric()))
            .find_map(|at| number_at(at + 1).map(|(v, _)| v))
            .filter(|&v| out.size.is_some_and(|size| v > size));
    }
    out
}

// --------------------------------------------------------------- by shape --

/// A part seen as a stack of coaxial cylinders about its dominant axis.
pub struct Profile {
    o: V3,
    d: V3,
    /// Extent of the whole part along the axis.
    l0: f64,
    l1: f64,
    /// The part's greatest radius about the axis.
    rt: f64,
    /// Coaxial full cylinders as (radius, t0, t1): holes, then solid ones.
    bores: Vec<(f64, f64, f64)>,
    bosses: Vec<(f64, f64, f64)>,
    /// The stretches of `bosses` that are modelled threads.
    threads: Vec<(f64, f64, f64)>,
    /// Six corners round the axis, 60 degrees apart: a hex body.
    hex: bool,
    /// A male stud at the `l0` end, then the `l1` end, as (where the body
    /// starts, stud radius).
    studs: [Option<(f64, f64)>; 2],
}

pub struct Shaped {
    pub kind: Kind,
    pub size: Option<f64>,
    pub length: Option<f64>,
}

impl Profile {
    pub fn of(geom: &PartGeom) -> Option<Profile> {
        let size = geom.bbox.size();
        if geom.cyls.is_empty() || norm(size) > 250.0 {
            return None;
        }
        // Group the cylinders by the line they sit on; the line carrying the
        // most cylinder is the part's axis.
        struct Line {
            o: V3,
            d: V3,
            score: f64,
            members: Vec<(bool, f64, f64, f64, bool)>,
        }
        let mut lines: Vec<Line> = Vec::new();
        for c in &geom.cyls {
            let found = lines.iter_mut().find(|l| dot(l.d, c.d).abs() > 1.0 - 1e-9 && line_dist(c.o, l.o, l.d) < 1e-3);
            let line = match found {
                Some(line) => line,
                None => {
                    lines.push(Line { o: c.o, d: c.d, score: 0.0, members: Vec::new() });
                    lines.last_mut().unwrap()
                }
            };
            let shift = dot(sub(c.o, line.o), line.d);
            let (a, b) = if dot(line.d, c.d) > 0.0 { (shift + c.t0, shift + c.t1) } else { (shift - c.t1, shift - c.t0) };
            line.score += c.len();
            line.members.push((c.concave, c.r, a, b, c.pitch.is_some()));
        }
        let line = lines.into_iter().max_by(|a, b| a.score.total_cmp(&b.score))?;

        let (mut l0, mut l1, mut rt) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64);
        for &p in &geom.points {
            let t = dot(sub(p, line.o), line.d);
            l0 = l0.min(t);
            l1 = l1.max(t);
            rt = rt.max(line_dist(p, line.o, line.d));
        }
        // The axis has to run through the middle of the part, or this is a
        // bracket with a hole in it rather than a turned part.
        if rt > 30.0 || line_dist(geom.bbox.center(), line.o, line.d) > 0.15 * rt + 0.1 {
            return None;
        }
        let pick = |concave: bool| -> Vec<(f64, f64, f64)> {
            line.members.iter().filter(|m| m.0 == concave).map(|m| (m.1, m.2, m.3)).collect()
        };
        let threads = line.members.iter().filter(|m| !m.0 && m.4).map(|m| (m.1, m.2, m.3)).collect();
        let hex = is_hex(&geom.points, line.o, line.d, rt);
        // A male stud: an end face well inside the body's outline, carrying on
        // until the body starts -- its chamfer, on a hex, short of the corners.
        let along: Vec<(f64, f64)> = geom.points.iter().map(|&p| (dot(sub(p, line.o), line.d), line_dist(p, line.o, line.d))).collect();
        let stud = |end: f64| -> Option<(f64, f64)> {
            let face = along.iter().filter(|a| (a.0 - end).abs() < 0.02).map(|a| a.1).fold(0.0, f64::max);
            if face >= 0.6 * rt {
                return None;
            }
            let base = along.iter().filter(|a| a.1 >= 0.75 * rt).map(|a| a.0).min_by(|a, b| (a - end).abs().total_cmp(&(b - end).abs()))?;
            let between = |t: f64| (t - end).abs() >= 0.02 && (t - base).abs() >= 0.02 && (t - end) * (t - base) < 0.0;
            let r = along.iter().filter(|a| between(a.0)).map(|a| a.1).fold(face, f64::max);
            ((base - end).abs() >= 1.0 && r < 0.75 * rt).then_some((base, r))
        };
        let studs = [stud(l0), stud(l1)];
        Some(Profile { o: line.o, d: line.d, l0, l1, rt, bores: pick(true), bosses: pick(false), threads, hex, studs })
    }

    /// What a standoff has at its `l0` (0) or `l1` (1) end: a stud, else the
    /// female thread of the bore reaching that end.
    fn end(&self, i: usize) -> End {
        if let Some((base, r)) = self.studs[i] {
            return End::Stud((base - [self.l0, self.l1][i]).abs(), r);
        }
        let depth = self
            .bores
            .iter()
            .filter_map(|b| if i == 0 { (b.1 <= self.l0 + 1.0).then(|| b.2 - self.l0) } else { (b.2 >= self.l1 - 1.0).then(|| self.l1 - b.1) })
            .fold(0.0, f64::max);
        if depth > 0.0 { End::Socket(depth) } else { End::Plain }
    }

    fn len(&self) -> f64 {
        self.l1 - self.l0
    }

    /// Diameter of the bore running the length of the part, if one does.
    fn through_bore(&self) -> Option<f64> {
        let covered: f64 = self.bores.iter().map(|b| b.2 - b.1).sum();
        if covered < 0.9 * self.len() {
            return None;
        }
        self.bores.iter().map(|b| b.0 * 2.0).reduce(f64::min)
    }

    /// Is the outside a cylinder (a washer, a round spacer) rather than a hex?
    fn is_round(&self) -> bool {
        let covered: f64 = self.bosses.iter().filter(|b| b.0 >= 0.8 * self.rt).map(|b| b.2 - b.1).sum();
        covered >= 0.5 * self.len()
    }

    /// A screw's shaft as (diameter, t0, t1), running to the tip.
    fn shaft(&self, needs_head: bool) -> Option<(f64, f64, f64)> {
        let limit = if needs_head { 0.8 * self.rt } else { f64::INFINITY };
        let core = self
            .bosses
            .iter()
            .filter(|b| b.0 < limit)
            .max_by(|a, b| (a.2 - a.1).total_cmp(&(b.2 - b.1)))?;
        let r = core.0;
        // A plain shank above the thread is drawn a touch wider or narrower.
        // A modelled thread is part of the shaft whatever its diameter: the
        // thread of a shoulder screw is well under its shoulder.
        let (mut t0, mut t1) = (core.1, core.2);
        let threads = self.threads.iter().filter(|b| b.0 < r);
        for b in self.bosses.iter().filter(|b| b.0 < limit && b.0 >= 0.7 * r && b.0 <= 1.3 * r).chain(threads) {
            t0 = t0.min(b.1);
            t1 = t1.max(b.2);
        }
        // The tip is whichever end of the part the shaft reaches (give or
        // take a chamfer); the head is at the other.
        let reach = 0.6 * r * 2.0;
        match (t0 - self.l0 <= reach, self.l1 - t1 <= reach) {
            (true, false) => Some((r * 2.0, self.l0, t1)),
            (false, true) => Some((r * 2.0, t0, self.l1)),
            (true, true) if !needs_head => Some((r * 2.0, self.l0, self.l1)),
            // A pointed tip (a self-tapping or wood screw) is a cone longer
            // than any chamfer -- up to about a diameter (ISO 1478) -- with no
            // cylinder past the shaft; the head is a wider one at the other end.
            (false, false) => {
                let bare = |below: bool| !self.bosses.iter().any(|b| if below { b.1 < t0 - 0.01 } else { b.2 > t1 + 0.01 });
                let head = |below: bool| self.bosses.iter().any(|b| b.0 > 1.3 * r && if below { b.2 <= t0 + 0.01 } else { b.1 >= t1 - 0.01 });
                let point = 2.0 * r;
                if t0 - self.l0 <= point && bare(true) && head(false) {
                    Some((r * 2.0, self.l0, t1))
                } else if self.l1 - t1 <= point && bare(false) && head(true) {
                    Some((r * 2.0, t0, self.l1))
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    pub fn classify(&self) -> Option<Shaped> {
        let len = self.len();
        let od = self.rt * 2.0;
        if let Some(bore) = self.through_bore() {
            let round = self.is_round();
            let threaded = metric::from_thread_bore(bore);
            let clear = metric::from_clearance_bore(bore);
            if let Some(m) = clear.or(threaded) {
                if round && len <= 0.4 * m.d && od >= 1.5 * m.d && od <= 4.5 * m.d {
                    return Some(Shaped { kind: Kind::Washer, size: Some(m.d), length: None });
                }
            }
            if let Some(m) = threaded {
                if od < 1.3 * m.d || od > 2.8 * m.d || len < 0.4 * m.d {
                    return None;
                }
                let long = metric::snap_length(len);
                return Some(if !round && len <= 1.3 * m.d {
                    Shaped { kind: Kind::Nut, size: Some(m.d), length: None }
                } else if round && len <= 2.5 * m.d && od <= 2.0 * m.d {
                    Shaped { kind: Kind::Insert, size: Some(m.d), length: None }
                } else {
                    Shaped { kind: Kind::Standoff, size: Some(m.d), length: Some(long) }
                });
            }
            if let Some(m) = clear {
                if (round || self.hex) && len > 0.4 * m.d && od <= 2.4 * m.d {
                    return Some(Shaped { kind: Kind::Spacer, size: Some(m.d), length: Some(metric::snap_length(len)) });
                }
            }
            return None;
        }
        let (d, t0, t1) = self.shaft(true)?;
        let m = metric::from_shaft(d)?;
        let shaft_len = t1 - t0;
        let head = len - shaft_len;
        let ok = shaft_len >= 0.8 * m.d && od >= 1.3 * d && od <= 3.5 * d && head >= 0.2 * d && head <= 1.7 * d;
        ok.then(|| Shaped { kind: Kind::Screw, size: Some(m.d), length: Some(metric::snap_length(shaft_len)) })
    }

    /// The mating stretch for a part known (by name or shape) to be `kind`.
    pub fn axis_for(&self, kind: Kind) -> Option<Axis> {
        let (r, t0, t1, tip) = match kind {
            Kind::Screw => {
                let (d, t0, t1) = self.shaft(true).or_else(|| self.shaft(false))?;
                // `shaft` runs the shaft out to the end of the part at the tip
                // and stops short of it at the head.
                let tip = match (t0 == self.l0, t1 == self.l1) {
                    (true, false) => Some(t0),
                    (false, true) => Some(t1),
                    _ => None,
                };
                (d / 2.0, t0, t1, tip)
            }
            Kind::SetScrew => (self.shaft(false)?.0 / 2.0, self.l0, self.l1, None),
            _ => {
                let bore = self.bores.iter().map(|b| b.0).reduce(f64::min)?;
                (bore, self.l0, self.l1, None)
            }
        };
        let ends = if kind == Kind::Standoff { [self.end(0), self.end(1)] } else { [End::Plain; 2] };
        let width = if self.hex { self.rt * 3f64.sqrt() } else { 2.0 * self.rt };
        Some(Axis { o: self.o, d: self.d, t0, t1, r, tip, ends, width, hex: self.hex })
    }
}

/// Do the part's outermost points about this axis sit at six corners, 60
/// degrees apart, as on a hex nut or a hex spacer?
fn is_hex(points: &[V3], o: V3, d: V3, rt: f64) -> bool {
    let x = unit(cross(d, if d[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] })).unwrap_or([0.0, 1.0, 0.0]);
    let y = cross(d, x);
    let corners: Vec<f64> = points
        .iter()
        .filter(|&&p| line_dist(p, o, d) >= 0.98 * rt)
        .map(|&p| {
            let q = sub(p, o);
            dot(q, y).atan2(dot(q, x))
        })
        .collect();
    let Some(&first) = corners.first() else { return false };
    let sixth = std::f64::consts::TAU / 6.0;
    let mut seen = [false; 6];
    for &a in &corners {
        let k = (a - first).rem_euclid(std::f64::consts::TAU) / sixth;
        // Every corner on a 60 degree mark, give or take 3 degrees.
        if (k - k.round()).abs() * 60.0 > 3.0 {
            return false;
        }
        seen[k.round() as usize % 6] = true;
    }
    seen.iter().all(|&s| s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Cyl;

    #[test]
    fn names() {
        let n = parse_name("ISO 4762 M3x12");
        assert_eq!((n.kind, n.size, n.length, n.style), (Some(Kind::Screw), Some(3.0), Some(12.0), Some("socket head cap")));
        assert_eq!(n.standard.as_deref(), Some("ISO 4762"));

        let n = parse_name("Hex Nut DIN934 - M4");
        assert_eq!((n.kind, n.size, n.length), (Some(Kind::Nut), Some(4.0), None));

        let n = parse_name("M2.5 x 0.45 x 8 BHCS");
        assert_eq!((n.kind, n.size, n.length, n.style), (Some(Kind::Screw), Some(2.5), Some(8.0), Some("button head")));

        let n = parse_name("M3 nyloc nut");
        assert_eq!((n.kind, n.style), (Some(Kind::Nut), Some("lock")));

        let n = parse_name("Heat set insert M3x5.7");
        assert_eq!((n.kind, n.size), (Some(Kind::Insert), Some(3.0)));

        // Not everything with an M and a digit is a thread.
        assert_eq!(parse_name("ARM3 bracket").size, None);
        assert_eq!(parse_name("Motor mount").kind, None);
        assert_eq!(parse_name("91290A117"), Named::default());
        for name in ["Screw_terminal_x2", "Screw-terminal M3", "Terminal block", "Screw connector"] {
            assert_eq!(parse_name(name).kind, None, "{name}");
        }
        assert_eq!(parse_name("M3 terminal retaining screw").kind, Some(Kind::Screw));

        // A shoulder screw names its shoulder first, then its thread.
        let n = parse_name("D2.5xM2x16mm Shoulder Bolt");
        assert_eq!((n.kind, n.size, n.length, n.style, n.shoulder), (Some(Kind::Screw), Some(2.0), Some(16.0), Some("shoulder"), Some(2.5)));
        // Self-tapping is part of what to buy.
        let n = parse_name("M2x6 Self-Tapping Screw");
        assert_eq!((n.size, n.length, n.style), (Some(2.0), Some(6.0), Some("self-tapping")));
        assert_eq!(parse_name("M3x10 pan head self tapping screw").style, Some("pan head self-tapping"));
        // An x only separates numbers; it does not start a size inside a word.
        assert_eq!(parse_name("Box M3 lid screw").size, Some(3.0));
        assert_eq!(parse_name("Boxm3 screw").size, None);
        // A standoff names its ends, and its length may stand on its own.
        let n = parse_name("Hex Standoff - Male-Female - M2.5 20mm");
        assert_eq!((n.kind, n.size, n.length, n.style), (Some(Kind::Standoff), Some(2.5), Some(20.0), Some("male-female hex")));
        assert_eq!(parse_name("M3x10 hex standoff").style, Some("hex"));
    }

    fn geom(cyls: Vec<Cyl>, points: Vec<V3>) -> PartGeom {
        let mut bbox = Aabb::EMPTY;
        points.iter().for_each(|&p| bbox.grow(p));
        PartGeom { faces: Vec::new(), cyls, traps: Vec::new(), points, bbox, solids: 1, wire: None }
    }

    fn cyl(r: f64, t0: f64, t1: f64, concave: bool, pitch: Option<f64>) -> Cyl {
        Cyl { o: [0.0, 0.0, 0.0], d: [0.0, 0.0, 1.0], r, t0, t1, concave, pitch, closed: [false; 2] }
    }

    #[test]
    fn a_hex_body_with_a_plain_bore_is_a_spacer() {
        // Corps001 from a board's mounting kit: 6.3 mm of hex, 4.9 across flats, Ø2.9 bore.
        let corners = |n: usize, r: f64| -> Vec<V3> {
            (0..n).flat_map(|k| {
                let a = std::f64::consts::TAU * k as f64 / n as f64;
                [[r * a.cos(), r * a.sin(), 0.0], [r * a.cos(), r * a.sin(), 6.3]]
            }).collect()
        };
        let hex = geom(vec![cyl(1.45, 0.0, 6.3, true, None)], corners(6, 2.829));
        let f = classify("Corps001", &hex).expect("a hex spacer");
        assert_eq!((f.kind, f.size, f.length), (Kind::Spacer, Some(2.5), Some(6.0)));
        // Found holding a screw, it is a female-female standoff, tapped through.
        let s = f.as_female_standoff().expect("a standoff");
        assert_eq!((s.kind, s.size, s.length, s.style), (Kind::Standoff, Some(2.5), Some(6.0), Some("female-female hex")));
        assert_eq!(s.axis.unwrap().ends, [End::Socket(6.3); 2]);
        // A square block with the same bore is a part, not hardware.
        let square = geom(vec![cyl(1.45, 0.0, 6.3, true, None)], corners(4, 2.829));
        assert!(classify("Corps001", &square).is_none());
    }

    #[test]
    fn a_shoulder_screws_thread_is_part_of_its_shaft() {
        // Head, a long Ø2.5 shoulder, and a thread well under the shoulder.
        let points = vec![[2.0, 0.0, 0.0], [-2.0, 0.0, 21.0], [0.0, 2.0, 21.0], [0.0, -2.0, 0.0]];
        let parts = |pitch| vec![cyl(2.0, 19.26, 21.0, false, None), cyl(1.25, 3.44, 19.26, false, None), cyl(0.8, 0.5, 2.52, false, pitch)];
        let name = "D2.5xM2x16mm Shoulder Bolt";
        let axis = classify(name, &geom(parts(Some(0.35)), points.clone())).unwrap().axis.expect("an axis");
        assert_eq!((axis.t0, axis.t1, axis.r), (0.0, 19.26, 1.25));
        // A plain cylinder that narrow is not taken for part of the shaft.
        assert!(classify(name, &geom(parts(None), points)).unwrap().axis.is_none());
    }

    #[test]
    fn a_pointed_tip_is_longer_than_a_chamfer() {
        // From an Onshape export: a Ø4 pan head 1.05 tall with its dome to 6.5,
        // the thread (pitch 0.8) stopping 1.3 short of the point at 0.
        let points = vec![[0.0, 0.0, 0.0], [2.0, 0.0, 5.0], [-2.0, 0.0, 6.05], [0.0, 2.0, 6.05], [0.0, -2.0, 5.0], [0.0, 0.0, 6.5]];
        let parts = |tip: f64| vec![cyl(2.0, 5.0, 6.05, false, None), cyl(1.0, tip, 5.0, false, Some(0.8))];
        let name = "M2x5 Pan Head Self Tapping Screw";
        let axis = classify(name, &geom(parts(1.3), points.clone())).unwrap().axis.expect("an axis");
        assert_eq!((axis.t0, axis.t1, axis.r, axis.tip), (0.0, 5.0, 1.0, Some(0.0)));
        // Bare for longer than a diameter, it is no screw's point.
        assert!(classify(name, &geom(parts(2.5), points)).unwrap().axis.is_none());
    }
}
