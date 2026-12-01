//! A reader for the STEP exchange structure (ISO 10303-21): the `#12 = NAME(...)`
//! records a `.step` file is made of, with no opinion about what they mean.
//!
//! Every instance is kept, parsed into a parameter tree. That is simple and it
//! is what lets `model` chase references in any direction; the cost is memory
//! proportional to the file, which is fine for the tens of megabytes a robot
//! assembly runs to.

use std::cell::RefCell;
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, PartialEq)]
pub enum Param {
    Num(f64),
    Str(String),
    /// `.T.`, `.MILLI.` -- stored without the dots.
    Enum(String),
    Ref(u64),
    List(Vec<Param>),
    /// `LENGTH_MEASURE(1.0)`.
    Typed(&'static str, Vec<Param>),
    /// `$`
    Null,
    /// `*`
    Derived,
}

impl Param {
    pub fn as_ref(&self) -> Option<u64> {
        match self {
            Param::Ref(id) => Some(*id),
            _ => None,
        }
    }
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Param::Num(v) => Some(*v),
            Param::Typed(_, args) => args.first().and_then(Param::as_f64),
            _ => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Param::Str(s) | Param::Enum(s) => Some(s),
            _ => None,
        }
    }
    pub fn as_list(&self) -> &[Param] {
        match self {
            Param::List(items) => items,
            _ => &[],
        }
    }
}

/// One `NAME(args)`. A simple instance is one record; a complex instance
/// (`#1 = ( A(...) B(...) );`) is several.
#[derive(Debug)]
pub struct Record {
    pub kind: &'static str,
    pub args: Vec<Param>,
}

impl Record {
    pub fn r(&self, i: usize) -> Option<u64> {
        self.args.get(i).and_then(Param::as_ref)
    }
    pub fn f(&self, i: usize) -> Option<f64> {
        self.args.get(i).and_then(Param::as_f64)
    }
    pub fn s(&self, i: usize) -> Option<&str> {
        self.args.get(i).and_then(Param::as_str)
    }
    pub fn l(&self, i: usize) -> &[Param] {
        self.args.get(i).map(Param::as_list).unwrap_or(&[])
    }
    /// The references in list argument `i`.
    pub fn refs(&self, i: usize) -> impl Iterator<Item = u64> + '_ {
        self.l(i).iter().filter_map(Param::as_ref)
    }
}

#[derive(Debug)]
pub struct Entity {
    pub records: Vec<Record>,
}

#[derive(Default)]
pub struct StepFile {
    entities: HashMap<u64, Entity>,
    by_kind: HashMap<&'static str, Vec<u64>>,
}

static NO_IDS: [u64; 0] = [];

impl StepFile {
    pub fn len(&self) -> usize {
        self.entities.len()
    }
    pub fn is_empty(&self) -> bool {
        self.entities.is_empty()
    }
    pub fn get(&self, id: u64) -> Option<&Entity> {
        self.entities.get(&id)
    }
    /// The kind of a simple instance, or of a complex one's first record.
    pub fn kind(&self, id: u64) -> &'static str {
        self.get(id).and_then(|e| e.records.first()).map_or("", |r| r.kind)
    }
    /// The first record of instance `id`.
    pub fn first(&self, id: u64) -> Option<&Record> {
        self.get(id).and_then(|e| e.records.first())
    }
    /// The record of the given kind inside instance `id`, simple or complex.
    pub fn rec(&self, id: u64, kind: &str) -> Option<&Record> {
        self.get(id)?.records.iter().find(|r| r.kind == kind)
    }
    /// Every instance carrying a record of this kind, in file order.
    pub fn ids(&self, kind: &str) -> &[u64] {
        self.by_kind.get(kind).map_or(&NO_IDS[..], |v| v.as_slice())
    }
}

/// Type names repeat millions of times and there are a few hundred distinct
/// ones, so each is stored once for the life of the program.
fn intern(name: &str) -> &'static str {
    thread_local! {
        static NAMES: RefCell<HashSet<&'static str>> = RefCell::new(HashSet::new());
    }
    NAMES.with(|names| {
        let mut names = names.borrow_mut();
        if let Some(known) = names.get(name) {
            return *known;
        }
        let leaked: &'static str = Box::leak(name.to_owned().into_boxed_str());
        names.insert(leaked);
        leaked
    })
}

pub fn parse(bytes: &[u8]) -> Result<StepFile, String> {
    let head = &bytes[..bytes.len().min(256)];
    if !head.windows(12).any(|w| w.eq_ignore_ascii_case(b"ISO-10303-21")) {
        return Err("not a STEP file (no ISO-10303-21 header)".into());
    }
    let mut p = Parser { b: bytes, i: 0 };
    let mut file = StepFile::default();
    loop {
        p.ws();
        if p.i >= p.b.len() {
            break;
        }
        if p.b[p.i] != b'#' {
            // Header statements, section keywords: nothing the model needs.
            p.skip_statement();
            continue;
        }
        let start = p.i;
        match p.instance() {
            Some((id, entity)) => {
                for record in &entity.records {
                    file.by_kind.entry(record.kind).or_default().push(id);
                }
                file.entities.insert(id, entity);
            }
            None => {
                // A record this reader cannot make sense of costs that record
                // and nothing else.
                p.i = start;
                p.skip_statement();
            }
        }
    }
    if file.is_empty() {
        return Err("the STEP file holds no data records".into());
    }
    Ok(file)
}

struct Parser<'a> {
    b: &'a [u8],
    i: usize,
}

impl Parser<'_> {
    fn peek(&self) -> u8 {
        self.b.get(self.i).copied().unwrap_or(0)
    }

    fn ws(&mut self) {
        loop {
            while self.peek().is_ascii_whitespace() {
                self.i += 1;
            }
            if self.peek() == b'/' && self.b.get(self.i + 1) == Some(&b'*') {
                self.i += 2;
                while self.i < self.b.len()
                    && !(self.b[self.i] == b'*' && self.b.get(self.i + 1) == Some(&b'/'))
                {
                    self.i += 1;
                }
                self.i = (self.i + 2).min(self.b.len());
            } else {
                return;
            }
        }
    }

    /// Past the next `;` that is not inside a string.
    fn skip_statement(&mut self) {
        let mut quoted = false;
        while self.i < self.b.len() {
            let c = self.b[self.i];
            self.i += 1;
            if c == b'\'' {
                quoted = !quoted;
            } else if c == b';' && !quoted {
                return;
            }
        }
    }

    fn eat(&mut self, c: u8) -> Option<()> {
        self.ws();
        (self.peek() == c).then(|| self.i += 1)
    }

    fn integer(&mut self) -> Option<u64> {
        let start = self.i;
        while self.peek().is_ascii_digit() {
            self.i += 1;
        }
        std::str::from_utf8(&self.b[start..self.i]).ok()?.parse().ok()
    }

    fn name(&mut self) -> Option<&'static str> {
        self.ws();
        let start = self.i;
        while self.peek().is_ascii_alphanumeric() || self.peek() == b'_' {
            self.i += 1;
        }
        (self.i > start).then(|| intern(&String::from_utf8_lossy(&self.b[start..self.i])))
    }

    fn instance(&mut self) -> Option<(u64, Entity)> {
        self.eat(b'#')?;
        let id = self.integer()?;
        self.eat(b'=')?;
        self.ws();
        let mut records = Vec::with_capacity(1);
        if self.peek() == b'(' {
            self.i += 1;
            loop {
                self.ws();
                if self.peek() == b')' {
                    self.i += 1;
                    break;
                }
                records.push(self.record()?);
            }
        } else {
            records.push(self.record()?);
        }
        self.eat(b';')?;
        Some((id, Entity { records }))
    }

    fn record(&mut self) -> Option<Record> {
        let kind = self.name()?;
        self.eat(b'(')?;
        Some(Record { kind, args: self.params()? })
    }

    /// The rest of a parameter list whose `(` has been consumed.
    fn params(&mut self) -> Option<Vec<Param>> {
        let mut out = Vec::new();
        loop {
            self.ws();
            match self.peek() {
                b')' => {
                    self.i += 1;
                    return Some(out);
                }
                b',' => self.i += 1,
                0 => return None,
                _ => out.push(self.value()?),
            }
        }
    }

    fn value(&mut self) -> Option<Param> {
        match self.peek() {
            b'\'' => {
                self.i += 1;
                let mut text = Vec::new();
                loop {
                    let c = *self.b.get(self.i)?;
                    self.i += 1;
                    if c == b'\'' {
                        if self.peek() == b'\'' {
                            self.i += 1;
                        } else {
                            break;
                        }
                    }
                    text.push(c);
                }
                Some(Param::Str(decode(&String::from_utf8_lossy(&text))))
            }
            b'#' => {
                self.i += 1;
                self.integer().map(Param::Ref)
            }
            b'$' => {
                self.i += 1;
                Some(Param::Null)
            }
            b'*' => {
                self.i += 1;
                Some(Param::Derived)
            }
            b'(' => {
                self.i += 1;
                self.params().map(Param::List)
            }
            b'"' => {
                self.i += 1;
                let start = self.i;
                while self.i < self.b.len() && self.b[self.i] != b'"' {
                    self.i += 1;
                }
                let text = String::from_utf8_lossy(&self.b[start..self.i]).into_owned();
                self.i += 1;
                Some(Param::Str(text))
            }
            b'.' if self.b.get(self.i + 1).is_some_and(|c| c.is_ascii_alphabetic()) => {
                self.i += 1;
                let start = self.i;
                while self.i < self.b.len() && self.b[self.i] != b'.' {
                    self.i += 1;
                }
                let text = String::from_utf8_lossy(&self.b[start..self.i]).into_owned();
                self.i += 1;
                Some(Param::Enum(text))
            }
            c if c.is_ascii_digit() || matches!(c, b'-' | b'+' | b'.') => {
                let start = self.i;
                while matches!(self.peek(), b'0'..=b'9' | b'+' | b'-' | b'.' | b'e' | b'E') {
                    self.i += 1;
                }
                let text = std::str::from_utf8(&self.b[start..self.i]).ok()?;
                text.parse().ok().map(Param::Num)
            }
            c if c.is_ascii_alphabetic() => {
                let kind = self.name()?;
                self.eat(b'(')?;
                Some(Param::Typed(kind, self.params()?))
            }
            _ => None,
        }
    }
}

/// Undo the escapes a STEP string uses for anything outside ASCII:
/// `\X2\00E9\X0\` (UTF-16 code units) and `\X\E9` (one ISO 8859-1 byte).
/// Some exporters escape each byte of UTF-8 that way (`\X\C3\X\B6` for
/// `ö`), so a run of `\X\` bytes that is valid UTF-8 is read as UTF-8.
fn decode(raw: &str) -> String {
    if !raw.contains('\\') {
        return raw.to_owned();
    }
    let mut out = String::new();
    let mut rest = raw;
    while let Some(at) = rest.find('\\') {
        out.push_str(&rest[..at]);
        let tail = &rest[at..];
        if let Some(body) = tail.strip_prefix("\\X2\\") {
            let end = body.find("\\X0\\").unwrap_or(body.len());
            let units: Vec<u16> = body.as_bytes()[..end]
                .chunks(4)
                .filter_map(|c| u16::from_str_radix(std::str::from_utf8(c).ok()?, 16).ok())
                .collect();
            out.push_str(&String::from_utf16_lossy(&units));
            rest = body.get(end + 4..).unwrap_or("");
        } else if tail.starts_with("\\X\\") {
            let mut bytes = Vec::new();
            rest = tail;
            while let Some(body) = rest.strip_prefix("\\X\\") {
                bytes.push(body.get(..2).and_then(|h| u8::from_str_radix(h, 16).ok()));
                rest = body.get(2..).unwrap_or("");
            }
            match bytes.iter().copied().collect::<Option<Vec<u8>>>().and_then(|b| String::from_utf8(b).ok()) {
                Some(text) => out.push_str(&text),
                None => out.extend(bytes.into_iter().map(|b| b.map_or('?', char::from))),
            }
        } else if let Some(body) = tail.strip_prefix("\\\\") {
            out.push('\\');
            rest = body;
        } else {
            out.push('\\');
            rest = &tail[1..];
        }
    }
    out.push_str(rest);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_simple_and_complex_records() {
        let text = b"ISO-10303-21;\nHEADER;\nFILE_NAME('a;b','');\nENDSEC;\nDATA;\n\
            #1 = CARTESIAN_POINT('it''s',(0.,1.E-07,-2.5));\n\
            /* note */ #2=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
            #3 = THING($,#1,(#1,#2),LENGTH_MEASURE(4.),.T.);\nENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse(text).unwrap();
        assert_eq!(file.len(), 3);
        let point = file.first(1).unwrap();
        assert_eq!(point.s(0), Some("it's"));
        assert_eq!(point.l(1)[1], Param::Num(1e-7));
        assert_eq!(file.rec(2, "SI_UNIT").unwrap().s(0), Some("MILLI"));
        assert_eq!(file.ids("LENGTH_UNIT"), &[2]);
        let thing = file.first(3).unwrap();
        assert_eq!(thing.args[0], Param::Null);
        assert_eq!(thing.refs(2).collect::<Vec<_>>(), vec![1, 2]);
        assert_eq!(thing.f(3), Some(4.0));
        assert_eq!(thing.s(4), Some("T"));
    }

    #[test]
    fn decodes_escaped_names() {
        assert_eq!(decode("caf\\X2\\00E9\\X0\\ M3"), "café M3");
        assert_eq!(decode("\\X\\E9"), "é");
        // UTF-8 escaped a byte at a time, and Latin-1 that is not UTF-8.
        assert_eq!(decode("Volumenk\\X\\C3\\X\\B6rper1"), "Volumenkörper1");
        assert_eq!(decode("\\X\\E9t\\X\\E9"), "été");
        assert_eq!(decode("\\X\\C3\\X\\A9\\X\\E9"), "Ã©é");
    }
}
