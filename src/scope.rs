//! What the user can change about an analysis: the boundaries of what to
//! buy, inferred from names and editable, and the hardware chosen per
//! connection. Boundary keys identify STEP occurrences, so two copies can
//! have different settings.

use std::collections::{BTreeMap, BTreeSet};
use serde::{Deserialize, Serialize};
use crate::model::Model;

#[derive(Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Options {
    pub include_buy_internals: bool,
    pub buy_overrides: BTreeMap<String, bool>,
    /// The alternatives chosen for a connection (`Joint::connection` ->
    /// labels from `Joint::alternatives`). One connection can hold different
    /// kinds of stack -- a tapped hole beside a through hole -- with
    /// nothing to choose in common, so there is a pick for each: a joint
    /// uses the first it offers. The rest, and every connection not in here,
    /// get the likeliest.
    pub choices: BTreeMap<String, Vec<String>>,
}

#[derive(Serialize, Debug)]
pub struct Assembly {
    pub key: String,
    pub path: Vec<String>,
    pub instances: Vec<usize>,
    pub buy: bool,
    pub inferred: bool,
}

/// Every assembly in the tree, and every single body to buy on its own (a
/// servo or a bearing exported as one solid), with whether to buy it.
/// One is inferred to be when it looks like a component -- by its name, or,
/// for an electronics module whatever it is called, by the packages on it
/// (`electronic`) -- and nothing it sits in already does. `hardware` marks
/// the products that are fasteners: one is never to buy by itself here (a
/// "servo screw" is a screw, for the BOM), and nor is a wire (a "servo
/// lead").
pub fn assemblies(model: &Model, options: &Options, hardware: &[bool]) -> Vec<Assembly> {
    let mut out: BTreeMap<String, Assembly> = BTreeMap::new();
    // The names of what sits directly in each assembly: bodies and subassemblies.
    let mut contents: BTreeMap<String, BTreeSet<&str>> = BTreeMap::new();
    for (id, inst) in model.instances.iter().enumerate() {
        for n in 0..inst.path.len() {
            let key = key_of(&inst.occurrence[..=n]);
            let child = inst.path.get(n + 1).map_or(inst.name.as_str(), |s| without_copy_count(s));
            contents.entry(key.clone()).or_default().insert(child);
            let a = out.entry(key.clone()).or_insert_with(|| Assembly {
                key, path: inst.path[..=n].to_vec(), instances: Vec::new(), buy: false, inferred: false,
            });
            a.instances.push(id);
        }
    }
    // The root is the whole design, never a component.
    let component: BTreeSet<String> = out.values()
        .filter(|a| a.path.len() > 1 && (named_to_buy(&a.path[a.path.len() - 1]) || electronic(&contents[&a.key])))
        .map(|a| a.key.clone())
        .collect();
    // The proper ancestors of a key, the root aside.
    let inside = |key: &str| key.match_indices('/').skip(1).any(|(at, _)| component.contains(&key[..at]));
    for a in out.values_mut() {
        a.inferred = component.contains(&a.key) && !inside(&a.key);
    }
    // Some exporters attach solids to the assembly definition itself, as
    // well as to its children. Those solids belong inside the boundary too.
    // Any other body is a boundary of its own when it is to buy by itself.
    for (id, inst) in model.instances.iter().enumerate() {
        let key = key_of(&inst.occurrence);
        if let Some(a) = out.get_mut(&key) {
            a.instances.push(id);
            a.instances.sort_unstable();
            continue;
        }
        let loose = !hardware[inst.product] && model.products[inst.product].geom.wire.is_none();
        let inferred = loose && body_named_to_buy(&inst.name) && !inside(&key);
        if inferred || options.buy_overrides.contains_key(&key) {
            let path = inst.path.iter().cloned().chain([inst.name.clone()]).collect();
            out.insert(key.clone(), Assembly { key, path, instances: vec![id], buy: false, inferred });
        }
    }
    let mut out: Vec<Assembly> = out.into_values().collect();
    for a in &mut out {
        a.buy = options.buy_overrides.get(&a.key).copied().unwrap_or(a.inferred);
    }
    out.sort_by(|a, b| a.path.len().cmp(&b.path.len()).then(a.key.cmp(&b.key)));
    out
}

/// The key of the STEP occurrence at `occurrence`, as `Assembly::key` and
/// `Options::buy_overrides` have it.
pub fn key_of(occurrence: &[u64]) -> String {
    occurrence.iter().map(u64::to_string).collect::<Vec<_>>().join("/")
}

/// An assembly's name without the count CAD puts on each copy: `STS3215 <2>`
/// is an `STS3215`.
pub fn without_copy_count(name: &str) -> &str {
    match name.rsplit_once(" <") {
        Some((base, count)) if count.strip_suffix('>').is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit())) => base,
        _ => name,
    }
}

/// The outermost ancestor to buy owns its internal parts. External contacts
/// remain checkable even when their other end is inside that ancestor.
pub fn owners(assemblies: &[Assembly], count: usize) -> Vec<Option<usize>> {
    let mut owners = vec![None; count];
    for (n, a) in assemblies.iter().enumerate().filter(|(_, a)| a.buy) {
        for &id in &a.instances { owners[id].get_or_insert(n); }
    }
    owners
}

fn named_to_buy(name: &str) -> bool {
    let lower = name.to_lowercase().replace(['_', '-'], " ");
    let words: Vec<&str> = lower.split(|c: char| !c.is_alphanumeric()).filter(|s| !s.is_empty()).collect();
    if ["mount", "holder", "bracket", "support", "connector", "horn", "plate", "cover"].iter().any(|s| words.contains(s)) {
        return false;
    }
    words.iter().any(|w| matches!(*w, "motor" | "servo" | "pcb" | "board" | "bearing" | "webcam" | "sts3215" | "st3215" | "sg90" | "mg90s" | "n20" | "esp32" | "lm2596" | "switch" | "kcd1"))
        || lower.contains("terminal block") || lower.contains("screw terminal") || lower.contains("barrel jack")
}

/// A single body to buy by itself. Besides the names any component goes by,
/// one that ends in "battery" is the battery: a "battery system" or a
/// "battery GND" lead is not.
fn body_named_to_buy(name: &str) -> bool {
    named_to_buy(name) || name.to_lowercase().split(|c: char| !c.is_alphanumeric()).rfind(|s| !s.is_empty()) == Some("battery")
}

/// What sits directly in an assembly is the board of an electronics module:
/// two or more different packages on it (`C0805`, `LED0805`, `TSSOP-16`).
/// One package could be an LED wired into a printed part; a spread of them is
/// a populated board, whatever the module is called (`Modulo DRV8833`).
fn electronic(contents: &BTreeSet<&str>) -> bool {
    contents.iter().filter(|name| package_name(name)).count() >= 2
}

/// The name of an electronic package: an SMD chip size (`C0805`,
/// `LED_0603_1608Metric`, `0805 Red`) or an IC or diode case (`TSSOP-PW-16PIN`,
/// `SOT-23`, `D_SOD-323`).
fn package_name(name: &str) -> bool {
    const CHIPS: [&str; 7] = ["0201", "0402", "0603", "0805", "1206", "1210", "2512"];
    const CASES: [&str; 10] = ["tssop", "ssop", "msop", "soic", "qfn", "dfn", "lqfp", "tqfp", "sot", "sod"];
    name.to_lowercase().split(|c: char| !c.is_ascii_alphanumeric()).any(|w| {
        let digits = w.trim_start_matches(|c: char| c.is_ascii_alphabetic());
        let size = digits.trim_end_matches(|c: char| c.is_ascii_alphabetic());
        (w.len() - digits.len() <= 3 && CHIPS.contains(&size))
            || CASES.iter().any(|case| w.strip_prefix(case).is_some_and(|rest| rest.bytes().all(|b| b.is_ascii_digit())))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn recognises_components_without_swallowing_their_mounts() {
        for name in ["STS3215 <1>", "N20 <2>", "YD-ESP32-S3", "Servo Driver Board", "PCB:1", "N20 43mm Wheel", "51104 Thrust Ball Bearing", "UVC Mini WebCam", "KCD1 Rocker Switch <1>", "Toggle switch", "KCD1"] {
            assert!(named_to_buy(name), "{name}");
        }
        for name in ["Robot Arm", "Motor mount", "Servo holder", "SG90 horn", "Arm Connector", "Bearing Holder", "Gripper w/ UVC Camera", "Battery System", "Switch plate", "Switch Cover", "Motor cover plate"] {
            assert!(!named_to_buy(name), "{name}");
        }
    }

    #[test]
    fn a_body_named_as_the_battery_is_to_buy_but_not_its_leads() {
        assert!(body_named_to_buy("Battery"));
        assert!(body_named_to_buy("LiPo battery"));
        for name in ["Battery GND", "Battery Power", "Battery System Holder"] {
            assert!(!body_named_to_buy(name), "{name}");
        }
    }

    #[test]
    fn a_board_is_known_by_its_packages() {
        for name in ["C0805_060__Part 3", "R0805__Volumenkörper1", "LED0805", "C_0603_1608Metric", "0805 Red v4:1", "TSSOP-PW-16PIN", "SOT-89-3:1", "D_SOD-323 (1):1"] {
            assert!(package_name(name), "{name}");
        }
        for name in ["placa", "Part 3", "M3x8", "Top Plate", "Sotto", "Disc 120"] {
            assert!(!package_name(name), "{name}");
        }
        let board: BTreeSet<&str> = ["placa", "C0805_060__Part 3", "R0805__Volumenkörper1", "PIN_macho_1x6", "TSSOP-PW-16PIN"].into();
        assert!(electronic(&board));
        // One LED in a printed part does not make it a module.
        let lamp: BTreeSet<&str> = ["Lamp shade", "LED0805", "Base"].into();
        assert!(!electronic(&lamp));
    }
}
