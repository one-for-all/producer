//! Print the report for a STEP file: `cargo run --example dump -- robot.step`.
//! Add `--json` for exactly what the page receives, and `--options JSON` for
//! what the page sends (what to buy, chosen hardware).

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    // The file: the first argument that is neither a flag nor the value of `--options`.
    let Some(path) = args.iter().enumerate().find(|(n, a)| !a.starts_with("--") && (*n == 0 || args[n - 1] != "--options")).map(|(_, a)| a) else {
        eprintln!("usage: dump [--json] [--include-internals] [--options JSON] <file.step>");
        std::process::exit(2);
    };
    let bytes = std::fs::read(path).expect("cannot read the file");
    // `--options '{"choices":{"1,2":["M2 × 3 self-tapping screw instead"]}}'`: what the page sends.
    let mut options: producer::scope::Options = match args.iter().position(|a| a == "--options") {
        Some(n) => serde_json::from_str(args.get(n + 1).map_or("", String::as_str)).unwrap_or_else(|e| {
            eprintln!("--options: {e}");
            std::process::exit(2);
        }),
        None => Default::default(),
    };
    options.include_buy_internals |= args.iter().any(|a| a == "--include-internals");
    let (report, _) = producer::analyze::analyze_with_options(&bytes, &options).unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(1);
    });
    if args.iter().any(|a| a == "--json") {
        println!("{}", serde_json::to_string_pretty(&report).unwrap());
        return;
    }
    let s = &report.stats;
    println!("{} parts, {} fasteners, {} holes ({} open), {} joints", s.parts, s.fasteners, s.holes, s.open_holes, s.joints);
    println!("\nBOM");
    for l in &report.bom {
        println!("  {:>3} x {:<36} [{}] {}", l.qty, l.description, l.source, l.names.join(", "));
    }
    println!("\nParts");
    for p in &report.parts {
        let size = match p.wire {
            Some(d) => format!("Ø{d}"),
            None => format!("{} x {} x {}", p.size[0], p.size[1], p.size[2]),
        };
        println!("  {:>3} x {:<36} {}{}", p.qty, p.name, size, if p.buy { "  [buy]" } else { "" });
    }
    println!("\nJoints");
    for j in &report.joints {
        let holes: Vec<String> = j.holes.iter().map(|h| format!("Ø{} {}", h.diameter, h.role)).collect();
        println!("  #{} {:?} {:?} holes[{}] fasteners{:?}", j.id, j.status, j.size, holes.join(", "), j.fasteners);
    }
    println!("\nIssues");
    for i in &report.issues {
        println!("  {:?} (joints {:?}): {}", i.severity, i.joints, i.message);
    }
}
