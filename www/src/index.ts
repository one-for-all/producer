// The page: take a dropped STEP file, hand the bytes to the Rust analysis,
// then show its report beside the model it meshed, with every row wired to
// the part of the model it is about.

import { analyze_options, type Analyzer } from "producer";
import type { Assembly, BomLine, Ghost, Issue, Kind, Marker, Options, PartLine, Report, Severity, Target } from "./report";
import { Viewer, ghostKey, markerKey, type Picked } from "./viewer";

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;

const view = $("view");
const viewer = new Viewer(view);
const status = $("status");
const tip = $("tip");
/** Shows a row's notes: what the analysis assumed or chose there, nothing wrong. */
const noteTip = $("note-tip");

let report: Report | undefined;
let fileName = "";
/** The open file, parsed, to analyse again with other options. */
let analyzer: Analyzer | undefined;
const freshOptions = (): Options => ({ include_buy_internals: false, buy_overrides: {}, choices: {} });
/** What the report on show was worked out with. */
let options = freshOptions();
/**
 * Connections the user has confirmed, by their heading's `placeOf` key (one
 * heading stands for every copy of a connection): for the open file, until
 * the page is left.
 */
const confirmed = new Set<string>();
/**
 * The choosers picked from under each connection's heading, by `placeOf` key,
 * as their `data-kind`: a connection offering several kinds of joint is
 * confirmed by picking only once every one of them has been picked for.
 */
const picked = new Map<string, Set<string>>();
/** Each connection's heading in the check-by list, by `placeOf` key. */
let connectionRows = new Map<string, HTMLElement>();
/** The selects in the rows under each connection's heading, by `placeOf` key. */
let choiceSelects = new Map<string, HTMLSelectElement[]>();
/** The findings tag the last jump to a warning opened (`jumpToFinding`), to fold again on the next. */
let jumpOpened: HTMLElement | undefined;
/** The row the user clicked: stays lit when the pointer moves away. */
let pinned: { row: HTMLElement; target: Target } | undefined;
/** Rows that mention each instance, for lighting rows from the 3D view. */
let rowsOf = new Map<number, HTMLElement[]>();
/** Rows that draw each piece of proposed hardware, by `ghostKey`. */
let ghostRows = new Map<string, HTMLElement[]>();
/** Rows that draw each capsule -- a joint with no hardware -- by `markerKey`. */
let markerRows = new Map<string, HTMLElement[]>();
/** What a proposed piece is called, by `ghostKey`, for the tooltip. */
let ghostNames = new Map<string, string>();
/** Rows that are a BOM line: where a fastener clicked in the model is found. */
let lineRows = new WeakSet<HTMLElement>();
const rowTargets = new WeakMap<HTMLElement, Target>();
/** Unfold an assembly in the check-by list, by its body. */
const openers = new Map<HTMLElement, () => void>();
let hotRows: HTMLElement[] = [];
/**
 * Assemblies opened or folded in the check-by list, by path. One not in here
 * starts folded, so the list opens as an outline of the robot -- unless it is
 * the only one at the top, which would leave a single folded row. Kept across
 * redraws of one file.
 */
const unfolded = new Map<string, boolean>();

// ---------------------------------------------------------------- loading --

function say(message: string | null, isError = false) {
  status.hidden = message === null;
  status.textContent = message ?? "";
  status.classList.toggle("error", isError);
}

/** Let the browser paint the status line before a long synchronous step. */
const painted = () => new Promise<void>((done) => requestAnimationFrame(() => setTimeout(done)));

async function open(name: string, bytes: Uint8Array) {
  try {
    say(`Analysing ${name}…`);
    await painted();
    // One call does everything: parse, check, and mesh for display.
    const fresh = freshOptions();
    const analysis = analyze_options(bytes, JSON.stringify(fresh));
    try {
      const next = JSON.parse(analysis.report()) as Report;
      say("Building the 3D view…");
      await painted();
      viewer.load(analysis, next.instances, next.joints.flatMap((j) => j.hardware), bareMarkers(next));
      analyzer?.free();
      analyzer = analysis.analyzer();
      unfolded.clear();
      unfoldedCopies.clear();
      confirmed.clear();
      picked.clear();
      report = next;
      fileName = name;
      options = fresh;
      unpin();
      show(next);
      showScope(next);
    } finally {
      // The meshes have been copied into the viewer's own buffers.
      analysis.free();
    }
    say(null);
  } catch (error) {
    console.error(error);
    say(`${name}: ${error instanceof Error ? error.message : String(error)}`, true);
  }
}

/**
 * Analyse the open file again with `next` -- the parts and their meshes stay
 * as they are -- and redraw the report, keeping the list where it was.
 */
async function reanalyze(next: Options): Promise<boolean> {
  if (!analyzer) return false;
  try {
    say("Updating…");
    await painted();
    const r = JSON.parse(analyzer.report(JSON.stringify(next))) as Report;
    viewer.setProposals(r.joints.flatMap((j) => j.hardware), bareMarkers(r), r.instances);
    report = r;
    options = next;
    const scroll = $("scroll").scrollTop;
    unpin();
    show(r);
    showScope(r);
    $("scroll").scrollTop = scroll;
    say(null);
    return true;
  } catch (error) {
    console.error(error);
    say(`${fileName}: ${error instanceof Error ? error.message : String(error)}`, true);
    return false;
  }
}

/** The capsules standing for joints no BOM line is for. */
function bareMarkers(r: Report) {
  return bareJoints(r).flatMap((id) => (r.joints[id] ? [{ joint: id, marker: r.joints[id].marker }] : []));
}

function showScope(r: Report) {
  // Only the outermost boundaries count: one inside a checked assembly is part
  // of it, and the list does not show it.
  const buy = new Set(r.assemblies.filter((a) => a.buy).map((a) => a.key));
  const inside = (key: string) => {
    for (let at = key.lastIndexOf("/"); at > 0; at = key.lastIndexOf("/", at - 1)) {
      if (buy.has(key.slice(0, at))) return true;
    }
    return false;
  };
  $("scope-count").textContent = String([...buy].filter((key) => !inside(key)).length);
  $<HTMLInputElement>("include-internals").checked = options.include_buy_internals;
  $("scope-excluded").textContent = `${r.stats.excluded_internal_joints} internal joints and ${r.stats.excluded_internal_fasteners} internal fasteners excluded. Uncheck an assembly to buy, or include internals, to inspect them.`;
  renderAssemblies();
}

/**
 * A row of the assemblies-to-buy list: the copies of one assembly that sit
 * side by side in the tree -- `N20 <1>`..`<4>` in one drive, or the servo in
 * each of four copies of a leg -- under the name they share.
 */
interface ScopeNode {
  name: string;
  members: Assembly[];
  children: ScopeNode[];
}

/** Rows whose copies are listed one by one, by their first copy's key. */
const unfoldedCopies = new Set<string>();

const scopeChecked = (a: Assembly) => a.buy;

/**
 * Analyse again with `next` scope options, then give the focus back to the
 * control that changed them -- the list is rebuilt, so it is a new element.
 * Should it fail, the list is redrawn to show what still applies.
 */
async function rescope(next: Options, focus: string) {
  if (!(await reanalyze(next))) renderAssemblies();
  document.querySelector<HTMLElement>(`[data-scope="${CSS.escape(focus)}"]`)?.focus();
}

/**
 * The assemblies as a tree under the root (which is the whole design, never a
 * component), copies folded into one row. Nothing inside a checked assembly is
 * listed: the outermost boundary to buy owns all of it, so a tick in there
 * would change nothing. Unchecking one brings its contents back.
 */
function scopeTree(assemblies: Assembly[]): ScopeNode[] {
  const byKey = new Map(assemblies.map((a) => [a.key, a]));
  const children = new Map<string, Assembly[]>();
  let root: Assembly | undefined;
  for (const a of assemblies) {
    // A body to buy by itself sits under its nearest assembly, however deep
    // the occurrence path goes.
    let parent = a.key;
    do parent = parent.slice(0, Math.max(0, parent.lastIndexOf("/"))); while (parent && !byKey.has(parent));
    if (!parent) { root ??= a; continue; }
    children.set(parent, [...(children.get(parent) ?? []), a]);
  }
  const grow = (members: Assembly[]): ScopeNode[] => {
    const nodes = new Map<string, Assembly[]>();
    for (const m of members) {
      if (scopeChecked(m)) continue;
      for (const c of children.get(m.key) ?? []) {
        const name = withoutCopyCount(c.path.at(-1) ?? "");
        nodes.set(name, [...(nodes.get(name) ?? []), c]);
      }
    }
    return [...nodes].map(([name, members]) => ({ name, members, children: grow(members) }));
  };
  return root ? grow([root]) : [];
}

function renderAssemblies() {
  const list = $("assemblies");
  list.replaceChildren();
  const search = $<HTMLInputElement>("assembly-search").value.trim().toLowerCase();
  const matches = (n: ScopeNode): boolean =>
    n.members.some((a) => a.path.join(" / ").toLowerCase().includes(search)) || n.children.some(matches);
  const hover = (target: HTMLElement, instances: number[]) => {
    target.addEventListener("mouseenter", () => viewer.highlight({ instances, hardware: [], markers: [], connected: [] }));
    target.addEventListener("mouseleave", () => viewer.highlight(pinned?.target ?? null));
  };
  const checkbox = (members: Assembly[]) => {
    const input = el("input");
    input.type = "checkbox";
    const on = members.filter(scopeChecked).length;
    input.checked = on === members.length;
    input.indeterminate = on > 0 && on < members.length;
    input.dataset.scope = members.map((a) => a.key).join("\n");
    input.addEventListener("change", () => {
      const overrides = { ...options.buy_overrides };
      for (const a of members) overrides[a.key] = input.checked;
      void rescope({ ...options, buy_overrides: overrides }, input.dataset.scope ?? "");
    });
    return input;
  };
  const bodies = (members: Assembly[]) => {
    const counts = new Set(members.map((a) => a.instances.length));
    const [each] = counts;
    return counts.size === 1 ? plural(each ?? 0, "body", "bodies") + (members.length > 1 ? " each" : "") : `${plural(members.reduce((n, a) => n + a.instances.length, 0), "body", "bodies")} in all`;
  };
  const render = (nodes: ScopeNode[], into: HTMLElement) => {
    for (const node of nodes) {
      if (search && !matches(node)) continue;
      const { members } = node;
      const first = members[0]?.key ?? "";
      const row = el("div", "scope-row");
      const label = el("label");
      label.title = members.map((a) => a.path.slice(1).join(" / ")).join("\n");
      const copies = members.length > 1 ? `${members.length}× ` : "";
      const inferred = members.some((a) => a.inferred) ? " · inferred" : "";
      label.append(checkbox(members), el("span", undefined, `${copies}${node.name} (${bodies(members)})${inferred}`));
      hover(label, members.flatMap((a) => a.instances));
      row.append(label);
      into.append(row);
      if (members.length > 1) {
        const open = unfoldedCopies.has(first);
        const fold = el("button", "fold");
        fold.setAttribute("aria-expanded", String(open));
        fold.setAttribute("aria-label", open ? "Hide the copies" : "Set each copy on its own");
        fold.title = open ? "Hide the copies" : "Set each copy on its own";
        fold.addEventListener("click", () => {
          if (!unfoldedCopies.delete(first)) unfoldedCopies.add(first);
          renderAssemblies();
        });
        row.append(fold);
        if (open) {
          const each = el("div", "scope-copies");
          // Copies in different places -- one servo in each leg -- are told
          // apart by where they are.
          const apart = new Set(members.map((a) => a.path.at(-2))).size > 1;
          for (const a of members) {
            const copy = el("label");
            copy.title = a.path.slice(1).join(" / ");
            const where = apart ? ` · in ${a.path.at(-2)}` : "";
            copy.append(checkbox([a]), el("span", undefined, `${a.path.at(-1)}${where}`));
            hover(copy, a.instances);
            each.append(copy);
          }
          into.append(each);
        }
      }
      if (node.children.length) {
        const inner = el("div", "scope-children");
        render(node.children, inner);
        if (inner.childElementCount) into.append(inner);
      }
    }
  };
  render(scopeTree(report?.assemblies ?? []), list);
}
$("assembly-search").addEventListener("input", renderAssemblies);
$("include-internals").addEventListener("change", () => {
  const include = $<HTMLInputElement>("include-internals");
  void (async () => {
    if (!(await reanalyze({ ...options, include_buy_internals: include.checked }))) {
      include.checked = options.include_buy_internals;
    }
  })();
});

async function openFile(file: File) {
  if (!/\.(step|stp|p21)$/i.test(file.name)) {
    say(`${file.name} is not a STEP file (.step or .stp).`, true);
    return;
  }
  await open(file.name, new Uint8Array(await file.arrayBuffer()));
}

// The whole window is the drop target, so a file let go over the panel is not
// opened by the browser as a document instead.
window.addEventListener("dragover", (event) => {
  event.preventDefault();
  view.classList.add("over");
});
window.addEventListener("dragleave", (event) => {
  if (event.relatedTarget === null) view.classList.remove("over");
});
window.addEventListener("drop", (event) => {
  event.preventDefault();
  view.classList.remove("over");
  const file = event.dataTransfer?.files[0];
  if (file) void openFile(file);
});

const picker = $<HTMLInputElement>("picker");
$("choose").addEventListener("click", () => picker.click());
picker.addEventListener("change", () => {
  const file = picker.files?.[0];
  if (file) void openFile(file);
  picker.value = "";
});
$("demo").addEventListener("click", async () => {
  // rspack.config.js copies tests/fixtures/demo.step beside the bundle.
  const response = await fetch("demo.step");
  await open("demo.step", new Uint8Array(await response.arrayBuffer()));
});

// ------------------------------------------------------------------ panel --

const reportTabs = [$("fasteners-tab"), $("buy-tab"), $("make-tab")];
function selectTab(selected: HTMLElement) {
  for (const tab of reportTabs) {
    const active = tab === selected;
    tab.setAttribute("aria-selected", String(active));
    tab.tabIndex = active ? 0 : -1;
    $(tab.getAttribute("aria-controls")!).hidden = !active;
  }
  $("scroll").scrollTop = 0;
  viewer.highlight(pinned?.target ?? null);
}
for (const [index, tab] of reportTabs.entries()) {
  tab.addEventListener("click", () => selectTab(tab));
  tab.addEventListener("keydown", (event) => {
    let next: number;
    switch (event.key) {
      case "ArrowRight": next = (index + 1) % reportTabs.length; break;
      case "ArrowLeft": next = (index + reportTabs.length - 1) % reportTabs.length; break;
      case "Home": next = 0; break;
      case "End": next = reportTabs.length - 1; break;
      default: return;
    }
    event.preventDefault();
    selectTab(reportTabs[next]);
    reportTabs[next].focus();
  });
}

function el<K extends keyof HTMLElementTagNameMap>(tag: K, className?: string, text?: string) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text !== undefined) node.textContent = text;
  return node;
}

const plural = (n: number, one: string, many = `${one}s`) => `${n} ${n === 1 ? one : many}`;

const KIND_LABEL: Record<Kind, string> = {
  screw: "Screws",
  setscrew: "Set screws",
  nut: "Nuts",
  washer: "Washers",
  standoff: "Standoffs",
  spacer: "Spacers",
  insert: "Inserts",
};

const SOURCE_NOTE: Record<BomLine["source"], string | null> = {
  name: "from CAD name",
  shape: "recognised by shape",
  proposed: "proposed",
};

/** What one finding of each severity is called on the page. */
const SEVERITY_NOUN: Record<Exclude<Severity, "ok">, string> = {
  error: "problem",
  warning: "warning",
  info: "note",
};

/** A row that lights up `target` on hover and pins it on click. */
function row(target: Target): HTMLElement {
  const node = el("div", "row");
  node.tabIndex = 0;
  const enter = () => viewer.highlight(target);
  const leave = () => viewer.highlight(pinned?.target ?? null);
  node.addEventListener("mouseenter", enter);
  node.addEventListener("mouseleave", leave);
  node.addEventListener("focus", enter);
  node.addEventListener("blur", leave);
  const toggle = () => {
    if (pinned?.row === node) {
      unpin();
    } else {
      pin(node, target);
      viewer.frame(target);
    }
  };
  node.addEventListener("click", toggle);
  node.addEventListener("keydown", (event) => {
    if (event.key === "Enter" || event.key === " ") {
      event.preventDefault();
      toggle();
    }
  });
  for (const id of target.instances) {
    const rows = rowsOf.get(id) ?? [];
    rows.push(node);
    rowsOf.set(id, rows);
  }
  for (const piece of target.hardware) {
    const key = ghostKey(piece);
    const rows = ghostRows.get(key) ?? [];
    rows.push(node);
    ghostRows.set(key, rows);
  }
  for (const marker of target.markers) {
    const key = markerKey(marker);
    const rows = markerRows.get(key) ?? [];
    rows.push(node);
    markerRows.set(key, rows);
  }
  rowTargets.set(node, target);
  return node;
}

/** Keep `node` lit, with its target, until something else is pinned. */
function pin(node: HTMLElement, target: Target) {
  unpin();
  pinned = { row: node, target };
  node.classList.add("pinned");
  viewer.highlight(target);
}

/** The parts holding the holes of `joints`, less the ones already in `lit`. */
function joinedBy(r: Report, joints: number[], lit: number[]): number[] {
  const skip = new Set(lit);
  const parts = new Set<number>();
  for (const joint of joints) {
    for (const hole of r.joints[joint]?.holes ?? []) {
      if (!skip.has(hole.instance) && !r.instances[hole.instance]?.fastener) parts.add(hole.instance);
    }
  }
  return [...parts];
}

/**
 * What to draw at `joints` beyond the parts that are there: the hardware
 * proposed for them, and a capsule where a joint is empty and nothing could be
 * proposed. Where a fastener is modelled, lighting it up already shows the place.
 */
function drawn(r: Report, joints: number[]): Pick<Target, "hardware" | "markers"> {
  const hardware: Ghost[] = [];
  const markers: Marker[] = [];
  for (const id of joints) {
    const joint = r.joints[id];
    if (!joint) continue;
    hardware.push(...joint.hardware);
    if (joint.fasteners.length === 0 && joint.hardware.length === 0) markers.push(joint.marker);
  }
  return { hardware, markers };
}

/** Joints no BOM line is for: nothing is modelled in them and nothing could be proposed. */
function bareJoints(r: Report): number[] {
  const listed = new Set(r.bom.flatMap((line) => line.joints));
  return r.joints.filter((j) => !listed.has(j.id)).map((j) => j.id);
}

/** Names `parts`, a run of the same one counted: `2× Bracket ↔ Plate`. */
function partsLabel(r: Report, parts: number[]): string {
  if (parts.length === 0) return "Not in any hole";
  const counts = new Map<string, number>();
  for (const p of parts) {
    const n = r.instances[p]?.name ?? `#${p}`;
    counts.set(n, (counts.get(n) ?? 0) + 1);
  }
  return [...counts].map(([n, c]) => (c > 1 ? `${c}× ${n}` : n)).join(" ↔ ");
}

/** The outermost assembly to buy each instance inside one belongs to. */
function buyOwners(r: Report): Map<number, Assembly> {
  const owners = new Map<number, Assembly>();
  // Outermost first, so an assembly to buy inside another counts as part of it.
  for (const a of [...r.assemblies].sort((x, y) => x.path.length - y.path.length)) {
    if (!a.buy) continue;
    for (const id of a.instances) if (!owners.has(id)) owners.set(id, a);
  }
  return owners;
}

/** An assembly's name without the count CAD puts on each copy: `STS3215 <2>` is an `STS3215`. */
const withoutCopyCount = (name: string) => name.replace(/ <\d+>$/, "");

/**
 * Where a joint goes in the check-by list. Its parts are taken as what is
 * to buy or to make: an assembly to buy is one part, whichever of its bodies the
 * hole is in, and copies of a part are that part. So `key` is the same for
 * every copy of a connection -- four motor mounts screwed to one plate alike
 * share it -- and `copy` tells the copies apart. `label` names the parts in
 * the order the assembly tree has them.
 */
function placeOf(r: Report, owners: Map<number, Assembly>, joint: number) {
  const units = new Map<string, { name: string; first: number; occurrences: Set<string> }>();
  for (const { instance } of r.joints[joint]?.holes ?? []) {
    const owner = owners.get(instance);
    const inst = r.instances[instance];
    // `mesh` is per distinct part, so it says which part this is a copy of.
    const [key, name, occurrence] = owner
      ? [`a:${withoutCopyCount(owner.path.at(-1) ?? "")}`, withoutCopyCount(owner.path.at(-1) ?? ""), `a:${owner.key}`]
      : [`p:${inst?.mesh ?? instance}`, inst?.name ?? `#${instance}`, `i:${instance}`];
    const unit = units.get(key) ?? { name, first: instance, occurrences: new Set<string>() };
    unit.first = Math.min(unit.first, instance);
    unit.occurrences.add(occurrence);
    units.set(key, unit);
  }
  const byKey = [...units.entries()].sort(([a], [b]) => (a < b ? -1 : a > b ? 1 : 0));
  return {
    key: byKey.map(([k, u]) => `${k}×${u.occurrences.size}`).join("|"),
    copy: byKey.flatMap(([, u]) => [...u.occurrences]).sort().join("|"),
    label: [...units.values()]
      .sort((a, b) => a.first - b.first)
      .map((u) => (u.occurrences.size > 1 ? `${u.occurrences.size}× ${u.name}` : u.name))
      .join(" ↔ "),
  };
}

/** The dot for `joints`: coloured only where something is wrong. */
function dotClass(r: Report, joints: Iterable<number>): string {
  const status = [...joints].map((j) => r.joints[j]?.status);
  return status.includes("error") ? "dot error" : status.includes("warning") ? "dot warning" : "dot";
}

/**
 * A row standing where a BOM line would be for `joints`, which have no
 * hardware: `title` over the diameters of their holes, lighting up where they are.
 */
function bareRow(r: Report, joints: number[], title: string, className?: string): HTMLElement {
  const node = row({ instances: [], ...drawn(r, joints), connected: joinedBy(r, joints, []) });
  // Where a joint clicked in the model is found, as a fastener's BOM line is.
  lineRows.add(node);
  if (className) node.classList.add(className);
  const holes = joints.flatMap((j) => r.joints[j]?.holes.filter((h) => h.role !== "nut trap") ?? []);
  const sizes = [...new Set(holes.map((h) => h.diameter))].sort((a, b) => a - b);
  const what = el("div", "what");
  what.title = title;
  what.append(el("div", undefined, title), el("div", "sub", `Holes ${sizes.map((d) => `Ø${+d.toFixed(2)}`).join(", ")} · no standard fastener fits`));
  node.append(el("div", "qty"), what);
  return node;
}

function unpin() {
  pinned?.row.classList.remove("pinned");
  pinned = undefined;
  viewer.highlight(null);
}

function show(r: Report) {
  pinned = undefined;
  rowsOf = new Map();
  ghostRows = new Map();
  markerRows = new Map();
  lineRows = new WeakSet();
  connectionRows = new Map();
  choiceSelects = new Map();
  openers.clear();
  hotRows = [];
  ghostNames = new Map(r.bom.flatMap((line) => line.hardware.map((piece) => [ghostKey(piece), `${line.description} (proposed)`] as const)));
  $("welcome").hidden = true;
  $("panel").hidden = false;
  $("file").textContent = fileName;
  $("file").title = fileName;
  noteTip.hidden = true;
  // What needs looking at, and nothing else: the findings themselves sit in
  // the fastener list, under the rows they are about, and notes are only a
  // row's tooltip.
  const count = (severity: Severity) => r.issues.filter((i) => i.severity === severity).length;
  const problems = (["error", "warning"] as const)
    .filter((severity) => count(severity) > 0)
    .map((severity) => plural(count(severity), SEVERITY_NOUN[severity]));
  $("summary").textContent = problems.length > 0 ? `${problems.join(" · ")} to look at` : "No problems found";
  $("summary").classList.toggle("warning", problems.length > 0);

  const bom = $("bom");
  bom.replaceChildren();
  const total = r.bom.reduce((sum, line) => sum + line.qty, 0);
  for (const button of [$("group-joint"), $("group-kind")]) {
    button.setAttribute("aria-checked", String(button.id === `group-${bomGrouping}`));
  }
  if (r.joints.length === 0 && r.bom.length === 0) {
    $("bom-count").textContent = "";
    bom.append(el("div", "empty", "No mating holes or fasteners were found in this file."));
  } else if (bomGrouping === "kind") {
    showByKind(r, bom);
    $("bom-count").textContent = `${total} pieces · ${plural(r.bom.length, "line")}`;
  } else {
    showByJoint(r, bom);
    countConfirmed();
  }
  // Something to step through: rows whose tag opens problems or warnings.
  $("finding-nav").hidden = bom.querySelector(".tag.toggle") === null;
  jumpOpened = undefined;

  // Assemblies, bodies and wire to buy on one tab, the designer's own parts on the other.
  showParts(r, r.parts.filter((part) => part.buy), "buy", "Nothing in this file is marked to buy. Tick an assembly under Assemblies to buy, or press Buy on a part under Make, to list it here.");
  showParts(r, r.parts.filter((part) => !part.buy), "make", "Every part in this file is marked to buy.");
}

/**
 * The button on a part's row that moves it between Make and Buy. Buying
 * makes each body of the line a boundary to buy of its own, as a body
 * guessed to buy by its name is. Making takes back the boundaries that own
 * the line: one the name guessed is overridden off, any other loses its
 * override, as if it had never been set. Wire, and a solid to buy only with
 * its assembly, get none.
 */
function buyButton(r: Report, part: PartLine): HTMLElement | null {
  if (part.wire !== null) return null;
  const overrides = { ...options.buy_overrides };
  if (part.buy) {
    const owners = buyOwners(r);
    const boundaries = new Set(part.instances.flatMap((id) => owners.get(id) ?? []));
    if (boundaries.size === 0) return null;
    for (const a of boundaries) {
      if (a.inferred) overrides[a.key] = false;
      else delete overrides[a.key];
    }
  } else {
    const keys = part.instances.flatMap((id) => r.instances[id]?.key ?? []);
    if (keys.length === 0) return null;
    for (const key of keys) overrides[key] = true;
  }
  const button = el("button", "buy", part.buy ? "Make" : "Buy");
  button.type = "button";
  button.title = part.buy ? "Make it: list it under Make again" : "Buy it: list it under Buy, and leave what is inside it unchecked";
  // Like confirming, it is not a question about the model: it should not pin the row.
  button.addEventListener("click", (event) => {
    event.stopPropagation();
    void rescope({ ...options, buy_overrides: overrides }, "");
  });
  button.addEventListener("keydown", (event) => event.stopPropagation());
  return button;
}

/** Lists `parts` under the tab `id`, a row each, and counts them in its heading. */
function showParts(r: Report, parts: PartLine[], id: "buy" | "make", empty: string) {
  const list = $(id);
  list.replaceChildren();
  if (parts.length === 0) list.append(el("div", "empty", empty));
  for (const part of parts) {
    const node = row({ instances: part.instances, hardware: [], markers: [], connected: [] });
    const what = el("div", "what");
    const size = part.wire !== null ? `Ø${+part.wire.toFixed(2)} mm` : `${part.size.map((v) => +v.toFixed(1)).join(" × ")} mm`;
    what.append(el("div", undefined, part.name), el("div", "sub", size));
    node.append(el("div", "qty", String(part.qty)), what);
    const buy = buyButton(r, part);
    if (buy) node.append(buy);
    list.append(node);
  }
  $(`${id}-count`).textContent = parts.length ? plural(parts.length, "distinct part") : "";
}

// ------------------------------------------------------------- fasteners --

/** How the Fasteners list is grouped: by the parts it joins, or by type to order. */
type Grouping = "joint" | "kind";
let bomGrouping: Grouping = (() => {
  try {
    return localStorage.getItem("producer.bomGrouping") === "kind" ? "kind" : "joint";
  } catch {
    return "joint";
  }
})();
for (const [id, grouping] of [["group-joint", "joint"], ["group-kind", "kind"]] as const) {
  $(id).addEventListener("click", () => {
    if (bomGrouping === grouping) return;
    bomGrouping = grouping;
    try {
      localStorage.setItem("producer.bomGrouping", grouping);
    } catch {
      // Only a convenience: the default is fine.
    }
    if (!report) return;
    // Every row is rebuilt, the pinned one with them.
    unpin();
    show(report);
  });
}

/** Put on `node` what was found about `joints`: its notes (`addNotes`) and its problems and warnings (`addWarnings`). */
function addFitTag(r: Report, node: HTMLElement, joints: Iterable<number>) {
  const scope = new Set(joints);
  addNotes(r, node, scope);
  // The report lists issues worst first.
  const about = r.issues.filter((i) => i.joints.some((j) => scope.has(j)));
  addWarnings(r, node, about.map((issue) => ({ issue, here: issue.joints.filter((j) => scope.has(j)) })));
}

/** Notes about `joints` -- what the analysis assumed or chose there, nothing wrong -- as a mark on `node` whose tooltip says them. */
function addNotes(r: Report, node: HTMLElement, joints: Set<number>) {
  const notes = r.issues.filter((i) => i.severity === "info" && i.joints.some((j) => joints.has(j))).map((i) => i.message);
  if (notes.length > 0) node.append(noteMark(notes));
}

/** A finding as a row says it: the issue, and `here`, those of its joints the row is for. */
interface Said {
  issue: Issue;
  here: number[];
}

/**
 * The problems and warnings among `said`, worst first, as a tag on `node`
 * naming the worst kind and how many there are of it, "2 problems" else "1
 * warning". A click on it opens them right under `node`, each lighting up
 * only its own joints there. Nothing wrong, no tag: a row says nothing it
 * need not.
 */
function addWarnings(r: Report, node: HTMLElement, said: Said[]) {
  const findings = said.filter(({ issue }) => issue.severity === "error" || issue.severity === "warning");
  const worst = findings[0]?.issue.severity;
  if (worst !== "error" && worst !== "warning") return;
  const tag = el("div", `tag ${worst}`, plural(findings.filter(({ issue }) => issue.severity === worst).length, SEVERITY_NOUN[worst]));
  // Before a heading's confirm button, which stays last.
  node.insertBefore(tag, node.querySelector(":scope > .confirm"));
  tag.classList.add("toggle");
  tag.tabIndex = 0;
  tag.setAttribute("role", "button");
  tag.setAttribute("aria-expanded", "false");
  tag.title = "Show the findings";
  // Built on first open and kept, so its rows are registered with `row` once.
  let list: HTMLElement | undefined;
  const toggle = (event: Event) => {
    // The tag sits in a row: opening it should not also pin that row.
    event.stopPropagation();
    if (!list) {
      list = el("div", "findings");
      for (const { issue, here } of findings) {
        const fasteners = here.flatMap((j) => r.joints[j]?.fasteners ?? []);
        const item = row({
          instances: fasteners,
          ...drawn(r, here),
          connected: joinedBy(r, here, fasteners),
        });
        item.append(el("div", `dot ${issue.severity}`), el("div", "what", issue.message));
        if (here.length > 1) item.append(el("div", "tag", `${here.length} places`));
        list.append(item);
      }
      node.after(list);
    } else {
      list.hidden = !list.hidden;
      if (list.hidden && pinned && list.contains(pinned.row)) unpin();
    }
    tag.setAttribute("aria-expanded", String(!list.hidden));
  };
  tag.addEventListener("click", toggle);
  tag.addEventListener("keydown", (event) => {
    if (event.key === "Enter" || event.key === " ") {
      event.preventDefault();
      toggle(event);
    }
  });
}

/**
 * A small mark that shows `notes` in a tooltip while it is hovered or
 * focused. The tooltip lives outside the scrolling panel, so it is never
 * clipped by it.
 */
function noteMark(notes: string[]): HTMLElement {
  const mark = el("span", "note", "i");
  mark.tabIndex = 0;
  mark.setAttribute("role", "button");
  mark.setAttribute("aria-label", `${plural(notes.length, "note")}: ${notes.join(" ")}`);
  const show = () => {
    noteTip.replaceChildren(...notes.map((note) => el("p", undefined, note)));
    noteTip.hidden = false;
    const at = mark.getBoundingClientRect();
    const size = noteTip.getBoundingClientRect();
    const below = at.bottom + 6;
    const top = below + size.height > window.innerHeight - 8 ? at.top - size.height - 6 : below;
    noteTip.style.left = `${Math.max(8, Math.min(at.left - 12, window.innerWidth - size.width - 8))}px`;
    noteTip.style.top = `${Math.max(8, top)}px`;
  };
  const hide = () => {
    noteTip.hidden = true;
  };
  mark.addEventListener("mouseenter", show);
  mark.addEventListener("mouseleave", hide);
  mark.addEventListener("focus", show);
  mark.addEventListener("blur", hide);
  // Reading a note is not a question about the model: it should not pin the row.
  mark.addEventListener("click", (event) => {
    event.stopPropagation();
    if (noteTip.hidden) show();
    else hide();
  });
  mark.addEventListener("keydown", (event) => {
    event.stopPropagation();
    if (event.key === "Escape") hide();
  });
  return mark;
}
// A tooltip fixed in the window would stay behind as the list moves under it.
$("scroll").addEventListener("scroll", () => (noteTip.hidden = true), { passive: true });

/** A BOM line's row: `qty` of `line`, lighting up `target`. */
function bomRow(line: BomLine, qty: number, target: Target, className?: string): HTMLElement {
  const node = row(target);
  lineRows.add(node);
  if (className) node.classList.add(className);
  const what = el("div", "what");
  what.append(el("div", undefined, line.description));
  const details = [line.standard, ...line.names.filter((name) => name !== line.description)].filter(Boolean);
  if (details.length > 0) what.append(el("div", "sub", details.join(" · ")));
  node.append(el("div", "qty", String(qty)), what);
  const note = SOURCE_NOTE[line.source];
  if (note) node.append(el("div", `tag ${line.source}`, note));
  return node;
}

/** The order-by list: one row per BOM line, under a heading per kind. */
function showByKind(r: Report, bom: HTMLElement) {
  let lastKind: Kind | undefined;
  for (const line of r.bom) {
    if (line.kind !== lastKind) {
      bom.append(el("div", "kind", KIND_LABEL[line.kind]));
      lastKind = line.kind;
    }
    const node = bomRow(line, line.qty, { instances: line.instances, hardware: line.hardware, markers: [], connected: joinedBy(r, line.joints, line.instances) });
    bom.append(node);
    addFitTag(r, node, line.joints);
  }
  // Holes nothing fits still join parts, and their findings belong somewhere.
  const bare = bareJoints(r);
  if (bare.length > 0) bom.append(el("div", "kind", "No hardware"));
  for (const joint of bare) {
    const node = bareRow(r, [joint], partsLabel(r, joinedBy(r, [joint], [])));
    bom.append(node);
    addFitTag(r, node, [joint]);
  }
}

/** A BOM line's pieces under one connection of the check-by list. */
interface Item {
  line: BomLine;
  instances: number[];
  hardware: Ghost[];
  joints: Set<number>;
  qty: number;
}

/**
 * The check-by list: one group per set of parts that joints hold together
 * (four screws fixing a bracket to a plate are one group), and under it the
 * hardware those joints use. Groups follow the assembly tree, so reading down
 * the list walks the robot: each sits under the deepest assembly holding all
 * of its parts, an assembly comes before its subassemblies, and inside one the
 * groups keep the file's order of their parts. Returns how many groups there are.
 */
function showByJoint(r: Report, bom: HTMLElement): number {
  const owners = buyOwners(r);
  const jointOf = new Map<number, number>();
  for (const j of r.joints) for (const f of j.fasteners) jointOf.set(f, j.id);

  interface Group {
    /** `Place.key`: what the joints hold together. */
    key: string;
    label: string;
    /** The parts with holes in its joints. */
    parts: Set<number>;
    /** The copies of the connection it stands for, by `Place.copy`. */
    copies: Set<string>;
    joints: Set<number>;
    items: Map<BomLine, Item>;
  }
  const groups = new Map<string, Group>();
  // The group a joint goes in -- fasteners in no joint have one of their own.
  const groupOf = (joint: number | undefined): Group => {
    const place = joint === undefined ? { key: "", copy: "", label: "Not in any hole" } : placeOf(r, owners, joint);
    let group = groups.get(place.key);
    if (!group) groups.set(place.key, (group = { key: place.key, label: place.label, parts: new Set(), copies: new Set(), joints: new Set(), items: new Map() }));
    if (joint !== undefined) {
      group.joints.add(joint);
      group.copies.add(place.copy);
      for (const hole of r.joints[joint]?.holes ?? []) group.parts.add(hole.instance);
    }
    return group;
  };
  const add = (line: BomLine, joint: number | undefined, instance: number | null, ghost: Ghost | null) => {
    const group = groupOf(joint);
    let item = group.items.get(line);
    if (!item) group.items.set(line, (item = { line, instances: [], hardware: [], joints: new Set(), qty: 0 }));
    item.qty += 1;
    if (instance !== null) item.instances.push(instance);
    if (ghost !== null) item.hardware.push(ghost);
    if (joint !== undefined) item.joints.add(joint);
  };
  for (const line of r.bom) {
    // Modelled hardware is placed instances; proposed hardware is one per joint it fills.
    for (const instance of line.instances) add(line, jointOf.get(instance), instance, null);
    if (line.source === "proposed") line.joints.forEach((joint, i) => add(line, joint, null, line.hardware[i] ?? null));
  }
  // Holes nothing fits still join parts: a group of their own, or a place in
  // the group of the hardware between the same parts.
  const bare = new Set(bareJoints(r));
  for (const joint of bare) groupOf(joint);

  // Instances are numbered depth-first through the assembly tree, so an
  // instance's id is its place in a walk of the robot.
  const pathOf = (id: number) => r.instances[id]?.path ?? [];
  const common = (paths: string[][]) =>
    paths.reduce((acc, p) => {
      let n = 0;
      while (n < acc.length && n < p.length && acc[n] === p[n]) n++;
      return acc.slice(0, n);
    });
  const SEP = "\u0000";
  // Where each assembly path is first met in that walk: a parent before its children.
  const firstUnder = new Map<string, number>();
  for (const inst of r.instances) {
    for (let n = 1; n <= inst.path.length; n++) {
      const key = inst.path.slice(0, n).join(SEP);
      if (!firstUnder.has(key)) firstUnder.set(key, inst.id);
    }
  }
  // Tree order of two assembly paths: where they part, the branch met first
  // in the walk goes first; an assembly goes before everything inside it.
  const treeOrder = (a: string[], b: string[]) => {
    for (let n = 0; n < Math.min(a.length, b.length); n++) {
      if (a[n] === b[n]) continue;
      return (firstUnder.get(a.slice(0, n + 1).join(SEP)) ?? Infinity) - (firstUnder.get(b.slice(0, n + 1).join(SEP)) ?? Infinity);
    }
    return a.length - b.length;
  };
  const sorted = [...groups.values()]
    .map((g) => {
      const items = [...g.items.values()];
      const parts = [...g.parts].sort((a, b) => a - b);
      // Fasteners in no hole have no parts: place them by their own position.
      const members = parts.length > 0 ? parts : items.flatMap((i) => i.instances);
      return {
        ...g,
        parts,
        // The same parts joined the same way in several places: one group, counted.
        label: g.copies.size > 1 ? `${g.copies.size}× ${g.label}` : g.label,
        home: members.length > 0 ? common(members.map(pathOf)) : [],
        first: members.length > 0 ? Math.min(...members) : Infinity,
      };
    })
    .sort(
      (a, b) =>
        // Fasteners in no hole go last; the rest walk the tree.
        (a.parts.length === 0 ? 1 : 0) - (b.parts.length === 0 ? 1 : 0) ||
        treeOrder(a.home, b.home) ||
        a.first - b.first ||
        a.label.localeCompare(b.label),
    );

  // Once the list spans more than one assembly, it is drawn as their tree: an
  // assembly's heading, then a body that folds away holding its own groups and
  // then its subassemblies. Its own groups come first in `sorted`, so an
  // assembly with any exists before its subassemblies look for their parent.
  const nested = new Set(sorted.filter((g) => g.parts.length > 0).map((g) => g.home.join(SEP))).size > 1;
  const sections = new Map<string, Section>();
  const roots: Section[] = [];
  const sectionOf = (path: string[]): Section => {
    const key = path.join(SEP);
    let section = sections.get(key);
    if (section) return section;
    let parent: Section | undefined;
    for (let n = path.length - 1; n > 0 && !parent; n--) parent = sections.get(path.slice(0, n).join(SEP));
    section = { key, path, parent, children: [], body: el("div", "assembly-body"), joints: [], groups: 0 };
    (parent?.children ?? roots).push(section);
    sections.set(key, section);
    return section;
  };
  for (const g of sorted) {
    let into = bom;
    if (nested && g.parts.length > 0) {
      const section = sectionOf(g.home);
      for (let s: Section | undefined = section; s; s = s.parent) {
        s.joints.push(...g.joints);
        s.groups += 1;
      }
      into = section.body;
    }
    // By id, not as met: they were met walking the BOM, whose lines change
    // with what is picked, and the choosers under the heading follow this
    // order -- picking one must not move it.
    const joints = [...g.joints].sort((a, b) => a - b);
    const items = [...g.items.values()];
    const fasteners = items.flatMap((i) => i.instances);
    const head = row({
      instances: fasteners,
      ...drawn(r, joints),
      connected: g.parts.length > 0 ? g.parts : joinedBy(r, joints, fasteners),
    });
    head.classList.add("group");
    const sizes = [...new Set(joints.map((j) => r.joints[j]?.size).filter((s): s is string => !!s))];
    // Joints the parts turn about: "pivot" when that is all of them, else how many.
    const pivots = joints.filter((j) => r.joints[j]?.motion === "pivot").length;
    const motion = pivots === 0 ? [] : pivots === joints.length ? [pivots > 1 ? "pivots" : "pivot"] : [plural(pivots, "pivot")];
    const what = el("div", "what");
    what.title = g.label;
    what.append(el("div", undefined, g.label), el("div", "sub", [plural(joints.length, "joint"), ...sizes, ...motion].join(" · ")));
    head.append(el("div", dotClass(r, joints)), what);
    into.append(head);
    // Notes are the connection's; each warning goes on the row it is about (`placeWarnings`).
    addNotes(r, head, new Set(joints));
    // A choice stands in for the proposed lines its pick brings, and a fix
    // for the modelled screw it is for.
    const { choices, rest } = g.parts.length > 0 ? choosers(r, joints, items) : { choices: [], rest: items };
    if (g.parts.length > 0) {
      connectionRows.set(g.key, head);
      head.append(confirmButton(head, g.key));
    }
    const rows: Spot[] = [];
    for (const item of rest) {
      const node = bomRow(item.line, item.qty, {
        instances: item.instances,
        hardware: item.hardware,
        markers: [],
        connected: g.parts.length > 0 ? g.parts : joinedBy(r, [...item.joints], item.instances),
      }, "item");
      into.append(node);
      rows.push({ node, joints: item.joints, fasteners: new Set(item.instances), line: true });
    }
    // What is modelled first -- the lines, then the screws offered fixes, each
    // the row of its own screw -- and after it what empty joints are given.
    for (const choice of [...choices.filter((c) => c.fix), ...choices.filter((c) => !c.fix)]) {
      const node = chooserRow(r, choice, g.key);
      into.append(node);
      rows.push({ node, joints: new Set(choice.joints), fasteners: new Set(choice.instances), line: false });
    }
    const empty = joints.filter((j) => bare.has(j));
    if (empty.length > 0) {
      const node = bareRow(r, empty, empty.length > 1 ? `${empty.length} joints without hardware` : "No hardware", "item");
      into.append(node);
      rows.push({ node, joints: new Set(empty), fasteners: new Set(), line: false });
    }
    placeWarnings(r, head, rows, joints);
  }
  if (roots.length > 0) {
    // A heading names its assembly from where its parent's leaves off; the top
    // ones from where they part, as the robot's own name says nothing.
    const top = common(roots.map((s) => s.path)).length;
    const nameOf = (path: string[], from: number) =>
      path
        .slice(Math.min(from, path.length - 1))
        .map((segment, n) => {
          // `Arm <1>` is CAD's count of copies: worth keeping only when there is a `<2>`.
          const at = Math.min(from, path.length - 1) + n;
          const plain = segment.replace(/ <1>$/, "");
          const twin = [...path.slice(0, at), `${plain} <2>`].join(SEP);
          return plain !== segment && !firstUnder.has(twin) ? plain : segment;
        })
        .join(" › ");
    const isOpen = (s: Section) => unfolded.get(s.key) ?? (roots.length === 1 && s === roots[0]);
    const build = (s: Section, depth: number): HTMLElement => {
      const node = el("div", "assembly");
      node.style.setProperty("--depth", String(depth));
      const label = nameOf(s.path, s.parent ? s.parent.path.length : top);
      const head = sectionRow(r, s, label, () => {
        unfolded.set(s.key, !isOpen(s));
        fold(s);
      });
      for (const child of s.children) s.body.append(build(child, depth + 1));
      node.append(head, s.body);
      const fold = (section: Section) => {
        const open = isOpen(section);
        section.body.hidden = !open;
        head.querySelector(".fold")?.setAttribute("aria-expanded", String(open));
        if (!open && pinned && section.body.contains(pinned.row)) unpin();
      };
      openers.set(s.body, () => {
        unfolded.set(s.key, true);
        fold(s);
      });
      fold(s);
      return node;
    };
    // Fasteners in no hole were appended straight to `bom`: the tree goes before them.
    bom.prepend(...roots.map((s) => build(s, 0)));
  }
  return groups.size;
}

/** The Fasteners heading's count: the pieces, and how many connections are confirmed. */
function countConfirmed() {
  if (!report) return;
  const total = report.bom.reduce((sum, line) => sum + line.qty, 0);
  const connections = [...connectionRows.keys()];
  const done = connections.filter((c) => confirmed.has(c)).length;
  $("bom-count").textContent = `${total} pieces · ${done} of ${plural(connections.length, "connection")} confirmed`;
}

/**
 * A toggle on a connection's heading, `group` being its `placeOf` key: the
 * user has looked at it and is happy with it.
 */
function confirmButton(head: HTMLElement, group: string): HTMLElement {
  const button = el("button", "confirm");
  button.type = "button";
  button.setAttribute("aria-label", "Confirmed");
  const sync = () => {
    const on = confirmed.has(group);
    button.setAttribute("aria-pressed", String(on));
    button.title = on ? "Confirmed. Click to take it back" : "Confirm this connection: its hardware is right";
    head.classList.toggle("confirmed", on);
    for (const select of choiceSelects.get(group) ?? []) showPick(select, group);
  };
  sync();
  // Confirming is not a question about the model: it should not pin the row.
  button.addEventListener("click", (event) => {
    event.stopPropagation();
    // Taking it back opens every choice under it again.
    if (confirmed.delete(group)) picked.delete(group);
    else confirmed.add(group);
    sync();
    countConfirmed();
  });
  button.addEventListener("keydown", (event) => event.stopPropagation());
  return button;
}

/** A row under a connection's heading, as `placeWarnings` sees it. */
interface Spot {
  node: HTMLElement;
  /** The joints its hardware is in. */
  joints: Set<number>;
  /** The modelled fasteners it lists. */
  fasteners: Set<number>;
  /** A BOM line's row, not a choice's or an empty joint's. */
  line: boolean;
}

/**
 * Tag the rows under a connection's heading `head`, whose joints are
 * `joints`, with the problems and warnings about them. A finding goes, at
 * each of its joints, on the row listing the fastener it names there -- a
 * screw's fix, where it has one, before a line -- failing that, on the
 * joint's own row -- its choice, or its empty joints' -- before the first line
 * with hardware there. One no row is for stays on `head`.
 */
function placeWarnings(r: Report, head: HTMLElement, rows: Spot[], joints: number[]) {
  const scope = new Set(joints);
  const said = new Map<HTMLElement, Said[]>();
  // The report lists issues worst first, and each row keeps their order.
  for (const issue of r.issues) {
    if (issue.severity !== "error" && issue.severity !== "warning") continue;
    const named = new Set(issue.instances);
    for (const joint of issue.joints) {
      if (!scope.has(joint)) continue;
      const at = rows.filter((row) => row.joints.has(joint));
      const names = (row: Spot) => [...row.fasteners].some((f) => named.has(f));
      const spot = at.find((row) => !row.line && names(row)) ?? at.find(names) ?? at.find((row) => !row.line) ?? at[0];
      const node = spot?.node ?? head;
      const list = said.get(node) ?? [];
      const last = list.at(-1);
      if (last?.issue === issue) last.here.push(joint);
      else list.push({ issue, here: [joint] });
      said.set(node, list);
    }
  }
  for (const [node, list] of said) addWarnings(r, node, list);
}

/** A choice of hardware under a connection: one select, for the joints offering the same alternatives. */
interface Choice {
  /** Its alternatives, joined by newlines: the select's `data-kind`. */
  key: string;
  alternatives: string[];
  choice: string | null;
  /** A modelled screw's fixes, not an empty joint's alternatives. */
  fix: boolean;
  joints: number[];
  /** The modelled screws a fix is for. */
  instances: number[];
  /** What its pick brings: an empty joint's proposed hardware, or a fix's. */
  hardware: Ghost[];
  /** The BOM lines it stands for, with how many of each: what its pick brings, and the modelled screws a fix is for. */
  lines: Map<BomLine, number>;
}

/**
 * The hardware that can be chosen for a connection, given its `joints` and
 * the BOM lines under it: for its empty joints, the alternatives proposed;
 * for modelled screws with warnings, replacements that fix them. One choice
 * per kind -- things offering the same alternatives -- since a tapped hole
 * and a through hole between the same parts have nothing in common to
 * choose. Each takes from `items` the proposed pieces its pick brings, and a
 * fix the modelled screws it is for, which its row names; `rest` is what is
 * left to list on its own.
 */
function choosers(r: Report, joints: number[], items: Item[]): { choices: Choice[]; rest: Item[] } {
  const kinds = new Map<string, Choice>();
  const add = (alternatives: string[], choice: string | null, fix: boolean, joint: number, instance?: number): Choice | undefined => {
    if (alternatives.length < 2) return undefined;
    const key = alternatives.join("\n");
    const kind: Choice = kinds.get(key) ?? { key, alternatives, choice, fix, joints: [], instances: [], hardware: [], lines: new Map() };
    kind.joints.push(joint);
    if (instance !== undefined) kind.instances.push(instance);
    kinds.set(key, kind);
    return kind;
  };
  // Which choice brings each proposed piece, by `ghostKey`, and which fix is
  // for each modelled screw.
  const bringer = new Map<string, Choice>();
  const fixer = new Map<number, Choice>();
  for (const id of joints) {
    const joint = r.joints[id];
    if (!joint) continue;
    // An empty joint's proposed hardware is all its pick's.
    const empty = add(joint.alternatives, joint.choice, false, id);
    if (empty) for (const piece of joint.hardware) bringer.set(ghostKey(piece), empty);
    for (const fix of joint.fixes) {
      const kind = add(fix.alternatives, fix.choice, true, id, fix.instance);
      if (!kind) continue;
      fixer.set(fix.instance, kind);
      for (const piece of fix.hardware) bringer.set(ghostKey(piece), kind);
    }
  }
  const rest: Item[] = [];
  for (const item of items) {
    const instances = item.instances.filter((id) => {
      const kind = fixer.get(id);
      if (!kind) return true;
      kind.lines.set(item.line, (kind.lines.get(item.line) ?? 0) + 1);
      return false;
    });
    const hardware = item.hardware.filter((piece) => {
      const kind = bringer.get(ghostKey(piece));
      if (!kind) return true;
      kind.hardware.push(piece);
      kind.lines.set(item.line, (kind.lines.get(item.line) ?? 0) + 1);
      return false;
    });
    const taken = item.instances.length - instances.length + item.hardware.length - hardware.length;
    if (taken === 0) rest.push(item);
    else if (item.qty > taken) rest.push({ ...item, instances, hardware, qty: item.qty - taken });
  }
  return { choices: [...kinds.values()], rest };
}

/**
 * A choice's row under the heading `group` (`placeOf` key): its select, and
 * under it the lines it stands in for and lights up -- what its pick brings
 * and, for a fix, the modelled screw it is for, whose row this is. A pick
 * goes to every connection the heading stands for: copies of it are filled
 * alike.
 */
function chooserRow(r: Report, c: Choice, group: string): HTMLElement {
  const node = row({
    instances: c.instances.filter((i) => !r.instances[i]?.replaced),
    hardware: c.hardware,
    markers: drawn(r, c.joints).markers,
    connected: joinedBy(r, c.joints, c.instances),
  });
  // Where a proposed piece clicked in the model is found, as a BOM line is.
  lineRows.add(node);
  node.classList.add("item");
  const label = el("label", "choice");
  const select = el("select");
  const pick = c.choice ?? c.alternatives[0];
  // What shows while the pick is not decided (`showPick`): not in the list.
  const standIn = el("option");
  standIn.value = "";
  standIn.hidden = true;
  standIn.disabled = true;
  select.append(standIn);
  for (const [n, alternative] of c.alternatives.entries()) {
    // A fix's first is the modelled hardware, which needs no recommending.
    const option = el("option", undefined, n === 0 && !c.fix ? `${alternative} (suggested)` : alternative);
    option.value = alternative;
    select.append(option);
    if (alternative === pick) standIn.textContent = option.textContent;
  }
  select.dataset.kind = c.key;
  select.dataset.pick = pick;
  choiceSelects.set(group, [...(choiceSelects.get(group) ?? []), select]);
  showPick(select, group);
  const connections = [...new Set(c.joints.map((j) => r.joints[j]?.connection).filter((s): s is string => !!s))];
  select.addEventListener("change", () => void choose(group, connections, c.alternatives, select.value));
  // Opening the list should not toggle the pin: a pick pins the row (`choose`).
  label.addEventListener("click", (event) => event.stopPropagation());
  label.addEventListener("keydown", (event) => event.stopPropagation());
  label.append(select);
  const what = el("div", "what");
  what.append(label);
  if (c.lines.size > 0) what.append(el("div", "sub", [...c.lines].map(([line, n]) => `${n} ${line.description}`).join(" · ")));
  node.append(el("div", "qty"), what);
  // Proposed once its pick brings anything; a fix left as modelled, where its screw came from.
  const source = c.hardware.length > 0 ? "proposed" : [...c.lines.keys()][0]?.source;
  const note = source && SOURCE_NOTE[source];
  if (note) node.append(el("div", `tag ${source}`, note));
  return node;
}

/**
 * Show a chooser's pick, under the heading `group`, as decided or not. A
 * select fires `change` only when its value does, so picking the option
 * already showing -- the suggested one, from the start -- would tell the
 * page nothing, and confirm nothing. Until it is picked from or the
 * connection confirmed, then, a stand-in outside the list shows the pick,
 * and any pick from the list is a change; after, the pick itself is
 * selected, so the open list marks it.
 */
function showPick(select: HTMLSelectElement, group: string) {
  const decided = confirmed.has(group) || !!picked.get(group)?.has(select.dataset.kind ?? "");
  select.value = decided ? (select.dataset.pick ?? "") : "";
}

/**
 * Use `pick` for the joints of `connections` that offer `alternatives`,
 * keeping what was picked for their other kinds of joint, and take `group`,
 * the list's heading over them, as confirmed once every kind of joint under
 * it has been picked for: choosing is deciding. The chooser's row is then
 * pinned and framed, as a click on it would, so what the pick brings stands
 * lit in the model.
 */
async function choose(group: string, connections: string[], alternatives: string[], pick: string) {
  const choices = { ...options.choices };
  for (const connection of connections) {
    choices[connection] = [...(choices[connection] ?? []).filter((p) => !alternatives.includes(p)), pick];
  }
  const key = alternatives.join("\n");
  const kinds = picked.get(group) ?? new Set<string>();
  const had = kinds.has(key);
  kinds.add(key);
  picked.set(group, kinds);
  const was = confirmed.has(group);
  if ((choiceSelects.get(group) ?? []).every((s) => kinds.has(s.dataset.kind ?? ""))) confirmed.add(group);
  if (await reanalyze({ ...options, choices })) {
    // The list was rebuilt: pin the new select's row, falling back to the
    // heading, and give the select the focus the old one had.
    const select = choiceSelects.get(group)?.find((s) => s.dataset.kind === key);
    const node = select?.closest<HTMLElement>(".row") ?? connectionRows.get(group);
    const target = node && rowTargets.get(node);
    if (node && target) {
      pin(node, target);
      viewer.frame(target);
    }
    select?.focus();
  } else {
    if (!was) confirmed.delete(group);
    if (!had) kinds.delete(key);
  }
}

// Assembly headings stick just under the Fasteners heading, whose height
// depends on the panel's width.
{
  const heading = $("bom").closest("section")?.querySelector("h2");
  if (heading) {
    new ResizeObserver(() => $("bom").style.setProperty("--head-top", `${heading.getBoundingClientRect().height}px`)).observe(heading);
  }
}

/** An assembly in the check-by list's tree. */
interface Section {
  key: string;
  path: string[];
  /** The nearest enclosing assembly that has a heading. */
  parent: Section | undefined;
  children: Section[];
  /** Its groups, then its children's headings and bodies. */
  body: HTMLElement;
  /** The joints of its groups and its subassemblies'. */
  joints: number[];
  /** How many groups it and its subassemblies have. */
  groups: number;
}

/** Whether assembly `path` is `outer` or inside it. */
const isWithin = (path: string[], outer: string[]) => path.length >= outer.length && outer.every((p, n) => path[n] === p);

/**
 * The heading of an assembly in the check-by list, lighting up its parts: a
 * button folding it, a dot for the worst of its joints and its subassemblies'
 * -- so a folded heading still says how everything under it fared -- its
 * name, and how many connections are under it.
 */
function sectionRow(r: Report, s: Section, label: string, toggle: () => void): HTMLElement {
  const under = r.instances.filter((i) => !i.fastener && isWithin(i.path, s.path)).map((i) => i.id);
  const node = row({ instances: under, hardware: [], markers: [], connected: [] });
  node.classList.add("assembly-head");
  const fold = el("button", "fold");
  fold.type = "button";
  fold.title = "Fold or unfold this assembly";
  fold.setAttribute("aria-label", label);
  // Folding is not a question about the model: it should not pin the row.
  fold.addEventListener("click", (event) => {
    event.stopPropagation();
    toggle();
  });
  fold.addEventListener("keydown", (event) => event.stopPropagation());
  const what = el("div", "what", label);
  what.title = s.path.join(" › ");
  node.append(fold, el("div", dotClass(r, s.joints)), what, el("div", "count", plural(s.groups, "connection")));
  return node;
}

// All the proposed hardware, and a capsule at every joint with none, stands in
// the model unless switched off; a row pointing at some still draws it either way.
let showProposed = (() => {
  try {
    return localStorage.getItem("producer.showProposed") !== "false";
  } catch {
    return true;
  }
})();
function setShowProposed(visible: boolean) {
  showProposed = visible;
  $("show-proposed").setAttribute("aria-pressed", String(visible));
  viewer.showProposals(visible);
}
setShowProposed(showProposed);
$("show-proposed").addEventListener("click", () => {
  setShowProposed(!showProposed);
  try {
    localStorage.setItem("producer.showProposed", String(showProposed));
  } catch {
    // Only a convenience: the default is fine.
  }
});

$("fit").addEventListener("click", () => {
  unpin();
  viewer.frame(null);
});
window.addEventListener("keydown", (event) => {
  if (event.key === "Escape") unpin();
});

// ---------------------------------------------------- from model to panel --

// Hovering a part names it and marks the rows that mention it.
let pending: PointerEvent | undefined;
viewer.canvas.addEventListener("pointermove", (event) => {
  if (pending === undefined) requestAnimationFrame(hover);
  pending = event;
});
viewer.canvas.addEventListener("pointerleave", () => setHot(null, 0, 0));

// Clicking a fastener -- modelled or proposed -- or a joint with no hardware
// finds it in the list, and
// clicking empty space unpins. A press that moves is an orbit or a pan.
let pressed: { x: number; y: number } | undefined;
viewer.canvas.addEventListener("pointerdown", (event) => {
  pressed = event.button === 0 ? { x: event.clientX, y: event.clientY } : undefined;
});
viewer.canvas.addEventListener("pointerup", (event) => {
  const from = pressed;
  pressed = undefined;
  if (!from || !report || event.button !== 0) return;
  if (Math.hypot(event.clientX - from.x, event.clientY - from.y) > 4) return;
  const picked = viewer.pick(event.clientX, event.clientY);
  // Empty space lets go of whatever is pinned.
  if (picked) reveal(picked);
  else unpin();
});

function rowsFor(picked: Picked): HTMLElement[] {
  if (picked.kind === "instance") return rowsOf.get(picked.id) ?? [];
  if (picked.kind === "ghost") return ghostRows.get(picked.key) ?? [];
  const marker = report?.joints[picked.id]?.marker;
  return (marker && markerRows.get(markerKey(marker))) ?? [];
}

/**
 * Scroll the list to the BOM line of a fastener picked in the model -- or the
 * row of a joint with no hardware -- and pin it, opening the Fasteners tab and
 * any folded assembly it is in. The camera stays put: the user is already
 * looking at it. Any other part has no such row and is left alone.
 */
function reveal(picked: Picked) {
  const node = rowsFor(picked).find((r) => lineRows.has(r));
  const target = node && rowTargets.get(node);
  if (!node || !target) return;
  if ($("fasteners-panel").hidden) selectTab($("fasteners-tab"));
  for (let e = node.parentElement; e; e = e.parentElement) {
    if (e.hidden) openers.get(e)?.();
  }
  if (pinned?.row !== node) pin(node, target);
  node.scrollIntoView({ block: "center", behavior: "smooth" });
}

/**
 * Go to the next row of the fastener list with problems or warnings after
 * the pinned row -- or the one before it, `step` -1 -- going round at the
 * ends, from the top when nothing is pinned: open the Fasteners tab and any
 * folded assembly it is in, pin it and fly to it, and open its findings.
 */
function jumpToFinding(step: 1 | -1) {
  const tags = [...$("bom").querySelectorAll<HTMLElement>(".tag.toggle")];
  const rows = tags.map((tag) => tag.closest<HTMLElement>(".row"));
  if (tags.length === 0) return;
  const from = pinned?.row;
  let at = from ? rows.indexOf(from) : -1;
  if (at >= 0) at = (at + step + tags.length) % tags.length;
  else if (!from) at = step > 0 ? 0 : tags.length - 1;
  else {
    // A row with nothing wrong, or a finding under one: the nearest row past it.
    const after = rows.findIndex((row) => !!row && !!(from.compareDocumentPosition(row) & Node.DOCUMENT_POSITION_FOLLOWING));
    at = step > 0 ? Math.max(after, 0) : (after < 0 ? tags.length : after) - 1;
    if (at < 0) at = tags.length - 1;
  }
  const tag = tags[at];
  const node = rows[at];
  const target = node && rowTargets.get(node);
  if (!tag || !node || !target) return;
  if (jumpOpened && jumpOpened !== tag && jumpOpened.getAttribute("aria-expanded") === "true") jumpOpened.click();
  if ($("fasteners-panel").hidden) selectTab($("fasteners-tab"));
  for (let e = node.parentElement; e; e = e.parentElement) {
    if (e.hidden) openers.get(e)?.();
  }
  if (tag.getAttribute("aria-expanded") !== "true") {
    tag.click();
    jumpOpened = tag;
  }
  pin(node, target);
  viewer.frame(target);
  node.scrollIntoView({ block: "center", behavior: "smooth" });
}
$("finding-prev").addEventListener("click", () => jumpToFinding(-1));
$("finding-next").addEventListener("click", () => jumpToFinding(1));

function hover() {
  const event = pending;
  pending = undefined;
  // A held button is an orbit or a pan, not a question about what is there.
  if (!event || !report || event.buttons !== 0) return;
  setHot(viewer.pick(event.clientX, event.clientY), event.clientX, event.clientY);
}

function setHot(picked: Picked | null, clientX: number, clientY: number) {
  for (const node of hotRows) node.classList.remove("hot");
  hotRows = picked === null ? [] : rowsFor(picked);
  for (const node of hotRows) node.classList.add("hot");
  // A fastener or a bare joint can be clicked to find its row.
  viewer.canvas.style.cursor = hotRows.some((r) => lineRows.has(r)) ? "pointer" : "";
  const name = picked === null ? undefined : nameOf(picked);
  tip.hidden = name === undefined;
  if (name !== undefined) {
    const box = view.getBoundingClientRect();
    tip.textContent = name;
    tip.style.left = `${clientX - box.left}px`;
    tip.style.top = `${clientY - box.top}px`;
  }
}

/** What the tooltip calls something under the pointer. */
function nameOf(picked: Picked): string | undefined {
  if (!report) return undefined;
  if (picked.kind === "instance") return report.instances[picked.id]?.name;
  if (picked.kind === "ghost") return ghostNames.get(picked.key);
  return `No hardware: ${partsLabel(report, joinedBy(report, [picked.id], []))}`;
}

// ----------------------------------------------------------------- export --

$("csv").addEventListener("click", () => {
  if (!report) return;
  const quote = (value: string | number | null) => {
    const text = value === null ? "" : String(value);
    return /[",\n]/.test(text) ? `"${text.replaceAll('"', '""')}"` : text;
  };
  const rows: (string | number | null)[][] = [["Qty", "Description", "Kind", "Size", "Length (mm)", "Standard", "Source", "CAD names", "Fit status", "Fit findings"]];
  for (const group of buyingLines(report.bom)) {
    const joints = new Set(group.flatMap((l) => l.joints));
    const findings = report.issues.filter((i) => i.joints.some((j) => joints.has(j)));
    const status = report.joints.filter((j) => joints.has(j.id)).map((j) => j.status);
    // As the page has it: only problems and warnings are a status; notes are findings all the same.
    const fit = status.includes("error") ? "error" : status.includes("warning") ? "warning" : "";
    const line = group[0];
    const qty = group.reduce((sum, l) => sum + l.qty, 0);
    const standard = group.find((l) => l.standard !== null)?.standard ?? null;
    const sources = [...new Set(group.map((l) => l.source))].join(" + ");
    const names = [...new Set(group.flatMap((l) => l.names))];
    rows.push([qty, line.description, line.kind, line.size, line.length, standard, sources, names.join("; "), fit, findings.map((i) => i.message).join("; ")]);
  }
  const csv = rows.map((cells) => cells.map(quote).join(",")).join("\n") + "\n";
  const link = el("a");
  link.href = URL.createObjectURL(new Blob([csv], { type: "text/csv" }));
  link.download = `${fileName.replace(/\.[^.]+$/, "")}-fasteners.csv`;
  link.click();
  URL.revokeObjectURL(link.href);
});

/**
 * The BOM as you buy it: lines that name the same item, one modelled and one
 * proposed (a fix keeps the modelled screw's style), are one order. Lines of
 * one description but different standards stay apart, and a line with no
 * standard then stays on its own: nothing says which of them it is.
 */
function buyingLines(bom: BomLine[]): BomLine[][] {
  const byDescription = new Map<string, BomLine[]>();
  for (const line of bom) {
    const key = `${line.kind}|${line.description}`;
    byDescription.set(key, [...(byDescription.get(key) ?? []), line]);
  }
  const groups: BomLine[][] = [];
  for (const lines of byDescription.values()) {
    const standards = new Set(lines.map((l) => l.standard).filter((s) => s !== null));
    if (standards.size <= 1) {
      groups.push(lines);
      continue;
    }
    const byStandard = new Map<string | null, BomLine[]>();
    for (const line of lines) byStandard.set(line.standard, [...(byStandard.get(line.standard) ?? []), line]);
    groups.push(...byStandard.values());
  }
  return groups;
}
