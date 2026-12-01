// What the wasm `analyze` returns, as JSON. Mirrors `Report` in
// ../../src/analyze.rs -- change the two together.

export type Vec3 = [number, number, number];
export type Severity = "ok" | "info" | "warning" | "error";
export type Kind = "screw" | "setscrew" | "nut" | "washer" | "standoff" | "spacer" | "insert";

/** A capsule to draw where there is no part to light up. */
export interface Marker {
  a: Vec3;
  b: Vec3;
  r: number;
}

/** A piece of proposed hardware, where it would go. */
export interface Ghost {
  kind: Kind;
  /** Nominal thread diameter. */
  d: number;
  /** Where it starts on the axis: under a screw's head, or a nut's or insert's face. */
  at: Vec3;
  /** Unit, from `at` the way the screw runs to its tip. */
  dir: Vec3;
  /** Along `dir`: a screw's length under the head, a nut's or insert's height. */
  length: number;
  /** Across: a screw head's diameter, a nut's width across flats, an insert's outside. */
  width: number;
  /** A screw head's height, behind `at`; 0 for anything else. */
  head: number;
  /** What sets it apart from the plain one of its kind, as its BOM line says it ("self-tapping", "lock", "shoulder", "male-female hex"...). The viewer draws each its own way. */
  style: string | null;
  /** A shoulder screw's shoulder, [diameter, length] from under the head; the thread (`d`) runs on to `length`. */
  shoulder: [number, number] | null;
  /** A standoff's male stud, running on past `length`; 0 for anything else. A standoff starts at its female end. */
  stud: number;
}

export interface Instance {
  id: number;
  name: string;
  product: string;
  path: string[];
  min: Vec3;
  max: Vec3;
  fastener: boolean;
  /** A fastener's style ("self-tapping", "lock", ...): lit in its own colour where that makes it a different thing to buy. */
  style: string | null;
  /** Which of the analysis's meshes draws it. */
  mesh: number;
  /** Where: a column-major 4x4, as THREE.Matrix4.fromArray takes it. */
  matrix: number[];
  /** Modelled hardware a chosen fix replaces: not to buy, and not drawn. */
  replaced: boolean;
  /** The key that marks this body to buy by itself in `Options.buy_overrides`; null for a solid on an assembly's own node, to buy only with it. */
  key: string | null;
}

export interface BomLine {
  kind: Kind;
  description: string;
  size: string | null;
  length: number | null;
  standard: string | null;
  qty: number;
  source: "name" | "shape" | "proposed";
  names: string[];
  instances: number[];
  /** Proposed hardware, one per joint in `joints`. */
  hardware: Ghost[];
  joints: number[];
}

export interface PartLine {
  name: string;
  qty: number;
  size: Vec3;
  instances: number[];
  /** To buy: an assembly as one line, every body of every copy in `instances`; or wire. These come first, and go on the Buy tab, the rest on Make. */
  buy: boolean;
  /** Wire of this diameter, every piece of it as one line (`qty` pieces); `size` is then zero. */
  wire: number | null;
}

export interface Hole {
  instance: number;
  /** For a nut trap, its width across flats. */
  diameter: number;
  depth: number;
  /** "clearance", "thread-sized (unverified)", ... or "nut trap": a hexagonal pocket, not a hole. */
  role: string;
}

/** Whether the parts a joint holds can turn about it. */
export type Motion = "fixed" | "pivot";

export interface Joint {
  id: number;
  size: string | null;
  status: Severity;
  motion: Motion;
  holes: Hole[];
  fasteners: number[];
  marker: Marker;
  /** The hardware proposed for it. */
  hardware: Ghost[];
  /** Its connection: the parts with holes in it, as sorted instance ids joined by commas. */
  connection: string;
  /** Ways to fill it that can be chosen between, likeliest first; empty unless it is an empty stack. */
  alternatives: string[];
  /** Which of `alternatives` is proposed. */
  choice: string | null;
  /** Modelled screws here with warnings, and replacements the same checks find better. */
  fixes: Fix[];
}

/** A modelled screw with warnings: "As modelled", then replacements; chosen per connection like `Joint.alternatives`. */
export interface Fix {
  instance: number;
  alternatives: string[];
  choice: string | null;
  /** What the chosen replacement brings, among the joint's `hardware`; nothing as modelled. */
  hardware: Ghost[];
}

/** One finding, said once however many joints raise it. */
export interface Issue {
  severity: Severity;
  message: string;
  joints: number[];
  instances: number[];
  markers: Marker[];
}

export interface Report {
  instances: Instance[];
  bom: BomLine[];
  parts: PartLine[];
  joints: Joint[];
  issues: Issue[];
  stats: {
    entities: number;
    parts: number;
    fasteners: number;
    holes: number;
    joints: number;
    open_holes: number;
    skipped_faces: number;
    excluded_internal_joints: number;
    excluded_internal_fasteners: number;
  };
  assemblies: Assembly[];
}

/** What the analysis can be asked to do differently. Mirrors `scope::Options`. */
export interface Options {
  include_buy_internals: boolean;
  buy_overrides: Record<string, boolean>;
  /** Alternatives picked per connection: a joint takes the first of them it offers. */
  choices: Record<string, string[]>;
}

export interface Assembly {
  key: string;
  path: string[];
  instances: number[];
  buy: boolean;
  inferred: boolean;
}

/** What a row of the panel points at in the model. */
export interface Target {
  instances: number[];
  /** Hardware to draw that the model does not have. */
  hardware: Ghost[];
  /** Capsules for empty joints nothing could be proposed for. */
  markers: Marker[];
  /** Parts the target's joints hold together, lit less strongly than the target itself. */
  connected: number[];
}
