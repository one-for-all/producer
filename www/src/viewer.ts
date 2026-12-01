// The 3D view: draws the assembly from the meshes the Rust side makes and
// lights up whatever the panel is pointing at.
//
// A robot is thousands of placed parts but far fewer distinct ones, so
// geometry is built once per distinct part and each placement is a mesh that
// shares it. Appearance is a few shared materials -- normal, lit, ghosted --
// swapped per placement, rather than a material each.

import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import type { Analysis } from "producer";
import type { Ghost, Instance, Marker, Target } from "./report";

const HIGHLIGHT = 0xff7a1a;
/** The parts a lit fastener holds together: there, but second to the fastener. */
const CONNECTED = 0x2f7bff;
/** A joint with no hardware: holes nothing standard fits, so nothing is modelled or proposed. */
const BARE = 0xe5484d;

/**
 * Two pieces of hardware on different BOM lines must not look alike. Kind,
 * size and length show in the shape; a style that makes it a different thing
 * to buy from the plain one, and could be missed at a glance, is a variant:
 * it gets its own colour, lit or proposed, and a proposed one its own shape
 * as well (see `ghost`). Styles that change only the shape -- a round
 * standoff against a hex one -- are drawn by `ghost` alone. A fifth variant
 * needs a fifth tint in `outlineShader`.
 */
type Variant = "plain" | "self-tapping" | "lock" | "shoulder";
const TINT: Record<Variant, number> = {
  plain: HIGHLIGHT,
  "self-tapping": 0x1fb85a,
  lock: 0xd63a9c,
  shoulder: 0xf2c418,
};

const VARIANTS = Object.keys(TINT) as Variant[];

/**
 * What each object is to the passes after the first (see `draw`). The camera
 * sees every layer in the first pass; the later ones pick: what can hide the
 * lit target, and the lit target. Lines never hide anything.
 */
const SOLID = 0;
const LIT = 1;
const LINES = 2;
const LIT_LINES = 3;
/** Capsules: drawn over everything already, and hide nothing. */
const MARKS = 4;

/** Outline width around a lit target, in CSS pixels. */
const OUTLINE = 2.5;

function variant(style: string | null): Variant {
  if (style?.includes("self-tapping")) return "self-tapping";
  if (style === "lock") return "lock";
  if (style === "shoulder") return "shoulder";
  return "plain";
}

/** The materials a variant is drawn in. */
interface Look {
  /** A placed part, lit. */
  lit: THREE.Material;
  /** Proposed hardware: solid, so it reads as a part, through the faded ones around it. */
  proposed: THREE.Material;
  proposedOutline: THREE.LineBasicMaterial;
  /** Proposed hardware the lit target is not about: faded like the parts around it. */
  faded: THREE.Material;
  /** A lit target where another part is in front of it: drawn through that part, faintly. */
  hidden: THREE.Material;
  /** The outline's mask (see `outlineLit`): all of a lit target, and the part of it nothing hides. */
  maskWhole: THREE.Material;
  maskSeen: THREE.Material;
}

function look(tint: number, index: number): Look {
  // The mask's red says which variant, so the outline takes its colour; green
  // is 0.5 where the target is and 1 where it is also in sight.
  const code = (index + 1) / 8;
  const mask = (green: number, seen: boolean) =>
    new THREE.MeshBasicMaterial({ color: new THREE.Color().setRGB(code, green, 0), side: THREE.DoubleSide, depthTest: seen, depthWrite: seen });
  return {
    hidden: new THREE.MeshBasicMaterial({ color: tint, side: THREE.DoubleSide, transparent: true, opacity: 0.45, depthFunc: THREE.GreaterDepth, depthWrite: false }),
    maskWhole: mask(0.5, false),
    maskSeen: mask(1, true),
    lit: new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.62, metalness: 0.08, side: THREE.DoubleSide, emissive: tint, emissiveIntensity: 0.55 }),
    proposed: new THREE.MeshStandardMaterial({ color: tint, roughness: 0.4, metalness: 0.3, emissive: tint, emissiveIntensity: 0.25, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 }),
    proposedOutline: new THREE.LineBasicMaterial({ color: new THREE.Color(tint).multiplyScalar(0.35) }),
    faded: new THREE.MeshStandardMaterial({ color: tint, side: THREE.DoubleSide, transparent: true, opacity: 0.1, depthWrite: false }),
  };
}

/**
 * What is under the pointer: a placed part, a piece of proposed hardware by
 * its `ghostKey`, or a joint with no hardware by its id.
 */
export type Picked = { kind: "instance"; id: number } | { kind: "ghost"; key: string } | { kind: "joint"; id: number };

/** A joint with no hardware in it, marked where it is. */
export interface BareJoint {
  joint: number;
  marker: Marker;
}

interface Part {
  mesh: THREE.Mesh;
  edges: THREE.LineSegments;
}

export class Viewer {
  private scene = new THREE.Scene();
  private camera = new THREE.PerspectiveCamera(35, 1, 0.1, 10000);
  private renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  private controls: OrbitControls;
  private model = new THREE.Group();
  private overlay = new THREE.Group();
  /** Every piece of proposed hardware and every joint without any, drawn all the time unless switched off. */
  private proposals = new THREE.Group();
  private proposalPieces: { key: string; object: THREE.Object3D; piece: Ghost }[] = [];
  private bareMarkers: { key: string; object: THREE.Mesh }[] = [];
  /** Joints with no hardware, by `markerKey`: a lit target's capsule for one is picked as that joint. */
  private bareJoints = new Map<string, number>();
  /** One per report instance, in the same order. */
  private parts: Part[] = [];
  private geometries: THREE.BufferGeometry[] = [];
  // Vertex colours carry each face's own colour; the material only decides
  // how a part is shown. DoubleSide because sheet bodies have no inside.
  private solid = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.62, metalness: 0.08, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
  // Translucent so the screw running through a connected part still shows.
  private joined = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.62, metalness: 0.08, side: THREE.DoubleSide, emissive: CONNECTED, emissiveIntensity: 0.3, transparent: true, opacity: 0.4, depthWrite: false });
  private ghost = new THREE.MeshStandardMaterial({ vertexColors: true, side: THREE.DoubleSide, transparent: true, opacity: 0.08, depthWrite: false });
  private outline = new THREE.LineBasicMaterial({ color: 0x14161a, transparent: true, opacity: 0.4 });
  private faintOutline = new THREE.LineBasicMaterial({ color: 0x14161a, transparent: true, opacity: 0.05, depthWrite: false });
  // Overlay materials are shared and live as long as the viewer; only the
  // overlay's geometry is thrown away between highlights.
  private looks = Object.fromEntries(VARIANTS.map((v, i) => [v, look(TINT[v], i)])) as Record<Variant, Look>;
  /** What is lit, and in which variant: drawn again, over the rest, after the first pass. */
  private lit: { mesh: THREE.Mesh; variant: Variant }[] = [];
  /** Everything that can hide the lit target, as depth alone. */
  private depthOnly = new THREE.MeshBasicMaterial({ colorWrite: false, side: THREE.DoubleSide });
  private mask = new THREE.WebGLRenderTarget(1, 1, { minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter });
  private outlineScene = new THREE.Scene();
  private outlineCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  private outlineMaterial = outlineShader(this.mask.texture);
  /** A capsule: drawn over everything, since the joint it marks may be buried. */
  private capsule = new THREE.MeshBasicMaterial({ color: HIGHLIGHT, transparent: true, opacity: 0.6, depthTest: false });
  /** A joint with no hardware, standing in the model: a pin through its holes, hidden where the parts cover it. */
  private bare = new THREE.MeshStandardMaterial({ color: BARE, roughness: 0.5, emissive: BARE, emissiveIntensity: 0.3, transparent: true, opacity: 0.8 });
  private bareFaded = new THREE.MeshStandardMaterial({ color: BARE, transparent: true, opacity: 0.1, depthWrite: false });
  private instanceOf = new Map<THREE.Object3D, number>();
  /** Modelled parts replaced by proposed ones: not drawn, and not picked. */
  private hidden = new Set<number>();
  private instances: Instance[] = [];
  private bounds = new THREE.Box3();
  private dirty = true;
  private raycaster = new THREE.Raycaster();

  constructor(private container: HTMLElement) {
    // CAD is Z-up. Set before the controls are made: they read it once.
    this.camera.up.set(0, 0, 1);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.12;
    this.controls.addEventListener("change", () => (this.dirty = true));

    // Lights are on every layer: the passes that redraw the lit target need them too.
    const sky = new THREE.HemisphereLight(0xffffff, 0x8a8f99, 0.9);
    sky.layers.enableAll();
    this.scene.add(sky);
    // The key light rides on the camera so no side of the model is ever unlit.
    const key = new THREE.DirectionalLight(0xffffff, 0.75);
    key.position.set(0.4, 0.7, 1);
    key.layers.enableAll();
    this.camera.add(key);
    this.scene.add(this.camera, this.model, this.proposals, this.overlay);
    // Several passes draw into one frame (see `draw`); it is cleared once, before them.
    this.renderer.autoClear = false;
    this.raycaster.layers.enableAll();
    const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), this.outlineMaterial);
    quad.frustumCulled = false;
    this.outlineScene.add(quad);

    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
    const tick = () => {
      requestAnimationFrame(tick);
      // Damping keeps moving the camera after the pointer lets go.
      this.controls.update();
      if (this.dirty) {
        this.dirty = false;
        this.draw();
      }
    };
    tick();
  }

  /**
   * One frame. The model as it is lit, then -- while something is lit -- that
   * target again, so it is never lost behind the parts in front of it: they
   * are all see-through then, and stacked up they bury a small screw. Where
   * a part is in front, the target shows through faintly; where none is, it
   * is drawn again over the see-through parts' wash; and an outline goes
   * round it, solid where it is in sight and faint where it is not.
   */
  private draw() {
    this.camera.layers.enableAll();
    this.renderer.clear();
    this.renderer.render(this.scene, this.camera);
    if (this.lit.length > 0) {
      this.showThrough();
      this.outlineLit();
      this.camera.layers.enableAll();
    }
  }

  /** Depth alone of everything that can hide the lit target, into whatever is being drawn to. */
  private depthOfTheRest() {
    this.renderer.clearDepth();
    this.camera.layers.set(SOLID);
    this.scene.overrideMaterial = this.depthOnly;
    this.renderer.render(this.scene, this.camera);
    this.scene.overrideMaterial = null;
  }

  /** Draw the lit target alone, each piece in the material its variant's look gives. */
  private drawLit(material: ((look: Look) => THREE.Material) | null, layers: number[]) {
    this.camera.layers.disableAll();
    for (const layer of layers) this.camera.layers.enable(layer);
    const own = this.lit.map(({ mesh }) => mesh.material);
    if (material) for (const { mesh, variant } of this.lit) mesh.material = material(this.looks[variant]);
    this.renderer.render(this.scene, this.camera);
    this.lit.forEach(({ mesh }, i) => (mesh.material = own[i]));
  }

  private showThrough() {
    this.depthOfTheRest();
    this.drawLit((look) => look.hidden, [LIT]);
    this.drawLit(null, [LIT, LIT_LINES]);
  }

  /**
   * Draw a mask of the lit target off screen, then a line round its edge
   * from it. A hand-made `OutlinePass`: that one wants the whole frame drawn
   * through an `EffectComposer`, for an outline in one colour.
   */
  private outlineLit() {
    const size = this.renderer.getDrawingBufferSize(new THREE.Vector2());
    if (this.mask.width !== size.x || this.mask.height !== size.y) this.mask.setSize(size.x, size.y);
    this.renderer.setRenderTarget(this.mask);
    this.renderer.clear();
    this.depthOfTheRest();
    this.drawLit((look) => look.maskWhole, [LIT]);
    this.drawLit((look) => look.maskSeen, [LIT]);
    this.renderer.setRenderTarget(null);
    const { uniforms } = this.outlineMaterial;
    uniforms.texel.value.set(1 / size.x, 1 / size.y);
    uniforms.width.value = OUTLINE * this.renderer.getPixelRatio();
    this.renderer.render(this.outlineScene, this.outlineCamera);
  }

  private resize() {
    const { clientWidth: w, clientHeight: h } = this.container;
    if (w === 0 || h === 0) return;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.dirty = true;
  }

  /** Replace whatever is shown with this assembly, the hardware proposed for it, and the joints nothing fits. */
  load(analysis: Analysis, instances: Instance[], proposed: Ghost[], bare: BareJoint[]) {
    this.clear();
    this.loadParts(analysis, instances);
    this.setProposals(proposed, bare, instances);
    this.frame(null);
  }

  /**
   * Replace the proposed hardware and the joints nothing fits, and hide the
   * modelled hardware that proposed hardware replaces, keeping the parts and
   * the camera.
   */
  setProposals(proposed: Ghost[], bare: BareJoint[], instances: Instance[]) {
    this.hidden = new Set(instances.filter((i) => i.replaced).map((i) => i.id));
    disposeAll(this.proposals);
    this.proposals.clear();
    this.proposalPieces = [];
    this.bareMarkers = [];
    this.bareJoints.clear();
    for (const piece of proposed) {
      const object = this.ghostOf(piece);
      this.proposals.add(object);
      this.proposalPieces.push({ key: ghostKey(piece), object, piece });
    }
    for (const { joint, marker } of bare) {
      const key = markerKey(marker);
      const object = capsule(marker, this.bare);
      object.renderOrder = 0;
      object.userData.joint = joint;
      this.proposals.add(object);
      this.bareMarkers.push({ key, object });
      this.bareJoints.set(key, joint);
    }
    this.highlight(null);
  }

  private loadParts(analysis: Analysis, instances: Instance[]) {
    this.instances = instances;

    // Geometry per distinct part, made the first time a placement needs it.
    const faces: (THREE.BufferGeometry | undefined)[] = [];
    const lines: (THREE.BufferGeometry | undefined)[] = [];
    const faceGeometry = (index: number) => {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(analysis.positions(index), 3));
      geometry.setAttribute("normal", new THREE.BufferAttribute(analysis.normals(index), 3));
      geometry.setAttribute("color", new THREE.BufferAttribute(analysis.colors(index), 3, true));
      geometry.setIndex(new THREE.BufferAttribute(analysis.indices(index), 1));
      this.geometries.push(geometry);
      return geometry;
    };
    const lineGeometry = (index: number) => {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(analysis.lines(index), 3));
      this.geometries.push(geometry);
      return geometry;
    };

    for (const instance of instances) {
      const mesh = new THREE.Mesh((faces[instance.mesh] ??= faceGeometry(instance.mesh)), this.solid);
      const edges = new THREE.LineSegments((lines[instance.mesh] ??= lineGeometry(instance.mesh)), this.outline);
      // Placements never move, so their matrices are set once and left alone.
      mesh.matrixAutoUpdate = false;
      mesh.matrix.fromArray(instance.matrix);
      edges.matrixAutoUpdate = false;
      edges.layers.set(LINES);
      mesh.add(edges);
      this.model.add(mesh);
      this.parts.push({ mesh, edges });
      this.instanceOf.set(mesh, instance.id);
      this.bounds.union(new THREE.Box3(new THREE.Vector3(...instance.min), new THREE.Vector3(...instance.max)));
    }
    this.model.updateMatrixWorld(true);
  }

  private clear() {
    for (const geometry of this.geometries) geometry.dispose();
    this.geometries = [];
    this.model.clear();
    disposeAll(this.proposals);
    this.proposals.clear();
    this.proposalPieces = [];
    this.bareMarkers = [];
    this.bareJoints.clear();
    this.clearOverlay();
    this.parts = [];
    this.lit = [];
    this.instanceOf.clear();
    this.bounds.makeEmpty();
  }

  /** Show or hide the standing proposed hardware and bare joints; a lit target still draws its own. */
  showProposals(visible: boolean) {
    this.proposals.visible = visible;
    this.dirty = true;
  }

  private ghostOf(piece: Ghost): THREE.Object3D {
    const { proposed, proposedOutline } = this.looks[variant(piece.style)];
    const object = ghost(piece, proposed, proposedOutline);
    object.userData.ghost = ghostKey(piece);
    object.traverse((child) => {
      if (child instanceof THREE.LineSegments) child.layers.set(LINES);
    });
    return object;
  }

  /** Light up a target and fade everything else, or restore with `null`. */
  highlight(target: Target | null) {
    this.clearOverlay();
    this.lit = [];
    const lit = new Set(target?.instances ?? []);
    const joined = new Set(target?.connected ?? []);
    this.parts.forEach((part, id) => {
      const isLit = lit.has(id);
      const isJoined = !isLit && joined.has(id);
      const faded = target !== null && !isLit && !isJoined;
      const litVariant = variant(this.instances[id]?.style ?? null);
      part.mesh.material = isLit ? this.looks[litVariant].lit : isJoined ? this.joined : faded ? this.ghost : this.solid;
      part.edges.material = faded ? this.faintOutline : this.outline;
      part.mesh.layers.set(isLit ? LIT : SOLID);
      part.edges.layers.set(isLit ? LIT_LINES : LINES);
      if (isLit && !this.hidden.has(id)) this.lit.push({ mesh: part.mesh, variant: litVariant });
      // Lit parts draw last so the ghosted ones never hide them, and joined
      // parts after the ghosts so they read over the faded rest.
      part.mesh.renderOrder = isLit ? 3 : isJoined ? 2 : faded ? 1 : 0;
      part.mesh.visible = !this.hidden.has(id);
    });
    for (const marker of target?.markers ?? []) {
      const object = capsule(marker, this.capsule);
      const joint = this.bareJoints.get(markerKey(marker));
      if (joint !== undefined) object.userData.joint = joint;
      object.layers.set(MARKS);
      this.overlay.add(object);
    }
    for (const piece of target?.hardware ?? []) {
      const object = this.ghostOf(piece);
      const pieceVariant = variant(piece.style);
      object.traverse((child) => {
        if (child instanceof THREE.LineSegments) child.layers.set(LIT_LINES);
        else if (child instanceof THREE.Mesh) {
          child.layers.set(LIT);
          this.lit.push({ mesh: child, variant: pieceVariant });
        }
      });
      this.overlay.add(object);
    }
    // The target's own pieces are drawn lit in the overlay; the rest fade with
    // the parts, or stand as they are when nothing is lit.
    const own = new Set(target?.hardware.map(ghostKey) ?? []);
    for (const { key, object, piece } of this.proposalPieces) {
      object.visible = !own.has(key);
      const faded = target !== null;
      const look = this.looks[variant(piece.style)];
      const material = faded ? look.faded : look.proposed;
      const outline = faded ? this.faintOutline : look.proposedOutline;
      object.traverse((child) => {
        if (child instanceof THREE.LineSegments) child.material = outline;
        else if (child instanceof THREE.Mesh) {
          child.material = material;
          child.renderOrder = faded ? 1 : 0;
        }
      });
    }
    // Likewise the bare joints: a lit one is the overlay's capsule.
    const marked = new Set(target?.markers.map(markerKey) ?? []);
    for (const { key, object } of this.bareMarkers) {
      object.visible = !marked.has(key);
      object.material = target !== null ? this.bareFaded : this.bare;
      object.renderOrder = target !== null ? 1 : 0;
    }
    this.dirty = true;
  }

  private clearOverlay() {
    disposeAll(this.overlay);
    this.overlay.clear();
  }

  /** Point the camera at a target, or at the whole model with `null`. */
  frame(target: Target | null) {
    const box = new THREE.Box3();
    if (target) {
      for (const id of target.instances) {
        const instance = this.instances[id];
        if (instance) box.union(new THREE.Box3(new THREE.Vector3(...instance.min), new THREE.Vector3(...instance.max)));
      }
      for (const marker of target.markers) {
        box.expandByPoint(new THREE.Vector3(...marker.a)).expandByPoint(new THREE.Vector3(...marker.b));
      }
      for (const piece of target.hardware) {
        const at = new THREE.Vector3(...piece.at);
        const dir = new THREE.Vector3(...piece.dir);
        box.expandByPoint(at.clone().addScaledVector(dir, -piece.head)).expandByPoint(at.addScaledVector(dir, piece.length));
      }
    }
    if (box.isEmpty()) box.copy(this.bounds);
    if (box.isEmpty()) return;

    const sphere = box.getBoundingSphere(new THREE.Sphere());
    // Never zoom in so far that a single screw fills the view with no context.
    const whole = this.bounds.getBoundingSphere(new THREE.Sphere()).radius;
    const radius = Math.max(sphere.radius, whole * 0.12, 1);
    const distance = (radius / Math.sin(THREE.MathUtils.degToRad(this.camera.fov / 2))) * 1.15;

    const direction = target
      ? this.camera.position.clone().sub(this.controls.target).normalize()
      : new THREE.Vector3(1, -1.25, 0.8).normalize();
    this.controls.target.copy(sphere.center);
    this.camera.position.copy(sphere.center).addScaledVector(direction, distance);
    this.camera.near = Math.max(whole / 1000, 0.01);
    this.camera.far = Math.max(whole * 50, 1000);
    this.camera.updateProjectionMatrix();
    this.controls.update();
    this.dirty = true;
  }

  /** The reported instance, proposed piece or bare joint under a pointer position, if any. */
  pick(clientX: number, clientY: number): Picked | null {
    const rect = this.renderer.domElement.getBoundingClientRect();
    const pointer = new THREE.Vector2(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1,
    );
    this.raycaster.setFromCamera(pointer, this.camera);
    // Parts are tested on their own, not their outline children: lines are
    // slow to hit and there are thousands. Proposed pieces and capsules are few.
    const pieces = [...(this.proposals.visible ? this.proposals.children : []), ...this.overlay.children];
    const hits = [
      ...this.raycaster.intersectObjects(this.model.children.filter((part) => part.visible), false),
      ...this.raycaster.intersectObjects(pieces, true).filter((hit) => hit.object instanceof THREE.Mesh),
    ].sort((a, b) => a.distance - b.distance);
    for (const hit of hits) {
      const id = this.instanceOf.get(hit.object);
      if (id !== undefined) return { kind: "instance", id };
      for (let o: THREE.Object3D | null = hit.object; o; o = o.parent) {
        if (typeof o.userData.ghost === "string") return { kind: "ghost", key: o.userData.ghost };
        if (typeof o.userData.joint === "number") return { kind: "joint", id: o.userData.joint };
      }
      // A capsule that is no bare joint's (a finding's span): nothing to name. Look past it.
    }
    return null;
  }

  get canvas(): HTMLCanvasElement {
    return this.renderer.domElement;
  }
}

/** Free the geometry under `group`; its materials are shared and kept. */
function disposeAll(group: THREE.Object3D) {
  group.traverse((child) => {
    if (child instanceof THREE.Mesh || child instanceof THREE.LineSegments) child.geometry.dispose();
  });
}

/** Where a piece sits: the same piece listed under a joint and a BOM line is equal JSON, not the same object. */
export function ghostKey(piece: Ghost): string {
  return `${piece.kind}@${piece.at.join(",")}>${piece.dir.join(",")}`;
}

/** Where a capsule sits: the same joint's marker reached through a row or a finding is equal JSON, not the same object. */
export function markerKey(marker: Marker): string {
  return `${marker.a.join(",")}>${marker.b.join(",")}`;
}

/**
 * A line round the lit target, from the mask `outlineLit` draws: on every
 * pixel outside the target that has some of it within the outline's width,
 * in that piece's variant colour, solid if that piece is in sight there.
 * The colours go in as sRGB and come out untouched: a `ShaderMaterial` does
 * no colour management of its own.
 */
function outlineShader(mask: THREE.Texture): THREE.ShaderMaterial {
  const srgb = (hex: number) => new THREE.Vector3(((hex >> 16) & 255) / 255, ((hex >> 8) & 255) / 255, (hex & 255) / 255);
  return new THREE.ShaderMaterial({
    uniforms: {
      mask: { value: mask },
      texel: { value: new THREE.Vector2() },
      width: { value: OUTLINE },
      ...Object.fromEntries(VARIANTS.map((v, i) => [`tint${i}`, { value: srgb(TINT[v]) }])),
    },
    vertexShader: "varying vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }",
    fragmentShader: /* glsl */ `
      uniform sampler2D mask;
      uniform vec2 texel;
      uniform float width;
      uniform vec3 tint0, tint1, tint2, tint3;
      varying vec2 vUv;
      void main() {
        if (texture2D(mask, vUv).g > 0.25) discard;
        // The nearest-looking piece: in sight wins over hidden.
        vec4 best = vec4(0.0);
        for (int i = 0; i < 16; i++) {
          float a = float(i) * 0.3927;
          for (int r = 1; r <= 3; r++) {
            vec4 m = texture2D(mask, vUv + vec2(cos(a), sin(a)) * texel * width * float(r) / 3.0);
            if (m.g > best.g) best = m;
          }
        }
        if (best.g < 0.25) discard;
        float code = floor(best.r * 8.0 + 0.5) - 1.0;
        vec3 tint = code < 0.5 ? tint0 : code < 1.5 ? tint1 : code < 2.5 ? tint2 : tint3;
        gl_FragColor = vec4(tint, best.g > 0.75 ? 1.0 : 0.45);
      }`,
    transparent: true,
    depthTest: false,
    depthWrite: false,
  });
}

/** A translucent rod along a joint's axis, visible through the parts around it. */
function capsule(marker: Marker, material: THREE.Material): THREE.Mesh {
  const a = new THREE.Vector3(...marker.a);
  const b = new THREE.Vector3(...marker.b);
  const axis = b.clone().sub(a);
  // Stick out both ends so the rod shows even when the joint is buried.
  const length = axis.length() + 6 * marker.r;
  const geometry = new THREE.CylinderGeometry(marker.r * 1.5, marker.r * 1.5, length, 24);
  const rod = new THREE.Mesh(geometry, material);
  rod.position.copy(a).add(b).multiplyScalar(0.5);
  if (axis.lengthSq() > 1e-12) {
    // CylinderGeometry runs along Y.
    rod.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis.normalize());
  }
  rod.renderOrder = 4;
  return rod;
}

/** A ring: `outer` with a round hole of radius `r` through it. */
function ring(outer: THREE.Shape, r: number): THREE.Shape {
  outer.holes.push(new THREE.Path().absarc(0, 0, r, 0, Math.PI * 2, true));
  return outer;
}

/** A circle of radius `r` around the origin. */
function disc(r: number): THREE.Shape {
  return new THREE.Shape().absarc(0, 0, r, 0, Math.PI * 2, false);
}

/** A regular polygon of `sides` around the origin, `across` wide between flats. */
function polygon(sides: number, across: number): THREE.Shape {
  const r = across / 2 / Math.cos(Math.PI / sides);
  const shape = new THREE.Shape();
  for (let i = 0; i <= sides; i++) {
    const angle = (i / sides) * Math.PI * 2 + Math.PI / sides;
    if (i === 0) shape.moveTo(r * Math.cos(angle), r * Math.sin(angle));
    else shape.lineTo(r * Math.cos(angle), r * Math.sin(angle));
  }
  return shape;
}

/** `shape` extruded along +Z from `z0`, `depth` long. */
function prism(shape: THREE.Shape, z0: number, depth: number): THREE.BufferGeometry {
  return new THREE.ExtrudeGeometry(shape, { depth, bevelEnabled: false, curveSegments: 24 }).translate(0, 0, z0);
}

/**
 * Proposed hardware modelled where it would go: a socket head cap screw (with
 * a pointed tip if it is self-tapping, a shoulder under the head if it is a
 * shoulder screw), a hex nut (with a lock nut's round collar), a hex or round
 * standoff, or a heat-set insert. Built along +Z from `at`, then turned onto
 * `dir`. Threads, chamfers and knurls are left out -- it only has to read as
 * the part, and not as any other.
 */
function ghost(piece: Ghost, material: THREE.Material, outline: THREE.LineBasicMaterial): THREE.Object3D {
  const geometries: THREE.BufferGeometry[] = [];
  const r = piece.d / 2;
  switch (piece.kind) {
    case "screw":
    case "setscrew": {
      // The socket goes right through the head: the end of the shank closes it.
      if (piece.head > 0) {
        const socket = polygon(6, 0.8 * piece.d);
        const head = disc(piece.width / 2);
        head.holes.push(socket);
        geometries.push(prism(head, -piece.head, piece.head));
      }
      // CylinderGeometry runs along Y, centred; rotated, +Y becomes +Z.
      // A shoulder screw's shoulder comes first, its thread after.
      const [shoulderD, shoulder] = piece.shoulder ?? [0, 0];
      if (shoulder > 0) {
        geometries.push(new THREE.CylinderGeometry(shoulderD / 2, shoulderD / 2, shoulder, 24).rotateX(Math.PI / 2).translate(0, 0, shoulder / 2));
      }
      // A self-tapping screw ends in a point rather than a flat end.
      const point = variant(piece.style) === "self-tapping" ? Math.min(piece.d, piece.length / 2) : 0;
      const shank = piece.length - point - shoulder;
      geometries.push(new THREE.CylinderGeometry(r, r, shank, 24).rotateX(Math.PI / 2).translate(0, 0, shoulder + shank / 2));
      if (point > 0) {
        geometries.push(new THREE.CylinderGeometry(0, r, point, 24, 1, true).rotateX(Math.PI / 2).translate(0, 0, shoulder + shank + point / 2));
      }
      break;
    }
    case "nut": {
      // A lock nut's nylon insert sits in a round collar, on the side away
      // from the parts it clamps.
      const collar = variant(piece.style) === "lock" ? 0.4 * piece.length : 0;
      geometries.push(prism(ring(polygon(6, piece.width), r), 0, piece.length - collar));
      if (collar > 0) geometries.push(prism(ring(disc(0.45 * piece.width), r), piece.length - collar, collar));
      break;
    }
    case "standoff": {
      // A body from the female end, hex unless its style says otherwise,
      // then the male stud if it has one.
      const round = piece.style !== null && !piece.style.includes("hex");
      geometries.push(prism(ring(round ? disc(piece.width / 2) : polygon(6, piece.width), r), 0, piece.length));
      if (piece.stud > 0) {
        geometries.push(new THREE.CylinderGeometry(r, r, piece.stud, 24).rotateX(Math.PI / 2).translate(0, 0, piece.length + piece.stud / 2));
      }
      break;
    }
    default:
      geometries.push(prism(ring(disc(piece.width / 2), r), 0, piece.length));
  }
  const group = new THREE.Group();
  for (const geometry of geometries) {
    const mesh = new THREE.Mesh(geometry, material);
    mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geometry, 30), outline));
    group.add(mesh);
  }
  group.position.set(...piece.at);
  group.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), new THREE.Vector3(...piece.dir));
  return group;
}
