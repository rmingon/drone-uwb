/*
 * The drawing: graph paper and strokes, nothing else. Text and symbols are HTML
 * laid over the canvas and placed with project().
 *
 * The camera is orthographic and its frustum is the canvas in pixels, so
 * camera.zoom reads directly as pixels per metre. That is what keeps stroke
 * widths, dashes and the scale bar honest at any zoom.
 */

import {
  Box3,
  BufferGeometry,
  Float32BufferAttribute,
  LineBasicMaterial,
  LineSegments,
  MOUSE,
  OrthographicCamera,
  Points,
  PointsMaterial,
  Scene,
  TOUCH,
  Vector3,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { LineMaterial } from "three/examples/jsm/lines/LineMaterial.js";
import { LineSegments2 } from "three/examples/jsm/lines/LineSegments2.js";
import { LineSegmentsGeometry } from "three/examples/jsm/lines/LineSegmentsGeometry.js";

export type View = "plan" | "3d";

export type Stroke =
  | "leg"
  | "legHidden"
  | "range"
  | "rangeHidden"
  | "circle"
  | "circleHidden"
  | "drop";

export const STROKES: Stroke[] = [
  "circle",
  "circleHidden",
  "drop",
  "range",
  "rangeHidden",
  "leg",
  "legHidden",
];

/** The paper, in the solver's frame. Multiples of half a metre. */
export interface Bounds {
  x0: number;
  x1: number;
  y0: number;
  y1: number;
}

/* Same values as tailwind.config.js. */
const PAPER = 0xfdfcf9;
const INK = 0x17181a;
const PEN = 0x1b3fb5;
const GRID_MINOR = 0xf5e8dc;
const GRID_MEDIUM = 0xedd5be;
const GRID_MAJOR = 0xe0b893;

/* Widths and dashes in pixels. A dashed stroke is a hidden line, the way a
   drawing shows what cannot be seen: here, no line of sight. */
const STYLE: Record<Stroke, { color: number; width: number; opacity: number; dash?: [number, number] }> = {
  circle: { color: PEN, width: 1, opacity: 0.45 },
  circleHidden: { color: PEN, width: 1, opacity: 0.45, dash: [4, 4] },
  drop: { color: INK, width: 1, opacity: 0.55, dash: [2, 3] },
  range: { color: PEN, width: 1.25, opacity: 1 },
  rangeHidden: { color: PEN, width: 1.25, opacity: 1, dash: [5, 4] },
  leg: { color: INK, width: 1.75, opacity: 1 },
  legHidden: { color: INK, width: 1.75, opacity: 1, dash: [7, 5] },
};

const MINOR_STEP = 0.1;
/** Below this many pixels between two lines, a grid turns into a wash. */
const MINOR_MIN_PX = 5;
const CAMERA_DISTANCE = 100;
/** Share of the canvas a fitted drawing fills, the rest is breathing room. */
const FIT_MARGIN = 0.8;

/** The solver works Z up, three.js Y up. A rotation, so nothing gets mirrored. */
export const toScene = (p: { x: number; y: number; z: number }) => new Vector3(p.x, p.z, -p.y);

const positions = (values: number[]) =>
  new BufferGeometry().setAttribute("position", new Float32BufferAttribute(values, 3));

export class Plan {
  /** Called after every frame actually drawn, to place what sits on top. */
  onFrame: (() => void) | null = null;

  private readonly renderer: WebGLRenderer;
  private readonly scene = new Scene();
  private readonly camera = new OrthographicCamera(-1, 1, 1, -1, 0.1, CAMERA_DISTANCE * 4);
  private readonly controls: OrbitControls;
  private readonly strokes = new Map<Stroke, LineSegments2>();
  private readonly minor = new LineSegments(
    new BufferGeometry(),
    new LineBasicMaterial({ color: GRID_MINOR, depthTest: false }),
  );
  private readonly medium = new LineSegments(
    new BufferGeometry(),
    new LineBasicMaterial({ color: GRID_MEDIUM, depthTest: false }),
  );
  private readonly major = new LineSegments(
    new BufferGeometry(),
    new LineBasicMaterial({ color: GRID_MAJOR, depthTest: false }),
  );
  private readonly trail = new Points(
    new BufferGeometry(),
    new PointsMaterial({
      color: PEN,
      size: 3,
      sizeAttenuation: false,
      transparent: true,
      opacity: 0.35,
      depthTest: false,
    }),
  );

  private readonly scratch = new Vector3();
  private width = 1;
  private height = 1;
  private view: View = "plan";
  private dirty = true;
  private frame = 0;

  constructor(canvas: HTMLCanvasElement) {
    this.renderer = new WebGLRenderer({ canvas, antialias: true });
    this.renderer.setClearColor(PAPER);

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.18;
    this.controls.zoomToCursor = true;
    this.controls.minZoom = 6;
    this.controls.maxZoom = 6000;
    this.controls.maxPolarAngle = Math.PI / 2;

    this.scene.add(this.minor, this.medium, this.major);

    STROKES.forEach((kind, index) => {
      const style = STYLE[kind];
      const material = new LineMaterial({
        color: style.color,
        linewidth: style.width,
        transparent: style.opacity < 1,
        opacity: style.opacity,
        dashed: style.dash !== undefined,
        dashSize: style.dash?.[0] ?? 1,
        gapSize: style.dash?.[1] ?? 1,
        depthTest: false,
      });
      const line = new LineSegments2(new LineSegmentsGeometry(), material);
      line.visible = false;
      line.frustumCulled = false;
      line.renderOrder = 1 + index;
      this.strokes.set(kind, line);
      this.scene.add(line);
    });

    this.trail.frustumCulled = false;
    this.trail.renderOrder = 1 + STROKES.length;
    this.scene.add(this.trail);

    this.place();
    this.frame = requestAnimationFrame(this.tick);
  }

  /** Pixels per metre. */
  get zoom() {
    return this.camera.zoom;
  }

  invalidate() {
    this.dirty = true;
  }

  resize(width: number, height: number) {
    this.width = Math.max(1, width);
    this.height = Math.max(1, height);

    const ratio = Math.min(window.devicePixelRatio, 2);
    this.renderer.setPixelRatio(ratio);
    this.renderer.setSize(this.width, this.height, false);
    this.trail.material.size = 3 * ratio;

    this.camera.left = -this.width / 2;
    this.camera.right = this.width / 2;
    this.camera.top = this.height / 2;
    this.camera.bottom = -this.height / 2;
    this.camera.updateProjectionMatrix();
    this.dirty = true;
  }

  setView(view: View) {
    this.view = view;
    this.place();
  }

  /** Centres on the points and zooms until they all fit with some margin. */
  fit(points: Vector3[]) {
    if (points.length === 0) return;

    new Box3().setFromPoints(points).getCenter(this.controls.target);
    this.place();
    this.camera.updateMatrixWorld();

    /* what the points span on screen, in metres, seen from where the camera now is */
    const span = new Box3();
    for (const point of points) {
      span.expandByPoint(this.scratch.copy(point).applyMatrix4(this.camera.matrixWorldInverse));
    }
    const wide = Math.max(0.5, span.max.x - span.min.x);
    const high = Math.max(0.5, span.max.y - span.min.y);
    this.camera.zoom = Math.min(this.width / wide, this.height / high) * FIT_MARGIN;

    const right = new Vector3().setFromMatrixColumn(this.camera.matrixWorld, 0);
    const up = new Vector3().setFromMatrixColumn(this.camera.matrixWorld, 1);
    this.controls.target
      .addScaledVector(right, (span.min.x + span.max.x) / 2)
      .addScaledVector(up, (span.min.y + span.max.y) / 2);
    this.place();
  }

  setGrid(bounds: Bounds) {
    /* graph paper: a line every 10 cm, heavier every 50 cm, heavier still every metre */
    const weights: number[][] = [[], [], []];
    const perMetre = Math.round(1 / MINOR_STEP);
    const weight = (index: number) => (index % perMetre === 0 ? 2 : index % (perMetre / 2) === 0 ? 1 : 0);
    const first = (metres: number) => Math.round(metres * perMetre);

    /* x and y are solver coordinates; the sheet lies on the floor, z = 0 */
    for (let i = first(bounds.x0); i <= first(bounds.x1); i++) {
      const x = i / perMetre;
      weights[weight(i)]!.push(x, 0, -bounds.y0, x, 0, -bounds.y1);
    }
    for (let i = first(bounds.y0); i <= first(bounds.y1); i++) {
      const y = i / perMetre;
      weights[weight(i)]!.push(bounds.x0, 0, -y, bounds.x1, 0, -y);
    }

    [this.minor, this.medium, this.major].forEach((lines, index) => {
      lines.geometry.dispose();
      lines.geometry = positions(weights[index]!);
    });
    this.dirty = true;
  }

  /** Replaces every stroke of one kind. Flat x, y, z pairs in scene coordinates. */
  draw(kind: Stroke, segments: number[]) {
    const line = this.strokes.get(kind)!;
    line.visible = segments.length > 0;

    if (line.visible) {
      line.geometry.dispose();
      line.geometry = new LineSegmentsGeometry().setPositions(segments);
      line.computeLineDistances();
    }
    this.dirty = true;
  }

  /** Where the drones have just been. Flat x, y, z in scene coordinates. */
  setTrail(points: number[]) {
    this.trail.geometry.dispose();
    this.trail.geometry = positions(points);
    this.dirty = true;
  }

  /** Scene point to canvas pixels, valid for the frame last drawn. */
  project(point: Vector3, out: { x: number; y: number }) {
    const v = this.scratch.copy(point).project(this.camera);
    out.x = (v.x + 1) * 0.5 * this.width;
    out.y = (1 - v.y) * 0.5 * this.height;
  }

  dispose() {
    cancelAnimationFrame(this.frame);
    this.controls.dispose();
    for (const line of this.strokes.values()) {
      line.geometry.dispose();
      line.material.dispose();
    }
    for (const object of [this.minor, this.medium, this.major, this.trail]) {
      object.geometry.dispose();
      object.material.dispose();
    }
    this.renderer.dispose();
  }

  private place() {
    const target = this.controls.target;
    const plan = this.view === "plan";

    if (plan) {
      /* straight down; the hair of z keeps x to the right and y up the screen */
      this.camera.position.set(target.x, target.y + CAMERA_DISTANCE, target.z + CAMERA_DISTANCE * 1e-4);
    } else {
      this.camera.position.set(
        target.x - 0.47 * CAMERA_DISTANCE,
        target.y + 0.57 * CAMERA_DISTANCE,
        target.z + 0.67 * CAMERA_DISTANCE,
      );
    }

    /* a plan is dragged around, a model is turned */
    this.controls.enableRotate = !plan;
    this.controls.mouseButtons.LEFT = plan ? MOUSE.PAN : MOUSE.ROTATE;
    this.controls.touches.ONE = plan ? TOUCH.PAN : TOUCH.ROTATE;

    this.camera.updateProjectionMatrix();
    this.controls.update();
    this.dirty = true;
  }

  private tick = () => {
    this.frame = requestAnimationFrame(this.tick);

    const moved = this.controls.update();
    if (!moved && !this.dirty) return;
    this.dirty = false;

    const zoom = this.camera.zoom;
    for (const line of this.strokes.values()) {
      if (line.material.dashed) line.material.dashScale = zoom;
    }
    this.minor.visible = zoom * MINOR_STEP >= MINOR_MIN_PX;
    this.medium.visible = zoom * MINOR_STEP * 5 >= MINOR_MIN_PX;

    this.renderer.render(this.scene, this.camera);
    this.onFrame?.();
  };
}
