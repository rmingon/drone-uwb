<script setup lang="ts">
/*
 * The sheet: the installation drawn to scale, with everything written on it.
 *
 * plan.ts draws the paper and the strokes. The symbols, dimensions and tick
 * labels are HTML placed on top after each frame, so text stays sharp and the
 * same size at any zoom.
 */
import { computed, onBeforeUnmount, onMounted, ref, shallowRef, watch } from 'vue'
import type { Vector3 } from 'three'
import { anchorName, droneNames } from '../naming'
import type { Point } from '../stores/history'
import { Plan, STROKES, toScene, type Bounds, type Stroke, type View } from '../three/plan'
import type { Snapshot } from '../types'

const props = defineProps<{
  snapshot: Snapshot | null
  trails: Map<string, Point[]>
  connected: boolean
  demo: boolean
  serverUrl: string
}>()

interface Mark {
  key: string
  kind: 'leg' | 'anchor' | 'drone' | 'tickX' | 'tickY'
  text: string
  main?: boolean
  note?: string
}

/** Sheet shown before anything is known. */
const BLANK: Bounds = { x0: -0.5, x1: 2.5, y0: -0.5, y1: 2.5 }
/** Paper left around the installation, and the step its edges snap to. */
const SHEET_MARGIN = 0.25
const SHEET_STEP = 0.5
/** Along its line, so the dimensions of two crossing diagonals do not collide. */
const DIMENSION_AT = 0.42
/** A wild fix must not ask for a square kilometre of paper. */
const SHEET_LIMIT = 60
/** Closer to the floor than this, a drop line is just a smudge. */
const ON_FLOOR = 0.01
const CIRCLE_STEPS = 96

const host = ref<HTMLElement>()
const canvas = ref<HTMLCanvasElement>()
const query = new URLSearchParams(location.search)
const view = ref<View>(query.get('view') === '3d' ? '3d' : 'plan')
const circles = ref(query.has('circles'))
/** pixels per metre, as last drawn */
const zoom = ref(100)
const bounds = shallowRef<Bounds>(BLANK)

let plan: Plan | null = null
let observer: ResizeObserver | null = null
/** anchors the sheet was last sized for */
let surveyed = ''

const segment = (into: number[], from: Point, to: Point) => {
  const a = toScene(from)
  const b = toScene(to)
  into.push(a.x, a.y, a.z, b.x, b.y, b.z)
}

const circle = (into: number[], centre: Point, radius: number) => {
  const at = (step: number) => {
    const angle = (step / CIRCLE_STEPS) * Math.PI * 2
    return {
      x: centre.x + radius * Math.cos(angle),
      y: centre.y + radius * Math.sin(angle),
      z: centre.z,
    }
  }
  for (let step = 0; step < CIRCLE_STEPS; step++) segment(into, at(step), at(step + 1))
}

/** Everything the snapshot puts on the sheet: strokes, and what is written where. */
const drawing = computed(() => {
  const strokes = Object.fromEntries(STROKES.map((kind) => [kind, [] as number[]])) as Record<Stroke, number[]>
  const marks: Mark[] = []
  const spots = new Map<string, Vector3>()

  const snapshot = props.snapshot
  if (!snapshot) return { strokes, marks, spots }

  const layout = snapshot.layout ?? []
  const where = new Map(layout.map((point) => [point.address, point]))
  const mainAddress = snapshot.anchors.find((anchor) => anchor.main)?.address

  for (const link of snapshot.links) {
    const a = where.get(link.a)
    const b = where.get(link.b)
    if (!a || !b) continue

    segment(strokes[link.los ? 'leg' : 'legHidden'], a, b)
    const key = `leg:${link.a}-${link.b}`
    marks.push({ key, kind: 'leg', text: `${link.distance.toFixed(2)} m` })
    const along = (from: number, to: number) => from + (to - from) * DIMENSION_AT
    spots.set(key, toScene({ x: along(a.x, b.x), y: along(a.y, b.y), z: along(a.z, b.z) }))
  }

  for (const point of layout) {
    if (Math.abs(point.z) > ON_FLOOR) segment(strokes.drop, point, { ...point, z: 0 })
    const key = `anchor:${point.address}`
    marks.push({
      key,
      kind: 'anchor',
      text: anchorName(point.address),
      main: point.address === mainAddress,
    })
    spots.set(key, toScene(point))
  }

  const names = droneNames(snapshot.tags)
  for (const tag of snapshot.tags) {
    const fix = tag.position

    for (const range of tag.ranges) {
      const anchor = where.get(range.anchor)
      if (!anchor) continue

      if (fix) segment(strokes[range.los ? 'range' : 'rangeHidden'], anchor, fix)

      if (circles.value) {
        /* where the drone can be at its own height, given this one distance */
        const height = fix ? fix.z : anchor.z
        const radius = Math.sqrt(Math.max(0, range.distance ** 2 - (height - anchor.z) ** 2))
        circle(strokes[range.los ? 'circle' : 'circleHidden'], { x: anchor.x, y: anchor.y, z: height }, radius)
      }
    }

    if (!fix) continue
    if (Math.abs(fix.z) > ON_FLOOR) segment(strokes.drop, fix, { ...fix, z: 0 })
    const key = `drone:${tag.eui}`
    marks.push({ key, kind: 'drone', text: names.get(tag.eui) ?? '', note: `z ${fix.z.toFixed(2)}` })
    spots.set(key, toScene(fix))
  }

  return { strokes, marks, spots }
})

/** Labels along two edges of the paper, thinned out when zoomed far. */
const ticks = computed(() => {
  const marks: Mark[] = []
  const spots = new Map<string, Vector3>()
  const { x0, x1, y0, y1 } = bounds.value
  const step = [0.5, 1, 2, 5, 10, 20].find((metres) => metres * zoom.value >= 56) ?? 50
  const label = (metres: number) => (Number.isInteger(metres) ? `${metres}` : metres.toFixed(1))

  for (let i = Math.ceil(x0 / step); i * step <= x1; i++) {
    const x = i * step
    const key = `x:${x}`
    marks.push({ key, kind: 'tickX', text: (i + 1) * step > x1 ? `${label(x)} m` : label(x) })
    spots.set(key, toScene({ x, y: y0, z: 0 }))
  }
  for (let i = Math.ceil(y0 / step); i * step <= y1; i++) {
    const y = i * step
    const key = `y:${y}`
    marks.push({ key, kind: 'tickY', text: label(y) })
    spots.set(key, toScene({ x: x0, y, z: 0 }))
  }

  return { marks, spots }
})

const marks = computed(() => [...ticks.value.marks, ...drawing.value.marks])

const points = computed<Point[]>(() => [
  ...(props.snapshot?.layout ?? []),
  ...(props.snapshot?.tags ?? []).flatMap((tag) => (tag.position ? [tag.position] : [])),
])

/**
 * Sizes the paper around what is on it. It only ever grows for a given set of
 * anchors: a grid that resizes because a reading crossed a line is worse than
 * a little spare paper. Returns true when the anchors changed.
 */
const stretch = () => {
  const key = (props.snapshot?.layout ?? []).map((point) => point.address).join(',')
  const fresh = key !== surveyed
  surveyed = key

  const all = points.value
  if (all.length === 0) {
    if (fresh) bounds.value = BLANK
    return fresh
  }

  const clamp = (value: number) => Math.max(-SHEET_LIMIT, Math.min(SHEET_LIMIT, value))
  const xs = all.map((point) => point.x)
  const ys = all.map((point) => point.y)
  const below = (value: number) => clamp(Math.floor((value - SHEET_MARGIN) / SHEET_STEP) * SHEET_STEP)
  const above = (value: number) => clamp(Math.ceil((value + SHEET_MARGIN) / SHEET_STEP) * SHEET_STEP)
  const wanted: Bounds = {
    x0: below(Math.min(...xs)),
    x1: above(Math.max(...xs)),
    y0: below(Math.min(...ys)),
    y1: above(Math.max(...ys)),
  }

  const kept = fresh ? wanted : bounds.value
  const next: Bounds = {
    x0: Math.min(kept.x0, wanted.x0),
    x1: Math.max(kept.x1, wanted.x1),
    y0: Math.min(kept.y0, wanted.y0),
    y1: Math.max(kept.y1, wanted.y1),
  }

  const now = bounds.value
  if (next.x0 !== now.x0 || next.x1 !== now.x1 || next.y0 !== now.y0 || next.y1 !== now.y1) {
    bounds.value = next
  }
  return fresh
}

/** Brings the whole sheet into view, and anything that has strayed off it. */
const frame = () => {
  const { x0, x1, y0, y1 } = bounds.value
  plan?.fit([
    toScene({ x: x0, y: y0, z: 0 }),
    toScene({ x: x1, y: y0, z: 0 }),
    toScene({ x: x1, y: y1, z: 0 }),
    toScene({ x: x0, y: y1, z: 0 }),
    ...points.value.map(toScene),
  ])
}

const paint = () => {
  if (!plan) return
  for (const kind of STROKES) plan.draw(kind, drawing.value.strokes[kind])
}

const elements = new Map<string, HTMLElement>()
const bind = (key: string) => (element: unknown) => {
  if (element) elements.set(key, element as HTMLElement)
  else elements.delete(key)
}

const pixel = { x: 0, y: 0 }
const place = () => {
  if (!plan) return

  for (const [key, element] of elements) {
    const spot = drawing.value.spots.get(key) ?? ticks.value.spots.get(key)
    if (!spot) continue
    plan.project(spot, pixel)
    element.style.transform = `translate(${pixel.x.toFixed(1)}px, ${pixel.y.toFixed(1)}px)`
  }

  if (Math.abs(plan.zoom - zoom.value) > zoom.value * 0.005) zoom.value = plan.zoom
}

watch(
  () => props.snapshot,
  () => {
    if (stretch()) frame()
  },
)
watch(bounds, (next) => plan?.setGrid(next))
watch(view, (next) => plan?.setView(next))
/* after the DOM update, so the marks of this snapshot exist when they get placed */
watch(drawing, paint, { flush: 'post' })
watch(ticks, () => plan?.invalidate(), { flush: 'post' })
watch(
  () => props.trails,
  (trails) => {
    const flat: number[] = []
    for (const trail of trails.values()) {
      for (const point of trail) {
        const spot = toScene(point)
        flat.push(spot.x, spot.y, spot.z)
      }
    }
    plan?.setTrail(flat)
  },
)

onMounted(() => {
  plan = new Plan(canvas.value!)
  plan.onFrame = place
  plan.setView(view.value)
  plan.setGrid(bounds.value)
  paint()

  let framed = false
  observer = new ResizeObserver(([entry]) => {
    const { width, height } = entry!.contentRect
    plan?.resize(width, height)
    if (!framed && width > 0 && height > 0) {
      framed = true
      stretch()
      frame()
    }
  })
  observer.observe(host.value!)
})

onBeforeUnmount(() => {
  observer?.disconnect()
  plan?.dispose()
  plan = null
})

const scaleBar = computed(() => {
  const lengths = [50, 20, 10, 5, 2, 1, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01]
  const metres = lengths.find((length) => length * zoom.value <= 110) ?? 0.01
  return {
    width: `${(metres * zoom.value).toFixed(1)}px`,
    label: metres >= 1 ? `${metres} m` : `${Math.round(metres * 100)} cm`,
  }
})

const status = computed(() => {
  if (props.demo) return { text: 'generated data', fault: false }
  if (props.connected) return { text: 'receiving', fault: false }
  return { text: 'no answer, retrying', fault: true }
})

/** Why the sheet is empty, when it is. */
const missingLayout = computed(() => {
  const snapshot = props.snapshot
  if (!snapshot || snapshot.layout) return ''

  const count = snapshot.anchors.length
  if (count < 3) return `A layout needs three anchors, ${count} connected.`
  return `No layout yet: ${snapshot.links.length} of ${(count * (count - 1)) / 2} distances between anchors measured.`
})
</script>

<template>
  <div ref="host" class="relative h-full w-full overflow-hidden bg-paper">
    <canvas ref="canvas" class="absolute inset-0 h-full w-full" />

    <div class="pointer-events-none absolute inset-0 overflow-hidden">
      <div v-for="mark in marks" :key="mark.key" :ref="bind(mark.key)" class="mark">
        <span v-if="mark.kind === 'leg'" class="dimension">{{ mark.text }}</span>

        <template v-else-if="mark.kind === 'anchor'">
          <svg class="glyph" width="26" height="26" viewBox="-13 -13 26 26">
            <circle v-if="mark.main" r="11" class="fill-paper stroke-ink" stroke-width="1.25" />
            <path d="M0 -7 6.06 3.5H-6.06Z" class="fill-ink" />
          </svg>
          <span class="name halo text-ink">{{ mark.text }}</span>
        </template>

        <template v-else-if="mark.kind === 'drone'">
          <svg class="glyph" width="30" height="30" viewBox="-15 -15 30 30">
            <circle r="6.5" class="fill-paper stroke-pen" stroke-width="1.5" />
            <path d="M-13 0H-6.5M6.5 0H13M0 -13V-6.5M0 6.5V13" class="stroke-pen" stroke-width="1.25" />
            <circle r="1.5" class="fill-pen" />
          </svg>
          <span class="name halo text-pen">
            {{ mark.text }}<span class="ml-1.5 text-[10.5px] font-normal">{{ mark.note }}</span>
          </span>
        </template>

        <span v-else class="tick halo" :class="mark.kind === 'tickX' ? 'tick-x' : 'tick-y'">{{ mark.text }}</span>
      </div>
    </div>

    <div class="absolute left-3 top-3 flex items-start gap-2 text-[12px]">
      <div class="flex border border-ink bg-paper">
        <button
          v-for="option in (['plan', '3d'] as const)"
          :key="option"
          type="button"
          class="px-2.5 py-1 first:border-r first:border-ink"
          :class="view === option ? 'bg-ink text-paper' : 'hover:bg-hair'"
          :aria-pressed="view === option"
          @click="view = option"
        >
          {{ option === 'plan' ? 'Plan' : '3D' }}
        </button>
      </div>
      <button
        type="button"
        class="border border-ink px-2.5 py-1"
        :class="circles ? 'bg-ink text-paper' : 'bg-paper hover:bg-hair'"
        :aria-pressed="circles"
        @click="circles = !circles"
      >
        Range circles
      </button>
      <button type="button" class="border border-ink bg-paper px-2.5 py-1 hover:bg-hair" @click="frame">
        Fit
      </button>
    </div>

    <div v-if="!snapshot" class="absolute left-3 top-14 max-w-sm border border-ink bg-paper px-3 py-2.5">
      <p class="text-[15px] font-semibold">Nothing received yet</p>
      <p class="mt-1 text-[13px] leading-snug text-graphite">
        Waiting for <span class="font-mono text-[12px] text-ink">{{ serverUrl }}</span>.
        Start the server in <span class="font-mono text-[12px]">code/server</span>, then power an anchor.
      </p>
      <a href="?demo=1" class="mt-2 inline-block text-[13px] text-pen underline underline-offset-2">
        Open it with generated data
      </a>
    </div>
    <p v-else-if="missingLayout" class="absolute left-3 top-14 border border-ink bg-paper px-3 py-1.5 text-[13px]">
      {{ missingLayout }}
    </p>

    <p class="pointer-events-none absolute bottom-2 left-3 hidden text-[11px] text-graphite sm:block">
      <template v-if="view === 'plan'">Drag to move, wheel to zoom.</template>
      <template v-else>Drag to turn, right drag to move, wheel to zoom.</template>
    </p>

    <!-- title block, where a drawing keeps it -->
    <div class="absolute bottom-0 right-0 border-l border-t border-ink bg-paper">
      <div class="border-b border-ink px-3 py-2">
        <h1 class="text-[15px] font-semibold leading-tight">UWB network</h1>
        <p class="text-[11px] text-graphite">Anchor survey and drone position</p>
      </div>
      <dl class="flex divide-x divide-ink font-mono text-[11px]">
        <div class="px-3 py-1.5">
          <dt class="font-sans text-[10px] text-graphite">source</dt>
          <dd>{{ demo ? 'none' : serverUrl }}</dd>
        </div>
        <div class="px-3 py-1.5">
          <dt class="font-sans text-[10px] text-graphite">state</dt>
          <dd :class="status.fault ? 'text-fault' : ''">{{ status.text }}</dd>
        </div>
        <div class="px-3 py-1.5">
          <dt class="font-sans text-[10px] text-graphite">scale</dt>
          <dd class="flex items-center gap-2">
            <span class="inline-block h-[5px] border-x border-b border-ink" :style="{ width: scaleBar.width }" />
            {{ scaleBar.label }}
          </dd>
        </div>
      </dl>
    </div>
  </div>
</template>

<style scoped>
.mark {
  position: absolute;
  left: 0;
  top: 0;
  white-space: nowrap;
  will-change: transform;
}

.mark > * {
  position: absolute;
}

.glyph {
  transform: translate(-50%, -50%);
}

/* keeps lettering readable where it crosses a stroke */
.halo {
  text-shadow:
    1px 0 theme('colors.paper'),
    -1px 0 theme('colors.paper'),
    0 1px theme('colors.paper'),
    0 -1px theme('colors.paper'),
    1px 1px theme('colors.paper'),
    -1px -1px theme('colors.paper'),
    1px -1px theme('colors.paper'),
    -1px 1px theme('colors.paper'),
    0 0 3px theme('colors.paper');
}

.name {
  left: 13px;
  top: -21px;
  font-family: theme('fontFamily.mono');
  font-size: 12px;
  font-weight: 500;
}

/* a dimension interrupts its line, as on any drawing */
.dimension {
  transform: translate(-50%, -50%);
  padding: 0 4px;
  background: theme('colors.paper');
  font-family: theme('fontFamily.mono');
  font-size: 11.5px;
  line-height: 16px;
}

.tick {
  font-family: theme('fontFamily.mono');
  font-size: 10.5px;
  color: theme('colors.bistre');
}

.tick-x {
  transform: translate(-50%, 5px);
}

.tick-y {
  transform: translate(calc(-100% - 6px), -50%);
}
</style>
