<script setup lang="ts">
import { computed, ref } from 'vue'
import { anchorName, droneNames } from '../naming'
import { altitudeKey, axisKey, linkKey, rangeKey } from '../stores/history'
import { updateAnchors } from '../stores/state'
import type { Snapshot, SnapshotAnchor } from '../types'

const props = defineProps<{
  snapshot: Snapshot | null
  spread: Map<string, number>
}>()

const STALE_SECONDS = 5
const AXES = ['x', 'y', 'z'] as const

const anchors = computed(() => {
  const layout = new Map((props.snapshot?.layout ?? []).map((point) => [point.address, point]))
  return [...(props.snapshot?.anchors ?? [])]
    .sort((a, b) => a.address - b.address)
    .map((anchor) => ({ ...anchor, at: layout.get(anchor.address) }))
})

const links = computed(() => props.snapshot?.links ?? [])

const firmware = computed(() => props.snapshot?.firmware ?? null)
const update = computed(() => props.snapshot?.update ?? null)
const updating = computed(() => update.value !== null && update.value.finishedAt === null)
const behind = computed(() => anchors.value.filter((anchor) => anchor.current === false))
const refused = ref('')

const startUpdate = async () => {
  refused.value = (await updateAnchors()) ?? ''
}

const firmwareState = (anchor: SnapshotAnchor) => {
  const job = update.value?.anchors.find((entry) => entry.address === anchor.address)

  if (job && updating.value) {
    if (job.state === 'queued') return { text: 'waiting its turn', fault: false }
    if (job.state === 'sent') return { text: 'update requested', fault: false }
    if (job.state === 'downloading') return { text: `updating ${job.progress} %`, fault: false }
    if (job.state === 'restarting') return { text: 'restarting', fault: false }
  }
  if (job?.state === 'failed') return { text: 'update failed', fault: true }

  if (anchor.hash === null) return { text: 'needs one flash over serial', fault: false }
  if (anchor.current === false) return { text: `${anchor.hash.slice(0, 8)}, behind`, fault: true }
  return { text: anchor.hash.slice(0, 8), fault: false }
}

const expectedLinks = computed(() => {
  const count = anchors.value.length
  return (count * (count - 1)) / 2
})

const drones = computed(() => {
  const tags = props.snapshot?.tags ?? []
  const names = droneNames(tags)
  return tags
    .map((tag) => ({ ...tag, name: names.get(tag.eui) ?? '' }))
    .sort((a, b) => a.eui.localeCompare(b.eui))
})

const seconds = (at: number) => Math.max(0, Math.round(((props.snapshot?.at ?? at) - at) / 1000))
const age = (at: number) => (seconds(at) < 1 ? 'now' : `${seconds(at)} s`)

const metres = (value: number | undefined) => (value === undefined ? '' : value.toFixed(2))
const signed = (value: number) => `${value < 0 ? '-' : '+'}${Math.abs(value).toFixed(2)}`
const wander = (key: string) => {
  const deviation = props.spread.get(key)
  return deviation === undefined ? '' : `±${deviation.toFixed(2)}`
}
</script>

<template>
  <aside class="flex flex-col overflow-y-auto bg-paper">
    <section class="border-b border-ink px-4 py-3">
      <h2 class="flex items-baseline justify-between text-[13px] font-semibold">
        Anchors
        <span class="font-mono text-[11px] font-normal text-graphite">{{ anchors.length }}</span>
      </h2>

      <p v-if="anchors.length === 0" class="mt-1 text-[12px] leading-snug text-graphite">
        None yet. An anchor announces itself over UDP 7051 when it boots.
      </p>

      <table v-else class="mt-2 w-full font-mono text-[12px] tabular-nums">
        <thead>
          <tr class="text-[10.5px] text-graphite">
            <th class="w-9" />
            <th class="pb-1 text-right font-normal">x</th>
            <th class="pb-1 text-right font-normal">y</th>
            <th class="pb-1 text-right font-normal">z</th>
            <th class="w-16 pb-1 text-right font-normal">seen</th>
          </tr>
        </thead>
        <tbody v-for="anchor in anchors" :key="anchor.id" class="border-t border-hair">
          <tr>
            <td class="pt-1.5 font-medium">{{ anchorName(anchor.address) }}</td>
            <td class="pt-1.5 text-right">{{ metres(anchor.at?.x) }}</td>
            <td class="pt-1.5 text-right">{{ metres(anchor.at?.y) }}</td>
            <td class="pt-1.5 text-right">{{ metres(anchor.at?.z) }}</td>
            <td
              class="pt-1.5 text-right"
              :class="seconds(anchor.lastSeen) > STALE_SECONDS ? 'text-fault' : ''"
            >
              {{ age(anchor.lastSeen) }}
            </td>
          </tr>
          <tr>
            <td colspan="5" class="pb-1.5 text-[10.5px] text-graphite">
              <div class="flex flex-wrap justify-between gap-x-2">
                <span class="whitespace-nowrap"><span v-if="anchor.main" class="text-ink">main, </span>{{ anchor.id }}, {{ anchor.ip }}</span>
                <span class="whitespace-nowrap" :class="firmwareState(anchor).fault ? 'text-fault' : ''">{{ firmwareState(anchor).text }}</span>
              </div>
            </td>
          </tr>
        </tbody>
      </table>

      <div v-if="firmware && anchors.length > 0" class="mt-1 border-t border-hair pt-2 text-[11px] leading-snug text-graphite">
        <div class="flex items-center justify-between gap-3">
          <span>
            Firmware on offer
            <span class="font-mono text-[10.5px] text-ink">{{ firmware.hash.slice(0, 8) }}</span>,
            built {{ firmware.built }}
          </span>
          <button
            v-if="behind.length > 0 && !updating"
            type="button"
            class="shrink-0 border border-ink px-2.5 py-1 text-[12px] text-ink hover:bg-hair"
            @click="startUpdate"
          >
            Update {{ behind.length }} {{ behind.length === 1 ? 'anchor' : 'anchors' }}
          </button>
        </div>
        <p v-if="update?.error" class="mt-1 text-fault">Update stopped, {{ update.error }}.</p>
        <p v-else-if="refused" class="mt-1 text-fault">{{ refused }}</p>
      </div>
    </section>

    <section class="border-b border-ink px-4 py-3">
      <h2 class="flex items-baseline justify-between text-[13px] font-semibold">
        Distances between anchors
        <span v-if="expectedLinks > 0" class="font-mono text-[11px] font-normal text-graphite">
          {{ links.length }} of {{ expectedLinks }}
        </span>
      </h2>

      <p v-if="links.length === 0" class="mt-1 text-[12px] leading-snug text-graphite">
        Nothing measured yet. Anchors range each other every few seconds.
      </p>

      <table v-else class="mt-2 w-full font-mono text-[12px] tabular-nums">
        <thead>
          <tr class="text-[10.5px] text-graphite">
            <th />
            <th class="pb-1 text-right font-normal">metres</th>
            <th class="pb-1 text-right font-normal">spread</th>
            <th class="pb-1 text-right font-normal">sight</th>
            <th class="w-12 pb-1 text-right font-normal">age</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="link in links" :key="`${link.a}-${link.b}`" class="border-t border-hair">
            <td class="py-1 font-medium">{{ anchorName(link.a) }}-{{ anchorName(link.b) }}</td>
            <td class="py-1 text-right">{{ link.distance.toFixed(2) }}</td>
            <td class="py-1 text-right text-graphite">{{ wander(linkKey(link.a, link.b)) }}</td>
            <td class="py-1 text-right" :class="link.los ? 'text-graphite' : 'text-fault'">
              {{ link.los ? 'clear' : 'blocked' }}
            </td>
            <td class="py-1 text-right text-graphite">{{ age(link.at) }}</td>
          </tr>
        </tbody>
      </table>
    </section>

    <section class="border-b border-ink px-4 py-3">
      <h2 class="flex items-baseline justify-between text-[13px] font-semibold">
        Drones
        <span class="font-mono text-[11px] font-normal text-graphite">{{ drones.length }}</span>
      </h2>

      <p v-if="drones.length === 0" class="mt-1 text-[12px] leading-snug text-graphite">
        No tag is ranging.
      </p>

      <div v-for="drone in drones" :key="drone.eui" class="mt-2 border-t border-hair pt-2">
        <div class="flex items-baseline justify-between font-mono">
          <span class="text-[12px] font-medium text-pen">{{ drone.name }}</span>
          <span class="text-[10.5px] text-graphite">{{ drone.eui }}</span>
        </div>

        <template v-if="drone.position">
          <div class="mt-2 grid grid-cols-3 font-mono tabular-nums">
            <div v-for="axis in AXES" :key="axis">
              <div class="text-[10.5px] text-graphite">{{ axis }}</div>
              <div class="text-[20px] leading-6">{{ drone.position[axis].toFixed(2) }}</div>
              <div class="h-4 text-[10.5px] text-graphite">{{ wander(axisKey(drone.eui, axis)) }}</div>
            </div>
          </div>
          <p class="mt-1 text-[11px] leading-snug text-graphite">
            Solved from {{ drone.position.used }} anchors.
            <template v-if="drone.position.zAssumed">
              They share a plane, so the drone is taken to be above it.
            </template>
          </p>
        </template>
        <p v-else class="mt-1 text-[12px] leading-snug text-graphite">
          No position. It takes three clear distances and a solved layout.
        </p>

        <div v-if="drone.telemetry" class="mt-2 grid grid-cols-3 border-t border-hair pt-2 font-mono tabular-nums">
          <div v-if="drone.telemetry.altitude !== null">
            <div class="text-[10.5px] text-graphite">barometer</div>
            <div class="text-[14px] leading-5">{{ signed(drone.telemetry.altitude) }} m</div>
            <div class="h-4 text-[10.5px] text-graphite">{{ wander(altitudeKey(drone.eui)) }}</div>
          </div>
          <div v-if="drone.telemetry.battery !== null">
            <div class="text-[10.5px] text-graphite">battery</div>
            <div class="text-[14px] leading-5">{{ drone.telemetry.battery.toFixed(2) }} V</div>
          </div>
        </div>

        <table class="mt-2 w-full font-mono text-[12px] tabular-nums">
          <tbody>
            <tr v-for="range in drone.ranges" :key="range.anchor" class="border-t border-hair">
              <td class="py-1 font-medium">{{ anchorName(range.anchor) }}</td>
              <td class="py-1 text-right">{{ range.distance.toFixed(2) }}</td>
              <td class="py-1 text-right text-graphite">{{ wander(rangeKey(drone.eui, range.anchor)) }}</td>
              <td class="py-1 text-right" :class="range.los ? 'text-graphite' : 'text-fault'">
                {{ range.los ? 'clear' : 'blocked' }}
              </td>
              <td class="w-12" />
            </tr>
          </tbody>
        </table>
      </div>
    </section>

    <section class="mt-auto px-4 py-3 text-[11px] leading-relaxed text-graphite">
      <h2 class="text-[12px] font-semibold text-ink">Notes</h2>
      <ol class="mt-1 list-decimal space-y-0.5 pl-4">
        <li>All lengths in metres, from two way ranging, not signal strength.</li>
        <li>
          Nothing is configured by hand. The frame comes from the anchors ranging each other: the
          first sits at the origin, the second on the x axis.
        </li>
        <li>A dashed stroke, or "blocked", is a measurement taken without a clear line of sight.</li>
        <li>
          The barometer reads the height above where the drone was switched on, and comes over UWB
          with the battery. It is not used for the position.
        </li>
        <li>
          Spread is the standard deviation over the last ten seconds, one minute between anchors.
          The dots behind a drone are where it was during those ten seconds.
        </li>
      </ol>
    </section>
  </aside>
</template>
