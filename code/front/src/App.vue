<script setup lang="ts">
import { onMounted } from 'vue'
import PlanView from './components/PlanView.vue'
import ReadingsPanel from './components/ReadingsPanel.vue'
import { networkState, serverAddress, startNetworkState } from './stores/state'

onMounted(startNetworkState)
</script>

<template>
  <div class="flex h-full w-full flex-col overflow-hidden lg:flex-row">
    <main class="relative min-h-0 min-w-0 flex-1">
      <PlanView
        :snapshot="networkState.snapshot"
        :trails="networkState.trails"
        :connected="networkState.connected"
        :demo="networkState.demo"
        :server-url="serverAddress()"
      />
    </main>

    <ReadingsPanel
      class="shrink-0 border-t border-ink max-lg:h-[42%] lg:w-[23rem] lg:border-l lg:border-t-0"
      :snapshot="networkState.snapshot"
      :spread="networkState.spread"
    />
  </div>
</template>
