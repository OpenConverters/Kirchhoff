<script setup>
// The engine log: every engine call that failed, with the engine's code. Ported from the OpenMagnetics
// WebFrontend's EngineLogPanel (same layout and behaviour: collapsed, a button at the bottom left with the
// failure count; expanded, a panel of level / module / message / count records with search, copy, clear and
// auto-scroll), in Kirchhoff's dark instrument style. Always available: no setting gates it. It sits above the
// part drawer, so a refusal raised while the drawer is open (a bound part the engine cannot simulate) is seen.
import { computed, nextTick, ref, watch } from 'vue'
import { engineDiagnostics as log } from '../stores/engineDiagnostics.js'

const searchQuery = ref('')
const autoScroll = ref(true)
const recordContainer = ref(null)
const copied = ref(false)

// Search reads every field a user would type: the call, the code, the reason, the message.
const filteredRecords = computed(() => {
  if (!searchQuery.value) return log.records
  const q = searchQuery.value.toLowerCase()
  return log.records.filter((r) =>
    [r.module, r.code, r.reason, r.message].some((f) => typeof f === 'string' && f.toLowerCase().includes(q)))
})

watch(() => log.records.length, () => {
  if (!autoScroll.value || !log.panelOpen) return
  nextTick(() => {
    const c = recordContainer.value
    if (c) c.scrollTop = c.scrollHeight
  })
})

function formatTime(timestamp) {
  return new Date(timestamp).toLocaleTimeString('en-GB', { hour12: false, hour: '2-digit', minute: '2-digit', second: '2-digit' })
}

function codeLabel(r) {
  if (!r.code) return 'no code'
  return [r.code, r.codeNumber !== null ? `#${r.codeNumber}` : null, r.reason].filter(Boolean).join(' · ')
}

async function copyToClipboard() {
  const text = filteredRecords.value.map((r) =>
    `[${formatTime(r.timestamp)}] [${r.level}] [${r.module}] [${codeLabel(r)}] ${r.message}${r.count > 1 ? ` (x${r.count})` : ''}`,
  ).join('\n')
  await navigator.clipboard.writeText(text)
  copied.value = true
  setTimeout(() => { copied.value = false }, 1200)
}
</script>

<template>
  <div v-if="log.panelOpen" class="engine-log-panel" data-testid="engine-log-panel">
    <div class="engine-log-header">
      <div class="engine-log-title">
        <span class="engine-log-glyph">⚙</span>
        ENGINE LOG
        <span class="engine-log-badge">
          {{ log.records.length }} records<span v-if="log.errorCount > 0" class="fault">, {{ log.errorCount }} errors</span>
        </span>
      </div>
      <div class="engine-log-controls">
        <button class="engine-log-btn" title="Clear" data-testid="engine-log-clear" @click="log.clearRecords()">clear</button>
        <button class="engine-log-btn" title="Copy all shown records" @click="copyToClipboard()">{{ copied ? 'copied' : 'copy' }}</button>
        <button class="engine-log-btn" title="Collapse" data-testid="engine-log-collapse" @click="log.panelOpen = false">▾</button>
      </div>
    </div>

    <div class="engine-log-toolbar">
      <input v-model="searchQuery" type="text" class="engine-log-search" placeholder="Search engine log…" />
      <label class="engine-log-autoscroll"><input v-model="autoScroll" type="checkbox"> auto-scroll</label>
    </div>

    <div ref="recordContainer" class="engine-log-body">
      <div v-if="filteredRecords.length === 0" class="engine-log-empty">No engine log records yet</div>
      <div v-for="record in filteredRecords" :key="record.id" class="engine-log-record"
           :class="`record-${record.level.toLowerCase()}`" data-testid="engine-log-record"
           :data-code="record.code ?? ''" :data-reason="record.reason ?? ''">
        <span class="engine-log-timestamp">{{ formatTime(record.timestamp) }}</span>
        <span class="engine-log-level">{{ record.level }}</span>
        <span class="engine-log-module">{{ record.module }}</span>
        <div class="engine-log-text">
          <span class="engine-log-code" data-testid="engine-log-code">{{ codeLabel(record) }}</span>
          <pre class="engine-log-message">{{ record.message }}<span v-if="record.count > 1" class="engine-log-count"> (x{{ record.count }})</span></pre>
        </div>
      </div>
    </div>
  </div>

  <button
    v-else
    class="engine-log-toggle"
    :class="{ 'has-errors': log.errorCount > 0 }"
    data-testid="engine-log-toggle"
    title="Engine log (failed engine calls)"
    @click="log.panelOpen = true"
  >
    <span class="engine-log-glyph">⚙</span>
    <span v-if="log.errorCount > 0" class="engine-log-count-badge" data-testid="engine-log-count">{{ log.errorCount }}</span>
  </button>
</template>

<style scoped>
/* Above the part drawer (z 40/41) and the maximised panes, like the OpenMagnetics panel (9997). */
.engine-log-panel {
  position: fixed;
  bottom: 0;
  left: 0;
  width: min(100vw, 900px);
  height: 280px;
  background: linear-gradient(180deg, var(--kh-panel-hi), var(--kh-bg-deep));
  border-top: 2px solid var(--kh-amber);
  border-right: 1px solid var(--kh-line);
  box-shadow: 0 -12px 40px rgba(var(--kh-shadow-rgb), 0.6);
  z-index: 9997;
  display: flex;
  flex-direction: column;
  font-family: var(--kh-mono);
  font-size: 0.8rem;
  color: var(--kh-ink);
}

.engine-log-header {
  display: flex;
  justify-content: space-between;
  align-items: center;
  padding: 0.45rem 1rem;
  background: rgba(var(--kh-shadow-rgb), 0.3);
  border-bottom: 1px solid var(--kh-line-soft);
}

.engine-log-title {
  display: flex;
  align-items: center;
  gap: 0.5rem;
  color: var(--kh-amber);
  font-weight: 600;
  letter-spacing: 0.12em;
}

.engine-log-badge {
  font-size: 0.72rem;
  font-weight: 400;
  letter-spacing: normal;
  color: var(--kh-ink-dim);
}

.fault { color: var(--kh-fault); }

.engine-log-controls { display: flex; gap: 0.5rem; }

.engine-log-btn {
  background: transparent;
  border: 1px solid var(--kh-line);
  color: var(--kh-ink);
  padding: 0.2rem 0.55rem;
  border-radius: 3px;
  cursor: pointer;
  font-family: inherit;
  font-size: 0.75rem;
}

.engine-log-btn:hover {
  background: rgba(var(--kh-amber-rgb), 0.08);
  border-color: var(--kh-amber);
}

.engine-log-toolbar {
  display: flex;
  gap: 0.5rem;
  padding: 0.45rem 1rem;
  background: rgba(var(--kh-shadow-rgb), 0.2);
  border-bottom: 1px solid var(--kh-line-soft);
  align-items: center;
}

.engine-log-search {
  flex: 1;
  background: var(--kh-field-bg);
  border: 1px solid var(--kh-line);
  color: var(--kh-ink);
  padding: 0.25rem 0.5rem;
  border-radius: 3px;
  font-family: inherit;
  font-size: 0.78rem;
}

.engine-log-search:focus { outline: none; border-color: var(--kh-amber); }

.engine-log-autoscroll {
  display: flex;
  align-items: center;
  gap: 0.25rem;
  color: var(--kh-ink-dim);
  font-size: 0.75rem;
  cursor: pointer;
}

.engine-log-body {
  flex: 1;
  overflow-y: auto;
  padding: 0.5rem;
}

.engine-log-empty {
  text-align: center;
  color: var(--kh-ink-dim);
  padding: 2rem;
}

.engine-log-record {
  display: flex;
  gap: 0.6rem;
  padding: 0.3rem 0.5rem;
  border-radius: 3px;
  margin-bottom: 1px;
  align-items: flex-start;
}

.engine-log-record:hover { background: rgba(var(--kh-amber-rgb), 0.05); }

.record-error { background: rgba(var(--kh-fault-rgb), 0.08); }

.engine-log-timestamp {
  color: var(--kh-ink-dim);
  font-size: 0.72rem;
  white-space: nowrap;
}

.engine-log-level {
  font-size: 0.68rem;
  font-weight: 600;
  min-width: 52px;
  color: var(--kh-fault);
}

.engine-log-module {
  font-size: 0.7rem;
  color: var(--kh-cyan);
  white-space: nowrap;
}

.engine-log-text { flex: 1; min-width: 0; display: flex; flex-direction: column; gap: 0.15rem; }

.engine-log-code {
  font-size: 0.7rem;
  color: var(--kh-amber);
  word-break: break-all;
}

.engine-log-message {
  margin: 0;
  color: var(--kh-ink);
  white-space: pre-wrap;
  word-break: break-word;
  font-size: 0.76rem;
  font-family: inherit;
}

.engine-log-count { color: var(--kh-ink-dim); }

.engine-log-glyph { font-size: 1.05rem; line-height: 1; }

.engine-log-toggle {
  position: fixed;
  bottom: 20px;
  left: 20px;
  width: 44px;
  height: 44px;
  border-radius: 50%;
  background: var(--kh-panel-hi);
  border: 1px solid var(--kh-line);
  color: var(--kh-ink-dim);
  cursor: pointer;
  z-index: 9997;
  display: flex;
  align-items: center;
  justify-content: center;
  box-shadow: 0 2px 12px rgba(var(--kh-shadow-rgb), 0.5);
}

.engine-log-toggle:hover { border-color: var(--kh-amber); color: var(--kh-amber); }

.engine-log-toggle.has-errors {
  border-color: var(--kh-fault);
  color: var(--kh-fault);
  box-shadow: 0 0 14px rgba(var(--kh-fault-rgb), 0.45);
}

.engine-log-count-badge {
  position: absolute;
  top: -5px;
  right: -5px;
  background: var(--kh-fault);
  color: var(--kh-on-amber);
  font-size: 0.68rem;
  min-width: 20px;
  height: 20px;
  padding: 0 4px;
  border-radius: 10px;
  display: flex;
  align-items: center;
  justify-content: center;
  font-weight: 700;
}
</style>
