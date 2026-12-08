import {
  SIM_VERSION,
  FIXED_DT,
  BENCHMARK_PROFILES,
  SCENARIOS,
  METRIC_DEFINITIONS,
  parseSeed,
  runBenchmarkSuite,
} from './sim-engine.js?v=0.6.1-public.1';

/**
 * Simulacra Twin v0.5 — Benchmark Lab Controller & Analytics Dashboard
 *
 * Completely independent of Three.js and WebGL: loads directly via its own
 * <script type="module"> entry point so headless benchmarking remains 100%
 * operational even when WebGL or external CDN assets are unavailable.
 */

let latestResult = null;
let isRunning = false;
let initialized = false;

function fmt(val, decimals = 1) {
  if (val === null || val === undefined || !Number.isFinite(val)) return '—';
  return Number(val).toFixed(decimals);
}

function escapeHtml(str) {
  return String(str)
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

function triggerDownload(filename, content, mimeType) {
  const blob = new Blob([content], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

export function buildCsvExport(result) {
  const metricKeys = METRIC_DEFINITIONS.map((m) => m.key);
  const headers = [
    'experiment_id',
    'simulation_version',
    'timestamp_utc',
    'benchmark_profile',
    'scenario_key',
    'scenario_label',
    'fleet_size',
    'policy',
    'effective_max_speed_mps',
    'base_seed',
    'trial_seed',
    'trial_number',
    'timestep_sec',
    'duration_sec',
    ...metricKeys,
  ];

  const rows = [headers.join(',')];
  for (const t of result.allTrials) {
    const vals = [
      result.experimentId,
      `"${result.simulationVersion}"`,
      result.timestamp,
      t.benchmarkProfile,
      result.config.scenarioKey,
      `"${result.config.scenarioLabel}"`,
      t.fleetSize,
      t.policyLabel,
      t.effectiveMaxSpeedMps,
      t.baseSeed,
      t.trialSeed,
      t.trialNumber,
      t.timestepSec,
      t.durationSec,
      ...metricKeys.map((k) => t.metrics[k]),
    ];
    rows.push(vals.join(','));
  }
  return rows.join('\n') + '\n';
}

export function buildJsonExport(result) {
  const payload = {
    experimentId: result.experimentId,
    simulationVersion: result.simulationVersion,
    timestamp: result.timestamp,
    config: result.config,
    metricDefinitions: METRIC_DEFINITIONS,
    summaryByPolicy: Object.fromEntries(
      Object.entries(result.byPolicy).map(([k, p]) => [
        k,
        {
          policyLabel: p.policyLabel,
          benchmarkProfile: p.benchmarkProfile,
          effectiveMaxSpeedMps: p.effectiveMaxSpeedMps,
          trialCount: p.trialCount,
          summary: p.summary,
          avgTimeline: p.avgTimeline,
        },
      ])
    ),
    trials: result.allTrials,
  };
  return JSON.stringify(payload, null, 2) + '\n';
}

// ============================================================================
// HIDPI CANVAS CHART RENDERERS (Zero external dependencies)
// ============================================================================
function setupHiDpiCanvas(canvas, cssHeight = 250) {
  const parentW = Math.max(280, Math.floor(canvas.parentElement.clientWidth - 28));
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  canvas.style.width = `${parentW}px`;
  canvas.style.height = `${cssHeight}px`;
  canvas.width = Math.round(parentW * dpr);
  canvas.height = Math.round(cssHeight * dpr);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w: parentW, h: cssHeight };
}

function drawLegend(ctx, policyList, rightX, topY) {
  ctx.font = '600 10.5px -apple-system, BlinkMacSystemFont, Inter, sans-serif';
  ctx.textBaseline = 'middle';
  ctx.textAlign = 'left';

  let totalW = 0;
  const items = policyList.map((p) => {
    const tw = ctx.measureText(p.policyLabel).width;
    const itemW = 14 + tw + 14;
    totalW += itemW;
    return { p, itemW };
  });

  let x = rightX - totalW + 14;
  for (const { p, itemW } of items) {
    ctx.fillStyle = p.color;
    ctx.beginPath();
    ctx.arc(x + 4, topY, 4, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = '#cbd5e1';
    ctx.fillText(p.policyLabel, x + 12, topY);
    x += itemW;
  }
}

function drawGroupedBarChart(canvas, policyList, metricsSpec, normalizePerGroup = false) {
  const { ctx, w, h } = setupHiDpiCanvas(canvas, 255);
  ctx.clearRect(0, 0, w, h);

  const pad = { top: 28, right: 16, bottom: 44, left: normalizePerGroup ? 44 : 50 };
  const plotW = w - pad.left - pad.right;
  const plotH = h - pad.top - pad.bottom;

  const groupMaxes = metricsSpec.map((m) => {
    let mx = 0;
    for (const p of policyList) {
      const s = p.summary[m.key];
      mx = Math.max(mx, s.mean + s.stdDev);
    }
    return mx > 0 ? mx * 1.24 : 1;
  });
  const globalMax = Math.max(...groupMaxes, 1);

  ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
  ctx.fillStyle = '#94a3b8';
  ctx.font = '10px -apple-system, BlinkMacSystemFont, Inter, sans-serif';
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';

  const ticks = 4;
  for (let i = 0; i <= ticks; i++) {
    const frac = i / ticks;
    const y = pad.top + plotH * (1 - frac);
    ctx.beginPath();
    ctx.moveTo(pad.left, y);
    ctx.lineTo(w - pad.right, y);
    ctx.stroke();

    const lbl = normalizePerGroup
      ? `${Math.round(frac * 100)}%`
      : (globalMax * frac).toFixed(globalMax < 10 ? 1 : 0);
    ctx.fillText(lbl, pad.left - 7, y);
  }

  const groupCount = metricsSpec.length;
  const groupW = plotW / groupCount;
  const barGap = 4;
  const innerPad = Math.min(18, groupW * 0.14);
  const availW = Math.max(12, groupW - innerPad * 2);
  const barW = Math.max(8, Math.min(34, (availW - barGap * (policyList.length - 1)) / policyList.length));
  const totalBarsW = barW * policyList.length + barGap * (policyList.length - 1);

  metricsSpec.forEach((m, gi) => {
    const gx = pad.left + gi * groupW + (groupW - totalBarsW) / 2;
    const scaleMax = normalizePerGroup ? groupMaxes[gi] : globalMax;

    policyList.forEach((p, pi) => {
      const stat = p.summary[m.key];
      const val = stat.mean;
      const barH = Math.max(2, (val / scaleMax) * plotH);
      const bx = gx + pi * (barW + barGap);
      const by = pad.top + plotH - barH;

      ctx.fillStyle = p.color;
      ctx.globalAlpha = 0.86;
      ctx.beginPath();
      ctx.roundRect ? ctx.roundRect(bx, by, barW, barH, [4, 4, 0, 0]) : ctx.rect(bx, by, barW, barH);
      ctx.fill();
      ctx.globalAlpha = 1;

      let labelAnchorY = by;
      if (p.trialCount > 1 && stat.stdDev > 0) {
        const yTop = Math.max(pad.top, pad.top + plotH - ((val + stat.stdDev) / scaleMax) * plotH);
        const yBot = Math.min(pad.top + plotH, pad.top + plotH - (Math.max(0, val - stat.stdDev) / scaleMax) * plotH);
        const cx = bx + barW / 2;
        ctx.strokeStyle = '#f8fafc';
        ctx.lineWidth = 1.25;
        ctx.beginPath();
        ctx.moveTo(cx, yTop);
        ctx.lineTo(cx, yBot);
        ctx.moveTo(cx - 3.5, yTop);
        ctx.lineTo(cx + 3.5, yTop);
        ctx.moveTo(cx - 3.5, yBot);
        ctx.lineTo(cx + 3.5, yBot);
        ctx.stroke();
        labelAnchorY = Math.min(by, yTop);
      }

      ctx.fillStyle = '#e2e8f0';
      ctx.font = '600 9.5px -apple-system, BlinkMacSystemFont, Inter, sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'bottom';
      const formattedVal = val >= 100 ? val.toFixed(0) : val.toFixed(m.decimals ?? 1);
      ctx.fillText(formattedVal, bx + barW / 2, Math.max(pad.top + 10, labelAnchorY - 4));
    });

    ctx.fillStyle = '#cbd5e1';
    ctx.font = '600 10.5px -apple-system, BlinkMacSystemFont, Inter, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    ctx.fillText(m.shortLabel, pad.left + gi * groupW + groupW / 2, pad.top + plotH + 8);
    if (m.unit) {
      ctx.fillStyle = '#64748b';
      ctx.font = '10px -apple-system, BlinkMacSystemFont, Inter, sans-serif';
      ctx.fillText(`(${m.unit})`, pad.left + gi * groupW + groupW / 2, pad.top + plotH + 22);
    }
  });

  drawLegend(ctx, policyList, w - pad.right, 10);
}

function drawThroughputLineChart(canvas, policyList, durationSec) {
  const { ctx, w, h } = setupHiDpiCanvas(canvas, 255);
  ctx.clearRect(0, 0, w, h);

  const pad = { top: 28, right: 18, bottom: 36, left: 48 };
  const plotW = w - pad.left - pad.right;
  const plotH = h - pad.top - pad.bottom;

  let maxY = 1.0;
  for (const p of policyList) {
    for (const pt of p.avgTimeline) {
      maxY = Math.max(maxY, pt.throughputPerMin);
    }
  }
  maxY = Math.ceil(maxY * 1.15 * 2) / 2;

  ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
  ctx.fillStyle = '#94a3b8';
  ctx.font = '10px -apple-system, BlinkMacSystemFont, Inter, sans-serif';
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';

  for (let i = 0; i <= 4; i++) {
    const frac = i / 4;
    const y = pad.top + plotH * (1 - frac);
    ctx.beginPath();
    ctx.moveTo(pad.left, y);
    ctx.lineTo(w - pad.right, y);
    ctx.stroke();
    ctx.fillText((maxY * frac).toFixed(1), pad.left - 8, y);
  }

  ctx.textAlign = 'center';
  ctx.textBaseline = 'top';
  const xTicks = 5;
  for (let i = 0; i <= xTicks; i++) {
    const frac = i / xTicks;
    const x = pad.left + plotW * frac;
    ctx.beginPath();
    ctx.moveTo(x, pad.top);
    ctx.lineTo(x, pad.top + plotH);
    ctx.stroke();
    ctx.fillText(`${Math.round(durationSec * frac)}s`, x, pad.top + plotH + 8);
  }

  ctx.save();
  ctx.translate(13, pad.top + plotH / 2);
  ctx.rotate(-Math.PI / 2);
  ctx.textAlign = 'center';
  ctx.fillStyle = '#64748b';
  ctx.font = '10px -apple-system, BlinkMacSystemFont, Inter, sans-serif';
  ctx.fillText('orders / min', 0, 0);
  ctx.restore();

  for (const p of policyList) {
    if (!p.avgTimeline || p.avgTimeline.length === 0) continue;
    ctx.strokeStyle = p.color;
    ctx.lineWidth = 2.4;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    p.avgTimeline.forEach((pt, idx) => {
      const x = pad.left + (pt.timeSec / durationSec) * plotW;
      const y = pad.top + plotH - (pt.throughputPerMin / maxY) * plotH;
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    ctx.fillStyle = p.color;
    const step = Math.max(1, Math.floor(p.avgTimeline.length / 10));
    p.avgTimeline.forEach((pt, idx) => {
      if (idx % step !== 0 && idx !== p.avgTimeline.length - 1) return;
      const x = pad.left + (pt.timeSec / durationSec) * plotW;
      const y = pad.top + plotH - (pt.throughputPerMin / maxY) * plotH;
      ctx.beginPath();
      ctx.arc(x, y, 3, 0, Math.PI * 2);
      ctx.fill();
    });
  }

  drawLegend(ctx, policyList, w - pad.right, 10);
}

// ============================================================================
// RESULTS DASHBOARD RENDERER
// ============================================================================
function renderBenchmarkResults(result) {
  const emptyEl = document.getElementById('bench-empty');
  const resultsEl = document.getElementById('bench-results');
  const exportCsvBtn = document.getElementById('btn-export-csv');
  const exportJsonBtn = document.getElementById('btn-export-json');

  emptyEl.style.display = 'none';
  resultsEl.style.display = 'flex';
  exportCsvBtn.disabled = false;
  exportJsonBtn.disabled = false;

  const policyList = result.config.policiesTested.map((k) => result.byPolicy[k]);

  // 1. Meta banner
  document.getElementById('bench-meta-summary').innerHTML = `
    <span><strong>Experiment ID:</strong> ${escapeHtml(result.experimentId)}</span>
    <span><strong>Profile:</strong> ${escapeHtml(result.config.benchmarkProfileLabel)}</span>
    <span><strong>Scenario:</strong> ${escapeHtml(result.config.scenarioLabel)}</span>
    <span><strong>Fleet:</strong> ${result.config.fleetSize} AMR${result.config.fleetSize > 1 ? 's' : ''}</span>
    <span><strong>Duration:</strong> ${result.config.durationSec}s (dt=${result.config.timestepSec}s)</span>
    <span><strong>Seed:</strong> ${result.config.baseSeed} · <strong>Trials:</strong> ${result.config.trials}</span>
  `;

  // 2. Side-by-side policy KPI cards
  const cardsEl = document.getElementById('bench-policy-cards');
  cardsEl.innerHTML = policyList
    .map((p) => {
      const s = p.summary;
      const sd = (stat, d) => (p.trialCount > 1 ? ` <small>±${fmt(stat.stdDev, d)}</small>` : '');
      return `
        <div class="bench-policy-card" style="border-top: 3px solid ${p.color};">
          <div class="bpc-header">
            <span class="bpc-name" style="color:${p.color}">${escapeHtml(p.policyLabel)} Policy</span>
            <span class="bpc-trials">${fmt(p.effectiveMaxSpeedMps, 2)} m/s · ${p.trialCount} trial${p.trialCount > 1 ? 's' : ''}</span>
          </div>
          <div class="bpc-grid">
            <div class="bpc-kpi">
              <div class="bpc-kpi-lbl">Throughput</div>
              <div class="bpc-kpi-val">${fmt(s.throughputPerMin.mean, 2)}${sd(s.throughputPerMin, 2)} <span>/min</span></div>
            </div>
            <div class="bpc-kpi">
              <div class="bpc-kpi-lbl">SLA Adherence (OnTime/Late)</div>
              <div class="bpc-kpi-val">${fmt(s.slaAdherencePct.mean, 1)}% <span>(${fmt(s.ordersCompletedOnTime.mean, 1)}/${fmt(s.ordersCompletedLate.mean, 1)})</span></div>
            </div>
            <div class="bpc-kpi">
              <div class="bpc-kpi-lbl">OBB Overlaps (Ticks)</div>
              <div class="bpc-kpi-val ${s.overlapEvents.mean > 0 ? 'val-red' : 'val-green'}">${fmt(s.overlapEvents.mean, 1)} <span>(${fmt(s.overlapPairTicks.mean, 0)}t)</span></div>
            </div>
            <div class="bpc-kpi">
              <div class="bpc-kpi-lbl">Safety / NearMiss</div>
              <div class="bpc-kpi-val">${fmt(s.safetyBoundaryViolations.mean, 1)} <span>/ ${fmt(s.nearMissEvents.mean, 1)}</span></div>
            </div>
            <div class="bpc-kpi">
              <div class="bpc-kpi-lbl">Rec (HW/DL/RR)</div>
              <div class="bpc-kpi-val">${fmt(s.hardwareRepairMeanSec.mean, 1)}/${fmt(s.deadlockRecoveryMeanSec.mean, 1)}/${fmt(s.rerouteRecoveryMeanSec.mean, 1)}<span>s</span></div>
            </div>
            <div class="bpc-kpi">
              <div class="bpc-kpi-lbl">Excl. Utilisation</div>
              <div class="bpc-kpi-val">${fmt(s.robotUtilisationPct.mean, 1)}%${sd(s.robotUtilisationPct, 1)}</div>
            </div>
          </div>
        </div>
      `;
    })
    .join('');

  // 3. Charts
  drawCharts(result);

  // 4. Statistical summary table (Mean, SD, Range across repeated trials)
  const tableEl = document.getElementById('bench-summary-table');
  const headerCols = policyList
    .map(
      (p) =>
        `<th style="color:${p.color}">${escapeHtml(p.policyLabel)}<div class="th-sub">${fmt(p.effectiveMaxSpeedMps, 2)} m/s · Mean ± SD (Min–Max)</div></th>`
    )
    .join('');

  const bodyRows = METRIC_DEFINITIONS.map((m) => {
    const cells = policyList
      .map((p) => {
        const st = p.summary[m.key];
        const d = m.decimals;
        const rangeStr = p.trialCount > 1 ? ` <span class="td-range">(${fmt(st.min, d)}–${fmt(st.max, d)})</span>` : '';
        const sdStr = p.trialCount > 1 ? ` ± ${fmt(st.stdDev, d)}` : '';
        return `<td><strong>${fmt(st.mean, d)}</strong>${sdStr}${rangeStr}</td>`;
      })
      .join('');
    return `
      <tr>
        <td><div class="td-metric">${escapeHtml(m.label)}</div></td>
        <td class="td-unit">${escapeHtml(m.unit)}</td>
        ${cells}
      </tr>
    `;
  }).join('');

  tableEl.innerHTML = `
    <thead>
      <tr>
        <th>Metric</th>
        <th>Unit</th>
        ${headerCols}
      </tr>
    </thead>
    <tbody>${bodyRows}</tbody>
  `;
}

function drawCharts(result) {
  if (!result) return;
  const policyList = result.config.policiesTested.map((k) => result.byPolicy[k]);

  const perfCanvas = document.getElementById('chart-performance');
  const lineCanvas = document.getElementById('chart-throughput-time');
  const safetyCanvas = document.getElementById('chart-congestion-recovery');

  if (perfCanvas) {
    drawGroupedBarChart(
        perfCanvas,
        policyList,
        [
          { key: 'throughputPerMin', shortLabel: 'Throughput', unit: 'orders/min', decimals: 2 },
          { key: 'tasksCompleted', shortLabel: 'Orders Done', unit: 'count', decimals: 1 },
          { key: 'slaAdherencePct', shortLabel: 'SLA Adh.', unit: '%', decimals: 1 },
          { key: 'robotUtilisationPct', shortLabel: 'Excl. Util', unit: '%', decimals: 1 },
          { key: 'orderLeadTimeMeanSec', shortLabel: 'Lead Time', unit: 's', decimals: 1 },
        ],
        true
      );
  }

  if (lineCanvas) {
    drawThroughputLineChart(lineCanvas, policyList, result.config.durationSec);
  }

  if (safetyCanvas) {
    drawGroupedBarChart(
      safetyCanvas,
      policyList,
      [
        { key: 'overlapEvents', shortLabel: 'Overlaps', unit: 'events', decimals: 1 },
        { key: 'safetyBoundaryViolations', shortLabel: 'Safety Viol', unit: 'events', decimals: 1 },
        { key: 'nearMissEvents', shortLabel: 'Near Miss', unit: 'events', decimals: 1 },
        { key: 'congestionWaitSec', shortLabel: 'Wait Time', unit: 's', decimals: 0 },
        { key: 'deadlocksResolved', shortLabel: 'DL Cycles', unit: 'resolved', decimals: 1 },
        { key: 'rerouteRecoveryMeanSec', shortLabel: 'Reroute Rec', unit: 's', decimals: 2 },
      ],
      true
    );
  }
}

function renderMetricGlossary() {
  const glossaryEl = document.getElementById('bench-metric-glossary');
  if (!glossaryEl) return;
  glossaryEl.innerHTML = METRIC_DEFINITIONS.map(
    (m) => `
      <div class="glossary-item">
        <div class="glossary-head">
          <strong>${escapeHtml(m.label)}</strong>
          <span class="glossary-unit">${escapeHtml(m.unit)}</span>
        </div>
        <p>${escapeHtml(m.formula)}</p>
      </div>
    `
  ).join('');
}

// ============================================================================
// INITIALIZE BENCHMARK LAB UI & EVENTS (Decoupled from Three.js / WebGL)
// ============================================================================
export function initBenchmarkLab() {
  if (initialized) return;
  const scenarioSelect = document.getElementById('bench-scenario');
  if (!scenarioSelect) return;
  initialized = true;

  const scenarioDescEl = document.getElementById('bench-scenario-desc');
  const profileSelect = document.getElementById('bench-profile');
  const profileDescEl = document.getElementById('bench-profile-desc');
  const fleetSelect = document.getElementById('bench-fleet');
  const policySelect = document.getElementById('bench-policy');
  const durationSelect = document.getElementById('bench-duration');
  const trialsSelect = document.getElementById('bench-trials');
  const seedInput = document.getElementById('bench-seed');
  const randomSeedBtn = document.getElementById('btn-random-seed');
  const runBtn = document.getElementById('btn-run-benchmark');
  const progressWrap = document.getElementById('bench-progress-wrap');
  const progressBar = document.getElementById('bench-progress-bar');
  const progressText = document.getElementById('bench-progress-text');
  const exportCsvBtn = document.getElementById('btn-export-csv');
  const exportJsonBtn = document.getElementById('btn-export-json');

  scenarioSelect.innerHTML = Object.values(SCENARIOS)
    .map((s) => `<option value="${s.key}">${escapeHtml(s.label)}</option>`)
    .join('');

  function updateScenarioDesc() {
    const sc = SCENARIOS[scenarioSelect.value];
    if (sc && scenarioDescEl) scenarioDescEl.textContent = sc.description;
  }
  scenarioSelect.addEventListener('change', updateScenarioDesc);
  updateScenarioDesc();

  if (profileSelect) {
    profileSelect.innerHTML = Object.values(BENCHMARK_PROFILES)
      .map((p) => `<option value="${p.key}">${escapeHtml(p.label)}</option>`)
      .join('');
    function updateProfileDesc() {
      const pr = BENCHMARK_PROFILES[profileSelect.value];
      if (pr && profileDescEl) profileDescEl.textContent = pr.description;
    }
    profileSelect.addEventListener('change', updateProfileDesc);
    updateProfileDesc();
  }

  renderMetricGlossary();

  randomSeedBtn.addEventListener('click', () => {
    seedInput.value = String(Math.floor(1000 + Math.random() * 90000));
  });

  async function executeBenchmark() {
    if (isRunning) return;
    isRunning = true;
    runBtn.disabled = true;
    runBtn.textContent = 'Running...';
    progressWrap.style.display = 'block';
    progressBar.style.width = '4%';

    // Explicitly preserve seed = 0 (never coerce 0 to 42!)
    const parsedSeed = parseSeed(seedInput.value, 42);
    seedInput.value = String(parsedSeed);

    const config = {
      scenarioKey: scenarioSelect.value,
      benchmarkProfile: profileSelect ? profileSelect.value : 'fair',
      fleetSize: Number(fleetSelect.value),
      policyMode: policySelect.value,
      durationSec: Number(durationSelect.value),
      trials: Number(trialsSelect.value),
      seed: parsedSeed,
    };

    try {
      const result = await runBenchmarkSuite(config, (p) => {
        const pct = Math.max(4, Math.round((p.completedRuns / Math.max(1, p.totalRuns)) * 100));
        progressBar.style.width = `${pct}%`;
        progressText.textContent =
          p.completedRuns < p.totalRuns
            ? `Simulating ${p.policyLabel} · Trial ${p.trialNumber}/${p.trials} (${p.completedRuns}/${p.totalRuns})`
            : `Completed ${p.totalRuns} headless trial${p.totalRuns > 1 ? 's' : ''} (${SIM_VERSION}, dt=${FIXED_DT}s)`;
      });
      latestResult = result;
      renderBenchmarkResults(result);
    } catch (err) {
      progressText.textContent = `Configuration error: ${err.message || err}`;
    } finally {
      isRunning = false;
      runBtn.disabled = false;
      runBtn.textContent = 'Run Benchmark';
    }
  }

  runBtn.addEventListener('click', executeBenchmark);

  exportCsvBtn.addEventListener('click', () => {
    if (!latestResult) return;
    const csv = buildCsvExport(latestResult);
    triggerDownload(`${latestResult.experimentId}.csv`, csv, 'text/csv;charset=utf-8');
  });

  exportJsonBtn.addEventListener('click', () => {
    if (!latestResult) return;
    const json = buildJsonExport(latestResult);
    triggerDownload(`${latestResult.experimentId}.json`, json, 'application/json;charset=utf-8');
  });

  const modeButtons = document.querySelectorAll('[data-app-mode]');
  const benchOverlay = document.getElementById('benchmark-lab-overlay');

  function setAppMode(mode) {
    const isBench = mode === 'benchmark';
    document.body.dataset.appMode = mode;
    benchOverlay.classList.toggle('open', isBench);
    modeButtons.forEach((b) => {
      b.classList.toggle('active', b.dataset.appMode === mode);
    });
    if (isBench && latestResult) {
      requestAnimationFrame(() => drawCharts(latestResult));
    }
    window.dispatchEvent(new CustomEvent('simulacra:mode-change', { detail: { mode } }));
  }

  modeButtons.forEach((btn) => {
    btn.addEventListener('click', () => setAppMode(btn.dataset.appMode));
  });

  const openFromControlsBtn = document.getElementById('btn-open-bench');
  if (openFromControlsBtn) {
    openFromControlsBtn.addEventListener('click', () => setAppMode('benchmark'));
  }

  const openFromFallbackBtn = document.getElementById('btn-fallback-bench');
  if (openFromFallbackBtn) {
    openFromFallbackBtn.addEventListener('click', () => setAppMode('benchmark'));
  }

  window.addEventListener('resize', () => {
    if (document.body.dataset.appMode === 'benchmark' && latestResult) {
      drawCharts(latestResult);
    }
  });

  window.__SIMULACRA_BENCHMARK_LAB__ = {
    setAppMode,
    getLatestResult: () => latestResult,
    runNow: executeBenchmark,
  };
}

// Self-bootstrap independently of Three.js / twin.js
if (typeof document !== 'undefined') {
  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', () => initBenchmarkLab());
  } else {
    initBenchmarkLab();
  }
}
