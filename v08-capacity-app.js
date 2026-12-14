/**
 * Simulacra Warehouse Twin v0.8 — Interactive Fleet Capacity Lab Controller
 *
 * Strictly separates PRECOMPUTED scientific benchmark results (loaded from
 * `./v08-precomputed-data.js`) from LIVE IN-BROWSER simulation runs executed
 * directly on the user's device via `ScalableFleetEngine`.
 */

import { TARGET_FLEET_SIZES, getWarehouseConfig, compileWarehouseV08 } from './v08-warehouses.js';
import { ScalableFleetEngine } from './v08-fleet-engine.js';
import { WarehouseFleetViewport } from './v08-3d-instanced.js';
import {
  renderCapacityCurveChart,
  renderMarginalProductivityChart,
  renderCongestionSafetyChart,
  renderStationUtilisationChart,
  renderSpatialHeatmap2D,
} from './v08-charts.js';

let PRECOMPUTED = null;

const state = {
  warehouseId: 'medium_scottish_dc_v08',
  fleetSize: 25,
  demandRegime: 'saturated',
  policy: 'balanced',
  disruption: 'none',
  seed: 101,
  dataSourceMode: 'precomputed', // 'precomputed' | 'live'
  liveResult: null,
  playing: true,
  speedMult: 4,
  mobileTab: 'controls',
};

let viewport = null;
let livePreviewEngine = null;
let animHandle = null;
let lastFrameTs = 0;

const $ = (id) => document.getElementById(id);

async function loadPrecomputedDataset() {
  try {
    const mod = await import('./v08-precomputed-data.js');
    PRECOMPUTED = mod.V08_PRECOMPUTED_BENCHMARK || null;
  } catch (err) {
    console.warn('[v0.8] Precomputed dataset not yet loaded; live-only mode active:', err?.message);
    PRECOMPUTED = null;
  }
}

function getCompiledForSelection() {
  return compileWarehouseV08(getWarehouseConfig(state.warehouseId, state.fleetSize));
}

function findPrecomputedRow(warehouseId, demandRegime, disruption, policy, fleetSize) {
  if (!PRECOMPUTED) return null;
  return PRECOMPUTED.aggregated.find(
    (r) =>
      r.warehouseId === warehouseId &&
      r.demandRegime === demandRegime &&
      r.disruption === disruption &&
      r.policy === policy &&
      r.fleetSize === fleetSize
  ) || null;
}

function findCurveRowsByPolicy(warehouseId, demandRegime) {
  const out = { free: [], balanced: [], strict: [] };
  if (!PRECOMPUTED) return out;
  for (const pol of ['free', 'balanced', 'strict']) {
    out[pol] = PRECOMPUTED.aggregated
      .filter((r) => r.warehouseId === warehouseId && r.demandRegime === demandRegime && r.disruption === 'none' && r.policy === pol)
      .sort((a, b) => a.fleetSize - b.fleetSize);
  }
  return out;
}

function findFinding(warehouseId, demandRegime, policy) {
  if (!PRECOMPUTED) return null;
  return PRECOMPUTED.findings.find(
    (f) => f.warehouseId === warehouseId && f.demandRegime === demandRegime && f.policy === policy
  ) || null;
}

function buildFleetChips() {
  const wrap = $('fleetChips');
  const compiled = compileWarehouseV08(getWarehouseConfig(state.warehouseId, 1));
  const maxFeas = compiled.geometricAudit.maxGeometricallyFeasibleRobots;
  $('geoAuditNote').textContent =
    `Exact physical spawn capacity: up to ${maxFeas} AMRs (0.92 × 1.18 m + 0.35 m clearance on ${compiled.freeFloorAreaM2} m² free floor).`;

  wrap.innerHTML = '';
  for (const n of TARGET_FLEET_SIZES) {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.textContent = String(n);
    const infeas = n > maxFeas;
    btn.className = `fleet-chip${n === state.fleetSize ? ' active' : ''}${infeas ? ' infeasible' : ''}`;
    btn.title = infeas ? `Geometrically infeasible (> ${maxFeas} AMRs)` : `${n} AMRs`;
    btn.addEventListener('click', () => {
      state.fleetSize = n;
      state.dataSourceMode = 'precomputed';
      state.liveResult = null;
      rebuildPreviewEngine();
      renderAll();
    });
    wrap.appendChild(btn);
  }
}

function rebuildPreviewEngine() {
  const compiledCheck = getCompiledForSelection();
  if (!compiledCheck.geometricAudit.geometricallyFeasible) {
    livePreviewEngine = null;
    if (viewport) viewport.loadWarehouse(compiledCheck);
    return;
  }
  livePreviewEngine = new ScalableFleetEngine({
    warehouseId: state.warehouseId,
    fleetSize: state.fleetSize,
    policy: state.policy,
    demandRegime: state.demandRegime,
    disruption: state.disruption,
    seed: state.seed,
    warmupSec: 0,
    measureSec: 3600,
    dt: 0.10,
  });
  if (viewport) {
    viewport.loadWarehouse(livePreviewEngine.compiled);
    viewport.renderEngineState(livePreviewEngine);
  }
}

function renderModeBanner() {
  const pill = $('modePill');
  const detail = $('modeDetail');
  if (state.dataSourceMode === 'live' && state.liveResult) {
    pill.className = 'mode-pill live';
    pill.textContent = 'LIVE IN-BROWSER SIMULATION';
    const r = state.liveResult;
    detail.textContent =
      `Executed live in your browser (seed=${r.seed}, ${r.warmupSec}s warm-up + ${r.measureSec}s measurement, wall-clock ${r.compute?.wallClockMs ?? 0} ms). Distinct from precomputed multi-seed averages.`;
  } else if (PRECOMPUTED) {
    pill.className = 'mode-pill precomputed';
    pill.textContent = 'PRECOMPUTED BENCHMARK DATASET';
    const m = PRECOMPUTED.meta;
    detail.textContent =
      `${m.completedTrials} verified paired-seed trials (${m.warmupSec / 60} min warm-up + ${m.measureSec / 60} min measurement, n=5–10 seeds/config, 95% CI).`;
  } else {
    pill.className = 'mode-pill live';
    pill.textContent = 'LIVE EXECUTION MODE';
    detail.textContent = 'Click "Run Live In-Browser Benchmark" to generate simulation metrics.';
  }
}

function renderKpisAndAlerts() {
  const compiled = getCompiledForSelection();
  const infeasBox = $('infeasibleAlert');

  if (!compiled.geometricAudit.geometricallyFeasible) {
    infeasBox.style.display = 'block';
    infeasBox.className = 'alert-box';
    infeasBox.innerHTML =
      `<strong>Geometrically Infeasible Configuration (No Fabricated Results):</strong> Requested <strong>${state.fleetSize} AMRs</strong> exceeds the exact physical non-overlapping spawn limit of <strong>${compiled.geometricAudit.maxGeometricallyFeasibleRobots} AMRs</strong> for <em>${compiled.name}</em> (enclosing diameter 1.497 m + 0.35 m safety clearance).`;
    $('kpiOph').textContent = 'N/A';
    $('kpiOphSub').textContent = 'Geometrically infeasible';
    $('kpiMarginal').textContent = 'N/A';
    $('kpiUtil').textContent = 'N/A';
    $('kpiAisle').textContent = 'N/A';
    $('kpiDeadlocks').textContent = 'N/A';
    $('kpiOverlaps').textContent = 'N/A';
    return;
  }

  let activeData = null;
  let isLive = state.dataSourceMode === 'live' && state.liveResult && state.liveResult.status === 'COMPLETED';
  if (isLive) {
    activeData = state.liveResult;
    infeasBox.style.display = 'none';
  } else {
    activeData = findPrecomputedRow(state.warehouseId, state.demandRegime, state.disruption, state.policy, state.fleetSize);
    if (!activeData) {
      infeasBox.style.display = 'block';
      infeasBox.className = 'alert-box info';
      infeasBox.innerHTML =
        `<strong>Live Execution Available:</strong> This exact combination (<em>${state.warehouseId}</em> · ${state.demandRegime} · ${state.disruption} · N=${state.fleetSize}) is outside the precomputed matrix. Click <strong>Run Live In-Browser Benchmark</strong> to evaluate it directly on your device.`;
      $('kpiOph').textContent = '--';
      $('kpiMarginal').textContent = '--';
      $('kpiUtil').textContent = '--';
      $('kpiAisle').textContent = '--';
      $('kpiDeadlocks').textContent = '--';
      $('kpiOverlaps').textContent = '--';
      return;
    }
    infeasBox.style.display = 'none';
  }

  const oph = isLive ? activeData.ordersPerHour : activeData.ordersPerHour.mean;
  const ophSub = isLive
    ? `${activeData.ordersCompleted} orders (live seed ${activeData.seed})`
    : `95% CI [${activeData.ordersPerHour.ci95Low}, ${activeData.ordersPerHour.ci95High}] (n=${activeData.nTrials})`;
  const marg = isLive ? activeData.throughputPerRobot : activeData.marginalOrdersPerRobot;
  const util = isLive ? activeData.robotUtilisationPct : activeData.robotUtilisationPct.mean;
  const aisle = isLive ? activeData.aisleCongestionPct : activeData.aisleCongestionPct.mean;
  const stQ = isLive ? activeData.stationQueuePct : activeData.stationQueuePct.mean;
  const dl = isLive ? activeData.deadlocksDetected : activeData.deadlocksDetected.mean;
  const rec = isLive ? activeData.meanRecoveryTimeSec : activeData.meanRecoveryTimeSec.mean;
  const ovlp = isLive ? activeData.obbOverlapEvents : activeData.obbOverlapEvents.mean;
  const saf = isLive ? activeData.safetyBoundaryViolations : activeData.safetyBoundaryViolations.mean;

  $('kpiOph').textContent = `${Number(oph).toFixed(1)}/hr`;
  $('kpiOphSub').textContent = ophSub;
  $('kpiMarginal').textContent = marg != null ? `${marg >= 0 ? '+' : ''}${Number(marg).toFixed(1)}` : '--';
  $('kpiMarginalSub').textContent = isLive ? 'Orders/hr per robot (single run)' : `Avg ${activeData.throughputPerRobot.mean}/hr per AMR`;
  $('kpiUtil').textContent = `${Number(util).toFixed(1)}%`;
  $('kpiUtilSub').textContent = `Station sat.: ${Number(isLive ? activeData.overallStationSatPct : activeData.overallStationSatPct.mean).toFixed(1)}%`;
  $('kpiAisle').textContent = `${Number(aisle).toFixed(1)}%`;
  $('kpiAisleSub').textContent = `Station queue: ${Number(stQ).toFixed(1)}%`;
  $('kpiDeadlocks').textContent = `${Number(dl).toFixed(1)}`;
  $('kpiDeadlocksSub').textContent = `Mean recovery: ${Number(rec).toFixed(1)} s`;
  $('kpiOverlaps').textContent = `${Number(ovlp).toFixed(1)}`;
  $('kpiOverlapsSub').textContent = `Safety viol.: ${Number(saf).toFixed(1)}`;
  $('kpiSafetyCard').className = `kpi ${ovlp > 0 ? 'danger' : 'ok'}`;
}

function renderThresholdCard() {
  const f = findFinding(state.warehouseId, state.demandRegime, state.policy);
  const el = $('thresholdSummary');
  if (!f) {
    el.innerHTML = 'No precomputed threshold curve for this layout/demand combination. Run a live benchmark or select Small, Medium Scottish DC, or Large Regional Hub.';
    return;
  }
  const warnUnsafe = !f.physicallyOverlapFreeAtPeak
    ? `<div style="color:#fda4af;margin-top:6px;"><strong>Safety Note:</strong> Peak throughput under <em>Free</em> involves ${f.peakObbOverlapsMean} mean physical OBB overlaps and is not physically overlap-free.</div>`
    : `<div style="color:#86efac;margin-top:6px;"><strong>Verified Overlap-Free:</strong> 0 physical OBB overlaps at peak throughput.</div>`;

  el.innerHTML = `
    <div><strong>Peak Observed:</strong> ${f.peakOrdersPerHour.mean} ord/hr at <strong>N = ${f.peakFleetSize}</strong> (95% CI [${f.peakOrdersPerHour.ci95Low}, ${f.peakOrdersPerHour.ci95High}])</div>
    <div style="margin-top:5px;"><strong>95% Peak Fleet (N95):</strong> <strong>${f.thresholds.pct95.fleetSize} AMRs</strong> (bootstrap 95% [${f.thresholds.pct95.ci95LowFleet}–${f.thresholds.pct95.ci95HighFleet}])</div>
    <div><strong>90% / 99% Sensitivity:</strong> N90 = ${f.thresholds.pct90.fleetSize} · N99 = ${f.thresholds.pct99.fleetSize} AMRs</div>
    <div style="margin-top:4px;"><strong>Regime:</strong> ${f.curveRegime.replace(/_/g, ' ')}</div>
    ${f.negativeMarginalStartsAtFleet ? `<div><strong>Negative Marginal Returns Start:</strong> N = ${f.negativeMarginalStartsAtFleet}</div>` : ''}
    ${warnUnsafe}
  `;
}

function renderChartsAndTables() {
  const compiled = getCompiledForSelection();
  const rowsByPol = findCurveRowsByPolicy(state.warehouseId, state.demandRegime);
  const activeRows = rowsByPol[state.policy] || [];
  const finding = findFinding(state.warehouseId, state.demandRegime, state.policy);

  renderCapacityCurveChart(
    $('chartCapacity'),
    rowsByPol,
    state.fleetSize,
    state.policy,
    finding,
    compiled.geometricAudit.maxGeometricallyFeasibleRobots
  );
  renderMarginalProductivityChart($('chartMarginal'), activeRows, state.fleetSize);
  renderCongestionSafetyChart($('chartCongestion'), activeRows, state.fleetSize);

  const selectedRow =
    state.dataSourceMode === 'live' && state.liveResult
      ? state.liveResult
      : findPrecomputedRow(state.warehouseId, state.demandRegime, state.disruption, state.policy, state.fleetSize);

  renderStationUtilisationChart($('chartStations'), selectedRow);

  // Spatial 2D heatmap
  let hm = null;
  if (state.dataSourceMode === 'live' && state.liveResult?.heatmap) {
    hm = state.liveResult.heatmap;
  } else if (PRECOMPUTED?.heatmaps) {
    const key = `${state.warehouseId}|${state.policy}|${state.demandRegime}|${state.disruption}|${state.fleetSize}`;
    hm = PRECOMPUTED.heatmaps[key] || PRECOMPUTED.heatmaps[`${state.warehouseId}|${state.policy}|saturated|none|${state.fleetSize}`] || null;
  }
  renderSpatialHeatmap2D($('chartHeatmap2d'), compiled, hm);
  if (viewport && hm && state.dataSourceMode === 'precomputed') {
    viewport.updateHeatmap(hm);
  }

  // Sweep Table
  const tbl = $('tableSweepWrap');
  if (activeRows.length === 0) {
    tbl.innerHTML = `<div class="v08-empty">No precomputed sweep table for this warehouse. Use Live Benchmark mode.</div>`;
  } else {
    let html = `<table class="v08-table"><thead><tr>
      <th>Fleet (N)</th><th>Status</th><th>Orders/hr (95% CI)</th><th>Δ/AMR</th><th>Util %</th>
      <th>Aisle %</th><th>Stn Q %</th><th>Deadlocks</th><th>OBB Overlaps</th><th>Wall ms</th>
    </tr></thead><tbody>`;
    for (const r of activeRows) {
      const hl = r.fleetSize === state.fleetSize ? ' class="highlight"' : '';
      if (r.status !== 'COMPLETED') {
        html += `<tr${hl}><td>${r.fleetSize}</td><td style="color:#fda4af;">Geometrically Infeasible (&gt;${r.maxGeometricallyFeasibleRobots})</td><td colspan="8">--</td></tr>`;
      } else {
        html += `<tr${hl}>
          <td><strong>${r.fleetSize}</strong></td>
          <td style="color:#86efac;">n=${r.nTrials}</td>
          <td><strong>${r.ordersPerHour.mean}</strong> [${r.ordersPerHour.ci95Low}, ${r.ordersPerHour.ci95High}]</td>
          <td style="color:${(r.marginalOrdersPerRobot ?? 0) < 0 ? '#fda4af' : '#7dd3fc'};">${r.marginalOrdersPerRobot >= 0 ? '+' : ''}${r.marginalOrdersPerRobot}</td>
          <td>${r.robotUtilisationPct.mean}%</td>
          <td>${r.aisleCongestionPct.mean}%</td>
          <td>${r.stationQueuePct.mean}%</td>
          <td>${r.deadlocksDetected.mean}</td>
          <td style="color:${r.obbOverlapEvents.mean > 0 ? '#fda4af' : '#86efac'};">${r.obbOverlapEvents.mean}</td>
          <td>${r.compute.wallClockMsMean}</td>
        </tr>`;
      }
    }
    html += `</tbody></table>`;
    tbl.innerHTML = html;
  }

  // Disruption Impact Table
  const dWrap = $('tableDisruptionsWrap');
  const deltas = (PRECOMPUTED?.disruptionDeltas || []).filter(
    (d) => d.warehouseId === state.warehouseId && d.policy === state.policy
  );
  if (deltas.length === 0) {
    dWrap.innerHTML = `<div class="v08-empty">No precomputed disruption stress tests for this warehouse/policy selection.</div>`;
  } else {
    let html = `<table class="v08-table"><thead><tr>
      <th>Disruption</th><th>Fleet (N)</th><th>Baseline ord/hr</th><th>Disrupted ord/hr</th><th>Delta</th><th>% Change</th><th>Disrupted Aisle %</th><th>Overlaps</th>
    </tr></thead><tbody>`;
    for (const d of deltas) {
      html += `<tr>
        <td>${d.disruption.replace(/_/g, ' ')}</td>
        <td>${d.fleetSize}</td>
        <td>${d.baselineOrdersPerHour}</td>
        <td><strong>${d.disruptedOrdersPerHour}</strong></td>
        <td style="color:${d.deltaOrdersPerHour < 0 ? '#fda4af' : '#86efac'};">${d.deltaOrdersPerHour >= 0 ? '+' : ''}${d.deltaOrdersPerHour}</td>
        <td style="color:${d.pctChange < 0 ? '#fda4af' : '#86efac'};">${d.pctChange >= 0 ? '+' : ''}${d.pctChange}%</td>
        <td>${d.disruptedAisleCongestionPct}%</td>
        <td>${d.disruptedObbOverlapsMean}</td>
      </tr>`;
    }
    html += `</tbody></table>`;
    dWrap.innerHTML = html;
  }
}

function renderAll() {
  buildFleetChips();
  renderModeBanner();
  renderKpisAndAlerts();
  renderThresholdCard();
  renderChartsAndTables();
}

async function runLiveBenchmarkInBrowser() {
  const btn = $('btnRunLive');
  const progWrap = $('liveProgressWrap');
  const progText = $('liveProgressText');
  const progFill = $('liveProgressFill');

  const compiled = getCompiledForSelection();
  if (!compiled.geometricAudit.geometricallyFeasible) {
    renderKpisAndAlerts();
    return;
  }

  btn.disabled = true;
  progWrap.style.display = 'block';
  progFill.style.width = '2%';
  progText.textContent = `Running live browser trial (N=${state.fleetSize}, ${state.policy}, 120s warm-up + 600s measurement)...`;

  // Use a responsive chunked loop (2 min warm-up + 10 min measurement in browser for crisp UX while reporting exact duration!)
  const warmupSec = 120;
  const measureSec = 600;
  const dt = 0.10;
  const eng = new ScalableFleetEngine({
    warehouseId: state.warehouseId,
    fleetSize: state.fleetSize,
    policy: state.policy,
    demandRegime: state.demandRegime,
    disruption: state.disruption,
    seed: state.seed,
    warmupSec,
    measureSec,
    dt,
  });

  const totalTicks = Math.round((warmupSec + measureSec) / dt);
  const chunkTicks = state.fleetSize > 75 ? 120 : 400;
  const t0 = performance.now();

  let done = 0;
  while (done < totalTicks) {
    const end = Math.min(totalTicks, done + chunkTicks);
    for (let k = done; k < end; k++) eng.step(dt);
    done = end;
    const pct = Math.round((done / totalTicks) * 100);
    progFill.style.width = `${pct}%`;
    progText.textContent = `Live trial progress: ${pct}% (${(done * dt).toFixed(0)}s / ${warmupSec + measureSec}s sim time)...`;
    if (viewport) viewport.renderEngineState(eng);
    await new Promise((r) => setTimeout(r, 0));
  }

  const wallMs = Number((performance.now() - t0).toFixed(1));
  state.liveResult = eng.getSummary(wallMs);
  state.dataSourceMode = 'live';
  livePreviewEngine = eng;
  progWrap.style.display = 'none';
  btn.disabled = false;
  renderAll();
}

function downloadBlob(filename, content, mime) {
  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function exportCurrentData(format) {
  const isLive = state.dataSourceMode === 'live' && state.liveResult;
  const stamp = `v0.8_${state.warehouseId}_${state.demandRegime}_${state.policy}`;

  if (format === 'json') {
    const payload = isLive
      ? { source: 'LIVE_IN_BROWSER_SIMULATION', result: state.liveResult }
      : {
          source: 'PRECOMPUTED_BENCHMARK_DATASET',
          meta: PRECOMPUTED?.meta,
          finding: findFinding(state.warehouseId, state.demandRegime, state.policy),
          rows: findCurveRowsByPolicy(state.warehouseId, state.demandRegime)[state.policy] || [],
        };
    downloadBlob(`${stamp}.json`, JSON.stringify(payload, null, 2), 'application/json');
    return;
  }

  // CSV export
  if (isLive) {
    const r = state.liveResult;
    const cols = ['source', 'warehouseId', 'fleetSize', 'policy', 'demandRegime', 'disruption', 'seed', 'warmupSec', 'measureSec', 'ordersCompleted', 'ordersPerHour', 'robotUtilisationPct', 'aisleCongestionPct', 'stationQueuePct', 'deadlocksDetected', 'obbOverlapEvents', 'safetyBoundaryViolations'];
    const vals = ['LIVE_BROWSER', r.warehouseId, r.fleetSize, r.policy, r.demandRegime, r.disruption, r.seed, r.warmupSec, r.measureSec, r.ordersCompleted, r.ordersPerHour, r.robotUtilisationPct, r.aisleCongestionPct, r.stationQueuePct, r.deadlocksDetected, r.obbOverlapEvents, r.safetyBoundaryViolations];
    downloadBlob(`${stamp}_live.csv`, `${cols.join(',')}\n${vals.join(',')}\n`, 'text/csv');
  } else {
    const rows = findCurveRowsByPolicy(state.warehouseId, state.demandRegime)[state.policy] || [];
    const header = 'warehouseId,demandRegime,policy,fleetSize,status,nTrials,ordersPerHourMean,ci95Low,ci95High,marginalOrdersPerRobot,robotUtilPct,aisleCongestionPct,stationQueuePct,deadlocksMean,obbOverlapsMean';
    const lines = rows.map((r) =>
      r.status !== 'COMPLETED'
        ? `${r.warehouseId},${r.demandRegime},${r.policy},${r.fleetSize},${r.status},${r.nTrials},,,,,,,,,`
        : `${r.warehouseId},${r.demandRegime},${r.policy},${r.fleetSize},${r.status},${r.nTrials},${r.ordersPerHour.mean},${r.ordersPerHour.ci95Low},${r.ordersPerHour.ci95High},${r.marginalOrdersPerRobot ?? ''},${r.robotUtilisationPct.mean},${r.aisleCongestionPct.mean},${r.stationQueuePct.mean},${r.deadlocksDetected.mean},${r.obbOverlapEvents.mean}`
    );
    downloadBlob(`${stamp}_benchmark.csv`, `${header}\n${lines.join('\n')}\n`, 'text/csv');
  }
}

function startAnimLoop() {
  const tick = (ts) => {
    if (!lastFrameTs) lastFrameTs = ts;
    const elapsedSec = Math.min(0.08, (ts - lastFrameTs) / 1000);
    lastFrameTs = ts;

    if (livePreviewEngine && viewport) {
      if (state.playing) {
        const simSteps = Math.max(1, Math.min(10, Math.round((elapsedSec * state.speedMult) / livePreviewEngine.dt)));
        for (let s = 0; s < simSteps; s++) {
          livePreviewEngine.step(livePreviewEngine.dt);
        }
        $('liveSimClock').textContent = `Live Preview t = ${livePreviewEngine.simTime.toFixed(1)} s · Active Orders Done: ${livePreviewEngine.metrics.ordersCompleted}`;
      }
      viewport.renderEngineState(livePreviewEngine);
    }
    animHandle = requestAnimationFrame(tick);
  };
  animHandle = requestAnimationFrame(tick);
}

function wireEvents() {
  $('selWarehouse').addEventListener('change', (e) => {
    state.warehouseId = e.target.value;
    state.dataSourceMode = 'precomputed';
    state.liveResult = null;
    rebuildPreviewEngine();
    renderAll();
  });
  $('selDemand').addEventListener('change', (e) => {
    state.demandRegime = e.target.value;
    state.dataSourceMode = 'precomputed';
    state.liveResult = null;
    rebuildPreviewEngine();
    renderAll();
  });
  $('selPolicy').addEventListener('change', (e) => {
    state.policy = e.target.value;
    state.dataSourceMode = 'precomputed';
    state.liveResult = null;
    rebuildPreviewEngine();
    renderAll();
  });
  $('selDisruption').addEventListener('change', (e) => {
    state.disruption = e.target.value;
    state.dataSourceMode = 'precomputed';
    state.liveResult = null;
    rebuildPreviewEngine();
    renderAll();
  });
  $('inpSeed').addEventListener('change', (e) => {
    const v = Math.max(0, Math.floor(Number(e.target.value) || 0));
    state.seed = v;
    e.target.value = String(v);
    rebuildPreviewEngine();
  });

  $('btnRunLive').addEventListener('click', runLiveBenchmarkInBrowser);
  $('btnViewPrecomputed').addEventListener('click', () => {
    state.dataSourceMode = 'precomputed';
    renderAll();
  });
  $('btnExportCsv').addEventListener('click', () => exportCurrentData('csv'));
  $('btnExportJson').addEventListener('click', () => exportCurrentData('json'));

  $('btnPlayPause').addEventListener('click', () => {
    state.playing = !state.playing;
    $('btnPlayPause').textContent = state.playing ? 'Pause' : 'Play';
  });
  const speeds = [1, 4, 10, 20];
  $('btnSpeed').addEventListener('click', () => {
    const nextIdx = (speeds.indexOf(state.speedMult) + 1) % speeds.length;
    state.speedMult = speeds[nextIdx];
    $('btnSpeed').textContent = `Speed: ${state.speedMult}×`;
  });
  $('btnCamOverview').addEventListener('click', () => viewport?.setCameraPreset('overview'));
  $('btnCamTop').addEventListener('click', () => viewport?.setCameraPreset('top'));
  $('btnCamBottleneck').addEventListener('click', () => viewport?.setCameraPreset('bottleneck'));
  $('chkHeatmap').addEventListener('change', (e) => viewport?.setHeatmapVisible(e.target.checked));

  // Mobile tab switching
  const tabBtns = document.querySelectorAll('#mobileTabs button');
  const applyMobileTab = (tab) => {
    state.mobileTab = tab;
    tabBtns.forEach((b) => b.classList.toggle('active', b.dataset.tab === tab));
    document.querySelectorAll('.panel-section').forEach((sec) => {
      sec.classList.toggle('mobile-hidden', sec.dataset.section !== tab);
    });
    viewport?.resize();
  };
  tabBtns.forEach((b) => b.addEventListener('click', () => applyMobileTab(b.dataset.tab)));
}

async function boot() {
  await loadPrecomputedDataset();
  viewport = new WarehouseFleetViewport($('viewport3d'));
  const mode = await viewport.init();
  $('rendererBadge').textContent = mode === 'webgl' ? '(WebGL Instanced 3D)' : '(2D Canvas Fallback)';
  wireEvents();
  rebuildPreviewEngine();
  renderAll();
  startAnimLoop();
}

boot();
