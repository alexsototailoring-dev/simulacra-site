/**
 * Simulacra Warehouse Twin v0.8 — Zero-Dependency Interactive SVG Capacity Charts
 *
 * Clean, responsive dark-slate scientific visualizations with 95% CI error bands,
 * 90%/95%/99% threshold annotations, policy comparisons, marginal productivity bars,
 * congestion & safety curves, station saturation breakdown, and 2D spatial heatmaps.
 */

const POL_COLORS = {
  free: '#f43f5e',
  balanced: '#00d4ff',
  strict: '#22c55e',
};

const POL_LABELS = {
  free: 'Free (Uncoordinated)',
  balanced: 'Balanced (Adaptive)',
  strict: 'Strict (Reserved)',
};

function esc(s) {
  return String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
}

/**
 * 1. Fleet Capacity Curve (Orders/hr vs Fleet Size with 95% CI bands + 95% peak marker + infeasible hatch)
 */
export function renderCapacityCurveChart(container, rowsByPolicy, activeFleet, activePolicy, finding, maxFeasible) {
  const W = 680, H = 290;
  const pad = { top: 24, right: 26, bottom: 44, left: 58 };
  const pw = W - pad.left - pad.right;
  const ph = H - pad.top - pad.bottom;

  const allFleets = [1, 5, 10, 15, 25, 35, 50, 75, 100, 150, 200, 250];
  let maxY = 100;
  for (const pol of ['free', 'balanced', 'strict']) {
    for (const r of rowsByPolicy[pol] || []) {
      if (r.status === 'COMPLETED' && r.ordersPerHour.ci95High > maxY) {
        maxY = r.ordersPerHour.ci95High;
      }
    }
  }
  maxY = Math.ceil((maxY * 1.12) / 50) * 50;

  const xPos = (n) => {
    const idx = allFleets.indexOf(n);
    if (idx >= 0) return pad.left + (idx / (allFleets.length - 1)) * pw;
    return pad.left + (Math.min(250, n) / 250) * pw;
  };
  const yPos = (v) => pad.top + ph - (Math.max(0, v) / maxY) * ph;

  let svg = `<svg viewBox="0 0 ${W} ${H}" class="v08-svg-chart" role="img" aria-label="Fleet capacity throughput curve">`;
  svg += `<defs><pattern id="infeasHatch" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)"><line x1="0" y1="0" x2="0" y2="8" stroke="#64748b" stroke-width="2" stroke-opacity="0.35"/></pattern></defs>`;

  // Horizontal grid lines
  for (let i = 0; i <= 4; i++) {
    const val = (maxY * i) / 4;
    const y = yPos(val);
    svg += `<line x1="${pad.left}" y1="${y}" x2="${W - pad.right}" y2="${y}" stroke="#1e293b" stroke-width="1"/>`;
    svg += `<text x="${pad.left - 8}" y="${y + 4}" text-anchor="end" fill="#94a3b8" font-size="11">${Math.round(val)}</text>`;
  }

  // Geometrically infeasible shaded region (e.g. N > 118 on Small)
  if (maxFeasible && maxFeasible < 250) {
    const firstInfeas = allFleets.find((f) => f > maxFeasible);
    if (firstInfeas !== undefined) {
      const ix = xPos(firstInfeas) - 10;
      svg += `<rect x="${ix}" y="${pad.top}" width="${W - pad.right - ix}" height="${ph}" fill="url(#infeasHatch)" stroke="#475569" stroke-dasharray="4 3"/>`;
      svg += `<text x="${ix + 6}" y="${pad.top + 16}" fill="#94a3b8" font-size="10" font-weight="600">GEOMETRICALLY</text>`;
      svg += `<text x="${ix + 6}" y="${pad.top + 29}" fill="#94a3b8" font-size="10" font-weight="600">INFEASIBLE (&gt;${maxFeasible})</text>`;
    }
  }

  // 95% Peak threshold dashed reference for active policy
  if (finding && finding.peakOrdersPerHour) {
    const y95 = yPos(finding.peakOrdersPerHour.mean * 0.95);
    svg += `<line x1="${pad.left}" y1="${y95}" x2="${W - pad.right}" y2="${y95}" stroke="${POL_COLORS[activePolicy]}" stroke-dasharray="5 4" stroke-opacity="0.65"/>`;
    svg += `<text x="${W - pad.right - 4}" y="${y95 - 5}" text-anchor="end" fill="${POL_COLORS[activePolicy]}" font-size="10" font-weight="600">95% of Peak (${Math.round(finding.peakOrdersPerHour.mean * 0.95)}/hr · N95=${finding.thresholds.pct95.fleetSize})</text>`;
  }

  // Policy CI bands + polylines
  for (const pol of ['free', 'strict', 'balanced']) {
    const pts = (rowsByPolicy[pol] || []).filter((r) => r.status === 'COMPLETED').sort((a, b) => a.fleetSize - b.fleetSize);
    if (pts.length === 0) continue;
    const isAct = pol === activePolicy;
    const color = POL_COLORS[pol];

    // 95% CI polygon
    const upper = pts.map((p) => `${xPos(p.fleetSize).toFixed(1)},${yPos(p.ordersPerHour.ci95High).toFixed(1)}`);
    const lower = pts.slice().reverse().map((p) => `${xPos(p.fleetSize).toFixed(1)},${yPos(p.ordersPerHour.ci95Low).toFixed(1)}`);
    svg += `<polygon points="${upper.concat(lower).join(' ')}" fill="${color}" fill-opacity="${isAct ? 0.18 : 0.07}"/>`;

    // Mean line
    const linePts = pts.map((p) => `${xPos(p.fleetSize).toFixed(1)},${yPos(p.ordersPerHour.mean).toFixed(1)}`).join(' ');
    svg += `<polyline points="${linePts}" fill="none" stroke="${color}" stroke-width="${isAct ? 2.8 : 1.7}" stroke-opacity="${isAct ? 1 : 0.65}" ${pol === 'free' ? 'stroke-dasharray="6 3"' : ''}/>`;

    // Points with native SVG title tooltips
    for (const p of pts) {
      const cx = xPos(p.fleetSize);
      const cy = yPos(p.ordersPerHour.mean);
      const r = isAct && p.fleetSize === activeFleet ? 6 : isAct ? 3.8 : 2.6;
      const tip = `${POL_LABELS[pol]} | N=${p.fleetSize}: ${p.ordersPerHour.mean} ord/hr (95% CI [${p.ordersPerHour.ci95Low}, ${p.ordersPerHour.ci95High}]) | OBB Overlaps: ${p.obbOverlapEvents.mean}`;
      svg += `<circle cx="${cx}" cy="${cy}" r="${r}" fill="${isAct && p.fleetSize === activeFleet ? '#ffffff' : color}" stroke="${color}" stroke-width="2"><title>${esc(tip)}</title></circle>`;
    }
  }

  // X-axis labels
  for (const n of allFleets) {
    const x = xPos(n);
    svg += `<text x="${x}" y="${H - 18}" text-anchor="middle" fill="${n === activeFleet ? '#00d4ff' : '#94a3b8'}" font-size="10.5" font-weight="${n === activeFleet ? '700' : '400'}">${n}</text>`;
  }
  svg += `<text x="${pad.left + pw / 2}" y="${H - 3}" text-anchor="middle" fill="#64748b" font-size="11">Fleet Size (Number of AMRs)</text>`;
  svg += `<text x="14" y="${pad.top + ph / 2}" text-anchor="middle" fill="#64748b" font-size="11" transform="rotate(-90 14 ${pad.top + ph / 2})">Throughput (Orders / hr)</text>`;

  // Legend
  let lx = pad.left + 6;
  for (const pol of ['balanced', 'strict', 'free']) {
    svg += `<rect x="${lx}" y="6" width="12" height="4" rx="2" fill="${POL_COLORS[pol]}"/>`;
    svg += `<text x="${lx + 16}" y="11" fill="#cbd5e1" font-size="10.5">${POL_LABELS[pol]}</text>`;
    lx += pol === 'free' ? 140 : 148;
  }
  svg += `</svg>`;
  container.innerHTML = svg;
}

/**
 * 2. Marginal Productivity Chart (Delta Orders/hr per Added Robot + Orders/hr per Robot)
 */
export function renderMarginalProductivityChart(container, rows, activeFleet) {
  const W = 680, H = 240;
  const pad = { top: 24, right: 24, bottom: 42, left: 56 };
  const pw = W - pad.left - pad.right;
  const ph = H - pad.top - pad.bottom;

  const pts = (rows || []).filter((r) => r.status === 'COMPLETED').sort((a, b) => a.fleetSize - b.fleetSize);
  if (pts.length === 0) {
    container.innerHTML = `<div class="v08-empty">No completed data points for this configuration.</div>`;
    return;
  }

  let maxV = 10, minV = 0;
  for (const p of pts) {
    const m = p.marginalOrdersPerRobot ?? 0;
    if (m > maxV) maxV = m;
    if (m < minV) minV = m;
  }
  maxV = Math.ceil((maxV * 1.15) / 5) * 5;
  minV = Math.floor((minV * 1.15) / 5) * 5;
  const range = Math.max(1, maxV - minV);
  const yPos = (v) => pad.top + ((maxV - v) / range) * ph;
  const yZero = yPos(0);

  let svg = `<svg viewBox="0 0 ${W} ${H}" class="v08-svg-chart" role="img" aria-label="Marginal throughput per added robot">`;
  svg += `<line x1="${pad.left}" y1="${yZero}" x2="${W - pad.right}" y2="${yZero}" stroke="#64748b" stroke-width="1.2"/>`;
  svg += `<text x="${pad.left - 8}" y="${yPos(maxV) + 4}" text-anchor="end" fill="#94a3b8" font-size="10.5">+${maxV}</text>`;
  svg += `<text x="${pad.left - 8}" y="${yZero + 4}" text-anchor="end" fill="#cbd5e1" font-size="10.5">0</text>`;
  if (minV < 0) {
    svg += `<text x="${pad.left - 8}" y="${yPos(minV) + 4}" text-anchor="end" fill="#f43f5e" font-size="10.5">${minV}</text>`;
  }

  const slotW = pw / pts.length;
  const barW = Math.max(10, Math.min(34, slotW * 0.62));

  pts.forEach((p, idx) => {
    const m = p.marginalOrdersPerRobot ?? 0;
    const cx = pad.left + (idx + 0.5) * slotW;
    const bx = cx - barW / 2;
    const by = m >= 0 ? yPos(m) : yZero;
    const bh = Math.max(2, Math.abs(yPos(m) - yZero));
    const fill = m >= 0 ? (p.fleetSize === activeFleet ? '#38bdf8' : '#0ea5e9') : '#f43f5e';
    const tip = `N=${p.fleetSize}: Marginal = ${m >= 0 ? '+' : ''}${m} ord/hr per added robot | Avg per robot = ${p.throughputPerRobot.mean} ord/hr`;
    svg += `<rect x="${bx.toFixed(1)}" y="${by.toFixed(1)}" width="${barW.toFixed(1)}" height="${bh.toFixed(1)}" rx="3" fill="${fill}" fill-opacity="${p.fleetSize === activeFleet ? 1 : 0.78}"><title>${esc(tip)}</title></rect>`;
    svg += `<text x="${cx.toFixed(1)}" y="${m >= 0 ? by - 4 : by + bh + 11}" text-anchor="middle" fill="${m >= 0 ? '#bae6fd' : '#fda4af'}" font-size="9.5">${m >= 0 ? '+' : ''}${m.toFixed(1)}</text>`;
    svg += `<text x="${cx.toFixed(1)}" y="${H - 16}" text-anchor="middle" fill="${p.fleetSize === activeFleet ? '#00d4ff' : '#94a3b8'}" font-size="10.5" font-weight="${p.fleetSize === activeFleet ? '700' : '400'}">${p.fleetSize}</text>`;
  });

  svg += `<text x="${pad.left + pw / 2}" y="${H - 2}" text-anchor="middle" fill="#64748b" font-size="10.5">Fleet Size (AMRs) — Cyan: Positive Marginal Return · Red: Congestion Loss (&lt; 0)</text>`;
  svg += `<text x="14" y="${pad.top + ph / 2}" text-anchor="middle" fill="#64748b" font-size="10.5" transform="rotate(-90 14 ${pad.top + ph / 2})">Δ Orders/hr / Robot</text>`;
  svg += `</svg>`;
  container.innerHTML = svg;
}

/**
 * 3. Congestion, Station Queue & Physical Safety Chart
 */
export function renderCongestionSafetyChart(container, rows, activeFleet) {
  const W = 680, H = 240;
  const pad = { top: 24, right: 24, bottom: 40, left: 52 };
  const pw = W - pad.left - pad.right;
  const ph = H - pad.top - pad.bottom;

  const pts = (rows || []).filter((r) => r.status === 'COMPLETED').sort((a, b) => a.fleetSize - b.fleetSize);
  if (pts.length === 0) {
    container.innerHTML = `<div class="v08-empty">No data available.</div>`;
    return;
  }

  const xPos = (i) => pad.left + (pts.length > 1 ? (i / (pts.length - 1)) * pw : pw / 2);
  const yPos = (pct) => pad.top + ph - (Math.min(100, Math.max(0, pct)) / 100) * ph;

  let svg = `<svg viewBox="0 0 ${W} ${H}" class="v08-svg-chart" role="img" aria-label="Robot utilisation, aisle congestion, and station queueing">`;
  for (const pct of [0, 25, 50, 75, 100]) {
    const y = yPos(pct);
    svg += `<line x1="${pad.left}" y1="${y}" x2="${W - pad.right}" y2="${y}" stroke="#1e293b" stroke-width="1"/>`;
    svg += `<text x="${pad.left - 8}" y="${y + 4}" text-anchor="end" fill="#94a3b8" font-size="10.5">${pct}%</text>`;
  }

  const series = [
    { key: 'robotUtilisationPct', label: 'Productive Util %', color: '#22c55e' },
    { key: 'aisleCongestionPct', label: 'Aisle Congestion %', color: '#ef4444' },
    { key: 'stationQueuePct', label: 'Station Queue %', color: '#f59e0b' },
    { key: 'overallStationSatPct', label: 'Station Saturation %', color: '#a855f7' },
  ];

  for (const s of series) {
    const poly = pts.map((p, i) => `${xPos(i).toFixed(1)},${yPos(p[s.key].mean).toFixed(1)}`).join(' ');
    svg += `<polyline points="${poly}" fill="none" stroke="${s.color}" stroke-width="2.2"/>`;
    pts.forEach((p, i) => {
      const tip = `N=${p.fleetSize} | ${s.label}: ${p[s.key].mean}% | Deadlocks: ${p.deadlocksDetected.mean} | OBB Overlaps: ${p.obbOverlapEvents.mean}`;
      svg += `<circle cx="${xPos(i)}" cy="${yPos(p[s.key].mean)}" r="${p.fleetSize === activeFleet ? 4.5 : 2.6}" fill="${s.color}"><title>${esc(tip)}</title></circle>`;
    });
  }

  pts.forEach((p, i) => {
    svg += `<text x="${xPos(i)}" y="${H - 16}" text-anchor="middle" fill="${p.fleetSize === activeFleet ? '#00d4ff' : '#94a3b8'}" font-size="10.5">${p.fleetSize}</text>`;
  });

  let lx = pad.left;
  for (const s of series) {
    svg += `<rect x="${lx}" y="6" width="10" height="4" rx="2" fill="${s.color}"/>`;
    svg += `<text x="${lx + 14}" y="11" fill="#cbd5e1" font-size="10">${s.label}</text>`;
    lx += 148;
  }
  svg += `</svg>`;
  container.innerHTML = svg;
}

/**
 * 4. Station Utilisation & Bottleneck Breakdown Bars
 */
export function renderStationUtilisationChart(container, row) {
  if (!row || row.status !== 'COMPLETED') {
    container.innerHTML = `<div class="v08-empty">Select a geometrically feasible fleet size to inspect station bottlenecks.</div>`;
    return;
  }
  const st = row.stationBreakdown || row.stationStats || {};
  const types = [
    { key: 'inbound', label: 'Inbound Docks', color: '#06b6d4' },
    { key: 'packing', label: 'Packing Lines', color: '#f59e0b' },
    { key: 'outbound', label: 'Outbound Dispatch', color: '#10b981' },
    { key: 'charging', label: 'Charging Banks', color: '#a855f7' },
  ];

  let html = `<div class="v08-station-bars">`;
  for (const t of types) {
    const info = st[t.key] || { utilisationPct: 0, saturationPct: 0, maxQueueLen: 0 };
    const u = Math.min(100, Number(info.utilisationPct || 0));
    const sat = Math.min(100, Number(info.saturationPct || 0));
    const mq = Number(info.maxQueueLen || 0);
    html += `
      <div class="v08-st-row">
        <div class="v08-st-head">
          <span class="v08-st-name"><span class="v08-dot" style="background:${t.color}"></span>${t.label}</span>
          <span class="v08-st-val">Util <strong>${u.toFixed(1)}%</strong> · Full <strong>${sat.toFixed(1)}%</strong> · Peak Q <strong>${mq.toFixed(1)}</strong></span>
        </div>
        <div class="v08-bar-track">
          <div class="v08-bar-fill" style="width:${u.toFixed(1)}%;background:${t.color}"></div>
        </div>
      </div>`;
  }
  html += `</div>`;
  container.innerHTML = html;
}

/**
 * 5. 2D Spatial Congestion Heatmap SVG
 */
export function renderSpatialHeatmap2D(container, compiled, heatmap) {
  if (!compiled || !heatmap || !heatmap.waitSec) {
    container.innerHTML = `<div class="v08-empty">No spatial heatmap recorded for this selection.</div>`;
    return;
  }
  const W = 520;
  const aspect = compiled.widthM / compiled.lengthM;
  const H = Math.round(W * aspect);
  const sx = (x) => ((x + compiled.halfL) / compiled.lengthM) * W;
  const sz = (z) => ((z + compiled.halfW) / compiled.widthM) * H;
  const sw = (d) => (d / compiled.lengthM) * W;
  const sh = (d) => (d / compiled.widthM) * H;

  let maxV = 0;
  for (const v of heatmap.waitSec) if (v > maxV) maxV = v;

  let svg = `<svg viewBox="0 0 ${W} ${H}" class="v08-svg-chart v08-hm-svg" role="img" aria-label="2D spatial congestion heatmap">`;
  svg += `<rect x="0" y="0" width="${W}" height="${H}" fill="#0a1324" stroke="#334155" stroke-width="2"/>`;

  if (maxV > 0.05) {
    const cw = W / heatmap.cols;
    const ch = H / heatmap.rows;
    for (let r = 0; r < heatmap.rows; r++) {
      for (let c = 0; c < heatmap.cols; c++) {
        const v = heatmap.waitSec[r * heatmap.cols + c];
        if (v <= 0.1) continue;
        const t = Math.min(1, Math.pow(v / maxV, 0.52));
        const R = Math.round(255 * Math.min(1, t * 1.7));
        const G = Math.round(210 * Math.max(0, 1 - Math.abs(t - 0.42) * 2.1));
        const B = Math.round(230 * Math.max(0, 1 - t * 2.4));
        svg += `<rect x="${(c * cw).toFixed(1)}" y="${(r * ch).toFixed(1)}" width="${(cw + 0.5).toFixed(1)}" height="${(ch + 0.5).toFixed(1)}" fill="rgba(${R},${G},${B},${(0.18 + t * 0.75).toFixed(2)})"><title>Wait intensity: ${v.toFixed(1)} s</title></rect>`;
      }
    }
  }

  for (const obs of compiled.staticObstacles) {
    svg += `<rect x="${sx(obs.minX).toFixed(1)}" y="${sz(obs.minZ).toFixed(1)}" width="${sw(obs.width).toFixed(1)}" height="${sh(obs.depth).toFixed(1)}" fill="#1e3a5f" stroke="#475569" stroke-width="0.8"/>`;
  }
  const stHex = { inbound: '#06b6d4', packing: '#f59e0b', outbound: '#10b981', charging: '#a855f7' };
  for (const st of compiled.allStations) {
    svg += `<circle cx="${sx(st.x).toFixed(1)}" cy="${sz(st.z).toFixed(1)}" r="4.5" fill="${stHex[st.type] || '#fff'}" stroke="#070d19" stroke-width="1"><title>${esc(st.label)} (${st.slots} bays)</title></circle>`;
  }
  svg += `</svg>`;
  container.innerHTML = svg;
}
