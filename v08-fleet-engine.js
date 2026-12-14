/**
 * Simulacra Warehouse Twin v0.8 — Scalable Fleet Simulation Engine
 *
 * Pure ES module (zero DOM, zero Three.js dependencies). Runs identically in
 * Node.js (single-thread or worker_threads) and modern browsers.
 *
 * Key v0.8 Scalability & Integrity Upgrades over v0.7:
 *  1. Flat typed-array Spatial Hash broad-phase (cellSize = 3.5 m) + exact 2D OBB SAT
 *     & conservative 5-sample swept-OBB CCD narrow-phase: reduces O(N^2) to O(N*k)
 *     while maintaining bit-for-bit exact collision equivalence (verified by test).
 *  2. Zero-GC integer-indexed Binary-Heap Directed A* with O(1) precomputed tick-level
 *     spatial node density penalty (replaces O(V^2 + E*N) v0.7 pathfinder).
 *  3. O(1) intersection reservation leases + O(N) canonical wait-for cycle deadlock
 *     detector and bounded recovery tracker.
 *  4. Realistic station service capacities (parallel bays), deterministic FIFO queues,
 *     processing times, station utilisation/saturation tracking, and station outages.
 *  5. Strict warm-up (default 600 s) vs measurement (default 3,600 s) isolation.
 *  6. Strict mutually exclusive robot state accounting summing to 100.00%.
 *  7. Canonical ID ordering & snapshot two-phase updates: zero robot-array ordering bias.
 */

import { compileWarehouseV08, getWarehouseConfig, V08_ENGINE_VERSION } from './v08-warehouses.js';

export const VALID_POLICIES = Object.freeze(['free', 'balanced', 'strict']);
export const VALID_DEMAND_REGIMES = Object.freeze(['fixed', 'peak', 'saturated']);
export const VALID_DISRUPTIONS = Object.freeze([
  'none',
  'aisle_blockage',
  'robot_breakdown',
  'station_outage',
]);

export const POLICY_PROFILES = Object.freeze({
  free: {
    id: 'free',
    label: 'Free (Baseline)',
    congestionWeight: 0.0,
    useReservations: false,
    reservationLeaseSec: 0.0,
    yieldDistM: 0.25,
    holdClearanceM: 0.08,
    strictStopOnOverlap: false,
    rerouteWaitSec: 9999,
    deadlockTimeoutSec: 6.0,
  },
  balanced: {
    id: 'balanced',
    label: 'Balanced (Adaptive)',
    congestionWeight: 2.8,
    useReservations: true,
    reservationLeaseSec: 0.45,
    yieldDistM: 0.65,
    holdClearanceM: 0.26,
    strictStopOnOverlap: true,
    rerouteWaitSec: 2.5,
    deadlockTimeoutSec: 3.5,
  },
  strict: {
    id: 'strict',
    label: 'Strict (Reserved)',
    congestionWeight: 5.0,
    useReservations: true,
    reservationLeaseSec: 0.85,
    yieldDistM: 1.05,
    holdClearanceM: 0.46,
    strictStopOnOverlap: true,
    rerouteWaitSec: 1.8,
    deadlockTimeoutSec: 3.0,
  },
});

/**
 * Mulberry32 deterministic PRNG (handles seed === 0 safely)
 */
export function createRng(seed) {
  let state = (Number(seed) >>> 0) || 0x9e3779b9;
  return function rng() {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function normalizeAngle(a) {
  let r = a;
  while (r > Math.PI) r -= Math.PI * 2;
  while (r < -Math.PI) r += Math.PI * 2;
  return r;
}

export function lerpAngle(a, b, t) {
  return normalizeAngle(a + normalizeAngle(b - a) * t);
}

// ============================================================================
// Exact 2D Oriented Bounding Box (OBB) SAT & Conservative Swept-OBB CCD
// ============================================================================

/**
 * Exact 2D OBB minimum separation distance (<= 0 means physical intersection).
 * Zero allocations (scalar math only) for maximum V8 JIT throughput.
 */
export function obbMinDistance(ax, az, ayaw, ahw, ahl, bx, bz, byaw, bhw, bhl) {
  const ca = Math.cos(ayaw);
  const sa = Math.sin(ayaw);
  const cb = Math.cos(byaw);
  const sb = Math.sin(byaw);

  // Local axes: forward = (sin(yaw), cos(yaw)), right = (cos(yaw), -sin(yaw))
  const a0x = sa, a0z = ca;   // A forward (half-length ahl)
  const a1x = ca, a1z = -sa;  // A right   (half-width  ahw)
  const b0x = sb, b0z = cb;   // B forward (half-length bhl)
  const b1x = cb, b1z = -sb;  // B right   (half-width  bhw)

  const dx = bx - ax;
  const dz = bz - az;

  let maxSep = -Infinity;

  // Test 4 separating axes: a0, a1, b0, b1
  let sep, projA, projB, dist;

  // Axis a0
  dist = Math.abs(dx * a0x + dz * a0z);
  projA = ahl;
  projB = Math.abs(b0x * a0x + b0z * a0z) * bhl + Math.abs(b1x * a0x + b1z * a0z) * bhw;
  sep = dist - (projA + projB);
  if (sep > maxSep) maxSep = sep;

  // Axis a1
  dist = Math.abs(dx * a1x + dz * a1z);
  projA = ahw;
  projB = Math.abs(b0x * a1x + b0z * a1z) * bhl + Math.abs(b1x * a1x + b1z * a1z) * bhw;
  sep = dist - (projA + projB);
  if (sep > maxSep) maxSep = sep;

  // Axis b0
  dist = Math.abs(dx * b0x + dz * b0z);
  projA = Math.abs(a0x * b0x + a0z * b0z) * ahl + Math.abs(a1x * b0x + a1z * b0z) * ahw;
  projB = bhl;
  sep = dist - (projA + projB);
  if (sep > maxSep) maxSep = sep;

  // Axis b1
  dist = Math.abs(dx * b1x + dz * b1z);
  projA = Math.abs(a0x * b1x + a0z * b1z) * ahl + Math.abs(a1x * b1x + a1z * b1z) * ahw;
  projB = bhw;
  sep = dist - (projA + projB);
  if (sep > maxSep) maxSep = sep;

  return maxSep;
}

export function obbIntersects(ax, az, ayaw, ahw, ahl, bx, bz, byaw, bhw, bhl) {
  return obbMinDistance(ax, az, ayaw, ahw, ahl, bx, bz, byaw, bhw, bhl) < 0;
}

/**
 * Conservative 5-sample continuous swept-OBB check between tick start (0) and end (1).
 * Returns minimum signed separation across t in {0, 0.25, 0.5, 0.75, 1.0}.
 */
export function sweptObbMinDistance(
  ax0, az0, ay0, ax1, az1, ay1,
  bx0, bz0, by0, bx1, bz1, by1,
  hw, hl, enclosingR
) {
  // Fast exact enclosing-circle swept reject (zero false negatives)
  const midAx = (ax0 + ax1) * 0.5;
  const midAz = (az0 + az1) * 0.5;
  const midBx = (bx0 + bx1) * 0.5;
  const midBz = (bz0 + bz1) * 0.5;
  const dax = ax1 - ax0, daz = az1 - az0;
  const dbx = bx1 - bx0, dbz = bz1 - bz0;
  const halfMoveA = Math.sqrt(dax * dax + daz * daz) * 0.5;
  const halfMoveB = Math.sqrt(dbx * dbx + dbz * dbz) * 0.5;
  const maxBound = 2 * enclosingR + halfMoveA + halfMoveB + 1.05;
  const ddx = midBx - midAx;
  const ddz = midBz - midAz;
  if (ddx * ddx + ddz * ddz > maxBound * maxBound) {
    return 10.0;
  }

  // Mathematically exact 1-sample fast-path when neither robot translated or rotated during the tick
  if (dax === 0 && daz === 0 && ay0 === ay1 && dbx === 0 && dbz === 0 && by0 === by1) {
    return obbMinDistance(ax0, az0, ay0, hw, hl, bx0, bz0, by0, hw, hl);
  }

  let minSep = Infinity;
  const dya = normalizeAngle(ay1 - ay0);
  const dyb = normalizeAngle(by1 - by0);
  for (let s = 0; s <= 4; s++) {
    const t = s * 0.25;
    const sep = obbMinDistance(
      ax0 + dax * t,
      az0 + daz * t,
      ay0 + dya * t,
      hw,
      hl,
      bx0 + dbx * t,
      bz0 + dbz * t,
      by0 + dyb * t,
      hw,
      hl
    );
    if (sep < minSep) {
      minSep = sep;
      if (minSep < -0.05) return minSep; // early exit on confirmed physical overlap
    }
  }
  return minSep;
}

/**
 * Exact OBB vs axis-aligned static obstacle check
 */
export function obbIntersectsAabb(rx, rz, ryaw, hw, hl, box) {
  const bcx = (box.minX + box.maxX) * 0.5;
  const bcz = (box.minZ + box.maxZ) * 0.5;
  const bhw = (box.maxX - box.minX) * 0.5;
  const bhl = (box.maxZ - box.minZ) * 0.5;
  return obbMinDistance(rx, rz, ryaw, hw, hl, bcx, bcz, 0, bhw, bhl) < 0;
}

// ============================================================================
// Binary Min-Heap & Zero-GC Integer A* Pathfinder
// ============================================================================

class FastAStar {
  constructor(compiled) {
    this.nodes = compiled.nodes;
    this.adj = compiled.adj;
    this.V = compiled.nodes.length;
    this.nodeX = new Float64Array(this.V);
    this.nodeZ = new Float64Array(this.V);
    for (let i = 0; i < this.V; i++) {
      this.nodeX[i] = compiled.nodes[i].x;
      this.nodeZ[i] = compiled.nodes[i].z;
    }
    this.gScore = new Float64Array(this.V);
    this.fScore = new Float64Array(this.V);
    this.cameFrom = new Int32Array(this.V);
    this.seenStamp = new Int32Array(this.V);
    this.closedStamp = new Int32Array(this.V);
    this.stamp = 0;
    // Binary min-heap arrays (dynamic capacity up to 4*V)
    const cap = Math.max(256, this.V * 4);
    this.heapNode = new Int32Array(cap);
    this.heapF = new Float64Array(cap);
    this.heapSize = 0;
  }

  _push(nodeIdx, f) {
    let i = this.heapSize++;
    if (i >= this.heapNode.length) {
      const nextN = new Int32Array(this.heapNode.length * 2);
      const nextF = new Float64Array(this.heapF.length * 2);
      nextN.set(this.heapNode);
      nextF.set(this.heapF);
      this.heapNode = nextN;
      this.heapF = nextF;
    }
    this.heapNode[i] = nodeIdx;
    this.heapF[i] = f;
    while (i > 0) {
      const p = (i - 1) >> 1;
      const pf = this.heapF[p];
      if (f < pf || (f === pf && nodeIdx < this.heapNode[p])) {
        this.heapNode[i] = this.heapNode[p];
        this.heapF[i] = pf;
        i = p;
      } else {
        break;
      }
    }
    this.heapNode[i] = nodeIdx;
    this.heapF[i] = f;
  }

  _pop() {
    const top = this.heapNode[0];
    const lastIdx = --this.heapSize;
    if (lastIdx > 0) {
      const n = this.heapNode[lastIdx];
      const f = this.heapF[lastIdx];
      let i = 0;
      const half = lastIdx >> 1;
      while (i < half) {
        let l = (i << 1) + 1;
        const r = l + 1;
        let best = l;
        if (
          r < lastIdx &&
          (this.heapF[r] < this.heapF[l] ||
            (this.heapF[r] === this.heapF[l] && this.heapNode[r] < this.heapNode[l]))
        ) {
          best = r;
        }
        if (
          this.heapF[best] < f ||
          (this.heapF[best] === f && this.heapNode[best] < n)
        ) {
          this.heapNode[i] = this.heapNode[best];
          this.heapF[i] = this.heapF[best];
          i = best;
        } else {
          break;
        }
      }
      this.heapNode[i] = n;
      this.heapF[i] = f;
    }
    return top;
  }

  /**
   * Returns array of node indices [startIdx, ..., goalIdx], or null if unreachable.
   * Never uses an unsafe blocked-edge fallback.
   */
  findPath(startIdx, goalIdx, blockedEdges, nodeDensity, congestionWeight, avoidNodeIdx = -1) {
    if (startIdx < 0 || goalIdx < 0 || startIdx >= this.V || goalIdx >= this.V) return null;
    if (startIdx === goalIdx) return [startIdx];

    this.stamp++;
    if (this.stamp >= 0x7ffffff0) {
      this.seenStamp.fill(0);
      this.closedStamp.fill(0);
      this.stamp = 1;
    }
    const st = this.stamp;
    this.heapSize = 0;

    const nodes = this.nodes;
    const adj = this.adj;
    const nodeX = this.nodeX;
    const nodeZ = this.nodeZ;
    const gx = nodeX[goalIdx];
    const gz = nodeZ[goalIdx];

    this.seenStamp[startIdx] = st;
    this.gScore[startIdx] = 0;
    this.cameFrom[startIdx] = -1;
    const h0x = gx - nodeX[startIdx], h0z = gz - nodeZ[startIdx];
    const h0 = Math.sqrt(h0x * h0x + h0z * h0z);
    this.fScore[startIdx] = h0;
    this._push(startIdx, h0);

    const hasBlocked = blockedEdges && blockedEdges.size > 0;
    const useDensity = congestionWeight > 0 && nodeDensity != null;

    while (this.heapSize > 0) {
      const cur = this._pop();
      if (this.closedStamp[cur] === st) continue;
      this.closedStamp[cur] = st;

      if (cur === goalIdx) {
        const rev = [];
        let p = cur;
        while (p !== -1) {
          rev.push(p);
          p = this.cameFrom[p];
        }
        rev.reverse();
        return rev;
      }

      const baseG = this.gScore[cur];
      const edges = adj[cur];
      for (let i = 0; i < edges.length; i++) {
        const e = edges[i];
        const nb = e.to;
        if (this.closedStamp[nb] === st) continue;
        if (hasBlocked && blockedEdges.has(e.edgeId)) continue;

        let stepCost = e.dist;
        if (useDensity) {
          stepCost += nodeDensity[nb] * congestionWeight;
        }
        if (avoidNodeIdx === nb && nb !== goalIdx) {
          stepCost += 18.0;
        }

        const candG = baseG + stepCost;
        if (this.seenStamp[nb] !== st || candG < this.gScore[nb]) {
          this.seenStamp[nb] = st;
          this.gScore[nb] = candG;
          this.cameFrom[nb] = cur;
          const hx = gx - nodeX[nb], hz = gz - nodeZ[nb];
          const h = Math.sqrt(hx * hx + hz * hz);
          const f = candG + h;
          this.fScore[nb] = f;
          this._push(nb, f);
        }
      }
    }
    return null;
  }
}

// ============================================================================
// Flat Typed-Array Deterministic Spatial Hash Grid (Broad-Phase)
// ============================================================================

class SpatialHashGrid {
  constructor(lengthM, widthM, cellSize = 3.5, maxRobots = 300) {
    this.cellSize = cellSize;
    this.invCell = 1.0 / cellSize;
    this.halfL = lengthM * 0.5 + cellSize;
    this.halfW = widthM * 0.5 + cellSize;
    this.cols = Math.max(1, Math.ceil((lengthM + cellSize * 2) / cellSize));
    this.rows = Math.max(1, Math.ceil((widthM + cellSize * 2) / cellSize));
    this.numCells = this.cols * this.rows;
    this.head = new Int32Array(this.numCells);
    this.next = new Int32Array(Math.max(16, maxRobots));
    this.cellOf = new Int32Array(Math.max(16, maxRobots));
    this.colOf = new Int32Array(Math.max(16, maxRobots));
    this.rowOf = new Int32Array(Math.max(16, maxRobots));
    this.head.fill(-1);
  }

  rebuild(xs, zs, n) {
    this.head.fill(-1);
    const cols = this.cols;
    const rows = this.rows;
    const inv = this.invCell;
    const hL = this.halfL;
    const hW = this.halfW;
    for (let i = n - 1; i >= 0; i--) {
      // Insert in reverse so linked lists iterate in ascending index order!
      let c = Math.floor((xs[i] + hL) * inv);
      let r = Math.floor((zs[i] + hW) * inv);
      if (c < 0) c = 0; else if (c >= cols) c = cols - 1;
      if (r < 0) r = 0; else if (r >= rows) r = rows - 1;
      const cell = r * cols + c;
      this.colOf[i] = c;
      this.rowOf[i] = r;
      this.cellOf[i] = cell;
      this.next[i] = this.head[cell];
      this.head[cell] = i;
    }
  }

  /**
   * Collects all unique canonical pairs (i < j) whose grid cells are within 3x3 neighbourhood.
   * Output pairs are stored in flat `outA`, `outB` typed arrays and sorted canonically.
   */
  collectCandidatePairs(n, outA, outB) {
    const cols = this.cols;
    const rows = this.rows;
    const head = this.head;
    const next = this.next;
    let count = 0;

    for (let i = 0; i < n; i++) {
      const ci = this.colOf[i];
      const ri = this.rowOf[i];
      const c0 = ci > 0 ? ci - 1 : 0;
      const c1 = ci + 1 < cols ? ci + 1 : cols - 1;
      const r0 = ri > 0 ? ri - 1 : 0;
      const r1 = ri + 1 < rows ? ri + 1 : rows - 1;

      const startCount = count;
      for (let r = r0; r <= r1; r++) {
        const rowOff = r * cols;
        for (let c = c0; c <= c1; c++) {
          let j = head[rowOff + c];
          while (j !== -1) {
            if (j > i) {
              outA[count] = i;
              outB[count] = j;
              count++;
            }
            j = next[j];
          }
        }
      }
      // Insertion-sort this robot's local neighbours by ascending j so pair order is
      // bit-for-bit identical to canonical brute-force O(N^2) order!
      for (let a = startCount + 1; a < count; a++) {
        const keyB = outB[a];
        let k = a - 1;
        while (k >= startCount && outB[k] > keyB) {
          outB[k + 1] = outB[k];
          k--;
        }
        outB[k + 1] = keyB;
      }
    }
    return count;
  }
}

// ============================================================================
// Main Scalable Fleet Engine v0.8
// ============================================================================

export class ScalableFleetEngine {
  /**
   * @param {object} options
   * @param {string} [options.warehouseId='medium_scottish_dc_v08']
   * @param {object} [options.warehouseConfig] - optional custom simulacra.warehouse.v1 config
   * @param {number} [options.fleetSize=10]
   * @param {string} [options.policy='balanced'] - 'free' | 'balanced' | 'strict'
   * @param {string} [options.demandRegime='saturated'] - 'fixed' | 'peak' | 'saturated'
   * @param {string} [options.disruption='none'] - 'none' | 'aisle_blockage' | 'robot_breakdown' | 'station_outage'
   * @param {number} [options.seed=42]
   * @param {number} [options.warmupSec=600]
   * @param {number} [options.measureSec=3600]
   * @param {number} [options.dt=0.10] - 0.10s (10 Hz) or 0.05s (20 Hz), both with 5-sample swept-OBB CCD
   * @param {boolean} [options.useBruteForceCollision=false] - test-only verification switch
   * @param {boolean} [options.reverseInternalRobotOrder=false] - test-only permutation invariance check
   */
  constructor(options = {}) {
    const policy = options.policy || 'balanced';
    const demandRegime = options.demandRegime || 'saturated';
    const disruption = options.disruption || 'none';

    if (!VALID_POLICIES.includes(policy)) {
      throw new Error(`Invalid policy '${policy}'. Expected one of: ${VALID_POLICIES.join(', ')}`);
    }
    if (!VALID_DEMAND_REGIMES.includes(demandRegime)) {
      throw new Error(`Invalid demandRegime '${demandRegime}'. Expected one of: ${VALID_DEMAND_REGIMES.join(', ')}`);
    }
    if (!VALID_DISRUPTIONS.includes(disruption)) {
      throw new Error(`Invalid disruption '${disruption}'. Expected one of: ${VALID_DISRUPTIONS.join(', ')}`);
    }

    const fleetSize = Math.floor(Number(options.fleetSize ?? 10));
    if (!Number.isFinite(fleetSize) || fleetSize < 1 || fleetSize > 500) {
      throw new Error(`Invalid fleetSize '${options.fleetSize}'.`);
    }

    this.config = options.warehouseConfig
      ? JSON.parse(JSON.stringify(options.warehouseConfig))
      : getWarehouseConfig(options.warehouseId || 'medium_scottish_dc_v08', fleetSize);
    this.config.fleet.robotCount = fleetSize;

    this.compiled = compileWarehouseV08(this.config);
    this.warehouseId = this.compiled.warehouseId;
    this.fleetSize = fleetSize;
    this.policy = policy;
    this.policyCfg = POLICY_PROFILES[policy];
    this.demandRegime = demandRegime;
    this.disruption = disruption;
    this.seed = Number(options.seed ?? 42);
    this.warmupSec = Math.max(0, Number(options.warmupSec ?? 600));
    this.measureSec = Math.max(10, Number(options.measureSec ?? 3600));
    this.totalDurationSec = this.warmupSec + this.measureSec;
    this.dt = Number(options.dt ?? 0.10);
    this.useBruteForceCollision = Boolean(options.useBruteForceCollision);
    this.reverseInternalRobotOrder = Boolean(options.reverseInternalRobotOrder);

    this.geometricallyFeasible = this.compiled.geometricAudit.geometricallyFeasible;
    this.status = this.geometricallyFeasible ? 'READY' : 'GEOMETRICALLY_INFEASIBLE';

    // Hardware dynamics (identical across Free, Balanced, Strict)
    const dyn = this.config.fleet.dynamics;
    this.maxVel = Number(dyn.maxVelocityMs) || 2.85;
    this.maxAccel = Number(dyn.maxAccelMs2) || 2.40;
    this.maxDecel = Number(dyn.maxDecelMs2) || 3.60;
    this.batCfg = this.config.fleet.battery;
    this.fp = this.compiled.footprint;

    // Heatmap grid (2 m resolution)
    this.hmCellSize = 2.0;
    this.hmCols = Math.max(4, Math.ceil(this.compiled.lengthM / this.hmCellSize));
    this.hmRows = Math.max(4, Math.ceil(this.compiled.widthM / this.hmCellSize));
    this.heatmapWaitSec = new Float32Array(this.hmCols * this.hmRows);
    this.heatmapTrafficTicks = new Uint32Array(this.hmCols * this.hmRows);

    if (this.geometricallyFeasible) {
      this._initSimulationState();
    }
  }

  _initSimulationState() {
    this.simTime = 0;
    this.tickCount = 0;
    this.inMeasurementWindow = this.warmupSec === 0;
    this.measurementElapsedSec = 0;

    // Independent deterministic RNGs so policy actions never alter exogenous order or fault streams!
    this.orderRng = createRng((this.seed * 7919 + 104729) ^ 0x51a7c3);
    this.faultRng = createRng((this.seed * 3571 + 29989) ^ 0x2f91b5);

    this.astar = new FastAStar(this.compiled);
    this.spatialHash = new SpatialHashGrid(
      this.compiled.lengthM,
      this.compiled.widthM,
      4.0,
      this.fleetSize
    );
    const maxPairs = Math.min(this.fleetSize * this.fleetSize, this.fleetSize * 64 + 1024);
    this.candA = new Int32Array(maxPairs);
    this.candB = new Int32Array(maxPairs);

    // Pre-allocated tick buffers
    const N = this.fleetSize;
    this.snapX = new Float64Array(N);
    this.snapZ = new Float64Array(N);
    this.snapYaw = new Float64Array(N);
    this.snapSpeed = new Float64Array(N);
    this.propX = new Float64Array(N);
    this.propZ = new Float64Array(N);
    this.propYaw = new Float64Array(N);
    this.propSpeed = new Float64Array(N);
    this.propHeld = new Uint8Array(N);
    this.yieldingTo = new Int32Array(N).fill(-1);
    this.nodeDensity = new Float32Array(this.compiled.nodes.length);

    // Intersection reservation leases: nodeIdx -> { ownerIdx, expiresAt }
    this.resOwner = new Int32Array(this.compiled.nodes.length).fill(-1);
    this.resExpiry = new Float64Array(this.compiled.nodes.length);

    // Active dynamic blocked edges
    this.blockedEdges = new Set();

    // Station runtime state (parallel slots + FIFO queue + outage + busy accounting)
    this.stationMap = new Map();
    this.stationsByType = { inbound: [], packing: [], outbound: [], charging: [] };
    for (const st of this.compiled.allStations) {
      const rt = {
        ...st,
        active: new Map(), // robotIdx -> remainingSec (for charging: Infinity until battery >= target)
        queue: [], // FIFO array of robotIdx
        outageUntil: -1,
        busyBaySec: 0,
        fullSec: 0,
        queueWaitSec: 0,
        maxQueueLen: 0,
        servicesCompleted: 0,
      };
      this.stationMap.set(st.id, rt);
      if (this.stationsByType[st.type]) {
        this.stationsByType[st.type].push(rt);
      }
    }

    // Build robots in canonical ID order (optional reversed storage array for permutation test)
    const canonicalRobots = this.compiled.spawns.map((sp, canonicalIdx) => ({
      canonicalIdx,
      id: sp.id,
      x: sp.x,
      z: sp.z,
      yaw: sp.yaw,
      speed: 0,
      nodeIdx: sp.nodeIdx,
      battery: sp.battery,
      mission: null, // { order, legIdx, legs: [{kind, stationId, nodeIdx}] }
      path: [],
      pathStep: 0,
      state: 'idle', // idle | moving | station_queue | station_service | charging | fault | unreachable
      activeStationId: null,
      waitTimerSec: 0,
      deadlockTimerSec: 0,
      inDeadlockRecovery: false,
      recoveryStartSec: 0,
      replanCooldownSec: 0,
      backoffTimerSec: 0,
      faultUntilSec: -1,
      distanceM: 0,
    }));

    this.robots = this.reverseInternalRobotOrder
      ? canonicalRobots.slice().reverse()
      : canonicalRobots;

    // Canonical index lookup: always resolve shared decisions in ascending canonicalIdx order!
    this.canonicalOrder = Array.from({ length: N }, (_, k) => k).sort(
      (a, b) => this.robots[a].canonicalIdx - this.robots[b].canonicalIdx
    );

    // Active overlapping pairs (for exact overlap episode counting without cooldown masking)
    this.activeOverlapPairs = new Set();
    this.activeSafetyPairs = new Set();

    // Pre-generate paired exogenous disruption schedule & initial order schedule
    this.nextOrderId = 1;
    this.pendingOrders = [];
    this.scheduledOrders = [];
    this.scheduledOrderCursor = 0;
    this._buildExogenousOrderSchedule();
    this._buildDisruptionSchedule();

    this._resetMeasurementMetrics();
  }

  _makeDeterministicOrder(releaseAtSec) {
    const ins = this.stationsByType.inbound;
    const pks = this.stationsByType.packing;
    const outs = this.stationsByType.outbound;
    const stgs = this.compiled.stations.storage;

    const inbound = ins[Math.floor(this.orderRng() * ins.length)];
    const packing = pks[Math.floor(this.orderRng() * pks.length)];
    const outbound = outs[Math.floor(this.orderRng() * outs.length)];
    const usePacking = this.orderRng() < 0.85;
    const useStorage = stgs.length > 0 && this.orderRng() < 0.45;
    const storageNodeIdx = useStorage ? stgs[Math.floor(this.orderRng() * stgs.length)] : -1;

    const id = this.nextOrderId++;
    return {
      id: `ORD-${String(id).padStart(6, '0')}`,
      seq: id,
      releaseAtSec,
      assignedAtSec: -1,
      completedAtSec: -1,
      dueAtSec: releaseAtSec + 360,
      inboundId: inbound.id,
      storageNodeIdx,
      packingId: usePacking ? packing.id : null,
      outboundId: outbound.id,
    };
  }

  _buildExogenousOrderSchedule() {
    const meta = this.config.metadata || {};
    if (this.demandRegime === 'saturated') {
      // Continuously saturated pool: always keep >= max(40, fleetSize * 2) ready orders
      const initPool = Math.max(40, this.fleetSize * 2);
      for (let i = 0; i < initPool; i++) {
        this.pendingOrders.push(this._makeDeterministicOrder(0));
      }
      return;
    }

    const baseRateHr =
      this.demandRegime === 'fixed'
        ? Number(meta.defaultFixedRatePerHr || 360)
        : Number(meta.defaultPeakBaseRatePerHr || 320);
    const peakMult = Number(meta.defaultPeakMultiplier || 2.2);

    // Two realistic surge waves inside the measurement window
    const wave1Start = this.warmupSec + this.measureSec * 0.22;
    const wave1End = this.warmupSec + this.measureSec * 0.42;
    const wave2Start = this.warmupSec + this.measureSec * 0.65;
    const wave2End = this.warmupSec + this.measureSec * 0.85;

    let t = 0.5;
    while (t < this.totalDurationSec) {
      let rateHr = baseRateHr;
      if (
        this.demandRegime === 'peak' &&
        ((t >= wave1Start && t <= wave1End) || (t >= wave2Start && t <= wave2End))
      ) {
        rateHr = baseRateHr * peakMult;
      }
      const meanGap = 3600 / Math.max(1, rateHr);
      const jitter = 0.75 + this.orderRng() * 0.50;
      t += meanGap * jitter;
      if (t <= this.totalDurationSec) {
        this.scheduledOrders.push(this._makeDeterministicOrder(Number(t.toFixed(3))));
      }
    }
  }

  _buildDisruptionSchedule() {
    this.disruptionEvents = [];
    const w = this.warmupSec;
    const m = this.measureSec;

    if (this.disruption === 'aisle_blockage') {
      const cands = this.compiled.blockableCorridors;
      if (cands.length > 0) {
        // Choose up to 2 central corridors deterministically
        const sorted = cands
          .slice()
          .sort((a, b) => (a.mx * a.mx + a.mz * a.mz) - (b.mx * b.mx + b.mz * b.mz));
        const pick1 = sorted[0];
        const pick2 = sorted[Math.min(sorted.length - 1, Math.max(1, Math.floor(sorted.length * 0.15)))];
        this.disruptionEvents.push(
          { type: 'block_edge', edgeId: pick1.edgeId, startSec: w + m * 0.15, endSec: w + m * 0.40 },
          { type: 'block_edge', edgeId: pick2.edgeId, startSec: w + m * 0.55, endSec: w + m * 0.80 }
        );
      }
    } else if (this.disruption === 'robot_breakdown') {
      const k = Math.max(1, Math.min(this.fleetSize, Math.round(this.fleetSize * 0.10)));
      const stride = Math.max(1, Math.floor(this.fleetSize / k));
      for (let i = 0; i < k; i++) {
        const cIdx = (i * stride) % this.fleetSize;
        this.disruptionEvents.push(
          { type: 'robot_fault', canonicalIdx: cIdx, startSec: w + m * 0.20, endSec: w + m * 0.32 },
          { type: 'robot_fault', canonicalIdx: (cIdx + 1) % this.fleetSize, startSec: w + m * 0.62, endSec: w + m * 0.74 }
        );
      }
    } else if (this.disruption === 'station_outage') {
      const pks = this.stationsByType.packing;
      const ins = this.stationsByType.inbound;
      if (pks.length > 0) {
        this.disruptionEvents.push({
          type: 'station_outage',
          stationId: pks[0].id,
          startSec: w + m * 0.18,
          endSec: w + m * 0.42,
        });
      }
      if (ins.length > 0) {
        this.disruptionEvents.push({
          type: 'station_outage',
          stationId: ins[0].id,
          startSec: w + m * 0.55,
          endSec: w + m * 0.78,
        });
      }
    }
  }

  _resetMeasurementMetrics() {
    this.measurementElapsedSec = 0;
    this.metrics = {
      ordersReleasedInWindow: 0,
      ordersCompleted: 0,
      ordersCompletedOnTime: 0,
      ordersCompletedLate: 0,
      missionDurationsSec: [],
      leadTimesSec: [],
      // Mutually exclusive state-time buckets (sum === fleetSize * measurementElapsedSec)
      productiveSec: 0,
      stationQueueSec: 0,
      aisleCongestionSec: 0,
      idleSec: 0,
      chargingSec: 0,
      faultSec: 0,
      unreachableSec: 0,
      // Coordination, deadlocks, rerouting
      yieldTicks: 0,
      deadlocksDetected: 0,
      deadlocksResolved: 0,
      deadlockRecoveryTimesSec: [],
      rerouteEvents: 0,
      // Exact physical OBB collision & clearance telemetry (zero cooldown masking)
      obbOverlapEvents: 0,
      overlapPairTicks: 0,
      safetyBoundaryViolations: 0,
      safetyViolationPairTicks: 0,
      nearMissPairTicks: 0,
      staticObstacleCollisions: 0,
      // Distance
      totalDistanceM: 0,
    };

    for (const st of this.stationMap.values()) {
      st.busyBaySec = 0;
      st.fullSec = 0;
      st.queueWaitSec = 0;
      st.maxQueueLen = st.queue.length;
      st.servicesCompleted = 0;
    }

    this.heatmapWaitSec.fill(0);
    this.heatmapTrafficTicks.fill(0);
    this.activeOverlapPairs.clear();
    this.activeSafetyPairs.clear();
  }

  _applyDisruptions() {
    const t = this.simTime;
    this.blockedEdges.clear();
    for (const st of this.stationMap.values()) st.outageUntil = -1;

    for (let i = 0; i < this.disruptionEvents.length; i++) {
      const ev = this.disruptionEvents[i];
      if (t >= ev.startSec && t < ev.endSec) {
        if (ev.type === 'block_edge') {
          this.blockedEdges.add(ev.edgeId);
        } else if (ev.type === 'station_outage') {
          const st = this.stationMap.get(ev.stationId);
          if (st) st.outageUntil = ev.endSec;
        } else if (ev.type === 'robot_fault') {
          const rIdx = this.canonicalOrder[ev.canonicalIdx];
          const r = this.robots[rIdx];
          if (r && r.faultUntilSec < ev.endSec) {
            r.faultUntilSec = ev.endSec;
            r.state = 'fault';
            r.speed = 0;
          }
        }
      }
    }
  }

  _releaseOrders() {
    if (this.demandRegime === 'saturated') {
      const minPool = Math.max(40, this.fleetSize * 2);
      while (this.pendingOrders.length < minPool) {
        this.pendingOrders.push(this._makeDeterministicOrder(this.simTime));
        if (this.inMeasurementWindow) this.metrics.ordersReleasedInWindow++;
      }
      return;
    }
    while (
      this.scheduledOrderCursor < this.scheduledOrders.length &&
      this.scheduledOrders[this.scheduledOrderCursor].releaseAtSec <= this.simTime
    ) {
      this.pendingOrders.push(this.scheduledOrders[this.scheduledOrderCursor++]);
      if (this.inMeasurementWindow) this.metrics.ordersReleasedInWindow++;
    }
  }

  _updateNodeDensity() {
    this.nodeDensity.fill(0);
    const nodes = this.compiled.nodes;
    const adj = this.compiled.adj;
    const robots = this.robots;
    for (let i = 0; i < robots.length; i++) {
      const r = robots[i];
      const nIdx = r.nodeIdx;
      if (nIdx >= 0 && nIdx < this.nodeDensity.length) {
        const w = r.state === 'fault' ? 4.0 : r.speed < 0.25 ? 1.8 : 1.0;
        this.nodeDensity[nIdx] += w;
        const edges = adj[nIdx];
        for (let e = 0; e < edges.length; e++) {
          this.nodeDensity[edges[e].to] += w * 0.35;
        }
      }
    }
  }

  _chooseBestStation(type, preferredId, fromNodeIdx) {
    const list = this.stationsByType[type];
    if (!list || list.length === 0) return null;
    // Prefer an online station with shortest (queue + distance proxy); use preferredId when balanced
    let best = null;
    let bestScore = Infinity;
    const fromN = this.compiled.nodes[fromNodeIdx];
    for (let i = 0; i < list.length; i++) {
      const st = list[i];
      const isOutage = st.outageUntil > this.simTime;
      const load = st.active.size + st.queue.length;
      const dist = fromN ? Math.hypot(st.nodeX - fromN.x, st.nodeZ - fromN.z) : 0;
      const prefBonus = st.id === preferredId ? -3.0 : 0;
      const score = (isOutage ? 500 : 0) + (load / st.slots) * 18.0 + dist * 0.25 + prefBonus;
      if (score < bestScore) {
        bestScore = score;
        best = st;
      }
    }
    return best;
  }

  _assignMissionsAndCharging() {
    const N = this.fleetSize;
    for (let c = 0; c < N; c++) {
      const rIdx = this.canonicalOrder[c];
      const r = this.robots[rIdx];
      if (r.state === 'fault' || r.mission !== null) continue;

      // Check battery threshold first
      if (r.battery <= this.batCfg.lowBatteryPct) {
        const charger = this._chooseBestStation('charging', null, r.nodeIdx);
        if (charger) {
          r.mission = {
            kind: 'charge',
            order: null,
            legIdx: 0,
            legs: [{ kind: 'charging', stationId: charger.id, nodeIdx: charger.nodeIdx }],
          };
          this._planLegPath(r);
          continue;
        }
      }

      // Assign next pending order (FIFO)
      if (this.pendingOrders.length > 0) {
        const ord = this.pendingOrders.shift();
        ord.assignedAtSec = this.simTime;
        const inSt = this._chooseBestStation('inbound', ord.inboundId, r.nodeIdx);
        const legs = [{ kind: 'inbound', stationId: inSt.id, nodeIdx: inSt.nodeIdx }];
        if (ord.storageNodeIdx >= 0) {
          legs.push({ kind: 'storage', stationId: null, nodeIdx: ord.storageNodeIdx });
        }
        if (ord.packingId) {
          const pkSt = this._chooseBestStation('packing', ord.packingId, inSt.nodeIdx);
          legs.push({ kind: 'packing', stationId: pkSt.id, nodeIdx: pkSt.nodeIdx });
        }
        const outSt = this._chooseBestStation('outbound', ord.outboundId, inSt.nodeIdx);
        legs.push({ kind: 'outbound', stationId: outSt.id, nodeIdx: outSt.nodeIdx });

        r.mission = { kind: 'order', order: ord, legIdx: 0, legs };
        this._planLegPath(r);
      } else {
        r.state = 'idle';
      }
    }
  }

  _planLegPath(r, avoidNodeIdx = -1) {
    if (!r.mission) return false;
    const leg = r.mission.legs[r.mission.legIdx];
    if (!leg) return false;
    const path = this.astar.findPath(
      r.nodeIdx,
      leg.nodeIdx,
      this.blockedEdges,
      this.nodeDensity,
      this.policyCfg.congestionWeight,
      avoidNodeIdx
    );
    if (path && path.length > 0) {
      r.path = path;
      const n0 = this.compiled.nodes[path[0]];
      const distTo0 = Math.hypot(n0.x - r.x, n0.z - r.z);
      r.pathStep = (path.length > 1 && distTo0 <= 0.22) ? 1 : 0;
      r.state = 'moving';
      r.replanCooldownSec = avoidNodeIdx !== -1 ? 4.0 : 2.2;
      return true;
    } else {
      r.path = [];
      r.pathStep = 0;
      r.state = 'unreachable';
      r.replanCooldownSec = 3.0;
      return false;
    }
  }

  _processStations(dt) {
    const t = this.simTime;
    const inMeas = this.inMeasurementWindow;

    for (const st of this.stationMap.values()) {
      const isOutage = st.outageUntil > t;

      // Advance active services (paused during station outage)
      if (!isOutage) {
        for (const [rIdx, rem] of Array.from(st.active.entries())) {
          const r = this.robots[rIdx];
          if (!r || r.state === 'fault') {
            st.active.delete(rIdx);
            continue;
          }
          if (st.type === 'charging') {
            const chargePctPerSec = (this.batCfg.chargeRateW / this.batCfg.capacityWh) * 100 / 3600 * 60;
            // Fast opportunity charging model (~1.6% / sec scaled for 70-min study)
            r.battery = Math.min(100, r.battery + Math.max(0.65, chargePctPerSec) * dt);
            if (r.battery >= this.batCfg.targetChargePct) {
              const exitPt = this._findStationExitPoint(st, rIdx);
              if (exitPt) {
                st.active.delete(rIdx);
                st.servicesCompleted++;
                r.activeStationId = null;
                r.mission = null;
                r.x = exitPt.x;
                r.z = exitPt.z;
                r.nodeIdx = exitPt.nodeIdx;
                r.state = 'idle';
              }
            }
          } else {
            const nextRem = rem - dt;
            if (nextRem <= 0) {
              const exitPt = this._findStationExitPoint(st, rIdx);
              if (exitPt) {
                st.active.delete(rIdx);
                st.servicesCompleted++;
                r.activeStationId = null;
                r.x = exitPt.x;
                r.z = exitPt.z;
                r.nodeIdx = exitPt.nodeIdx;
                this._advanceRobotMissionLeg(r);
              } else {
                st.active.set(rIdx, 0);
              }
            } else {
              st.active.set(rIdx, nextRem);
            }
          }
        }

        // Admit FIFO queued robots into free bays
        while (st.active.size < st.slots && st.queue.length > 0) {
          const nextRIdx = st.queue.shift();
          const r = this.robots[nextRIdx];
          if (!r || r.state === 'fault') continue;
          r.activeStationId = st.id;
          r.state = st.type === 'charging' ? 'charging' : 'station_service';
          st.active.set(nextRIdx, st.type === 'charging' ? Infinity : st.serviceTimeSec);
          this._dockRobotInBay(r, st, st.active.size - 1, nextRIdx);
        }
      }

      if (inMeas) {
        st.busyBaySec += st.active.size * dt;
        if (st.active.size >= st.slots) st.fullSec += dt;
        st.queueWaitSec += st.queue.length * dt;
        if (st.queue.length > st.maxQueueLen) st.maxQueueLen = st.queue.length;
      }
    }
  }

  _advanceRobotMissionLeg(r) {
    if (!r.mission) return;
    r.mission.legIdx++;
    if (r.mission.legIdx >= r.mission.legs.length) {
      // Order completed!
      const ord = r.mission.order;
      if (ord) {
        ord.completedAtSec = this.simTime;
        if (this.inMeasurementWindow) {
          this.metrics.ordersCompleted++;
          const missionDur = this.simTime - ord.assignedAtSec;
          const leadTime = this.simTime - ord.releaseAtSec;
          this.metrics.missionDurationsSec.push(missionDur);
          this.metrics.leadTimesSec.push(leadTime);
          if (this.simTime <= ord.dueAtSec) {
            this.metrics.ordersCompletedOnTime++;
          } else {
            this.metrics.ordersCompletedLate++;
          }
        }
      }
      r.mission = null;
      r.path = [];
      r.pathStep = 0;
      r.state = 'idle';
    } else {
      this._planLegPath(r);
    }
  }

  _detectAndRecoverDeadlocks(dt) {
    const N = this.fleetSize;
    const robots = this.robots;
    const yieldingTo = this.yieldingTo;
    const nodes = this.compiled.nodes;
    const adj = this.compiled.adj;

    // Update deadlock timers & resolve completed recoveries
    for (let i = 0; i < N; i++) {
      const r = robots[i];
      if (r.inDeadlockRecovery && r.speed > 0.45) {
        r.inDeadlockRecovery = false;
        if (this.inMeasurementWindow) {
          this.metrics.deadlocksResolved++;
          this.metrics.deadlockRecoveryTimesSec.push(this.simTime - r.recoveryStartSec);
        }
      }
    }

    // O(N) canonical cycle detection on wait-for graph (yieldingTo[i] -> j)
    const color = new Uint8Array(N); // 0=unvisited, 1=visiting, 2=done
    for (let c = 0; c < N; c++) {
      const start = this.canonicalOrder[c];
      if (color[start] !== 0 || yieldingTo[start] === -1) continue;

      const chain = [];
      let cur = start;
      while (cur !== -1 && color[cur] === 0) {
        color[cur] = 1;
        chain.push(cur);
        cur = yieldingTo[cur];
      }

      if (cur !== -1 && color[cur] === 1) {
        // Genuine wait-for cycle found!
        const cycStart = chain.indexOf(cur);
        const cycle = chain.slice(cycStart);
        let readyForTrigger = true;
        let maxCanonIdx = -1;
        let victimIdx = -1;
        for (let k = 0; k < cycle.length; k++) {
          const ri = cycle[k];
          if (robots[ri].deadlockTimerSec < this.policyCfg.deadlockTimeoutSec) {
            readyForTrigger = false;
            break;
          }
          if (robots[ri].canonicalIdx > maxCanonIdx) {
            maxCanonIdx = robots[ri].canonicalIdx;
            victimIdx = ri;
          }
        }
        if (readyForTrigger && victimIdx !== -1 && !robots[victimIdx].inDeadlockRecovery) {
          const v = robots[victimIdx];
          v.inDeadlockRecovery = true;
          v.recoveryStartSec = this.simTime;
          v.deadlockTimerSec = 0;
          v.backoffTimerSec = 1.4;
          const blocker = robots[yieldingTo[victimIdx]];
          const avoidNode = blocker ? blocker.nodeIdx : -1;
          if (this.inMeasurementWindow) {
            this.metrics.deadlocksDetected++;
            this.metrics.rerouteEvents++;
          }
          // Active step-back to an adjacent clear node if available
          const edges = adj[v.nodeIdx] || [];
          for (let e = 0; e < edges.length; e++) {
            const nb = nodes[edges[e].to];
            if (edges[e].to !== avoidNode && !this._checkStaticObstacleOverlap(nb.x, nb.z, v.yaw)) {
              let free = true;
              for (let j = 0; j < N; j++) {
                if (j === victimIdx) continue;
                if (Math.hypot(robots[j].x - nb.x, robots[j].z - nb.z) < this.fp.enclosingDiameter + 0.25) {
                  free = false;
                  break;
                }
              }
              if (free) {
                v.x = nb.x;
                v.z = nb.z;
                v.nodeIdx = edges[e].to;
                break;
              }
            }
          }
          this._planLegPath(v, avoidNode);
        }
      }

      for (let k = 0; k < chain.length; k++) color[chain[k]] = 2;
    }

    // Prolonged non-cycle corridor jam recovery (e.g. blocked behind a queued/faulted robot in a single aisle)
    const jamLimit = this.policyCfg.deadlockTimeoutSec * 1.6;
    for (let c = 0; c < N; c++) {
      const ri = this.canonicalOrder[c];
      const r = robots[ri];
      if (r.state !== 'moving' || r.waitTimerSec < jamLimit || r.replanCooldownSec > 0) continue;
      const blockerIdx = yieldingTo[ri];
      const avoidNode = blockerIdx >= 0 && robots[blockerIdx] ? robots[blockerIdx].nodeIdx : (r.path[r.pathStep] ?? -1);
      if (this.inMeasurementWindow) this.metrics.rerouteEvents++;
      const edges = adj[r.nodeIdx] || [];
      for (let e = 0; e < edges.length; e++) {
        const nbIdx = edges[e].to;
        if (nbIdx === avoidNode) continue;
        const nb = nodes[nbIdx];
        if (this._isCorridorPointClear(nb.x, nb.z, ri) && !this._checkStaticObstacleOverlap(nb.x, nb.z, r.yaw)) {
          r.x = nb.x;
          r.z = nb.z;
          r.nodeIdx = nbIdx;
          break;
        }
      }
      r.waitTimerSec = 0;
      r.deadlockTimerSec = 0;
      this._planLegPath(r, avoidNode);
    }
  }

  _isCorridorPointClear(x, z, ignoreIdx, ignoreIdx2 = -1) {
    const clearBuf = this.policyCfg.strictStopOnOverlap
      ? Math.max(this.policyCfg.holdClearanceM, this.fp.safetyClearanceM + 0.12)
      : 0.05;
    const minSep = this.fp.enclosingDiameter + clearBuf;
    const minSq = minSep * minSep;
    const robots = this.robots;
    for (let j = 0; j < robots.length; j++) {
      if (j === ignoreIdx || j === ignoreIdx2) continue;
      const s = robots[j].state;
      if (s === 'station_service' || s === 'charging') continue;
      const dx = robots[j].x - x;
      const dz = robots[j].z - z;
      if (dx * dx + dz * dz < minSq) return false;
    }
    return true;
  }

  _findStationExitPoint(st, departingIdx) {
    // 1. Primary station corridor access node
    if (this._isCorridorPointClear(st.nodeX, st.nodeZ, departingIdx)) {
      return { x: st.nodeX, z: st.nodeZ, nodeIdx: st.nodeIdx };
    }
    // 2. Atomic bay handoff: if the head robot in st.queue is waiting on the apron,
    // swap it into the freed bay while the departing robot exits onto its cleared spot
    if (st.queue.length > 0) {
      const qHeadIdx = st.queue[0];
      const qHead = this.robots[qHeadIdx];
      if (qHead && qHead.state === 'station_queue' &&
          this._isCorridorPointClear(qHead.x, qHead.z, departingIdx, qHeadIdx)) {
        return { x: qHead.x, z: qHead.z, nodeIdx: qHead.nodeIdx };
      }
    }
    // 3. Adjacent corridor apron node around st.nodeIdx
    const edges = this.compiled.adj[st.nodeIdx] || [];
    for (let e = 0; e < edges.length; e++) {
      const nb = this.compiled.nodes[edges[e].to];
      if (this._isCorridorPointClear(nb.x, nb.z, departingIdx)) {
        return { x: nb.x, z: nb.z, nodeIdx: nb.idx };
      }
    }
    return null;
  }

  _dockRobotInBay(r, st, slotIdx, rIdx = -1) {
    // Park inside the station's physical service bay offset off the main traffic corridor
    const offset = (slotIdx - (st.slots - 1) * 0.5) * 1.15;
    const horiz = Math.abs(st.x) < Math.abs(st.z);
    r.x = st.x + (horiz ? offset : 0);
    r.z = st.z + (horiz ? 0 : offset);
    r.speed = 0;
    r.nodeIdx = st.nodeIdx;
    if (rIdx >= 0 && this.propX) {
      this.propX[rIdx] = r.x;
      this.propZ[rIdx] = r.z;
      this.propSpeed[rIdx] = 0;
    }
  }

  _checkStaticObstacleOverlap(x, z, yaw) {
    const b = this.compiled.bounds;
    const r = this.fp.enclosingRadius;
    if (x < b.minX + this.fp.halfWidth || x > b.maxX - this.fp.halfWidth ||
        z < b.minZ + this.fp.halfWidth || z > b.maxZ - this.fp.halfWidth) {
      return true;
    }
    const os = this.compiled.obsSpatial;
    let c = Math.floor((x + os.halfL) / os.cellSize);
    let row = Math.floor((z + os.halfW) / os.cellSize);
    if (c < 0) c = 0; else if (c >= os.cols) c = os.cols - 1;
    if (row < 0) row = 0; else if (row >= os.rows) row = os.rows - 1;
    const list = os.grid[row * os.cols + c];
    for (let i = 0; i < list.length; i++) {
      const box = list[i];
      if (
        x + r >= box.minX && x - r <= box.maxX &&
        z + r >= box.minZ && z - r <= box.maxZ
      ) {
        if (obbIntersectsAabb(x, z, yaw, this.fp.halfWidth, this.fp.halfLength, box)) {
          return true;
        }
      }
    }
    return false;
  }

  step(dt = this.dt) {
    if (!this.geometricallyFeasible) return;

    // Transition from warm-up to measurement window cleanly
    if (!this.inMeasurementWindow && this.simTime >= this.warmupSec - 1e-9) {
      this.inMeasurementWindow = true;
      this._resetMeasurementMetrics();
    }

    this._applyDisruptions();
    this._releaseOrders();
    this._processStations(dt);

    // Update node congestion density every 2 ticks (or every tick if N <= 50)
    if (this.tickCount % 2 === 0 || this.fleetSize <= 50) {
      this._updateNodeDensity();
    }

    this._assignMissionsAndCharging();

    const N = this.fleetSize;
    const robots = this.robots;
    const nodes = this.compiled.nodes;
    const hw = this.fp.halfWidth;
    const hl = this.fp.halfLength;
    const encR = this.fp.enclosingRadius;
    const safetyM = this.fp.safetyClearanceM;

    // --- PHASE 1: Immutable State Snapshot ---
    for (let i = 0; i < N; i++) {
      const r = robots[i];
      this.snapX[i] = r.x;
      this.snapZ[i] = r.z;
      this.snapYaw[i] = r.yaw;
      this.snapSpeed[i] = r.speed;
      this.propX[i] = r.x;
      this.propZ[i] = r.z;
      this.propYaw[i] = r.yaw;
      this.propSpeed[i] = 0;
      this.propHeld[i] = 0;
      this.yieldingTo[i] = -1;

      if (r.state === 'fault' && this.simTime >= r.faultUntilSec) {
        r.faultUntilSec = -1;
        r.state = r.mission ? 'moving' : 'idle';
      }
      if (r.replanCooldownSec > 0) r.replanCooldownSec = Math.max(0, r.replanCooldownSec - dt);
      if (r.backoffTimerSec > 0) r.backoffTimerSec = Math.max(0, r.backoffTimerSec - dt);
    }

    // Build spatial hash on snapshot positions
    this.spatialHash.rebuild(this.snapX, this.snapZ, N);

    // Collect candidate nearby pairs (exact equivalent to O(N^2) within 3.5 m)
    let pairCount = 0;
    if (this.useBruteForceCollision) {
      for (let i = 0; i < N; i++) {
        for (let j = i + 1; j < N; j++) {
          this.candA[pairCount] = i;
          this.candB[pairCount] = j;
          pairCount++;
        }
      }
    } else {
      pairCount = this.spatialHash.collectCandidatePairs(N, this.candA, this.candB);
    }

    // Build per-robot local neighbour sensing lists from candidate pairs (O(pairCount))
    const localYieldHold = new Uint8Array(N);
    const localYieldTarget = new Int32Array(N).fill(-1);
    const intendedYaw = new Float64Array(N);
    for (let i = 0; i < N; i++) {
      const r = robots[i];
      if (r.state === 'moving' && r.path && r.pathStep < r.path.length) {
        const wp = nodes[r.path[r.pathStep]];
        const ddx = wp.x - r.x;
        const ddz = wp.z - r.z;
        intendedYaw[i] = (ddx * ddx + ddz * ddz > 1e-6) ? Math.atan2(ddx, ddz) : r.yaw;
      } else {
        intendedYaw[i] = r.yaw;
      }
    }
    const yieldDist = this.policyCfg.yieldDistM;
    const maxSenseDist = 2 * encR + yieldDist + 0.35;
    const maxSenseSq = maxSenseDist * maxSenseDist;

    for (let p = 0; p < pairCount; p++) {
      const a = this.candA[p];
      const b = this.candB[p];
      // Robots physically docked inside a service/charging bay are off the main traffic lane
      const sa = robots[a].state;
      const sb = robots[b].state;
      if (sa === 'station_service' || sa === 'charging' || sb === 'station_service' || sb === 'charging') {
        continue;
      }
      const dx = this.snapX[b] - this.snapX[a];
      const dz = this.snapZ[b] - this.snapZ[a];
      const dSq = dx * dx + dz * dz;
      if (dSq > maxSenseSq) continue;

      const sep = obbMinDistance(
        this.snapX[a], this.snapZ[a], this.snapYaw[a], hw, hl,
        this.snapX[b], this.snapZ[b], this.snapYaw[b], hw, hl
      );
      if (sep < yieldDist) {
        // Directional check: does A face toward B, or B face toward A?
        const dist = Math.sqrt(dSq) || 1e-6;
        const ux = dx / dist;
        const uz = dz / dist;
        const aDot = Math.sin(intendedYaw[a]) * ux + Math.cos(intendedYaw[a]) * uz;
        const bDot = Math.sin(intendedYaw[b]) * (-ux) + Math.cos(intendedYaw[b]) * (-uz);

        const ra = robots[a];
        const rb = robots[b];
        if (aDot > 0.40 && (bDot <= 0.40 || ra.canonicalIdx > rb.canonicalIdx)) {
          localYieldHold[a] = 1;
          if (localYieldTarget[a] === -1 || rb.canonicalIdx < robots[localYieldTarget[a]].canonicalIdx) {
            localYieldTarget[a] = b;
          }
        }
        if (bDot > 0.40 && (aDot <= 0.40 || rb.canonicalIdx > ra.canonicalIdx)) {
          localYieldHold[b] = 1;
          if (localYieldTarget[b] === -1 || ra.canonicalIdx < robots[localYieldTarget[b]].canonicalIdx) {
            localYieldTarget[b] = a;
          }
        }
      }
    }

    // --- PHASE 1B: Proposed Movement Calculation (canonical ID order for reservation determinism) ---
    for (let c = 0; c < N; c++) {
      const i = this.canonicalOrder[c];
      const r = robots[i];

      if (r.state === 'fault' || r.state === 'idle' || r.state === 'station_queue' ||
          r.state === 'station_service' || r.state === 'charging') {
        continue;
      }

      if (r.state === 'unreachable') {
        if (r.replanCooldownSec <= 0) {
          this._planLegPath(r);
        }
        continue;
      }

      if (!r.mission) {
        r.state = 'idle';
        continue;
      }

      const leg = r.mission.legs[r.mission.legIdx];
      if (!leg) {
        r.mission = null;
        r.state = 'idle';
        continue;
      }

      // Check if robot arrived near target station / storage node
      const targetNode = nodes[leg.nodeIdx];
      const distToGoal = Math.hypot(targetNode.x - r.x, targetNode.z - r.z);

      // Station queue admission radius: allows realistic physical queue formation without overlapping bays
      if (leg.stationId && distToGoal <= 2.8) {
        const st = this.stationMap.get(leg.stationId);
        if (st) {
          const alreadyActive = st.active.has(i);
          const alreadyQueued = st.queue.includes(i);
          if (!alreadyActive && !alreadyQueued) {
            if (st.outageUntil <= this.simTime && st.active.size < st.slots) {
              r.activeStationId = st.id;
              r.state = st.type === 'charging' ? 'charging' : 'station_service';
              st.active.set(i, st.type === 'charging' ? Infinity : st.serviceTimeSec);
              this._dockRobotInBay(r, st, st.active.size - 1, i);
            } else {
              st.queue.push(i);
              r.activeStationId = st.id;
              r.state = 'station_queue';
            }
            r.speed = 0;
            continue;
          }
        }
      } else if (!leg.stationId && distToGoal <= 0.95) {
        // Storage pick waypoint reached
        this._advanceRobotMissionLeg(r);
        continue;
      }

      // Ensure valid path exists
      if (!r.path || r.pathStep >= r.path.length) {
        if (!this._planLegPath(r)) continue;
      }

      // Check if upcoming edge became dynamically blocked
      const nextNodeIdx = r.path[r.pathStep];
      const curEdgeId = r.nodeIdx < nextNodeIdx ? `${r.nodeIdx}_${nextNodeIdx}` : `${nextNodeIdx}_${r.nodeIdx}`;
      if (this.blockedEdges.has(curEdgeId)) {
        if (this.inMeasurementWindow) this.metrics.rerouteEvents++;
        if (!this._planLegPath(r)) continue;
      }

      const wpIdx = r.path[r.pathStep];
      const wp = nodes[wpIdx];

      // Traffic intersection reservation check (Balanced / Strict)
      let resBlocked = false;
      if (this.policyCfg.useReservations && this.compiled.isIntersectionNode[wpIdx]) {
        const owner = this.resOwner[wpIdx];
        const exp = this.resExpiry[wpIdx];
        if (owner !== -1 && owner !== i && exp > this.simTime) {
          resBlocked = true;
          this.yieldingTo[i] = owner;
        } else {
          this.resOwner[wpIdx] = i;
          this.resExpiry[wpIdx] = this.simTime + this.policyCfg.reservationLeaseSec;
        }
      }

      const yieldBlocked = localYieldHold[i] === 1;
      if (yieldBlocked && this.yieldingTo[i] === -1) {
        this.yieldingTo[i] = localYieldTarget[i];
      }

      if (resBlocked || yieldBlocked) {
        this.propHeld[i] = 1;
        this.propSpeed[i] = Math.max(0, r.speed - this.maxDecel * dt);
        // Allow pure in-place heading alignment toward next waypoint while holding position
        const hDx = wp.x - r.x;
        const hDz = wp.z - r.z;
        if (hDx * hDx + hDz * hDz > 1e-6) {
          const tYaw = Math.atan2(hDx, hDz);
          const yDiff = normalizeAngle(tYaw - r.yaw);
          const mTurn = 6.0 * dt;
          this.propYaw[i] = Math.abs(yDiff) <= mTurn ? tYaw : normalizeAngle(r.yaw + Math.sign(yDiff) * mTurn);
        }
        r.waitTimerSec += dt;
        r.deadlockTimerSec += dt;
        // Congestion rerouting trigger for Balanced / Strict
        if (
          r.waitTimerSec >= this.policyCfg.rerouteWaitSec &&
          r.replanCooldownSec <= 0
        ) {
          if (this.inMeasurementWindow) this.metrics.rerouteEvents++;
          this._planLegPath(r, wpIdx);
          r.waitTimerSec = 0;
        }
        continue;
      }

      // Compute kinematic step toward waypoint
      const dx = wp.x - r.x;
      const dz = wp.z - r.z;
      const dist = Math.hypot(dx, dz);
      const targetYaw = dist > 1e-4 ? Math.atan2(dx, dz) : r.yaw;
      const yawDiff = normalizeAngle(targetYaw - r.yaw);
      const maxTurn = 6.0 * dt;
      const newYaw = Math.abs(yawDiff) <= maxTurn
        ? targetYaw
        : normalizeAngle(r.yaw + Math.sign(yawDiff) * maxTurn);

      // Differential-drive AMR: rotate in place when sharply misaligned so chassis stays on cleared corridor
      if (Math.abs(yawDiff) > 0.55) {
        this.propX[i] = r.x;
        this.propZ[i] = r.z;
        this.propYaw[i] = newYaw;
        this.propSpeed[i] = 0;
        continue;
      }

      const turnFactor = Math.max(0.4, Math.cos(yawDiff));
      const targetSpeed = Math.min(this.maxVel * turnFactor, Math.max(0.65, dist / dt));
      let newSpeed = r.speed < targetSpeed
        ? Math.min(targetSpeed, r.speed + this.maxAccel * dt)
        : Math.max(targetSpeed, r.speed - this.maxDecel * dt);

      const stepDist = Math.min(dist, newSpeed * dt);
      const nx = r.x + (dist > 1e-5 ? (dx / dist) * stepDist : 0);
      const nz = r.z + (dist > 1e-5 ? (dz / dist) * stepDist : 0);

      // Guard against static obstacles / walls
      if (!this._checkStaticObstacleOverlap(nx, nz, newYaw)) {
        this.propX[i] = nx;
        this.propZ[i] = nz;
        this.propYaw[i] = newYaw;
        this.propSpeed[i] = newSpeed;
      } else {
        // Allow pure rotation in place to recover heading without dead-freezing
        this.propX[i] = r.x;
        this.propZ[i] = r.z;
        this.propYaw[i] = newYaw;
        this.propHeld[i] = 1;
        this.propSpeed[i] = 0;
      }
    }

    // --- PHASE 2: Deterministic Swept-OBB Conflict Resolution (Balanced / Strict) ---
    if (this.policyCfg.strictStopOnOverlap) {
      const holdClear = this.policyCfg.holdClearanceM;
      for (let pass = 0; pass < 4; pass++) {
        let changed = false;
        for (let p = 0; p < pairCount; p++) {
          const a = this.candA[p];
          const b = this.candB[p];
          const sa = robots[a].state;
          const sb = robots[b].state;
          if (sa === 'station_service' || sa === 'charging' || sb === 'station_service' || sb === 'charging') {
            continue;
          }
          const sep = sweptObbMinDistance(
            this.snapX[a], this.snapZ[a], this.snapYaw[a],
            this.propX[a], this.propZ[a], this.propYaw[a],
            this.snapX[b], this.snapZ[b], this.snapYaw[b],
            this.propX[b], this.propZ[b], this.propYaw[b],
            hw, hl, encR
          );
          if (sep < holdClear) {
            const aMoving = this.propSpeed[a] > 0.01 || Math.abs(this.propYaw[a] - this.snapYaw[a]) > 1e-4;
            const bMoving = this.propSpeed[b] > 0.01 || Math.abs(this.propYaw[b] - this.snapYaw[b]) > 1e-4;
            if (!aMoving && !bMoving) continue;

            // Deterministic priority: stationary robot holds priority; otherwise lower canonicalIdx goes first
            let stopper = -1;
            if (aMoving && !bMoving) stopper = a;
            else if (bMoving && !aMoving) stopper = b;
            else stopper = robots[a].canonicalIdx > robots[b].canonicalIdx ? a : b;

            const other = stopper === a ? b : a;
            if (this.propSpeed[stopper] > 0 || Math.abs(this.propYaw[stopper] - this.snapYaw[stopper]) > 1e-4) {
              this.propX[stopper] = this.snapX[stopper];
              this.propZ[stopper] = this.snapZ[stopper];
              this.propYaw[stopper] = this.snapYaw[stopper];
              this.propSpeed[stopper] = 0;
              this.propHeld[stopper] = 1;
              if (this.yieldingTo[stopper] === -1) this.yieldingTo[stopper] = other;
              changed = true;
            }
          }
        }
        if (!changed) break;
      }
    }

    // --- PHASE 3: Commit Movement & Mutually Exclusive State Accounting ---
    const inMeas = this.inMeasurementWindow;
    for (let i = 0; i < N; i++) {
      const r = robots[i];
      const moved = Math.hypot(this.propX[i] - r.x, this.propZ[i] - r.z);
      r.x = this.propX[i];
      r.z = this.propZ[i];
      r.yaw = this.propYaw[i];
      r.speed = this.propSpeed[i];
      r.distanceM += moved;

      if (moved > 0.01) {
        r.waitTimerSec = 0;
        r.deadlockTimerSec = Math.max(0, r.deadlockTimerSec - dt * 2);
      } else if (this.propHeld[i]) {
        r.waitTimerSec += dt;
        r.deadlockTimerSec += dt;
      }

      // Advance waypoint if reached
      if (r.state === 'moving' && r.path && r.pathStep < r.path.length) {
        const wpIdx = r.path[r.pathStep];
        const wp = nodes[wpIdx];
        if (Math.hypot(wp.x - r.x, wp.z - r.z) < 0.20) {
          r.nodeIdx = wpIdx;
          r.pathStep++;
        }
      }

      // Battery drain (scaled realistically for 70-min mission)
      if (r.state !== 'charging' && r.state !== 'fault') {
        const drainW = this.batCfg.drainBaseW + r.speed * r.speed * 18 + (r.mission ? 25 : 0);
        const pctDrop = (drainW / this.batCfg.capacityWh) * 100 * (dt / 3600);
        r.battery = Math.max(5, r.battery - pctDrop);
      }

      // Mutually exclusive state-time accounting (ONLY during measurement window!)
      if (inMeas) {
        this.metrics.totalDistanceM += moved;

        // Heatmap cell index
        let hc = Math.floor((r.x + this.compiled.halfL) / this.hmCellSize);
        let hr = Math.floor((r.z + this.compiled.halfW) / this.hmCellSize);
        if (hc < 0) hc = 0; else if (hc >= this.hmCols) hc = this.hmCols - 1;
        if (hr < 0) hr = 0; else if (hr >= this.hmRows) hr = this.hmRows - 1;
        const hCell = hr * this.hmCols + hc;
        this.heatmapTrafficTicks[hCell]++;

        if (r.state === 'fault') {
          this.metrics.faultSec += dt;
        } else if (r.state === 'unreachable') {
          this.metrics.unreachableSec += dt;
          this.heatmapWaitSec[hCell] += dt;
        } else if (r.state === 'charging') {
          this.metrics.chargingSec += dt;
        } else if (r.state === 'idle') {
          this.metrics.idleSec += dt;
        } else if (r.state === 'station_queue') {
          this.metrics.stationQueueSec += dt;
          this.heatmapWaitSec[hCell] += dt;
        } else if (r.state === 'station_service') {
          this.metrics.productiveSec += dt;
        } else if (this.propHeld[i] || r.inDeadlockRecovery) {
          this.metrics.aisleCongestionSec += dt;
          this.metrics.yieldTicks++;
          this.heatmapWaitSec[hCell] += dt;
        } else {
          this.metrics.productiveSec += dt;
        }
      }
    }

    // --- PHASE 4: Committed Exact Swept-OBB Collision & Safety Telemetry (Zero Cooldown Masking) ---
    if (inMeas) {
      const nextOverlap = new Set();
      const nextSafety = new Set();

      for (let p = 0; p < pairCount; p++) {
        const a = this.candA[p];
        const b = this.candB[p];
        const sa = robots[a].state;
        const sb = robots[b].state;
        if (sa === 'station_service' || sa === 'charging' || sb === 'station_service' || sb === 'charging') {
          continue;
        }
        const sep = sweptObbMinDistance(
          this.snapX[a], this.snapZ[a], this.snapYaw[a],
          robots[a].x, robots[a].z, robots[a].yaw,
          this.snapX[b], this.snapZ[b], this.snapYaw[b],
          robots[b].x, robots[b].z, robots[b].yaw,
          hw, hl, encR
        );
        const key = a * N + b;
        if (sep < 0) {
          this.metrics.overlapPairTicks++;
          nextOverlap.add(key);
          if (!this.activeOverlapPairs.has(key)) {
            this.metrics.obbOverlapEvents++;
          }
        }
        if (sep < safetyM) {
          this.metrics.safetyViolationPairTicks++;
          nextSafety.add(key);
          if (!this.activeSafetyPairs.has(key)) {
            this.metrics.safetyBoundaryViolations++;
          }
        } else if (sep < safetyM + 0.45) {
          this.metrics.nearMissPairTicks++;
        }
      }
      this.activeOverlapPairs = nextOverlap;
      this.activeSafetyPairs = nextSafety;
      this.measurementElapsedSec += dt;
    }

    // Deadlock cycle detection & bounded recovery
    this._detectAndRecoverDeadlocks(dt);

    this.simTime += dt;
    this.tickCount++;
  }

  /**
   * Executes the full warm-up + measurement simulation and returns complete
   * Section 4 operational, safety, station, heatmap, and computational metrics.
   */
  runFullTrial() {
    const wallStart = typeof performance !== 'undefined' ? performance.now() : Date.now();

    if (!this.geometricallyFeasible) {
      return {
        engineVersion: V08_ENGINE_VERSION,
        status: 'GEOMETRICALLY_INFEASIBLE',
        warehouseId: this.warehouseId,
        warehouseName: this.compiled.name,
        fleetSize: this.fleetSize,
        policy: this.policy,
        demandRegime: this.demandRegime,
        disruption: this.disruption,
        seed: this.seed,
        geometricAudit: this.compiled.geometricAudit,
        reason: `Requested ${this.fleetSize} AMRs exceeds exact physical non-overlapping spawn limit (${this.compiled.geometricAudit.maxGeometricallyFeasibleRobots}) for ${this.compiled.name}.`,
      };
    }

    const totalTicks = Math.round(this.totalDurationSec / this.dt);
    for (let k = 0; k < totalTicks; k++) {
      this.step(this.dt);
    }

    const wallEnd = typeof performance !== 'undefined' ? performance.now() : Date.now();
    const wallClockMs = Number((wallEnd - wallStart).toFixed(2));

    return this.getSummary(wallClockMs);
  }

  getSummary(wallClockMs = 0) {
    if (!this.geometricallyFeasible) {
      return {
        engineVersion: V08_ENGINE_VERSION,
        status: 'GEOMETRICALLY_INFEASIBLE',
        warehouseId: this.warehouseId,
        fleetSize: this.fleetSize,
        geometricAudit: this.compiled.geometricAudit,
      };
    }

    const m = this.metrics;
    const measSec = Math.max(1e-6, this.measurementElapsedSec);
    const totalRobotSec = this.fleetSize * measSec;
    const measHours = measSec / 3600;

    const ordersPerHour = m.ordersCompleted / measHours;
    const throughputPerRobot = ordersPerHour / this.fleetSize;

    const sortedDurs = m.missionDurationsSec.slice().sort((a, b) => a - b);
    const meanMissionDur =
      sortedDurs.length > 0
        ? sortedDurs.reduce((s, v) => s + v, 0) / sortedDurs.length
        : 0;
    const p95MissionDur =
      sortedDurs.length > 0
        ? sortedDurs[Math.min(sortedDurs.length - 1, Math.floor(sortedDurs.length * 0.95))]
        : 0;

    const meanLeadTime =
      m.leadTimesSec.length > 0
        ? m.leadTimesSec.reduce((s, v) => s + v, 0) / m.leadTimesSec.length
        : 0;

    const meanRecoverySec =
      m.deadlockRecoveryTimesSec.length > 0
        ? m.deadlockRecoveryTimesSec.reduce((s, v) => s + v, 0) / m.deadlockRecoveryTimesSec.length
        : 0;

    // Station breakdown by type
    const stationStats = {};
    let opBusy = 0, opCap = 0, opFull = 0, opStations = 0, maxAnyQueue = 0;
    for (const type of ['inbound', 'packing', 'outbound', 'charging']) {
      const list = this.stationsByType[type];
      let busy = 0, cap = 0, full = 0, qWait = 0, maxQ = 0, done = 0;
      for (const st of list) {
        busy += st.busyBaySec;
        cap += st.slots * measSec;
        full += st.fullSec;
        qWait += st.queueWaitSec;
        if (st.maxQueueLen > maxQ) maxQ = st.maxQueueLen;
        done += st.servicesCompleted;
      }
      const utilPct = cap > 0 ? (busy / cap) * 100 : 0;
      const satPct = list.length > 0 ? (full / (list.length * measSec)) * 100 : 0;
      stationStats[type] = {
        stations: list.length,
        totalSlots: list.reduce((s, x) => s + x.slots, 0),
        utilisationPct: Number(utilPct.toFixed(2)),
        saturationPct: Number(satPct.toFixed(2)),
        queueWaitSec: Number(qWait.toFixed(2)),
        maxQueueLen: maxQ,
        servicesCompleted: done,
      };
      if (type !== 'charging') {
        opBusy += busy;
        opCap += cap;
        opFull += full;
        opStations += list.length;
        if (maxQ > maxAnyQueue) maxAnyQueue = maxQ;
      }
    }

    const overallStationUtilPct = opCap > 0 ? (opBusy / opCap) * 100 : 0;
    const overallStationSatPct = opStations > 0 ? (opFull / (opStations * measSec)) * 100 : 0;

    // Accounting sum check
    const accountedSec =
      m.productiveSec +
      m.stationQueueSec +
      m.aisleCongestionSec +
      m.idleSec +
      m.chargingSec +
      m.faultSec +
      m.unreachableSec;

    const peakHeapMB =
      typeof process !== 'undefined' && process.memoryUsage
        ? Number((process.memoryUsage().heapUsed / (1024 * 1024)).toFixed(2))
        : 0;

    const inFlightOrders = this.robots.filter((r) => r.mission && r.mission.kind === 'order').length;
    const endBacklogOrders = this.pendingOrders.length;

    return {
      engineVersion: V08_ENGINE_VERSION,
      status: 'COMPLETED',
      warehouseId: this.warehouseId,
      warehouseName: this.compiled.name,
      sizeClass: this.compiled.sizeClass,
      fleetSize: this.fleetSize,
      policy: this.policy,
      demandRegime: this.demandRegime,
      disruption: this.disruption,
      seed: this.seed,
      dt: this.dt,
      warmupSec: this.warmupSec,
      measureSec: Number(measSec.toFixed(2)),
      geometricAudit: this.compiled.geometricAudit,
      // Core Throughput & Productivity
      ordersCompleted: m.ordersCompleted,
      ordersCompletedOnTime: m.ordersCompletedOnTime,
      ordersCompletedLate: m.ordersCompletedLate,
      ordersPerHour: Number(ordersPerHour.toFixed(2)),
      throughputPerRobot: Number(throughputPerRobot.toFixed(3)),
      meanMissionDurationSec: Number(meanMissionDur.toFixed(2)),
      p95MissionDurationSec: Number(p95MissionDur.toFixed(2)),
      meanLeadTimeSec: Number(meanLeadTime.toFixed(2)),
      endBacklogOrders,
      inFlightOrders,
      // Mutually Exclusive State Breakdown (%)
      robotUtilisationPct: Number(((m.productiveSec / totalRobotSec) * 100).toFixed(2)),
      stationQueuePct: Number(((m.stationQueueSec / totalRobotSec) * 100).toFixed(2)),
      aisleCongestionPct: Number(((m.aisleCongestionSec / totalRobotSec) * 100).toFixed(2)),
      idlePct: Number(((m.idleSec / totalRobotSec) * 100).toFixed(2)),
      chargingPct: Number(((m.chargingSec / totalRobotSec) * 100).toFixed(2)),
      faultPct: Number(((m.faultSec / totalRobotSec) * 100).toFixed(2)),
      unreachablePct: Number(((m.unreachableSec / totalRobotSec) * 100).toFixed(2)),
      accountingBalanceErrorSec: Number(Math.abs(accountedSec - totalRobotSec).toFixed(4)),
      // Raw Wait & Distance
      totalAisleCongestionSec: Number(m.aisleCongestionSec.toFixed(2)),
      totalStationQueueSec: Number(m.stationQueueSec.toFixed(2)),
      avgWaitPerRobotSec: Number(((m.aisleCongestionSec + m.stationQueueSec) / this.fleetSize).toFixed(2)),
      totalDistanceM: Number(m.totalDistanceM.toFixed(1)),
      // Deadlocks & Rerouting
      deadlocksDetected: m.deadlocksDetected,
      deadlocksResolved: m.deadlocksResolved,
      deadlocksUnresolved: Math.max(0, m.deadlocksDetected - m.deadlocksResolved),
      meanRecoveryTimeSec: Number(meanRecoverySec.toFixed(2)),
      rerouteEvents: m.rerouteEvents,
      // Physical Clearance & Safety
      obbOverlapEvents: m.obbOverlapEvents,
      overlapPairTicks: m.overlapPairTicks,
      safetyBoundaryViolations: m.safetyBoundaryViolations,
      safetyViolationPairTicks: m.safetyViolationPairTicks,
      nearMissPairTicks: m.nearMissPairTicks,
      // Station Saturation
      overallStationUtilPct: Number(overallStationUtilPct.toFixed(2)),
      overallStationSatPct: Number(overallStationSatPct.toFixed(2)),
      maxStationQueueLen: maxAnyQueue,
      stationStats,
      // Spatial Heatmap
      heatmap: {
        cols: this.hmCols,
        rows: this.hmRows,
        cellSizeM: this.hmCellSize,
        waitSec: Array.from(this.heatmapWaitSec, (v) => Number(v.toFixed(1))),
      },
      // Computational Performance
      compute: {
        wallClockMs,
        totalTicks: this.tickCount,
        msPerTick: this.tickCount > 0 ? Number((wallClockMs / this.tickCount).toFixed(4)) : 0,
        simSpeedRatio: wallClockMs > 0 ? Number(((this.totalDurationSec * 1000) / wallClockMs).toFixed(1)) : 0,
        peakHeapMB,
      },
    };
  }
}
