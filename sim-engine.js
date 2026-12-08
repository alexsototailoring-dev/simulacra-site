/**
 * Simulacra Twin v0.3.2 — Geometry & Benchmark Integrity
 *
 * Pure ES module with ZERO DOM and ZERO Three.js dependencies.
 * Drives both the interactive 3D digital twin (via fixed-timestep accumulator)
 * and the accelerated headless Benchmark Lab (independent of FPS, WebGL, and CDN).
 *
 * Key v0.3.2 Integrity Upgrades (building on v0.3.1):
 *  1. Exact 2D Oriented Bounding Box (OBB) SAT intersection + adaptive branch-and-bound
 *     conservative swept OBB continuous collision detection (CCD) covering translation AND
 *     rotation for the 0.92 × 1.18 m chassis (enclosing diameter 1.4963 m), used consistently
 *     across motion conflict resolution, telemetry, and 3D visualization.
 *  2. Complete removal of residual robot-array ordering bias via canonical robot-ID ordering,
 *     snapshot-only Phase 1 pathfinding/sensing, deterministic idle order dispatch, and
 *     fixed-point iterative Phase 2 pairwise conflict resolution.
 *  3. Strengthened SLA accounting separating completed-on-time, completed-late, deadline-failed,
 *     unreachable-failed, and outstanding orders, plus lead time (mean & P95), adherence %,
 *     and lateness (mean & max).
 *  4. Strict configuration validation rejecting invalid scenario names, unsupported fleet sizes,
 *     and invalid policy/profile parameters instead of silently falling back to defaults.
 */

export const SIM_VERSION = 'Simulacra Twin v0.5.1 — Gazebo Control Integrity & Scientific Validation';
export const ENGINE_CORE_BASELINE = 'Simulacra Twin v0.3.2 — Geometry & Benchmark Integrity';
export const FIXED_DT = 0.05; // 20 Hz deterministic simulation timestep (seconds)
export const SUPPORTED_FLEET_SIZES = Object.freeze([1, 5]);
export const VALID_CONTROL_MODES = Object.freeze(['internal', 'external', 'gazebo']);
export const VALID_BACKENDS = Object.freeze(['internal', 'ros2_external', 'gazebo_harmonic']);
export const ESTOP_RESET_CONFIRMATION = 'CONFIRM_ESTOP_RESET';
export const MAX_EXTERNAL_ANGULAR_VEL = 2.2; // rad/s
export const DEFAULT_EXTERNAL_CMD_TIMEOUT_SEC = 0.5;
export const DEFAULT_EXTERNAL_HEARTBEAT_TIMEOUT_SEC = 1.5;
export const DEFAULT_EXTERNAL_MAX_CMD_AGE_SEC = 0.5;
export const DEFAULT_MAX_FUTURE_SKEW_SEC = 0.25;
export const LIDAR_MOUNT_OFFSET_FORWARD_M = 0.38; // +X in amr_01/base_link (+Z in Three.js local)
export const LIDAR_MOUNT_HEIGHT_M = 0.46;         // +Z in amr_01/base_link (+Y in Three.js local)

export function getMonotonicNowSec() {
  if (typeof performance !== 'undefined' && typeof performance.now === 'function') {
    return performance.now() / 1000;
  }
  return Date.now() / 1000;
}

// Physical rectangular robot footprint (0.92 m width × 1.18 m length)
const FOOTPRINT_WIDTH = 0.92;
const FOOTPRINT_LENGTH = 1.18;
const FOOTPRINT_HALF_W = FOOTPRINT_WIDTH / 2; // 0.46 m (local X / lateral)
const FOOTPRINT_HALF_L = FOOTPRINT_LENGTH / 2; // 0.59 m (local Z / forward)
const ENCLOSING_RADIUS = Math.hypot(FOOTPRINT_HALF_W, FOOTPRINT_HALF_L); // ~0.748131 m
const ENCLOSING_DIAMETER = ENCLOSING_RADIUS * 2; // ~1.496262 m (~1.497 m)

export const ROBOT_FOOTPRINT = {
  width: FOOTPRINT_WIDTH,
  length: FOOTPRINT_LENGTH,
  halfWidth: FOOTPRINT_HALF_W,
  halfLength: FOOTPRINT_HALF_L,
  enclosingRadius: ENCLOSING_RADIUS,
  enclosingDiameter: ENCLOSING_DIAMETER,
};

// Policy-independent OBB clearance thresholds (measured between exact 0.92 × 1.18 m rectangles)
export const OVERLAP_OBB_EXIT_CLEARANCE_M = 0.02; // 2 cm hysteresis for episode exit only; continuing overlap is never masked
export const SAFETY_OBB_CLEARANCE_M = 0.35; // Non-overlap OBB clearance < 0.35 m -> safety boundary violation
export const SAFETY_OBB_EXIT_CLEARANCE_M = 0.41;
export const NEAR_MISS_OBB_CLEARANCE_M = 0.85; // Closing approach with 0.35 m <= OBB clearance < 0.85 m -> near miss
export const NEAR_MISS_OBB_EXIT_CLEARANCE_M = 0.95;
// Backward-referenced conservative enclosing center-distance constant
export const COLLISION_RADIUS = ENCLOSING_DIAMETER;

export const MAX_ACTIVE_BLOCKAGES = 3;
export const ROBOT_AUTO_REPAIR_SEC = 14.0;
export const UNREACHABLE_RETRY_INTERVAL_SEC = 1.5;
export const UNREACHABLE_ORDER_FAIL_SEC = 45.0;
export const ORDER_SLA_DEADLINE_SEC = 180.0;

// Shared hardware dynamics used in Fair Benchmark Mode (and shared accel/decel in Operational Profile)
export const SHARED_HARDWARE = {
  maxSpeed: 2.85, // m/s
  maxAccel: 2.40, // m/s^2
  maxDecel: 3.60, // m/s^2
  batteryDrainBase: 0.28,
  batteryDrainSpeedCoeff: 0.14,
};

export const BENCHMARK_PROFILES = {
  fair: {
    key: 'fair',
    label: 'Fair Scientific Mode',
    shortLabel: 'Fair Mode',
    description:
      'Identical maxSpeed (2.85 m/s), acceleration (2.40 m/s²), deceleration (3.60 m/s²), footprint, and exogenous workload across Free, Balanced, and Strict. Isolates pure coordination & routing behavior.',
    equalizeHardware: true,
  },
  operational: {
    key: 'operational',
    label: 'Operational Speed Profile',
    shortLabel: 'Operational Profile',
    description:
      'Preserves policy-specific speed limits (Free 3.15 m/s, Balanced 2.85 m/s, Strict 2.50 m/s) with shared acceleration dynamics and v0.3.1 engine integrity fixes.',
    equalizeHardware: false,
  },
};

export const WAREHOUSE = {
  width: 48,
  depth: 34,
  wallHeight: 5.6,
};

// Inner clear floor envelope matching perimeter walls in twin.js (with 0.15 m safety inset)
export const WAREHOUSE_INNER_BOUNDS = Object.freeze({
  minX: -WAREHOUSE.width / 2 + 0.15,
  maxX: WAREHOUSE.width / 2 - 0.15,
  minZ: -WAREHOUSE.depth / 2 + 0.15,
  maxZ: WAREHOUSE.depth / 2 - 0.15,
});

// Exact 2D footprint boxes matching every physical 3D rack, pallet dock, conveyor,
// and charging tower rendered in twin.js (used for external collision checks & real LiDAR raycasts).
export const WAREHOUSE_STATIC_OBSTACLES = Object.freeze([
  // Storage Rack Blocks (North row: 3 bays × 2.25m = 6.75m; South row: 2.6 bays × 2.25m = 5.85m)
  { id: 'rack_a_north', kind: 'rack', cx: -9.5, cz: -8.1, width: 2.0, depth: 6.75 },
  { id: 'rack_a_south', kind: 'rack', cx: -9.5, cz: 1.5, width: 2.0, depth: 5.85 },
  { id: 'rack_b_north', kind: 'rack', cx: -3.2, cz: -8.1, width: 2.0, depth: 6.75 },
  { id: 'rack_b_south', kind: 'rack', cx: -3.2, cz: 1.5, width: 2.0, depth: 5.85 },
  { id: 'rack_c_north', kind: 'rack', cx: 3.2, cz: -8.1, width: 2.0, depth: 6.75 },
  { id: 'rack_c_south', kind: 'rack', cx: 3.2, cz: 1.5, width: 2.0, depth: 5.85 },
  { id: 'rack_d_north', kind: 'rack', cx: 9.5, cz: -8.1, width: 2.0, depth: 6.75 },
  { id: 'rack_d_south', kind: 'rack', cx: 9.5, cz: 1.5, width: 2.0, depth: 5.85 },
  // Inbound & Outbound Dock Pallet Stacks
  { id: 'inbound_pallets', kind: 'dock', cx: -21.7, cz: -3.0, width: 2.2, depth: 10.6 },
  { id: 'outbound_pallets', kind: 'dock', cx: 21.7, cz: -3.0, width: 2.2, depth: 10.6 },
  // Packing Station Conveyor & Tables
  { id: 'packing_station', kind: 'packing', cx: 1.0, cz: 13.4, width: 13.0, depth: 3.6 },
  // Charging Bay Dock Towers (along south wall behind CH_1..CH_5)
  { id: 'charging_towers', kind: 'charger', cx: -17.0, cz: 15.25, width: 8.65, depth: 0.45 },
]);

export const POLICIES = {
  free: {
    key: 'free',
    label: 'Free',
    color: '#38bdf8',
    congestionWeight: 0.1,
    safetyRadius: 1.05,
    yieldRadius: 1.65,
    safetyObbClearanceM: 0.0,
    yieldObbClearanceM: 0.35,
    maxSpeed: 3.15, // Used only in 'operational' profile; overridden to 2.85 in 'fair' mode
    yieldDotThreshold: 0.68,
    sidePriorityYield: false,
    enforcesPreOverlapStop: false,
  },
  balanced: {
    key: 'balanced',
    label: 'Balanced',
    color: '#22c55e',
    congestionWeight: 2.8,
    safetyRadius: 1.85, // Enclosing diameter (1.496m) + 0.35m OBB safety clearance
    yieldRadius: 3.0,
    safetyObbClearanceM: SAFETY_OBB_CLEARANCE_M, // 0.35 m exact OBB clearance
    yieldObbClearanceM: 1.15,
    maxSpeed: 2.85,
    yieldDotThreshold: 0.28,
    sidePriorityYield: true,
    enforcesPreOverlapStop: true,
    minObbClearanceM: 0.02, // Guaranteed positive clearance between rectangular OBBs
  },
  strict: {
    key: 'strict',
    label: 'Strict',
    color: '#a855f7',
    congestionWeight: 6.5,
    safetyRadius: 2.15, // Enclosing diameter (1.496m) + 0.65m OBB safety clearance
    yieldRadius: 3.95,
    safetyObbClearanceM: 0.65, // Conservative exact OBB clearance
    yieldObbClearanceM: 1.75,
    maxSpeed: 2.5, // Used only in 'operational' profile; overridden to 2.85 in 'fair' mode
    yieldDotThreshold: 0.12,
    sidePriorityYield: true,
    enforcesPreOverlapStop: true,
    minObbClearanceM: 0.08, // Conservative positive clearance between rectangular OBBs
  },
};

export const POLICY_ORDER = ['free', 'balanced', 'strict'];

export function validateSimulationConfig(options = {}, { allowCompareAll = false } = {}) {
  const out = {};

  if (options.fleetSize !== undefined) {
    const fs = Number(options.fleetSize);
    if (!Number.isInteger(fs) || !SUPPORTED_FLEET_SIZES.includes(fs)) {
      throw new RangeError(
        `Unsupported fleetSize "${options.fleetSize}". Supported fleet sizes are: ${SUPPORTED_FLEET_SIZES.join(', ')}.`
      );
    }
    out.fleetSize = fs;
  }

  if (options.scenarioKey !== undefined) {
    if (typeof options.scenarioKey !== 'string' || !Object.prototype.hasOwnProperty.call(SCENARIOS, options.scenarioKey)) {
      throw new RangeError(
        `Invalid scenarioKey "${options.scenarioKey}". Valid scenarios are: ${Object.keys(SCENARIOS).join(', ')}.`
      );
    }
    out.scenarioKey = options.scenarioKey;
  }

  const policyField = options.policyMode !== undefined ? 'policyMode' : 'policyKey';
  const rawPolicy = options.policyMode !== undefined ? options.policyMode : options.policyKey;
  if (rawPolicy !== undefined) {
    const validPolicy =
      typeof rawPolicy === 'string' &&
      (Object.prototype.hasOwnProperty.call(POLICIES, rawPolicy) || (allowCompareAll && rawPolicy === 'compare_all'));
    if (!validPolicy) {
      const allowed = allowCompareAll ? ['compare_all', ...POLICY_ORDER] : POLICY_ORDER;
      throw new RangeError(
        `Invalid ${policyField} "${rawPolicy}". Valid values are: ${allowed.join(', ')}.`
      );
    }
    out[policyField] = rawPolicy;
  }

  if (options.benchmarkProfile !== undefined) {
    if (
      typeof options.benchmarkProfile !== 'string' ||
      !Object.prototype.hasOwnProperty.call(BENCHMARK_PROFILES, options.benchmarkProfile)
    ) {
      throw new RangeError(
        `Invalid benchmarkProfile "${options.benchmarkProfile}". Valid profiles are: ${Object.keys(BENCHMARK_PROFILES).join(', ')}.`
      );
    }
    out.benchmarkProfile = options.benchmarkProfile;
  }

  if (options.durationSec !== undefined) {
    const d = Number(options.durationSec);
    if (!Number.isFinite(d) || d <= 0) {
      throw new RangeError(`Invalid durationSec "${options.durationSec}". Must be a positive finite number.`);
    }
    out.durationSec = d;
  }

  if (options.trials !== undefined) {
    const tr = Number(options.trials);
    if (!Number.isInteger(tr) || tr < 1 || tr > 50) {
      throw new RangeError(`Invalid trials "${options.trials}". Must be an integer between 1 and 50.`);
    }
    out.trials = tr;
  }

  return out;
}

export function getEffectivePolicy(policyKey, benchmarkProfile = 'fair') {
  if (!Object.prototype.hasOwnProperty.call(POLICIES, policyKey)) {
    throw new RangeError(`Invalid policyKey "${policyKey}".`);
  }
  if (!Object.prototype.hasOwnProperty.call(BENCHMARK_PROFILES, benchmarkProfile)) {
    throw new RangeError(`Invalid benchmarkProfile "${benchmarkProfile}".`);
  }
  const base = POLICIES[policyKey];
  const profile = BENCHMARK_PROFILES[benchmarkProfile];
  return {
    ...base,
    maxSpeed: profile.equalizeHardware ? SHARED_HARDWARE.maxSpeed : base.maxSpeed,
    maxAccel: SHARED_HARDWARE.maxAccel,
    maxDecel: SHARED_HARDWARE.maxDecel,
  };
}

export const SCENARIOS = {
  normal: {
    key: 'normal',
    label: 'Normal Warehouse Operations',
    shortLabel: 'Normal Ops',
    description:
      'Standard inbound-to-outbound order flow with nominal station dwell times, shared timestamped order arrivals every 12s, and zero injected failures.',
    dwellSec: 1.1,
    orderIntervalSec: 12.0,
    viaStorageProb: 0.45,
    blockageSchedule: null,
    breakdownSchedule: null,
  },
  high_demand: {
    key: 'high_demand',
    label: 'High Task Demand',
    shortLabel: 'High Demand',
    description:
      'Accelerated station turnaround (0.3s dwell) and rapid shared order arrivals every 7.5s creating dense corridor contention.',
    dwellSec: 0.3,
    orderIntervalSec: 7.5,
    viaStorageProb: 0.2,
    blockageSchedule: null,
    breakdownSchedule: null,
  },
  blocked_aisle: {
    key: 'blocked_aisle',
    label: 'Blocked Aisle',
    shortLabel: 'Blocked Aisle',
    description:
      'Deterministic aisle obstructions injected every 42s (starting at t=14s, lasting 26s) with shared order arrivals every 11s forcing live A* detours.',
    dwellSec: 0.85,
    orderIntervalSec: 11.0,
    viaStorageProb: 0.4,
    blockageSchedule: { startSec: 14, intervalSec: 42, durationSec: 26 },
    breakdownSchedule: null,
  },
  robot_breakdown: {
    key: 'robot_breakdown',
    label: 'Robot Breakdown',
    shortLabel: 'Robot Fault',
    description:
      'Deterministic mid-route AMR breakdowns every 46s (starting at t=18s, 14s repair) with shared order arrivals every 11s creating live corridor obstacles.',
    dwellSec: 0.85,
    orderIntervalSec: 11.0,
    viaStorageProb: 0.4,
    blockageSchedule: null,
    breakdownSchedule: { startSec: 18, intervalSec: 46, repairSec: 14 },
  },
  combined_stress: {
    key: 'combined_stress',
    label: 'Combined Stress Scenario',
    shortLabel: 'Combined Stress',
    description:
      'High task demand (orders every 7.5s) combined with overlapping aisle blockages (every 36s) and mid-operation robot breakdowns (every 44s).',
    dwellSec: 0.4,
    orderIntervalSec: 7.5,
    viaStorageProb: 0.25,
    blockageSchedule: { startSec: 12, intervalSec: 36, durationSec: 26 },
    breakdownSchedule: { startSec: 22, intervalSec: 44, repairSec: 14 },
  },
};

export const METRIC_DEFINITIONS = [
  {
    key: 'tasksCompleted',
    label: 'Orders Completed',
    unit: 'orders',
    decimals: 1,
    higherIsBetter: true,
    formula: 'Count of shared exogenous warehouse orders completed end-to-end at outbound dispatch.',
  },
  {
    key: 'throughputPerMin',
    label: 'Throughput',
    unit: 'orders/min',
    decimals: 2,
    higherIsBetter: true,
    formula: '(Orders Completed / Simulated Duration in seconds) × 60.',
  },
  {
    key: 'ordersReleased',
    label: 'Orders Released',
    unit: 'orders',
    decimals: 1,
    higherIsBetter: null,
    formula: 'Total timestamped orders released by the shared exogenous order schedule during the trial (identical across policies).',
  },
  {
    key: 'ordersAssigned',
    label: 'Orders Assigned',
    unit: 'orders',
    decimals: 1,
    higherIsBetter: true,
    formula: 'Count of released orders claimed by an active robot during the trial.',
  },
  {
    key: 'ordersPending',
    label: 'Orders Pending',
    unit: 'orders',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Released orders still waiting unassigned in the shared backlog at trial end.',
  },
  {
    key: 'ordersCompletedOnTime',
    label: 'Orders Completed On Time',
    unit: 'orders',
    decimals: 1,
    higherIsBetter: true,
    formula: 'Completed orders delivered at or before their SLA deadline (completedAt <= createdAt + 180s).',
  },
  {
    key: 'ordersCompletedLate',
    label: 'Orders Completed Late',
    unit: 'orders',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Completed orders delivered after their SLA deadline (completedAt > createdAt + 180s).',
  },
  {
    key: 'ordersFailedDeadline',
    label: 'Deadline Failures (Unassigned)',
    unit: 'orders',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Unassigned backlog orders whose SLA deadline expired before any robot claimed them.',
  },
  {
    key: 'ordersOutstanding',
    label: 'Orders Outstanding',
    unit: 'orders',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Orders still open at trial end (ordersInProgress + ordersPending). Conserves released === onTime + late + failed + outstanding.',
  },
  {
    key: 'ordersFailed',
    label: 'Orders Failed',
    unit: 'orders',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Total failed orders (ordersFailedDeadline + ordersFailedUnreachable).',
  },
  {
    key: 'taskCompletionRatePct',
    label: 'Order Completion Rate',
    unit: '%',
    decimals: 1,
    higherIsBetter: true,
    formula: '(Orders Completed / Orders Released) × 100 against the identical shared exogenous order schedule.',
  },
  {
    key: 'slaAdherencePct',
    label: 'SLA Adherence (Resolved)',
    unit: '%',
    decimals: 1,
    higherIsBetter: true,
    formula: '(Orders Completed On Time / (Completed On Time + Completed Late + Orders Failed)) × 100. Measures deadline adherence among resolved orders; not enterprise WMS SLA validation.',
  },
  {
    key: 'orderLeadTimeMeanSec',
    label: 'Order Lead Time (Mean)',
    unit: 's',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Mean elapsed time from exogenous order release (createdAt) to outbound delivery (completedAt) across completed orders.',
  },
  {
    key: 'orderLeadTimeP95Sec',
    label: 'Order Lead Time (P95)',
    unit: 's',
    decimals: 1,
    higherIsBetter: false,
    formula: '95th percentile lead time (completedAt - createdAt) across completed orders.',
  },
  {
    key: 'orderLatenessMeanSec',
    label: 'Order Lateness (Mean)',
    unit: 's',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Mean lateness (completedAt - deadlineSec) across orders completed after deadline (0 if none late).',
  },
  {
    key: 'orderLatenessMaxSec',
    label: 'Order Lateness (Max)',
    unit: 's',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Maximum lateness (completedAt - deadlineSec) among orders completed after deadline (0 if none late).',
  },
  {
    key: 'totalDistanceM',
    label: 'Total Distance',
    unit: 'm',
    decimals: 1,
    higherIsBetter: null,
    formula: 'Sum of committed Euclidean distances travelled across all active robots.',
  },
  {
    key: 'avgDistanceM',
    label: 'Avg Distance / Robot',
    unit: 'm/robot',
    decimals: 1,
    higherIsBetter: null,
    formula: 'Total Distance / Active Fleet Size.',
  },
  {
    key: 'robotUtilisationPct',
    label: 'Robot Utilisation (Exclusive)',
    unit: '%',
    decimals: 1,
    higherIsBetter: true,
    formula: '(Exclusive Productive Seconds [unimpeded order motion + station transfer] / (Fleet Size × Duration)) × 100. Strictly mutually exclusive with congestion, deadlock, unreachable, fault, charging, and idle time.',
  },
  {
    key: 'congestionWaitSec',
    label: 'Congestion & Wait Time',
    unit: 's',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Mutually exclusive robot-seconds spent yielding, in safety hold, or in overlap pause (never double-counted in utilisation).',
  },
  {
    key: 'stationQueueWaitSec',
    label: 'Station Queue Wait',
    unit: 's',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Subset of waiting time spent behind a robot actively dwelling at a station (distinguished from deadlocks).',
  },
  {
    key: 'yieldEvents',
    label: 'Yield Events',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Count of discrete transitions into yielding/safety-hold deceleration between robots.',
  },
  {
    key: 'overlapEvents',
    label: 'OBB Overlap Events',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: `Count of distinct robot-pair oriented bounding box (0.92 × 1.18 m) overlap episodes detected by conservative swept OBB CCD (translation + rotation); exits at >= ${OVERLAP_OBB_EXIT_CLEARANCE_M}m OBB clearance.`,
  },
  {
    key: 'overlapDurationSec',
    label: 'Continuing Overlap Time',
    unit: 'pair-s',
    decimals: 2,
    higherIsBetter: false,
    formula: 'Cumulative pair-seconds during which two 0.92 × 1.18 m oriented robot footprints physically intersect (every overlapping pair-tick counted; zero cooldown concealment).',
  },
  {
    key: 'overlapPairTicks',
    label: 'OBB Overlap Pair-Ticks',
    unit: 'pair-ticks',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Exact integer count of robot-pair simulation ticks with rectangular OBB intersection (overlapDurationSec / dt).',
  },
  {
    key: 'safetyBoundaryViolations',
    label: 'Safety Boundary Violations',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: `Count of non-overlap robot-pair entries with exact OBB clearance < ${SAFETY_OBB_CLEARANCE_M}m (exits at >= ${SAFETY_OBB_EXIT_CLEARANCE_M}m).`,
  },
  {
    key: 'nearMissEvents',
    label: 'Near Miss Events',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: `Count of closing robot-pair approaches with ${SAFETY_OBB_CLEARANCE_M}m <= OBB clearance < ${NEAR_MISS_OBB_CLEARANCE_M}m and closing velocity > 0.15 m/s.`,
  },
  {
    key: 'rerouteEvents',
    label: 'Rerouting Events',
    unit: 'events',
    decimals: 1,
    higherIsBetter: null,
    formula: 'Count of dynamic A* route recalculations triggered by blockages, faulted robots, or prolonged congestion.',
  },
  {
    key: 'deadlocksDetected',
    label: 'Deadlock Cycles Detected',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Count of genuine directed wait-for cycles detected among non-dwelling robots (excludes ordinary station queues and single-blocker congestion).',
  },
  {
    key: 'deadlocksResolved',
    label: 'Deadlock Cycles Resolved',
    unit: 'events',
    decimals: 1,
    higherIsBetter: null,
    formula: 'Count of detected wait-for deadlock cycles successfully cleared via priority escape-node backoff.',
  },
  {
    key: 'prolongedCongestionEvents',
    label: 'Prolonged Congestion Standoffs',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Count of non-cyclic stalls (>= 2.5s) behind a faulted, unreachable, or stationary non-dwelling robot (tracked separately from wait-for cycles).',
  },
  {
    key: 'unreachableEvents',
    label: 'Unreachable Route Events',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Count of entries into explicit route-unreachable hold/parking state when no valid unblocked A* path exists.',
  },
  {
    key: 'hardwareRepairMeanSec',
    label: 'Hardware Repair Mean',
    unit: 's',
    decimals: 2,
    higherIsBetter: false,
    formula: 'Arithmetic mean duration of completed AMR hardware breakdown repairs (isolated from deadlock & reroute recovery).',
  },
  {
    key: 'deadlockRecoveryMeanSec',
    label: 'Deadlock Recovery Mean',
    unit: 's',
    decimals: 2,
    higherIsBetter: false,
    formula: 'Arithmetic mean duration from genuine deadlock cycle detection until escape-node resolution.',
  },
  {
    key: 'rerouteRecoveryMeanSec',
    label: 'Reroute Recovery Mean',
    unit: 's',
    decimals: 2,
    higherIsBetter: false,
    formula: 'Arithmetic mean duration from dynamic detour initiation until unimpeded cruise resumes.',
  },
  {
    key: 'unresolvedRecoveriesTotal',
    label: 'Unresolved Recoveries',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Count of hardware repairs, deadlock recoveries, and reroute recoveries still incomplete at trial end.',
  },
  {
    key: 'abortedRecoveriesTotal',
    label: 'Aborted Recoveries',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Count of active deadlock or reroute recoveries interrupted/aborted by a hardware fault or unreachable route.',
  },
  {
    key: 'scheduleDivergenceCount',
    label: 'Failure Schedule Divergences',
    unit: 'events',
    decimals: 1,
    higherIsBetter: false,
    formula: 'Count of scheduled exogenous failures skipped without substitution because target was already faulted or would disconnect the warehouse graph.',
  },
];

// ============================================================================
// WAREHOUSE GRAPH & TOPOLOGY
// ============================================================================
export const NODES = {
  W_N:  { x: -13.5, z: -14.0 },
  W_M1: { x: -13.5, z: -6.0 },
  W_C:  { x: -13.5, z: -3.0 },
  W_M2: { x: -13.5, z: 0.0 },
  W_S:  { x: -13.5, z: 7.5 },
  W_CH: { x: -13.5, z: 11.2 },

  IN_1: { x: -17.2, z: -6.0 },
  IN_2: { x: -17.2, z: 0.0 },

  A1_N: { x: -6.35, z: -14.0 },
  A1_C: { x: -6.35, z: -3.0 },
  A1_S: { x: -6.35, z: 7.5 },

  A2_N: { x: 0.0, z: -14.0 },
  A2_C: { x: 0.0, z: -3.0 },
  A2_S: { x: 0.0, z: 7.5 },

  A3_N: { x: 6.35, z: -14.0 },
  A3_C: { x: 6.35, z: -3.0 },
  A3_S: { x: 6.35, z: 7.5 },

  E_N:  { x: 13.5, z: -14.0 },
  E_M1: { x: 13.5, z: -6.0 },
  E_C:  { x: 13.5, z: -3.0 },
  E_M2: { x: 13.5, z: 0.0 },
  E_S:  { x: 13.5, z: 7.5 },

  OUT_1: { x: 17.2, z: -6.0 },
  OUT_2: { x: 17.2, z: 0.0 },

  PK_1: { x: -4.0, z: 10.2 },
  PK_2: { x: 1.0,  z: 10.2 },
  PK_3: { x: 6.0,  z: 10.2 },

  CH_W: { x: -19.0, z: 11.2 },
  CH_1: { x: -21.0, z: 13.8 },
  CH_2: { x: -19.0, z: 13.8 },
  CH_3: { x: -17.0, z: 13.8 },
  CH_4: { x: -15.0, z: 13.8 },
  CH_5: { x: -13.0, z: 13.8 },
};

const ALL_NODE_IDS = Object.keys(NODES);

export const EDGE_PAIRS = [
  ['W_N', 'W_M1'], ['W_M1', 'W_C'], ['W_C', 'W_M2'], ['W_M2', 'W_S'], ['W_S', 'W_CH'],
  ['W_M1', 'IN_1'], ['W_M2', 'IN_2'], ['IN_1', 'IN_2'],
  ['W_N', 'A1_N'], ['A1_N', 'A2_N'], ['A2_N', 'A3_N'], ['A3_N', 'E_N'],
  ['W_C', 'A1_C'], ['A1_C', 'A2_C'], ['A2_C', 'A3_C'], ['A3_C', 'E_C'],
  ['W_S', 'A1_S'], ['A1_S', 'A2_S'], ['A2_S', 'A3_S'], ['A3_S', 'E_S'],
  ['A1_N', 'A1_C'], ['A1_C', 'A1_S'],
  ['A2_N', 'A2_C'], ['A2_C', 'A2_S'],
  ['A3_N', 'A3_C'], ['A3_C', 'A3_S'],
  ['E_N', 'E_M1'], ['E_M1', 'E_C'], ['E_C', 'E_M2'], ['E_M2', 'E_S'],
  ['E_M1', 'OUT_1'], ['E_M2', 'OUT_2'], ['OUT_1', 'OUT_2'],
  ['A1_S', 'PK_1'], ['A2_S', 'PK_2'], ['A3_S', 'PK_3'],
  ['PK_1', 'PK_2'], ['PK_2', 'PK_3'],
  ['W_CH', 'CH_W'],
  ['CH_W', 'CH_1'], ['CH_W', 'CH_2'], ['CH_W', 'CH_3'],
  ['W_CH', 'CH_4'], ['W_CH', 'CH_5'],
];

export const BLOCKABLE_CORRIDORS = [
  { a: 'A1_N', b: 'A1_C', name: 'Aisle 1 North' },
  { a: 'A1_C', b: 'A1_S', name: 'Aisle 1 South' },
  { a: 'A2_N', b: 'A2_C', name: 'Aisle 2 North' },
  { a: 'A2_C', b: 'A2_S', name: 'Aisle 2 South' },
  { a: 'A3_N', b: 'A3_C', name: 'Aisle 3 North' },
  { a: 'A3_C', b: 'A3_S', name: 'Aisle 3 South' },
  { a: 'A1_C', b: 'A2_C', name: 'Cross-Aisle West' },
  { a: 'A2_C', b: 'A3_C', name: 'Cross-Aisle East' },
  { a: 'A1_S', b: 'A2_S', name: 'South Blvd West' },
  { a: 'A2_S', b: 'A3_S', name: 'South Blvd East' },
];

export const ROBOT_SPECS = [
  { id: 'AMR-01', startNode: 'IN_1', accent: 0x38bdf8, battery: 94, initialStage: 'to_packing' },
  { id: 'AMR-02', startNode: 'A1_C', accent: 0x818cf8, battery: 82, initialStage: 'to_outbound' },
  { id: 'AMR-03', startNode: 'PK_2', accent: 0x34d399, battery: 71, initialStage: 'to_outbound' },
  { id: 'AMR-04', startNode: 'E_M1', accent: 0xf472b6, battery: 58, initialStage: 'to_inbound' },
  { id: 'AMR-05', startNode: 'CH_3', accent: 0xfbbf24, battery: 34, initialStage: 'charging' },
];

const INBOUND_NODES = ['IN_1', 'IN_2'];
const STORAGE_NODES = ['A1_C', 'A2_C', 'A3_C', 'A1_N', 'A2_N', 'A3_N'];
const PACKING_NODES = ['PK_1', 'PK_2', 'PK_3'];
const OUTBOUND_NODES = ['OUT_1', 'OUT_2'];
const CHARGER_NODES = ['CH_1', 'CH_2', 'CH_3', 'CH_4', 'CH_5'];
const STATION_NODES = new Set([...INBOUND_NODES, ...PACKING_NODES, ...OUTBOUND_NODES, ...CHARGER_NODES]);

export function edgeKey(a, b) {
  return a < b ? `${a}|${b}` : `${b}|${a}`;
}

export function pairKeyOf(idA, idB) {
  return idA < idB ? `${idA}|${idB}` : `${idB}|${idA}`;
}

export const ADJACENCY = {};
ALL_NODE_IDS.forEach((id) => { ADJACENCY[id] = []; });
EDGE_PAIRS.forEach(([a, b]) => {
  const na = NODES[a];
  const nb = NODES[b];
  const dist = Math.hypot(nb.x - na.x, nb.z - na.z);
  ADJACENCY[a].push({ to: b, dist });
  ADJACENCY[b].push({ to: a, dist });
});

// ============================================================================
// DETERMINISTIC SEED PARSING & PRNG (Mulberry32)
// ============================================================================
export function parseSeed(value, fallback = 42) {
  if (value === '' || value === null || value === undefined) return fallback;
  const n = Number(value);
  return Number.isFinite(n) ? Math.max(0, Math.floor(n)) : fallback;
}

export function createRng(seed) {
  let a = (parseSeed(seed, 0) >>> 0);
  function nextFloat() {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  nextFloat.getState = () => a >>> 0;
  nextFloat.setState = (stateUint32) => {
    a = (Number(stateUint32) >>> 0);
  };
  return nextFloat;
}

export function deriveTrialSeed(baseSeed, trialNumber) {
  const b = (parseSeed(baseSeed, 0) >>> 0);
  const t = (Math.max(1, Math.floor(Number(trialNumber) || 1)) >>> 0);
  return (Math.imul(b ^ 0x9e3779b9, 2654435761) + Math.imul(t, 1013904223)) >>> 0;
}

function pickFrom(arr, rng) {
  return arr[Math.floor(rng() * arr.length)];
}

export function formatSimClock(sec) {
  const mins = Math.floor(sec / 60);
  const s = Math.floor(sec % 60);
  return `${String(mins).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
}

// ============================================================================
// EXACT CONTINUOUS SWEPT SEGMENT CLOSEST-APPROACH DISTANCE
// ============================================================================
export function sweptSegmentMinDist(ax0, az0, ax1, az1, bx0, bz0, bx1, bz1) {
  const dx0 = bx0 - ax0;
  const dz0 = bz0 - az0;
  const rvx = (bx1 - bx0) - (ax1 - ax0);
  const rvz = (bz1 - bz0) - (az1 - az0);
  const denom = rvx * rvx + rvz * rvz;
  let u = 0;
  if (denom > 1e-12) {
    u = -(dx0 * rvx + dz0 * rvz) / denom;
    if (u < 0) u = 0;
    else if (u > 1) u = 1;
  }
  const cx = dx0 + u * rvx;
  const cz = dz0 + u * rvz;
  return Math.hypot(cx, cz);
}

// ============================================================================
// EXACT 2D ORIENTED BOUNDING BOX (OBB) GEOMETRY & CONSERVATIVE SWEPT CCD
// Chassis: width 0.92 m (local X) × length 1.18 m (local Z), rotated by yaw
// around +Y matching Three.js rotation.y:
//   local forward (0, 1) -> (sin(yaw), cos(yaw))
//   local right   (1, 0) -> (cos(yaw), -sin(yaw))
// ============================================================================
export function wrapAngleDelta(delta) {
  let d = delta;
  while (d > Math.PI) d -= Math.PI * 2;
  while (d < -Math.PI) d += Math.PI * 2;
  return d;
}

/**
 * Shortest-arc wrapped angular distance between two angles in radians, always in [0, PI].
 */
export function wrappedAngularDistance(angleA, angleB) {
  return Math.abs(wrapAngleDelta(Number(angleA) - Number(angleB)));
}

export function getObbCorners(
  x,
  z,
  yaw,
  halfW = ROBOT_FOOTPRINT.halfWidth,
  halfL = ROBOT_FOOTPRINT.halfLength
) {
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  const rx = c * halfW;
  const rz = -s * halfW;
  const fx = s * halfL;
  const fz = c * halfL;
  return [
    [x + rx + fx, z + rz + fz],
    [x - rx + fx, z - rz + fz],
    [x - rx - fx, z - rz - fz],
    [x + rx - fx, z + rz - fz],
  ];
}

/**
 * Exact 2D Separating Axis Theorem (SAT) test for two oriented rectangles.
 * Returns true iff the two OBBs intersect or touch (within optional pad >= 0).
 */
export function obbSatIntersects(
  ax,
  az,
  ayaw,
  bx,
  bz,
  byaw,
  pad = 0,
  halfW = ROBOT_FOOTPRINT.halfWidth,
  halfL = ROBOT_FOOTPRINT.halfLength
) {
  const dx = bx - ax;
  const dz = bz - az;
  const maxDist = 2 * Math.hypot(halfW, halfL) + pad;
  if (dx * dx + dz * dz > maxDist * maxDist + 1e-12) return false;

  const ca = Math.cos(ayaw);
  const sa = Math.sin(ayaw);
  const cb = Math.cos(byaw);
  const sb = Math.sin(byaw);

  const hw = halfW + pad * 0.5;
  const hl = halfL + pad * 0.5;

  const axes = [
    [ca, -sa],
    [sa, ca],
    [cb, -sb],
    [sb, cb],
  ];

  for (let i = 0; i < 4; i++) {
    const ux = axes[i][0];
    const uz = axes[i][1];
    const distProj = Math.abs(dx * ux + dz * uz);
    const rA = hw * Math.abs(ca * ux - sa * uz) + hl * Math.abs(sa * ux + ca * uz);
    const rB = hw * Math.abs(cb * ux - sb * uz) + hl * Math.abs(sb * ux + cb * uz);
    if (distProj > rA + rB + 1e-12) {
      return false;
    }
  }
  return true;
}

function pointToSegmentDistSq(px, pz, ax, az, bx, bz) {
  const vx = bx - ax;
  const vz = bz - az;
  const lenSq = vx * vx + vz * vz;
  let t = 0;
  if (lenSq > 1e-12) {
    t = ((px - ax) * vx + (pz - az) * vz) / lenSq;
    if (t < 0) t = 0;
    else if (t > 1) t = 1;
  }
  const cx = ax + t * vx - px;
  const cz = az + t * vz - pz;
  return cx * cx + cz * cz;
}

/**
 * Exact Euclidean minimum clearance between two 2D oriented rectangles.
 * Returns 0 if intersecting or touching; otherwise exact edge/vertex distance in meters.
 */
export function obbMinDistance(
  ax,
  az,
  ayaw,
  bx,
  bz,
  byaw,
  halfW = ROBOT_FOOTPRINT.halfWidth,
  halfL = ROBOT_FOOTPRINT.halfLength
) {
  if (obbSatIntersects(ax, az, ayaw, bx, bz, byaw, 0, halfW, halfL)) return 0;
  const cA = getObbCorners(ax, az, ayaw, halfW, halfL);
  const cB = getObbCorners(bx, bz, byaw, halfW, halfL);
  let minSq = Infinity;
  for (let i = 0; i < 4; i++) {
    const pA = cA[i];
    const pB = cB[i];
    for (let j = 0; j < 4; j++) {
      const j2 = (j + 1) & 3;
      const d1 = pointToSegmentDistSq(pA[0], pA[1], cB[j][0], cB[j][1], cB[j2][0], cB[j2][1]);
      if (d1 < minSq) minSq = d1;
      const d2 = pointToSegmentDistSq(pB[0], pB[1], cA[j][0], cA[j][1], cA[j2][0], cA[j2][1]);
      if (d2 < minSq) minSq = d2;
    }
  }
  return Math.sqrt(minSq);
}

/**
 * Conservative continuous swept OBB intersection & minimum clearance across t in [0, 1].
 * Accounts for BOTH linear translation (x0->x1, z0->z1) AND shortest-arc rotation (yaw0->yaw1)
 * using exact Lipschitz interval branch-and-bound:
 *   On any sub-interval [t0, t1] with midpoint tm, every corner moves at most
 *   halfDisp = 0.5 * (t1 - t0) * (linA + linB + R_enc * (|dYawA| + |dYawB|))
 *   so if obbMinDistance(tm) > halfDisp, intersection on [t0, t1] is mathematically impossible.
 */
export function sweptObbCheck(
  a0,
  a1,
  b0,
  b1,
  halfW = ROBOT_FOOTPRINT.halfWidth,
  halfL = ROBOT_FOOTPRINT.halfLength
) {
  const rEnc = Math.hypot(halfW, halfL);
  const dEnc = 2 * rEnc;
  const sweptCenterDist = sweptSegmentMinDist(a0.x, a0.z, a1.x, a1.z, b0.x, b0.z, b1.x, b1.z);
  const endCenterDist = Math.hypot(b1.x - a1.x, b1.z - a1.z);

  if (sweptCenterDist > dEnc + NEAR_MISS_OBB_CLEARANCE_M + 0.05) {
    return {
      overlaps: false,
      minClearance: Math.max(0, sweptCenterDist - dEnc),
      endClearance: Math.max(0, endCenterDist - dEnc),
      startClearance: Math.max(0, Math.hypot(b0.x - a0.x, b0.z - a0.z) - dEnc),
    };
  }

  const dax = a1.x - a0.x;
  const daz = a1.z - a0.z;
  const dbx = b1.x - b0.x;
  const dbz = b1.z - b0.z;
  const dYawA = wrapAngleDelta(a1.yaw - a0.yaw);
  const dYawB = wrapAngleDelta(b1.yaw - b0.yaw);

  const totalLipschitzRate =
    Math.hypot(dax, daz) + Math.hypot(dbx, dbz) + rEnc * (Math.abs(dYawA) + Math.abs(dYawB));

  const startClearance = obbMinDistance(a0.x, a0.z, a0.yaw, b0.x, b0.z, b0.yaw, halfW, halfL);
  const endClearance = obbMinDistance(a1.x, a1.z, a1.yaw, b1.x, b1.z, b1.yaw, halfW, halfL);

  if (startClearance === 0 || endClearance === 0) {
    return {
      overlaps: true,
      minClearance: 0,
      endClearance,
      startClearance,
    };
  }

  if (totalLipschitzRate < 1e-12) {
    return {
      overlaps: false,
      minClearance: startClearance,
      endClearance: startClearance,
      startClearance,
    };
  }

  let overlaps = false;
  let bestClearance = Math.min(startClearance, endClearance);
  const stack = [[0, 1, 0]];
  const MAX_DEPTH = 10;

  while (stack.length > 0) {
    const [t0, t1, depth] = stack.pop();
    const tm = 0.5 * (t0 + t1);
    const axm = a0.x + dax * tm;
    const azm = a0.z + daz * tm;
    const aym = a0.yaw + dYawA * tm;
    const bxm = b0.x + dbx * tm;
    const bzm = b0.z + dbz * tm;
    const bym = b0.yaw + dYawB * tm;

    const distMid = obbMinDistance(axm, azm, aym, bxm, bzm, bym, halfW, halfL);
    if (distMid < bestClearance) bestClearance = distMid;

    if (distMid === 0) {
      overlaps = true;
      bestClearance = 0;
      break;
    }

    const halfSpanDisp = 0.5 * (t1 - t0) * totalLipschitzRate;

    if (distMid > halfSpanDisp) {
      if (depth < 4 && distMid - halfSpanDisp < bestClearance - 0.01 && distMid < NEAR_MISS_OBB_CLEARANCE_M + 0.1) {
        stack.push([t0, tm, depth + 1], [tm, t1, depth + 1]);
      }
      continue;
    }

    if (depth >= MAX_DEPTH) {
      // Conservative decision at sub-millimeter depth: unresolved <= halfSpanDisp treated as overlap
      overlaps = true;
      bestClearance = 0;
      break;
    }

    stack.push([t0, tm, depth + 1], [tm, t1, depth + 1]);
  }

  return {
    overlaps,
    minClearance: overlaps ? 0 : bestClearance,
    endClearance,
    startClearance,
  };
}

// ============================================================================
// COORDINATE CONVERSION: THREE.JS (Y-UP) <-> ROS 2 REP-103/105 (Z-UP)
// Exact right-handed rigid rotation (det = +1):
//   x_ros = x_three, y_ros = -z_three, z_ros = y_three
//   theta_ros = wrapAngleDelta(yaw_three - PI/2)
// ============================================================================
export function threePositionToRos(xThree, yThree, zThree) {
  return { x: Number(xThree), y: -Number(zThree), z: Number(yThree) };
}

export function rosPositionToThree(xRos, yRos, zRos) {
  return { x: Number(xRos), y: Number(zRos), z: -Number(yRos) };
}

export function threeYawToRosYaw(yawThree) {
  return wrapAngleDelta(Number(yawThree) - Math.PI * 0.5);
}

export function rosYawToThreeYaw(yawRos) {
  return wrapAngleDelta(Number(yawRos) + Math.PI * 0.5);
}

export function yawToQuaternion(yawRad) {
  const half = 0.5 * Number(yawRad);
  return { x: 0, y: 0, z: Math.sin(half), w: Math.cos(half) };
}

export function threePoseToRos(xThree, zThree, yawThree, yThree = 0) {
  const pos = threePositionToRos(xThree, yThree, zThree);
  const yaw = threeYawToRosYaw(yawThree);
  const q = yawToQuaternion(yaw);
  return { ...pos, yaw, qx: q.x, qy: q.y, qz: q.z, qw: q.w };
}

export function threeWorldVelToRosBodyTwist(vxThree, vzThree, yawThree, omegaThree = 0) {
  const s = Math.sin(yawThree);
  const c = Math.cos(yawThree);
  return {
    linearX: vxThree * s + vzThree * c,
    linearY: vxThree * c - vzThree * s,
    angularZ: omegaThree,
  };
}

export function rosBodyTwistToThreeWorldVel(linearX, linearY, angularZ, yawThree) {
  const s = Math.sin(yawThree);
  const c = Math.cos(yawThree);
  return {
    vx: linearX * s + linearY * c,
    vz: linearX * c - linearY * s,
    omega: angularZ,
  };
}

// ============================================================================
// STATIC OBSTACLE & BOUNDARY OBB COLLISION + ANALYTICAL 2D LIDAR RAYCASTER
// ============================================================================
export function obbWithinWarehouseBounds(
  x,
  z,
  yaw,
  margin = 0.02,
  halfW = ROBOT_FOOTPRINT.halfWidth,
  halfL = ROBOT_FOOTPRINT.halfLength
) {
  const corners = getObbCorners(x, z, yaw, halfW, halfL);
  const minX = WAREHOUSE_INNER_BOUNDS.minX + margin;
  const maxX = WAREHOUSE_INNER_BOUNDS.maxX - margin;
  const minZ = WAREHOUSE_INNER_BOUNDS.minZ + margin;
  const maxZ = WAREHOUSE_INNER_BOUNDS.maxZ - margin;
  for (let i = 0; i < 4; i++) {
    const cx = corners[i][0];
    const cz = corners[i][1];
    if (cx < minX || cx > maxX || cz < minZ || cz > maxZ) return false;
  }
  return true;
}

export function obbIntersectsAabb(
  x,
  z,
  yaw,
  box,
  pad = 0,
  halfW = ROBOT_FOOTPRINT.halfWidth,
  halfL = ROBOT_FOOTPRINT.halfLength
) {
  // Exact 2D SAT between robot OBB and axis-aligned obstacle box
  const boxHW = box.width * 0.5 + pad;
  const boxHD = box.depth * 0.5 + pad;
  const dx = box.cx - x;
  const dz = box.cz - z;

  const c = Math.cos(yaw);
  const s = Math.sin(yaw);

  // 4 separating axes: world X (1,0), world Z (0,1), robot right (c,-s), robot forward (s,c)
  const axes = [
    [1, 0],
    [0, 1],
    [c, -s],
    [s, c],
  ];

  for (let i = 0; i < 4; i++) {
    const ux = axes[i][0];
    const uz = axes[i][1];
    const distProj = Math.abs(dx * ux + dz * uz);
    const rRob = halfW * Math.abs(c * ux - s * uz) + halfL * Math.abs(s * ux + c * uz);
    const rBox = boxHW * Math.abs(ux) + boxHD * Math.abs(uz);
    if (distProj > rRob + rBox + 1e-12) return false;
  }
  return true;
}

export function sweptObbStaticCollides(
  pose0,
  pose1,
  extraObstacles = [],
  pad = 0.02,
  halfW = ROBOT_FOOTPRINT.halfWidth,
  halfL = ROBOT_FOOTPRINT.halfLength
) {
  const dx = pose1.x - pose0.x;
  const dz = pose1.z - pose0.z;
  const dYaw = wrapAngleDelta(pose1.yaw - pose0.yaw);
  const travel = Math.hypot(dx, dz) + Math.hypot(halfW, halfL) * Math.abs(dYaw);
  const steps = Math.max(1, Math.min(12, Math.ceil(travel / 0.04)));

  for (let s = 1; s <= steps; s++) {
    const t = s / steps;
    const px = pose0.x + dx * t;
    const pz = pose0.z + dz * t;
    const pyaw = pose0.yaw + dYaw * t;
    if (!obbWithinWarehouseBounds(px, pz, pyaw, pad, halfW, halfL)) {
      return { collides: true, obstacleId: 'warehouse_wall' };
    }
    for (let i = 0; i < WAREHOUSE_STATIC_OBSTACLES.length; i++) {
      const box = WAREHOUSE_STATIC_OBSTACLES[i];
      if (obbIntersectsAabb(px, pz, pyaw, box, pad, halfW, halfL)) {
        return { collides: true, obstacleId: box.id };
      }
    }
    for (let i = 0; i < extraObstacles.length; i++) {
      const box = extraObstacles[i];
      if (obbIntersectsAabb(px, pz, pyaw, box, pad, halfW, halfL)) {
        return { collides: true, obstacleId: box.id };
      }
    }
  }
  return { collides: false, obstacleId: null };
}

function rayIntersectAabb2D(ox, oz, dx, dz, minX, maxX, minZ, maxZ, maxRange) {
  let tmin = 0;
  let tmax = maxRange;
  if (Math.abs(dx) < 1e-12) {
    if (ox < minX || ox > maxX) return Infinity;
  } else {
    let t1 = (minX - ox) / dx;
    let t2 = (maxX - ox) / dx;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
    tmin = Math.max(tmin, t1);
    tmax = Math.min(tmax, t2);
    if (tmin > tmax) return Infinity;
  }
  if (Math.abs(dz) < 1e-12) {
    if (oz < minZ || oz > maxZ) return Infinity;
  } else {
    let t1 = (minZ - oz) / dz;
    let t2 = (maxZ - oz) / dz;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
    tmin = Math.max(tmin, t1);
    tmax = Math.min(tmax, t2);
    if (tmin > tmax) return Infinity;
  }
  return tmin >= 0 && tmin <= maxRange ? tmin : Infinity;
}

function rayIntersectObb2D(ox, oz, dx, dz, rx, rz, ryaw, halfW, halfL, maxRange) {
  // Transform ray into robot-local frame (right = (cos,-sin), forward = (sin,cos))
  const c = Math.cos(ryaw);
  const s = Math.sin(ryaw);
  const relX = ox - rx;
  const relZ = oz - rz;
  const lx = relX * c - relZ * s;
  const lz = relX * s + relZ * c;
  const ldx = dx * c - dz * s;
  const ldz = dx * s + dz * c;
  return rayIntersectAabb2D(lx, lz, ldx, ldz, -halfW, halfW, -halfL, halfL, maxRange);
}

function rayIntersectWarehouseWalls2D(ox, oz, dx, dz, maxRange) {
  const halfW = WAREHOUSE.width * 0.5;
  const halfD = WAREHOUSE.depth * 0.5;
  let best = Infinity;
  if (dx > 1e-12) {
    const t = (halfW - ox) / dx;
    if (t > 0 && t < best) best = t;
  } else if (dx < -1e-12) {
    const t = (-halfW - ox) / dx;
    if (t > 0 && t < best) best = t;
  }
  if (dz > 1e-12) {
    const t = (halfD - oz) / dz;
    if (t > 0 && t < best) best = t;
  } else if (dz < -1e-12) {
    const t = (-halfD - oz) / dz;
    if (t > 0 && t < best) best = t;
  }
  return best <= maxRange ? best : Infinity;
}

// ============================================================================
// DETERMINISTIC SHARED ORDER-ARRIVAL & FAILURE SCHEDULE GENERATORS
// Every policy faces the EXACT SAME timestamped orders and exogenous failures.
// ============================================================================
export function buildOrderSchedule(trialSeed, scenarioKey, durationSec, fleetSize = 5) {
  validateSimulationConfig({ scenarioKey, durationSec, fleetSize });
  const scen = SCENARIOS[scenarioKey];
  const rng = createRng((trialSeed ^ 0x9e3779b9) >>> 0);
  const orders = [];
  let seq = 1;

  const makeOrder = (createdAt) => ({
    orderId: `ORD-${String(seq++).padStart(3, '0')}`,
    createdAt: Number(createdAt.toFixed(2)),
    deadlineSec: Number((createdAt + ORDER_SLA_DEADLINE_SEC).toFixed(2)),
    inboundNode: pickFrom(INBOUND_NODES, rng),
    viaStorage: rng() < scen.viaStorageProb,
    storageNode: pickFrom(STORAGE_NODES, rng),
    packingNode: pickFrom(PACKING_NODES, rng),
    outboundNode: pickFrom(OUTBOUND_NODES, rng),
    status: 'scheduled', // scheduled -> pending -> assigned -> completed | failed
    assignedTo: null,
    assignedAt: null,
    completedAt: null,
    leadTimeSec: null,
    latenessSec: null,
    failedAt: null,
    failureReason: null,
  });

  // Initial fleet-sized wave released at t = 0 so every active robot begins with an exogenous order
  const initialWave = Math.max(1, fleetSize);
  for (let i = 0; i < initialWave; i++) {
    orders.push(makeOrder(0));
  }

  // Subsequent deterministic timestamped arrivals across (0, durationSec]
  // Scale interval slightly for solo 1-robot tests so single-robot demand stays proportional
  const baseInterval = scen.orderIntervalSec || 12.0;
  const interval = fleetSize === 1 ? baseInterval * 3.0 : baseInterval;
  for (let t = interval; t <= durationSec + 1e-6; t += interval) {
    orders.push(makeOrder(t));
  }

  return orders;
}

export function buildScenarioFailureEvents(trialSeed, scenarioKey, durationSec, fleetSize) {
  validateSimulationConfig({ scenarioKey, durationSec, fleetSize });
  const scen = SCENARIOS[scenarioKey];
  const rng = createRng((trialSeed ^ 0x85ebca6b) >>> 0);
  const events = [];

  if (scen.blockageSchedule) {
    const { startSec, intervalSec, durationSec: blkDur } = scen.blockageSchedule;
    for (let t = startSec; t < durationSec - 4; t += intervalSec) {
      const corridorIdx = Math.floor(rng() * BLOCKABLE_CORRIDORS.length);
      events.push({
        time: Number(t.toFixed(2)),
        type: 'block_aisle',
        corridorIdx,
        corridorName: BLOCKABLE_CORRIDORS[corridorIdx].name,
        durationSec: blkDur,
        fired: false,
      });
    }
  }

  if (scen.breakdownSchedule) {
    const { startSec, intervalSec, repairSec } = scen.breakdownSchedule;
    for (let t = startSec; t < durationSec - 4; t += intervalSec) {
      const robotIdx = Math.floor(rng() * Math.max(1, fleetSize));
      events.push({
        time: Number(t.toFixed(2)),
        type: 'robot_fault',
        robotIdx,
        robotId: ROBOT_SPECS[robotIdx].id,
        repairSec,
        fired: false,
      });
    }
  }

  events.sort((a, b) => a.time - b.time);
  return events;
}

// ============================================================================
// DETERMINISTIC WAREHOUSE SIMULATION ENGINE (TWO-PHASE FIXED-TIMESTEP)
// ============================================================================
export class WarehouseSimEngine {
  constructor(options = {}) {
    const validated = validateSimulationConfig(options);
    this.fleetSize = validated.fleetSize ?? 5;
    this.policyKey = validated.policyKey ?? 'balanced';
    this.benchmarkProfile = validated.benchmarkProfile ?? 'fair';
    this.scenarioKey = validated.scenarioKey ?? 'normal';
    this.seed = parseSeed(options.seed, 42);
    this.durationLimit = validated.durationSec ?? 3600;
    this.useScenarioSchedule = Boolean(options.useScenarioSchedule);
    this.onBlockageChange = options.onBlockageChange || null;
    this.onEvent = options.onEvent || null;
    this.onAuditEvent = options.onAuditEvent || null;
    // Persistent E-STOP latches survive mode switches, disconnects, reconnects, and reset()
    this.persistentEstopByRobot = new Map();
    this.commandEpochByRobot = new Map();
    this.replayMode = false;
    this._inStep = false;
    this.activeBackend = 'internal';
    this.telemetrySource = 'simulacra_internal_engine';

    this.reset({
      fleetSize: this.fleetSize,
      policyKey: this.policyKey,
      benchmarkProfile: this.benchmarkProfile,
      scenarioKey: this.scenarioKey,
      seed: this.seed,
      durationSec: this.durationLimit,
      useScenarioSchedule: this.useScenarioSchedule,
    });
  }

  reset(options = {}) {
    if (
      options.clearPersistentEstop === true &&
      options.authorizedBy &&
      options.confirmation === ESTOP_RESET_CONFIRMATION
    ) {
      this.persistentEstopByRobot.clear();
    }

    const validated = validateSimulationConfig(options);
    if (validated.fleetSize !== undefined) this.fleetSize = validated.fleetSize;
    if (validated.policyKey !== undefined) this.policyKey = validated.policyKey;
    if (validated.benchmarkProfile !== undefined) this.benchmarkProfile = validated.benchmarkProfile;
    if (validated.scenarioKey !== undefined) this.scenarioKey = validated.scenarioKey;
    if (options.seed !== undefined) this.seed = parseSeed(options.seed, 42);
    if (validated.durationSec !== undefined) this.durationLimit = validated.durationSec;
    if (options.useScenarioSchedule !== undefined) this.useScenarioSchedule = Boolean(options.useScenarioSchedule);

    this.scenario = SCENARIOS[this.scenarioKey];
    this.rng = createRng(this.seed);

    // Exogenous shared order-arrival schedule (long horizon for live interactive mode)
    const orderHorizon = this.useScenarioSchedule ? this.durationLimit : Math.max(this.durationLimit, 7200);
    this.orderSchedule = buildOrderSchedule(this.seed, this.scenarioKey, orderHorizon, this.fleetSize);
    this.nextOrderReleaseIdx = 0;
    this.pendingOrderQueue = [];

    this.scheduledEvents = this.useScenarioSchedule
      ? buildScenarioFailureEvents(this.seed, this.scenarioKey, this.durationLimit, this.fleetSize)
      : [];

    this.failureScheduleAudit = {
      applied: [],
      skippedOrDiverged: [],
    };

    this.simTime = 0;
    this.tickCount = 0;
    this.deadlockCheckAccum = 0;
    this.autoFaultMode = false;
    this.autoFaultTimer = 12.0;

    // Active aisle blockages & non-masked pair-state trackers
    this.activeBlockages = new Map();
    this.activeOverlapPairs = new Set();
    this.activeSafetyPairs = new Set();
    this.activeNearMissPairs = new Set();
    this.edgeCongestion = {};
    EDGE_PAIRS.forEach(([a, b]) => { this.edgeCongestion[edgeKey(a, b)] = 0; });

    this.eventLog = [];
    this.metrics = {
      // Order lifecycle
      ordersReleased: 0,
      ordersAssigned: 0,
      tasksCompleted: 0,
      ordersCompletedOnTime: 0,
      ordersCompletedLate: 0,
      ordersFailedDeadline: 0,
      ordersFailedUnreachable: 0,
      ordersFailed: 0,
      orderLeadTimeSamples: [],
      lateOrderLatenessSamples: [],

      // Distance
      totalDistanceM: 0,

      // Mutually exclusive state-time buckets (sum === fleetSize * simTime)
      productiveSec: 0,
      congestionWaitSec: 0,
      deadlockRecoverySec: 0,
      unreachableWaitSec: 0,
      faultDowntimeSec: 0,
      chargingSec: 0,
      idleSec: 0,

      // Sub-breakdown of waiting
      stationQueueWaitSec: 0,
      stationQueueEvents: 0,

      // Interaction & safety metrics (no cooldown masking)
      yieldEvents: 0,
      overlapEvents: 0,
      overlapDurationSec: 0,
      overlapPairTicks: 0,
      safetyBoundaryViolations: 0,
      nearMissEvents: 0,

      // Routing, deadlocks & reachability
      rerouteEvents: 0,
      deadlocksDetected: 0, // Genuine wait-for cycles only
      deadlocksResolved: 0,
      prolongedCongestionEvents: 0,
      unreachableEvents: 0,

      // Split recovery sample arrays & aborted counters
      hardwareRepairSamples: [],
      deadlockRecoverySamples: [],
      rerouteRecoverySamples: [],
      deadlocksAborted: 0,
      rerouteRecoveriesAborted: 0,
      // Kept for live HUD quick glance (union of completed recovery events)
      recoverySamples: [],
    };

    this.timeline = [];
    this.nextSampleSec = 10;

    // Release initial t = 0 orders before creating robots
    this._releaseDueOrders(0);

    this.robots = [];
    this._createRobots();
    this._emitBlockageChange();
    this._log(`Fleet nominal · Ready (${BENCHMARK_PROFILES[this.benchmarkProfile].shortLabel})`, 'info');
  }

  getEffectivePolicy() {
    return getEffectivePolicy(this.policyKey, this.benchmarkProfile);
  }

  // Always return robots in canonical stable ID order (eliminates array-permutation bias)
  _canonicalRobots() {
    return [...this.robots].sort((a, b) => a.id.localeCompare(b.id));
  }

  _canonicalActiveRobots() {
    return this.robots.filter((r) => r.active).sort((a, b) => a.id.localeCompare(b.id));
  }

  setFleetSize(n) {
    const { fleetSize } = validateSimulationConfig({ fleetSize: n });
    this.fleetSize = fleetSize;
    this._canonicalRobots().forEach((r, idx) => {
      r.active = idx < this.fleetSize;
    });
    this._emitAudit('fleet_size_changed', {
      fleet_size: this.fleetSize,
      source: this._inStep ? 'engine_internal' : 'external_action',
      replayable: !this._inStep,
    });
  }

  setPolicy(key) {
    const { policyKey } = validateSimulationConfig({ policyKey: key });
    this.policyKey = policyKey;
    this._emitAudit('policy_changed', {
      policy_key: this.policyKey,
      source: this._inStep ? 'engine_internal' : 'external_action',
      replayable: !this._inStep,
    });
  }

  setBenchmarkProfile(profileKey) {
    const { benchmarkProfile } = validateSimulationConfig({ benchmarkProfile: profileKey });
    this.benchmarkProfile = benchmarkProfile;
    this._emitAudit('benchmark_profile_changed', {
      benchmark_profile: this.benchmarkProfile,
      source: this._inStep ? 'engine_internal' : 'external_action',
      replayable: !this._inStep,
    });
  }

  setReplayMode(enabled) {
    const flag = Boolean(enabled);
    this.replayMode = flag;
    for (const r of this.robots) {
      if (r.externalControl) {
        r.externalControl.replayMode = flag;
      }
    }
    return this.replayMode;
  }

  /**
   * Capture a complete, JSON-serializable snapshot of all mutable engine state:
   * configuration, simulation clock, Mulberry32 PRNG internal state, all orders & backlog,
   * scheduled failure events, active obstacles, pair trackers, persistent E-STOP latches,
   * command epochs, metrics, timeline, event log, and every robot's full kinematic/mission state.
   */
  exportStateSnapshot() {
    const deepClone = (obj) => JSON.parse(JSON.stringify(obj));
    return {
      snapshotVersion: '0.4.2',
      config: {
        fleetSize: this.fleetSize,
        policyKey: this.policyKey,
        benchmarkProfile: this.benchmarkProfile,
        scenarioKey: this.scenarioKey,
        seed: this.seed,
        durationSec: this.durationLimit,
        useScenarioSchedule: this.useScenarioSchedule,
        fixedDt: FIXED_DT,
      },
      simTime: this.simTime,
      tickCount: this.tickCount,
      deadlockCheckAccum: this.deadlockCheckAccum,
      nextSampleSec: this.nextSampleSec,
      autoFaultMode: this.autoFaultMode,
      autoFaultTimer: this.autoFaultTimer,
      rngState: typeof this.rng?.getState === 'function' ? this.rng.getState() : (parseSeed(this.seed, 0) >>> 0),
      nextOrderReleaseIdx: this.nextOrderReleaseIdx,
      orderSchedule: deepClone(this.orderSchedule),
      pendingOrderIds: this.pendingOrderQueue.map((o) => o.orderId),
      scheduledEvents: deepClone(this.scheduledEvents),
      failureScheduleAudit: deepClone(this.failureScheduleAudit),
      activeBlockages: Array.from(this.activeBlockages.entries()).map(([k, v]) => [k, deepClone(v)]),
      activeOverlapPairs: Array.from(this.activeOverlapPairs),
      activeSafetyPairs: Array.from(this.activeSafetyPairs),
      activeNearMissPairs: Array.from(this.activeNearMissPairs),
      edgeCongestion: deepClone(this.edgeCongestion),
      persistentEstopByRobot: Array.from(this.persistentEstopByRobot.entries()).map(([k, v]) => [k, deepClone(v)]),
      commandEpochByRobot: Array.from(this.commandEpochByRobot.entries()),
      metrics: deepClone(this.metrics),
      timeline: deepClone(this.timeline),
      eventLog: deepClone(this.eventLog),
      robots: this.robots.map((r) => {
        const { activeOrder, ...rest } = r;
        return {
          ...deepClone(rest),
          activeOrderId: activeOrder ? activeOrder.orderId : null,
        };
      }),
    };
  }

  /**
   * Restore the engine to an exact previously exported state snapshot, preserving object
   * references between `orderSchedule`, `pendingOrderQueue`, and each robot's `activeOrder`,
   * as well as the exact Mulberry32 PRNG internal state and simulation clock.
   */
  restoreStateSnapshot(snapshot) {
    if (!snapshot || typeof snapshot !== 'object' || !snapshot.config || !Array.isArray(snapshot.robots)) {
      throw new RangeError('Invalid simulation state snapshot.');
    }
    const deepClone = (obj) => JSON.parse(JSON.stringify(obj));
    const cfg = snapshot.config;
    validateSimulationConfig({
      fleetSize: cfg.fleetSize,
      policyKey: cfg.policyKey,
      benchmarkProfile: cfg.benchmarkProfile,
      scenarioKey: cfg.scenarioKey,
      durationSec: cfg.durationSec,
    });

    this.fleetSize = cfg.fleetSize;
    this.policyKey = cfg.policyKey;
    this.benchmarkProfile = cfg.benchmarkProfile;
    this.scenarioKey = cfg.scenarioKey;
    this.seed = parseSeed(cfg.seed, 42);
    this.durationLimit = cfg.durationSec;
    this.useScenarioSchedule = Boolean(cfg.useScenarioSchedule);
    this.scenario = SCENARIOS[this.scenarioKey];

    this.rng = createRng(this.seed);
    if (snapshot.rngState !== undefined && snapshot.rngState !== null) {
      this.rng.setState(snapshot.rngState);
    }

    this.simTime = Number(snapshot.simTime ?? 0);
    this.tickCount = Number(snapshot.tickCount ?? 0);
    this.deadlockCheckAccum = Number(snapshot.deadlockCheckAccum ?? 0);
    this.nextSampleSec = Number(snapshot.nextSampleSec ?? 10);
    this.autoFaultMode = Boolean(snapshot.autoFaultMode);
    this.autoFaultTimer = Number(snapshot.autoFaultTimer ?? 12.0);

    this.orderSchedule = deepClone(snapshot.orderSchedule || []);
    const orderById = new Map();
    for (const ord of this.orderSchedule) {
      orderById.set(ord.orderId, ord);
    }
    this.nextOrderReleaseIdx = Number(snapshot.nextOrderReleaseIdx ?? 0);
    this.pendingOrderQueue = (snapshot.pendingOrderIds || [])
      .map((id) => orderById.get(id))
      .filter(Boolean);

    this.scheduledEvents = deepClone(snapshot.scheduledEvents || []);
    this.failureScheduleAudit = deepClone(snapshot.failureScheduleAudit || { applied: [], skippedOrDiverged: [] });

    this.activeBlockages = new Map(
      (snapshot.activeBlockages || []).map(([k, v]) => [k, deepClone(v)])
    );
    this.activeOverlapPairs = new Set(snapshot.activeOverlapPairs || []);
    this.activeSafetyPairs = new Set(snapshot.activeSafetyPairs || []);
    this.activeNearMissPairs = new Set(snapshot.activeNearMissPairs || []);
    this.edgeCongestion = deepClone(snapshot.edgeCongestion || {});

    this.persistentEstopByRobot = new Map(
      (snapshot.persistentEstopByRobot || []).map(([k, v]) => [k, deepClone(v)])
    );
    this.commandEpochByRobot = new Map(snapshot.commandEpochByRobot || []);

    this.metrics = deepClone(snapshot.metrics || {});
    this.timeline = deepClone(snapshot.timeline || []);
    this.eventLog = deepClone(snapshot.eventLog || []);

    this.robots = snapshot.robots.map((rSnap) => {
      const cloned = deepClone(rSnap);
      const activeOrderId = cloned.activeOrderId || null;
      delete cloned.activeOrderId;
      cloned.activeOrder = activeOrderId ? (orderById.get(activeOrderId) || null) : null;
      if (this.replayMode && cloned.externalControl) {
        cloned.externalControl.replayMode = true;
      }
      if (!cloned.gazeboState || typeof cloned.gazeboState !== 'object') {
        cloned.gazeboState = {
          active: cloned.controlMode === 'gazebo',
          telemetrySource: cloned.controlMode === 'gazebo' ? 'gazebo_harmonic' : 'simulacra_internal',
          simTimeSec: 0,
          framesReceived: 0,
          lastUpdateMonoSec: null,
          physicalContacts: 0,
          amclPoseRos: null,
          nav2Status: 'idle',
          nav2Goal: null,
          planPointsRos: [],
          lastScanRos: null,
        };
      }
      return cloned;
    });

    this._emitBlockageChange();
    return true;
  }

  _emitBlockageChange() {
    if (this.onBlockageChange) this.onBlockageChange(this.activeBlockages);
  }

  _log(text, kind = 'info') {
    const entry = { time: formatSimClock(this.simTime), simTime: this.simTime, text, kind };
    this.eventLog.unshift(entry);
    if (this.eventLog.length > 20) this.eventLog.pop();
    if (this.onEvent) this.onEvent(entry);
  }

  _recordRecovery(category, seconds, robot = null) {
    const val = Math.max(FIXED_DT, Number(seconds));
    if (category === 'hardware') this.metrics.hardwareRepairSamples.push(val);
    else if (category === 'deadlock') this.metrics.deadlockRecoverySamples.push(val);
    else if (category === 'reroute') this.metrics.rerouteRecoverySamples.push(val);
    this.metrics.recoverySamples.push(val);
    if (robot) robot.lastRecoverySec = val;
  }

  _releaseDueOrders(currentTime) {
    while (
      this.nextOrderReleaseIdx < this.orderSchedule.length &&
      this.orderSchedule[this.nextOrderReleaseIdx].createdAt <= currentTime + 1e-9
    ) {
      const ord = this.orderSchedule[this.nextOrderReleaseIdx];
      ord.status = 'pending';
      this.pendingOrderQueue.push(ord);
      this.metrics.ordersReleased += 1;
      this.nextOrderReleaseIdx += 1;
    }

    // Expire pending unassigned orders whose SLA deadline has elapsed
    for (let i = this.pendingOrderQueue.length - 1; i >= 0; i--) {
      const ord = this.pendingOrderQueue[i];
      if (currentTime > ord.deadlineSec + 1e-9) {
        ord.status = 'failed_deadline';
        ord.failedAt = Number(currentTime.toFixed(2));
        ord.failureReason = 'sla_deadline_expired_pending';
        this.pendingOrderQueue.splice(i, 1);
        this.metrics.ordersFailedDeadline += 1;
        this.metrics.ordersFailed += 1;
        this._log(`${ord.orderId} failed (SLA deadline expired in backlog)`, 'fault');
      }
    }
  }

  _claimNextPendingOrder(robot) {
    if (this.pendingOrderQueue.length === 0) return null;
    const ord = this.pendingOrderQueue.shift();
    ord.status = 'assigned';
    ord.assignedTo = robot.id;
    ord.assignedAt = Number(this.simTime.toFixed(2));
    this.metrics.ordersAssigned += 1;
    return ord;
  }

  _createRobots() {
    this.robots = ROBOT_SPECS.map((spec, idx) => {
      const startPos = NODES[spec.startNode];
      const active = idx < this.fleetSize;
      const robot = {
        id: spec.id,
        priority: idx,
        accent: spec.accent,
        active,
        x: startPos.x,
        z: startPos.z,
        vx: 0,
        vz: 0,
        yaw: 0,
        angularVel: 0,
        currentNode: spec.startNode,
        prevNode: spec.startNode,
        nextNode: null,
        goalNode: spec.startNode,
        path: [],
        stage: spec.initialStage,
        carrying: spec.initialStage === 'to_outbound' || spec.initialStage === 'to_packing',
        battery: spec.battery,
        speed: 0,
        distanceTraveled: 0,
        dwellTimer: spec.initialStage === 'charging' ? 4.5 : 0,
        collisionPauseTimer: 0,
        isYielding: false,
        inStationQueue: false,
        boundaryStatus: 'clear',
        yieldCooldown: 0,
        stuckTimer: 0,
        blockedBy: null,
        faulted: false,
        faultTimer: 0,
        faultStartTime: 0,
        faultEdgeKey: null,
        rerouteFlashTimer: 0,
        rerouteCooldown: 0,
        disruptionStartTime: null,
        deadlockRecovering: false,
        deadlockStartTime: 0,
        deadlockEscapeNode: null,
        prolongedStandoffRecovering: false,
        routeUnreachable: false,
        unreachableTimer: 0,
        routeRetryTimer: 0,
        parkingTargetNode: null,
        lastRecoverySec: null,
        missionLabel: '',
        stateLabel: 'Cruising',
        activeOrder: null,
        // v0.4 ROS 2 Bridge external control state (default strictly 'internal')
        controlMode: 'internal', // 'internal' | 'external' (mutually exclusive)
        rejoiningGraph: false,
        rejoinTargetNode: null,
        gazeboState: {
          active: false,
          telemetrySource: 'gazebo_harmonic',
          simTimeSec: 0,
          framesReceived: 0,
          lastUpdateMonoSec: null,
          physicalContacts: 0,
          amclPoseRos: null,
          nav2Status: 'idle',
          nav2Goal: null,
          planPointsRos: [],
          lastScanRos: null,
        },
        externalControl: {
          targetLinearX: 0,
          targetAngularZ: 0,
          appliedLinearX: 0,
          appliedAngularZ: 0,
          sessionId: null,
          commandEpoch: this.commandEpochByRobot.get(spec.id) || 0,
          lastSeq: -1,
          lastCmdMonoSec: null,
          lastCmdWallSec: null,
          lastHeartbeatMonoSec: null,
          replayMode: false,
          replayCmdTick: null,
          cmdTimeoutSec: DEFAULT_EXTERNAL_CMD_TIMEOUT_SEC,
          heartbeatTimeoutSec: DEFAULT_EXTERNAL_HEARTBEAT_TIMEOUT_SEC,
          maxCmdAgeSec: DEFAULT_EXTERNAL_MAX_CMD_AGE_SEC,
          maxFutureSkewSec: DEFAULT_MAX_FUTURE_SKEW_SEC,
          cmdTimedOut: false,
          estopActive: Boolean(this.persistentEstopByRobot.get(spec.id)?.active),
          estopReason: this.persistentEstopByRobot.get(spec.id)?.reason || '',
          estopLatchedMonoSec: this.persistentEstopByRobot.get(spec.id)?.latchedAtMonoSec ?? null,
          lastEstopResetBy: '',
          collisionBlocked: false,
          collisionObstacleId: null,
          commandsAccepted: 0,
          commandsRejectedMode: 0,
          commandsRejectedStale: 0,
          commandsRejectedFuture: 0,
          commandsRejectedEstop: 0,
          commandsRejectedEpoch: 0,
          commandsRejectedInvalid: 0,
        },
      };
      if (robot.externalControl.estopActive) {
        robot.stateLabel = `E-STOP LATCHED (${robot.externalControl.estopReason})`;
        robot.boundaryStatus = 'fault';
      }

      if (active) {
        if (robot.stage !== 'charging') {
          robot.activeOrder = this._claimNextPendingOrder(robot);
          if (!robot.activeOrder) {
            robot.stage = 'idle';
          }
        }
        this._assignNextMission(robot, true);
      }
      return robot;
    });
  }

  _setRobotUnreachable(robot, reasonLabel = 'Route blocked') {
    if (!robot.routeUnreachable) {
      robot.routeUnreachable = true;
      robot.unreachableTimer = 0;
      this.metrics.unreachableEvents += 1;
      if (robot.deadlockRecovering) {
        robot.deadlockRecovering = false;
        robot.deadlockEscapeNode = null;
        this.metrics.deadlocksAborted += 1;
      }
      if (robot.disruptionStartTime !== null) {
        robot.disruptionStartTime = null;
        this.metrics.rerouteRecoveriesAborted += 1;
      }
      this._log(`${robot.id} route unreachable (${reasonLabel}) -> holding/parking`, 'fault');
    }

    robot.routeRetryTimer = UNREACHABLE_RETRY_INTERVAL_SEC;
    robot.path = [];
    robot.nextNode = null;
    robot.boundaryStatus = 'unreachable';
    robot.stateLabel = 'Route Blocked · Holding';

    // Safe parking where feasible: pull back to an unblocked adjacent node if mid-edge or near obstruction
    const blocked = this.getBlockedEdgeSet();
    const anchor = robot.currentNode;
    const distFromAnchor = Math.hypot(NODES[anchor].x - robot.x, NODES[anchor].z - robot.z);
    if (distFromAnchor > 0.30 && (!robot.prevNode || !blocked.has(edgeKey(anchor, robot.prevNode)))) {
      robot.parkingTargetNode = anchor;
      robot.nextNode = anchor;
    } else {
      robot.parkingTargetNode = null;
    }
  }

  _retryUnreachableRobots() {
    for (const r of this._canonicalActiveRobots()) {
      if (!r.active || r.faulted || r.controlMode === 'external' || !r.routeUnreachable || !r.goalNode) continue;
      const startNode = r.currentNode;
      const path = this.findPath(startNode, r.goalNode);
      if (path !== null) {
        r.routeUnreachable = false;
        r.unreachableTimer = 0;
        r.routeRetryTimer = 0;
        r.parkingTargetNode = null;
        r.path = path.slice(1);
        r.prevNode = startNode;
        r.nextNode = r.path[0] || null;
        r.stateLabel = 'Resuming';
        this._log(`${r.id} route restored to ${r.goalNode}`, 'recover');
      } else {
        r.routeRetryTimer = UNREACHABLE_RETRY_INTERVAL_SEC;
      }
    }
  }

  _assignNextMission(robot, useInitial = false, snapshotRobots = null) {
    // Never advance a mission while route is unreachable!
    if (robot.routeUnreachable || robot.controlMode === 'external') return;

    let targetNode = null;

    if (!useInitial) {
      if (robot.stage === 'charging') {
        robot.battery = 100;
        robot.stage = 'idle';
      } else if (robot.stage === 'to_charge') {
        robot.stage = 'charging';
        robot.dwellTimer = 5.0;
        robot.missionLabel = 'Charging Bay';
        robot.stateLabel = 'Charging';
        robot.path = [];
        robot.nextNode = null;
        return;
      } else if (robot.battery < 26 && robot.stage !== 'to_charge' && !robot.activeOrder) {
        robot.stage = 'to_charge';
        robot.carrying = false;
      } else if (robot.stage === 'to_inbound') {
        robot.carrying = true;
        robot.stage = robot.activeOrder && robot.activeOrder.viaStorage ? 'to_storage' : 'to_packing';
      } else if (robot.stage === 'to_storage') {
        robot.stage = 'to_packing';
      } else if (robot.stage === 'to_packing') {
        robot.carrying = true;
        robot.stage = 'to_outbound';
      } else if (robot.stage === 'to_outbound') {
        robot.carrying = false;
        if (robot.activeOrder) {
          const ord = robot.activeOrder;
          const leadTime = Math.max(0, this.simTime - ord.createdAt);
          const lateness = Math.max(0, this.simTime - ord.deadlineSec);
          ord.completedAt = Number(this.simTime.toFixed(2));
          ord.leadTimeSec = Number(leadTime.toFixed(2));
          ord.latenessSec = Number(lateness.toFixed(2));
          this.metrics.orderLeadTimeSamples.push(leadTime);
          if (this.simTime <= ord.deadlineSec + 1e-9) {
            ord.status = 'completed_on_time';
            this.metrics.ordersCompletedOnTime += 1;
          } else {
            ord.status = 'completed_late';
            this.metrics.ordersCompletedLate += 1;
            this.metrics.lateOrderLatenessSamples.push(lateness);
          }
          robot.activeOrder = null;
          this.metrics.tasksCompleted += 1;
        }
        if (robot.battery < 26) {
          robot.stage = 'to_charge';
        } else {
          robot.stage = 'idle';
        }
      }
    }

    if (robot.stage === 'idle') {
      if (robot.battery < 26) {
        robot.stage = 'to_charge';
      } else {
        const nextOrd = this._claimNextPendingOrder(robot);
        if (nextOrd) {
          robot.activeOrder = nextOrd;
          robot.stage = 'to_inbound';
        } else {
          robot.missionLabel = 'Awaiting Order';
          robot.stateLabel = 'Idle';
          robot.goalNode = robot.currentNode;
          robot.path = [];
          robot.nextNode = null;
          return;
        }
      }
    }

    switch (robot.stage) {
      case 'to_inbound':
        targetNode = robot.activeOrder.inboundNode;
        robot.missionLabel = `${robot.activeOrder.orderId} · Inbound`;
        break;
      case 'to_storage':
        targetNode = robot.activeOrder.storageNode;
        robot.missionLabel = `${robot.activeOrder.orderId} · Rack`;
        break;
      case 'to_packing':
        targetNode = robot.activeOrder.packingNode;
        robot.missionLabel = `${robot.activeOrder.orderId} · Packing`;
        break;
      case 'to_outbound':
        targetNode = robot.activeOrder.outboundNode;
        robot.missionLabel = `${robot.activeOrder.orderId} · Outbound`;
        break;
      case 'to_charge':
        targetNode = CHARGER_NODES[robot.priority % CHARGER_NODES.length];
        robot.missionLabel = 'Return to Charger';
        break;
      case 'charging':
        robot.missionLabel = 'Charging Bay';
        robot.stateLabel = 'Charging';
        robot.goalNode = robot.currentNode;
        robot.path = [];
        robot.nextNode = null;
        return;
      default:
        return;
    }

    robot.goalNode = targetNode;
    const path = this.findPath(robot.currentNode, targetNode, null, snapshotRobots);
    if (path === null) {
      this._setRobotUnreachable(robot, `no valid path to ${targetNode}`);
      return;
    }
    robot.path = path.slice(1);
    robot.prevNode = robot.currentNode;
    robot.nextNode = robot.path[0] || null;
  }

  getBlockedEdgeSet(extraAvoidEdges = null) {
    const blocked = new Set(this.activeBlockages.keys());
    for (const r of this._canonicalRobots()) {
      if (r.active && r.faulted && r.faultEdgeKey) {
        blocked.add(r.faultEdgeKey);
      }
    }
    if (extraAvoidEdges) {
      for (const k of extraAvoidEdges) blocked.add(k);
    }
    return blocked;
  }

  getLiveEdgeOccupancy(snapshotRobots = null) {
    const list = snapshotRobots || this._canonicalRobots();
    const counts = {};
    for (const r of list) {
      if (!r.active) continue;
      if (r.prevNode && r.nextNode && r.prevNode !== r.nextNode) {
        const k = edgeKey(r.prevNode, r.nextNode);
        counts[k] = (counts[k] || 0) + (r.isYielding || r.faulted || r.routeUnreachable ? 2.5 : 1.0);
      }
    }
    return counts;
  }

  // Full 33-node graph connectivity check (no unguarded leaf nodes)
  keepsWarehouseConnected(candidateKey) {
    const blocked = this.getBlockedEdgeSet();
    blocked.add(candidateKey);
    const visited = new Set(['IN_1']);
    const queue = ['IN_1'];
    while (queue.length > 0) {
      const cur = queue.shift();
      for (const { to } of ADJACENCY[cur]) {
        if (visited.has(to)) continue;
        if (blocked.has(edgeKey(cur, to))) continue;
        visited.add(to);
        queue.push(to);
      }
    }
    return visited.size === ALL_NODE_IDS.length;
  }

  /**
   * Safe Obstacle-Aware A* Pathfinding.
   * Returns an array of node IDs from startId to goalId avoiding all blocked edges,
   * or `null` if no valid unblocked route exists. Never silently routes through blocked edges.
   */
  findPath(startId, goalId, extraAvoidEdges = null, snapshotRobots = null) {
    if (!NODES[startId] || !NODES[goalId]) return null;
    if (startId === goalId) return [startId];

    const policy = this.getEffectivePolicy();
    const occ = this.getLiveEdgeOccupancy(snapshotRobots);
    const blocked = this.getBlockedEdgeSet(extraAvoidEdges);

    const open = new Set([startId]);
    const cameFrom = {};
    const gScore = { [startId]: 0 };
    const fScore = {
      [startId]: Math.hypot(NODES[goalId].x - NODES[startId].x, NODES[goalId].z - NODES[startId].z),
    };

    while (open.size > 0) {
      let current = null;
      let bestF = Infinity;
      for (const id of open) {
        const fs = fScore[id] ?? Infinity;
        if (fs < bestF) {
          bestF = fs;
          current = id;
        }
      }

      if (current === goalId) {
        const path = [current];
        while (cameFrom[current]) {
          current = cameFrom[current];
          path.unshift(current);
        }
        return path;
      }

      open.delete(current);

      for (const { to, dist } of ADJACENCY[current]) {
        const k = edgeKey(current, to);
        if (blocked.has(k)) continue;
        const penalty = (occ[k] || 0) * policy.congestionWeight * 2.4;
        const tentativeG = (gScore[current] ?? Infinity) + dist + penalty;
        if (tentativeG < (gScore[to] ?? Infinity)) {
          cameFrom[to] = current;
          gScore[to] = tentativeG;
          fScore[to] = tentativeG + Math.hypot(NODES[goalId].x - NODES[to].x, NODES[goalId].z - NODES[to].z);
          open.add(to);
        }
      }
    }

    // Explicitly unreachable — no unsafe fallback across blocked edges
    return null;
  }

  // ============================================================================
  // FAILURE INJECTION & RECOVERY
  // ============================================================================
  injectAisleBlockage(autoClearAfterSec = null, specificCorridorIdx = null, strictNoSubstitute = false) {
    if (this.activeBlockages.size >= MAX_ACTIVE_BLOCKAGES) {
      const oldestKey = this.activeBlockages.keys().next().value;
      this.removeAisleBlockage(oldestKey, false);
    }

    let chosen = null;

    if (specificCorridorIdx !== null) {
      const target = BLOCKABLE_CORRIDORS[specificCorridorIdx % BLOCKABLE_CORRIDORS.length];
      const targetKey = edgeKey(target.a, target.b);

      if (strictNoSubstitute) {
        if (this.activeBlockages.has(targetKey)) {
          this.failureScheduleAudit.skippedOrDiverged.push({
            time: Number(this.simTime.toFixed(2)),
            type: 'block_aisle',
            target: target.name,
            reason: 'already_blocked',
          });
          this._log(`Scheduled blockage skipped (${target.name} already blocked)`, 'info');
          return false;
        }
        if (!this.keepsWarehouseConnected(targetKey)) {
          this.failureScheduleAudit.skippedOrDiverged.push({
            time: Number(this.simTime.toFixed(2)),
            type: 'block_aisle',
            target: target.name,
            reason: 'would_disconnect_graph',
          });
          this._log(`Scheduled blockage skipped (${target.name} would disconnect graph)`, 'info');
          return false;
        }
        chosen = target;
      } else {
        for (let offset = 0; offset < BLOCKABLE_CORRIDORS.length; offset++) {
          const c = BLOCKABLE_CORRIDORS[(specificCorridorIdx + offset) % BLOCKABLE_CORRIDORS.length];
          const k = edgeKey(c.a, c.b);
          if (!this.activeBlockages.has(k) && this.keepsWarehouseConnected(k)) {
            chosen = c;
            break;
          }
        }
      }
    } else {
      const activeRouteEdges = new Set();
      for (const r of this._canonicalActiveRobots()) {
        if (!r.active || r.faulted) continue;
        if (r.prevNode && r.nextNode) activeRouteEdges.add(edgeKey(r.prevNode, r.nextNode));
        for (let i = 0; i < r.path.length - 1; i++) {
          activeRouteEdges.add(edgeKey(r.path[i], r.path[i + 1]));
        }
      }

      const available = BLOCKABLE_CORRIDORS.filter((c) => {
        const k = edgeKey(c.a, c.b);
        return !this.activeBlockages.has(k) && this.keepsWarehouseConnected(k);
      });
      if (available.length === 0) {
        this._log('Max safe aisle blockages active', 'fault');
        return false;
      }

      const hot = available.filter((c) => activeRouteEdges.has(edgeKey(c.a, c.b)));
      const pool = hot.length > 0 ? hot : available;
      chosen = pool[Math.floor(this.rng() * pool.length)];
    }

    if (!chosen) return false;

    const key = edgeKey(chosen.a, chosen.b);
    const na = NODES[chosen.a];
    const nb = NODES[chosen.b];
    const mx = (na.x + nb.x) / 2;
    const mz = (na.z + nb.z) / 2;

    this.activeBlockages.set(key, {
      key,
      a: chosen.a,
      b: chosen.b,
      name: chosen.name,
      x: mx,
      z: mz,
      createdAt: this.simTime,
      autoClearAt: autoClearAfterSec ? this.simTime + autoClearAfterSec : null,
    });

    if (strictNoSubstitute) {
      this.failureScheduleAudit.applied.push({
        time: Number(this.simTime.toFixed(2)),
        type: 'block_aisle',
        target: chosen.name,
      });
    }

    this._emitBlockageChange();
    const rerouted = this._triggerFleetRerouteForEdge(key, mx, mz);
    if (rerouted.length > 0) {
      this._log(`${chosen.name} blocked -> ${rerouted.join(', ')} rerouted`, 'reroute');
    } else {
      this._log(`${chosen.name} blocked (hazard active)`, 'fault');
    }
    const corridorIdx = BLOCKABLE_CORRIDORS.findIndex((c) => edgeKey(c.a, c.b) === key);
    this._emitAudit('aisle_blockage_injected', {
      corridor_key: key,
      corridor_idx: corridorIdx >= 0 ? corridorIdx : null,
      corridor_name: chosen.name,
      auto_clear_after_sec: autoClearAfterSec,
      strict_no_substitute: Boolean(strictNoSubstitute),
      rng_state_after: typeof this.rng?.getState === 'function' ? this.rng.getState() : null,
      source: this._inStep ? 'engine_internal' : 'external_action',
      replayable: !this._inStep,
    });
    return true;
  }

  removeAisleBlockage(key, log = true) {
    const b = this.activeBlockages.get(key);
    if (!b) return;
    this.activeBlockages.delete(key);
    this._emitBlockageChange();
    if (log) this._log(`${b.name} cleared`, 'recover');
    this._retryUnreachableRobots();
    this._emitAudit('aisle_blockage_removed', {
      corridor_key: key,
      corridor_name: b.name,
      source: this._inStep ? 'engine_internal' : 'external_action',
      replayable: !this._inStep,
    });
  }

  triggerRobotBreakdown(
    targetRobot = null,
    repairSec = ROBOT_AUTO_REPAIR_SEC,
    preferredIndex = null,
    strictNoSubstitute = false
  ) {
    let robot = targetRobot;
    if (!robot) {
      const canonicalFleet = this._canonicalRobots();
      if (preferredIndex !== null) {
        const candidate = canonicalFleet[preferredIndex % this.fleetSize];
        if (strictNoSubstitute) {
          if (!candidate || !candidate.active || candidate.faulted) {
            this.failureScheduleAudit.skippedOrDiverged.push({
              time: Number(this.simTime.toFixed(2)),
              type: 'robot_fault',
              target: candidate ? candidate.id : `idx:${preferredIndex}`,
              reason: !candidate || !candidate.active ? 'robot_inactive' : 'already_faulted',
            });
            this._log(`Scheduled robot fault skipped (${candidate ? candidate.id : preferredIndex} unavailable)`, 'info');
            return false;
          }
          robot = candidate;
        } else if (candidate && candidate.active && !candidate.faulted) {
          robot = candidate;
        }
      }
      if (!robot && !strictNoSubstitute) {
        const candidates = canonicalFleet.filter((r) => r.active && !r.faulted && r.stage !== 'charging');
        if (candidates.length === 0) {
          const fallback = canonicalFleet.filter((r) => r.active && !r.faulted);
          if (fallback.length === 0) return false;
          robot = fallback[0];
        } else {
          robot = candidates[Math.floor(this.rng() * candidates.length)];
        }
      }
    }

    if (!robot || !robot.active || robot.faulted) return false;

    // Track aborted in-flight recoveries if hardware fault interrupts them
    if (robot.deadlockRecovering) {
      robot.deadlockRecovering = false;
      robot.deadlockEscapeNode = null;
      this.metrics.deadlocksAborted += 1;
    }
    if (robot.disruptionStartTime !== null) {
      robot.disruptionStartTime = null;
      this.metrics.rerouteRecoveriesAborted += 1;
    }

    robot.faulted = true;
    robot.faultTimer = repairSec;
    robot.faultStartTime = this.simTime;
    robot.speed = 0;
    robot.vx = 0;
    robot.vz = 0;
    robot.isYielding = false;
    robot.blockedBy = null;
    robot.prolongedStandoffRecovering = false;
    robot.stateLabel = `FAULT (${Math.ceil(robot.faultTimer)}s)`;

    if (robot.prevNode && robot.nextNode && robot.prevNode !== robot.nextNode) {
      robot.faultEdgeKey = edgeKey(robot.prevNode, robot.nextNode);
    } else {
      robot.faultEdgeKey = null;
    }

    if (strictNoSubstitute) {
      this.failureScheduleAudit.applied.push({
        time: Number(this.simTime.toFixed(2)),
        type: 'robot_fault',
        target: robot.id,
      });
    }

    const rerouted = robot.faultEdgeKey
      ? this._triggerFleetRerouteForEdge(robot.faultEdgeKey, robot.x, robot.z)
      : [];

    if (rerouted.length > 0) {
      this._log(`${robot.id} breakdown -> ${rerouted.join(', ')} rerouted`, 'fault');
    } else {
      this._log(`${robot.id} breakdown · Auto-repair in ${Math.round(repairSec)}s`, 'fault');
    }
    this._emitAudit('robot_breakdown_triggered', {
      robot_id: robot.id,
      repair_sec: repairSec,
      strict_no_substitute: Boolean(strictNoSubstitute),
      rng_state_after: typeof this.rng?.getState === 'function' ? this.rng.getState() : null,
      source: this._inStep ? 'engine_internal' : 'external_action',
      replayable: !this._inStep,
    });
    return true;
  }

  repairRobot(robot, log = true) {
    if (!robot || !robot.faulted) return;
    const elapsed = Math.max(FIXED_DT, this.simTime - robot.faultStartTime);
    this._recordRecovery('hardware', elapsed, robot);

    robot.faulted = false;
    robot.faultTimer = 0;
    robot.faultEdgeKey = null;
    robot.stateLabel = 'Resuming';
    robot.stuckTimer = 0;

    if (robot.goalNode && robot.stage !== 'idle' && robot.stage !== 'charging') {
      const resumeFrom = robot.nextNode || robot.currentNode;
      const p = this.findPath(resumeFrom, robot.goalNode);
      if (p === null) {
        this._setRobotUnreachable(robot, `post-repair route to ${robot.goalNode} blocked`);
      } else {
        robot.routeUnreachable = false;
        robot.path = resumeFrom === robot.nextNode ? [robot.nextNode, ...p.slice(1)] : p.slice(1);
        robot.nextNode = robot.path[0] || null;
      }
    }

    if (log) this._log(`${robot.id} repaired & resumed (${elapsed.toFixed(1)}s)`, 'recover');
    this._retryUnreachableRobots();
    this._emitAudit('robot_repaired', {
      robot_id: robot.id,
      source: this._inStep ? 'engine_internal' : 'external_action',
      replayable: !this._inStep,
    });
  }

  clearAllFaults() {
    let count = 0;
    for (const key of Array.from(this.activeBlockages.keys())) {
      const b = this.activeBlockages.get(key);
      if (b) {
        this.activeBlockages.delete(key);
        count += 1;
      }
    }
    if (count > 0) this._emitBlockageChange();
    for (const r of this._canonicalRobots()) {
      if (r.faulted) {
        const elapsed = Math.max(FIXED_DT, this.simTime - r.faultStartTime);
        this._recordRecovery('hardware', elapsed, r);
        r.faulted = false;
        r.faultTimer = 0;
        r.faultEdgeKey = null;
        r.stateLabel = 'Resuming';
        r.stuckTimer = 0;
        if (r.goalNode && r.stage !== 'idle' && r.stage !== 'charging') {
          const resumeFrom = r.nextNode || r.currentNode;
          const p = this.findPath(resumeFrom, r.goalNode);
          if (p === null) {
            this._setRobotUnreachable(r, `post-repair route to ${r.goalNode} blocked`);
          } else {
            r.routeUnreachable = false;
            r.path = resumeFrom === r.nextNode ? [r.nextNode, ...p.slice(1)] : p.slice(1);
            r.nextNode = r.path[0] || null;
          }
        }
        count += 1;
      }
    }
    this._retryUnreachableRobots();
    if (count > 0) {
      this._log(`Cleared ${count} active fault(s) · Fleet restored`, 'recover');
      this._emitAudit('all_faults_cleared', {
        cleared_count: count,
        source: this._inStep ? 'engine_internal' : 'external_action',
        replayable: !this._inStep,
      });
    }
    return count;
  }

  _isObstacleAheadOnSegment(rx, rz, nextNodeId, ox, oz) {
    if (!nextNodeId || !NODES[nextNodeId]) return false;
    const target = NODES[nextNodeId];
    const segX = target.x - rx;
    const segZ = target.z - rz;
    const segLenSq = segX * segX + segZ * segZ;
    if (segLenSq < 0.04) return false;
    const proj = ((ox - rx) * segX + (oz - rz) * segZ) / segLenSq;
    return proj > 0.02 && proj < 0.98;
  }

  _recalculateRobotRoute(robot, blockedEdgeKey = null, obsX = null, obsZ = null, snapshotRobots = null) {
    if (!robot.active || robot.faulted || robot.controlMode === 'external' || robot.controlMode === 'gazebo' || robot.stage === 'charging' || robot.stage === 'idle') return false;
    const goal = robot.goalNode || (robot.path.length > 0 ? robot.path[robot.path.length - 1] : null);
    if (!goal) return false;

    const onBlockedCurrentEdge =
      blockedEdgeKey &&
      robot.prevNode &&
      robot.nextNode &&
      edgeKey(robot.prevNode, robot.nextNode) === blockedEdgeKey;

    let startNode = robot.nextNode || robot.currentNode;
    let reverseBack = false;

    if (
      onBlockedCurrentEdge &&
      obsX !== null &&
      this._isObstacleAheadOnSegment(robot.x, robot.z, robot.nextNode, obsX, obsZ)
    ) {
      startNode = robot.prevNode;
      reverseBack = true;
    }

    const avoid = blockedEdgeKey ? new Set([blockedEdgeKey]) : null;
    const detour = this.findPath(startNode, goal, avoid, snapshotRobots);

    if (detour === null) {
      // Safe handling: never route through blocked edge, enter unreachable hold/parking
      this._setRobotUnreachable(robot, `detour to ${goal} blocked`);
      return false;
    }

    robot.routeUnreachable = false;
    robot.unreachableTimer = 0;
    robot.parkingTargetNode = null;

    if (reverseBack) {
      robot.path = [startNode, ...detour.slice(1)];
      robot.nextNode = robot.path[0];
    } else if (robot.nextNode) {
      robot.path = [robot.nextNode, ...detour.slice(1)];
      robot.nextNode = robot.path[0];
    } else {
      robot.path = detour.slice(1);
      robot.nextNode = robot.path[0] || null;
    }

    this.metrics.rerouteEvents += 1;
    robot.rerouteFlashTimer = 3.0;
    if (robot.disruptionStartTime === null) {
      robot.disruptionStartTime = this.simTime;
    }
    robot.stuckTimer = 0;
    return true;
  }

  _triggerFleetRerouteForEdge(blockedKey, obsX, obsZ) {
    const reroutedIds = [];
    for (const r of this._canonicalActiveRobots()) {
      if (!r.active || r.faulted || r.controlMode === 'external' || r.controlMode === 'gazebo' || r.stage === 'charging' || r.stage === 'idle') continue;
      let affected = false;
      if (r.prevNode && r.nextNode && edgeKey(r.prevNode, r.nextNode) === blockedKey) {
        affected = true;
      } else if (r.path.length > 1) {
        for (let i = 0; i < r.path.length - 1; i++) {
          if (edgeKey(r.path[i], r.path[i + 1]) === blockedKey) {
            affected = true;
            break;
          }
        }
      }
      if (affected && this._recalculateRobotRoute(r, blockedKey, obsX, obsZ)) {
        reroutedIds.push(r.id);
      }
    }
    return reroutedIds;
  }

  // ============================================================================
  // DEADLOCK, PROLONGED CONGESTION & STATION QUEUE CLASSIFIER (4 Hz)
  // ============================================================================
  _isStationQueueBlocker(blocker) {
    if (!blocker || blocker.faulted || blocker.routeUnreachable) return false;
    return blocker.dwellTimer > 0 && STATION_NODES.has(blocker.currentNode);
  }

  _detectAndResolveDeadlocks() {
    const canonicalActive = this._canonicalActiveRobots();
    const byId = {};
    for (const r of canonicalActive) {
      if (!r.faulted && r.controlMode === 'internal') byId[r.id] = r;
    }

    // 1. Genuine Wait-For Graph Cycles (excludes dwelling station queues)
    const visitedGlobal = new Set();
    for (const r of canonicalActive) {
      if (r.faulted || r.controlMode !== 'internal') continue;
      if (visitedGlobal.has(r.id) || !r.blockedBy || r.deadlockRecovering || r.routeUnreachable) continue;

      const chain = [];
      const chainIdx = {};
      let cur = r;
      while (cur && cur.blockedBy && byId[cur.blockedBy]) {
        if (this._isStationQueueBlocker(byId[cur.blockedBy])) break;
        if (chainIdx[cur.id] !== undefined) {
          const cycle = chain.slice(chainIdx[cur.id]);
          const allStalled = cycle.every((m) => m.stuckTimer >= 0.75 && m.dwellTimer <= 0);
          if (allStalled && !cycle.some((m) => m.deadlockRecovering)) {
            const yielder = cycle.reduce((a, b) => (b.priority > a.priority ? b : a), cycle[0]);
            const blocker = byId[yielder.blockedBy];
            this._initiateEscapeRecovery(yielder, blocker, cycle.map((c) => c.id).join('/'), 'cycle');
          }
          break;
        }
        chainIdx[cur.id] = chain.length;
        chain.push(cur);
        visitedGlobal.add(cur.id);
        cur = byId[cur.blockedBy];
      }
    }

    // 2. Non-Cyclic Prolonged Congestion Standoffs (excludes ordinary station queues)
    for (const r of canonicalActive) {
      if (r.faulted || r.controlMode !== 'internal') continue;
      if (r.deadlockRecovering || r.prolongedStandoffRecovering || r.routeUnreachable) continue;
      if (!r.blockedBy || r.stuckTimer < 2.5) continue;
      const blocker = canonicalActive.find((o) => o.id === r.blockedBy);
      if (!blocker) continue;

      // Ordinary station queue — do NOT treat as deadlock or prolonged standoff
      if (this._isStationQueueBlocker(blocker)) continue;

      if (blocker.faulted || blocker.routeUnreachable || (blocker.speed < 0.15 && blocker.dwellTimer <= 0)) {
        this._initiateEscapeRecovery(r, blocker, `${r.id}/${blocker.id}`, 'congestion');
      }
    }

    // 3. Re-escape safeguard: if an already-recovering robot gets wedged >= 4.0s against a blocker,
    // redirect it to an alternative unblocked neighbor away from the blocker without double-counting deadlocks.
    for (const r of canonicalActive) {
      if (r.faulted || r.controlMode !== 'internal' || r.routeUnreachable || (!r.deadlockRecovering && !r.prolongedStandoffRecovering)) continue;
      if (!r.blockedBy || r.stuckTimer < 4.0) continue;
      const blocker = canonicalActive.find((o) => o.id === r.blockedBy);
      if (!blocker || this._isStationQueueBlocker(blocker)) continue;
      this._redirectWedgedEscape(r, blocker);
    }
  }

  _redirectWedgedEscape(robot, blocker) {
    const blockedEdges = this.getBlockedEdgeSet();
    const anchorNode = robot.currentNode;
    const neighbors = ADJACENCY[anchorNode] || [];
    let bestEscape = null;
    let bestScore = -Infinity;
    for (const { to } of neighbors) {
      if (to === robot.nextNode) continue;
      if (blockedEdges.has(edgeKey(anchorNode, to))) continue;
      const p = NODES[to];
      const distFromBlocker = Math.hypot(p.x - blocker.x, p.z - blocker.z);
      if (distFromBlocker > bestScore) {
        bestScore = distFromBlocker;
        bestEscape = to;
      }
    }
    if (!bestEscape) return;
    robot.deadlockEscapeNode = bestEscape;
    robot.path = [bestEscape];
    robot.nextNode = bestEscape;
    robot.stuckTimer = 0;
    robot.rerouteFlashTimer = 2.0;
  }

  _initiateEscapeRecovery(robot, blocker, pairLabel, kind) {
    if (robot.controlMode !== 'internal') return;
    const blockedEdges = this.getBlockedEdgeSet();
    const anchorNode =
      robot.prevNode && robot.prevNode !== robot.nextNode ? robot.prevNode : robot.currentNode;
    const neighbors = ADJACENCY[anchorNode] || [];

    let bestEscape = null;
    let bestScore = -Infinity;

    for (const { to } of neighbors) {
      if (to === robot.nextNode) continue;
      if (blockedEdges.has(edgeKey(anchorNode, to))) continue;
      const p = NODES[to];
      const distFromBlocker = blocker ? Math.hypot(p.x - blocker.x, p.z - blocker.z) : 6.0;
      if (distFromBlocker > bestScore) {
        bestScore = distFromBlocker;
        bestEscape = to;
      }
    }

    const escapePath = [];
    if (anchorNode !== robot.nextNode) escapePath.push(anchorNode);
    if (bestEscape && bestEscape !== anchorNode) escapePath.push(bestEscape);
    if (escapePath.length === 0) return;

    if (kind === 'cycle') {
      this.metrics.deadlocksDetected += 1;
      if (robot.disruptionStartTime !== null) {
        robot.disruptionStartTime = null;
        this.metrics.rerouteRecoveriesAborted += 1;
      }
      robot.deadlockRecovering = true;
      robot.deadlockStartTime = this.simTime;
      robot.deadlockEscapeNode = escapePath[escapePath.length - 1];
      robot.path = escapePath;
      robot.nextNode = robot.path[0];
      robot.stuckTimer = 0;
      robot.rerouteFlashTimer = 3.2;
      this._log(`Deadlock cycle (${pairLabel}) -> ${robot.id} yielding via ${robot.deadlockEscapeNode}`, 'deadlock');
    } else {
      // Non-cyclic prolonged congestion standoff: tracked separately from wait-for cycles
      this.metrics.prolongedCongestionEvents += 1;
      this.metrics.rerouteEvents += 1;
      robot.prolongedStandoffRecovering = true;
      robot.deadlockEscapeNode = escapePath[escapePath.length - 1];
      robot.path = escapePath;
      robot.nextNode = robot.path[0];
      robot.stuckTimer = 0;
      robot.rerouteFlashTimer = 2.8;
      if (robot.disruptionStartTime === null) {
        robot.disruptionStartTime = this.simTime;
      }
      this._log(`Congestion standoff (${pairLabel}) -> ${robot.id} detouring via ${robot.deadlockEscapeNode}`, 'reroute');
    }
  }

  // ============================================================================
  // DETERMINISTIC TWO-PHASE FIXED-TIMESTEP UPDATE (dt = FIXED_DT = 0.05s)
  // ============================================================================
  // ============================================================================
  // v0.4 ROS 2 EXTERNAL CONTROL, WATCHDOGS, E-STOP & REAL 2D LIDAR RAYCASTING
  // ============================================================================
  getRobotById(robotId) {
    return this.robots.find((r) => r.id === robotId) || null;
  }

  _findNearestGraphNode(x, z) {
    let bestId = ALL_NODE_IDS[0];
    let bestDist = Infinity;
    for (const id of ALL_NODE_IDS) {
      const n = NODES[id];
      const d = Math.hypot(n.x - x, n.z - z);
      if (d < bestDist) {
        bestDist = d;
        bestId = id;
      }
    }
    return bestId;
  }

  _emitAudit(type, payload = {}) {
    if (typeof this.onAuditEvent === 'function') {
      const inStep = payload.in_step !== undefined ? Boolean(payload.in_step) : this._inStep;
      const stepTick =
        payload.step_tick !== undefined
          ? Number(payload.step_tick)
          : (inStep ? Math.max(0, this.tickCount - 1) : this.tickCount);
      this.onAuditEvent({
        type,
        sim_time_sec: Number(this.simTime.toFixed(4)),
        tick: this.tickCount,
        step_tick: stepTick,
        in_step: inStep,
        wall_sec: Date.now() / 1000,
        mono_sec: getMonotonicNowSec(),
        ...payload,
      });
    }
  }

  _bumpCommandEpoch(robot, explicitEpoch = null) {
    const ec = robot.externalControl;
    const next =
      explicitEpoch !== null && Number.isInteger(explicitEpoch) && explicitEpoch > ec.commandEpoch
        ? explicitEpoch
        : ec.commandEpoch + 1;
    ec.commandEpoch = next;
    this.commandEpochByRobot.set(robot.id, next);
    return next;
  }

  syncCommandEpoch(robotId, commandEpoch, reason = 'bridge_epoch_sync') {
    const robot = this.getRobotById(robotId);
    if (!robot) return null;
    if (!Number.isInteger(commandEpoch) || commandEpoch <= robot.externalControl.commandEpoch) {
      return robot.externalControl.commandEpoch;
    }
    robot.externalControl.commandEpoch = commandEpoch;
    this.commandEpochByRobot.set(robot.id, commandEpoch);
    this._emitAudit('epoch_synced', {
      robot_id: robot.id,
      session_id: robot.externalControl.sessionId,
      command_epoch: commandEpoch,
      reason,
      replayable: true,
    });
    return commandEpoch;
  }

  applyReplayWatchdogState(robotId, { cmdTimedOut } = {}) {
    const robot = this.getRobotById(robotId);
    if (!robot) return false;
    const ec = robot.externalControl;
    const nextTimedOut = Boolean(cmdTimedOut);
    ec.cmdTimedOut = nextTimedOut;
    if (nextTimedOut) {
      ec.targetLinearX = 0;
      ec.targetAngularZ = 0;
    }
    return true;
  }

  establishBridgeSession(robotId, { sessionId, commandEpoch = null, nowMonoSec = null } = {}) {
    const robot = this.getRobotById(robotId);
    if (!robot) throw new RangeError(`Unknown robotId "${robotId}".`);
    if (!sessionId || typeof sessionId !== 'string') {
      throw new RangeError('establishBridgeSession requires a non-empty string sessionId.');
    }
    const ec = robot.externalControl;
    const mono = Number.isFinite(nowMonoSec) ? Number(nowMonoSec) : getMonotonicNowSec();
    ec.sessionId = sessionId;
    ec.lastSeq = -1;
    ec.lastCmdMonoSec = null;
    ec.lastHeartbeatMonoSec = mono;
    ec.targetLinearX = 0;
    ec.targetAngularZ = 0;
    ec.cmdTimedOut = false;
    const epoch = this._bumpCommandEpoch(robot, commandEpoch);
    this._emitAudit('session_established', {
      robot_id: robot.id,
      session_id: sessionId,
      command_epoch: epoch,
      estop_active: ec.estopActive,
      replayable: true,
    });
    return { sessionId: ec.sessionId, commandEpoch: epoch, estopActive: ec.estopActive };
  }

  _findSafeRejoinNode(robot) {
    const barricades = this._getDynamicBarricadeBoxes();
    const candidates = Object.keys(NODES)
      .map((id) => ({
        id,
        node: NODES[id],
        dist: Math.hypot(NODES[id].x - robot.x, NODES[id].z - robot.z),
      }))
      .sort((a, b) => a.dist - b.dist || a.id.localeCompare(b.id));

    for (const c of candidates) {
      const targetYaw =
        c.dist > 0.05 ? Math.atan2(c.node.x - robot.x, c.node.z - robot.z) : robot.yaw;
      const hit = sweptObbStaticCollides(
        { x: robot.x, z: robot.z, yaw: robot.yaw },
        { x: c.node.x, z: c.node.z, yaw: targetYaw },
        barricades,
        0.02
      );
      if (!hit.collides) {
        return c;
      }
    }
    return null;
  }

  setRobotControlMode(robotId, mode, { commandEpoch = null } = {}) {
    if (!VALID_CONTROL_MODES.includes(mode)) {
      throw new RangeError(`Invalid controlMode "${mode}". Valid modes: ${VALID_CONTROL_MODES.join(', ')}.`);
    }
    const robot = this.getRobotById(robotId);
    if (!robot) throw new RangeError(`Unknown robotId "${robotId}".`);
    if (robot.controlMode === mode) return robot.controlMode;

    const prevMode = robot.controlMode;
    const ec = robot.externalControl;
    const epoch = this._bumpCommandEpoch(robot, commandEpoch);
    ec.targetLinearX = 0;
    ec.targetAngularZ = 0;
    ec.appliedLinearX = 0;
    ec.appliedAngularZ = 0;
    ec.lastCmdMonoSec = null;
    ec.replayCmdTick = null;
    ec.cmdTimedOut = false;
    ec.collisionBlocked = false;
    ec.collisionObstacleId = null;
    robot.rejoiningGraph = false;
    robot.rejoinTargetNode = null;

    if (mode === 'external') {
      robot.controlMode = 'external';
      robot.gazeboState.active = false;
      this.activeBackend = 'ros2_external';
      this.telemetrySource = 'simulacra_ros2_bridge';
      robot.path = [];
      robot.nextNode = null;
      robot.dwellTimer = 0;
      robot.deadlockRecovering = false;
      robot.prolongedStandoffRecovering = false;
      robot.routeUnreachable = false;
      robot.speed = 0;
      robot.vx = 0;
      robot.vz = 0;
      robot.angularVel = 0;
      robot.missionLabel = 'External ROS 2 (/cmd_vel)';
      robot.stateLabel = ec.estopActive ? `E-STOP LATCHED (${ec.estopReason})` : 'ROS 2 External · Ready';
      this._log(`${robot.id} switched to EXTERNAL ROS 2 control (epoch ${epoch}, internal planner halted)`, 'reroute');
    } else if (mode === 'gazebo') {
      robot.controlMode = 'gazebo';
      robot.gazeboState.active = true;
      this.activeBackend = 'gazebo_harmonic';
      this.telemetrySource = 'gazebo_harmonic';
      robot.path = [];
      robot.nextNode = null;
      robot.dwellTimer = 0;
      robot.deadlockRecovering = false;
      robot.prolongedStandoffRecovering = false;
      robot.routeUnreachable = false;
      robot.speed = 0;
      robot.vx = 0;
      robot.vz = 0;
      robot.angularVel = 0;
      robot.missionLabel = 'Gazebo Harmonic + Nav2 (Authoritative)';
      robot.stateLabel = ec.estopActive ? `E-STOP LATCHED (${ec.estopReason})` : 'Gazebo Physics · Syncing';
      this._log(`${robot.id} switched to GAZEBO HARMONIC authoritative physics (JS integration disabled)`, 'reroute');
    } else {
      robot.controlMode = 'internal';
      robot.gazeboState.active = false;
      if (!this.robots.some((o) => o.controlMode === 'gazebo' || o.controlMode === 'external')) {
        this.activeBackend = 'internal';
        this.telemetrySource = 'simulacra_internal_engine';
      }
      // v0.4.1: Persistent E-STOP NEVER clears on mode transition!
      robot.speed = 0;
      robot.vx = 0;
      robot.vz = 0;
      robot.angularVel = 0;
      robot.path = [];
      robot.nextNode = null;

      // Safe transition from free-space pose back to waypoint graph (no rack/wall penetration)
      const safeNode = this._findSafeRejoinNode(robot);
      if (safeNode === null) {
        robot.stateLabel = ec.estopActive ? `E-STOP LATCHED (${ec.estopReason})` : 'Rejoin Blocked · Safe Hold';
        this._setRobotUnreachable(robot, 'no collision-free approach back to waypoint graph');
      } else if (safeNode.dist <= 0.15) {
        robot.currentNode = safeNode.id;
        robot.prevNode = safeNode.id;
        robot.stateLabel = ec.estopActive ? `E-STOP LATCHED (${ec.estopReason})` : 'Internal Control Resumed';
        if (robot.active && !robot.faulted) {
          if (robot.goalNode && robot.stage !== 'idle' && robot.stage !== 'charging') {
            const p = this.findPath(safeNode.id, robot.goalNode);
            if (p !== null) {
              robot.path = p.slice(1);
              robot.nextNode = robot.path[0] || null;
            } else {
              this._setRobotUnreachable(robot, `return-to-internal path to ${robot.goalNode} blocked`);
            }
          } else {
            this._assignNextMission(robot, false);
          }
        }
      } else {
        robot.rejoiningGraph = true;
        robot.rejoinTargetNode = safeNode.id;
        robot.currentNode = safeNode.id;
        robot.prevNode = safeNode.id;
        robot.stateLabel = ec.estopActive
          ? `E-STOP LATCHED (${ec.estopReason})`
          : `Rejoining Graph (${safeNode.id})`;
      }
      this._log(
        `${robot.id} returned to INTERNAL Simulacra control (epoch ${epoch}${ec.estopActive ? ', E-STOP STILL LATCHED' : ''})`,
        ec.estopActive ? 'fault' : 'recover'
      );
    }
    this._emitAudit('control_mode_changed', {
      robot_id: robot.id,
      previous_mode: prevMode,
      control_mode: robot.controlMode,
      session_id: ec.sessionId,
      command_epoch: epoch,
      estop_active: ec.estopActive,
      rejoining_graph: robot.rejoiningGraph,
      rejoin_target_node: robot.rejoinTargetNode,
      replayable: true,
    });
    return robot.controlMode;
  }

  setExternalVelocityCommand(robotId, cmd = {}) {
    const robot = this.getRobotById(robotId);
    if (!robot) return { accepted: false, reason: 'unknown_robot' };
    const ec = robot.externalControl;

    if (robot.controlMode !== 'external') {
      ec.commandsRejectedMode += 1;
      return {
        accepted: false,
        reason: robot.controlMode === 'gazebo' ? 'gazebo_is_authoritative_physics' : 'robot_in_internal_mode',
      };
    }
    if (ec.estopActive) {
      ec.commandsRejectedEstop += 1;
      return { accepted: false, reason: `estop_active:${ec.estopReason}` };
    }
    if (robot.faulted) {
      return { accepted: false, reason: 'robot_faulted' };
    }

    // Enforce session_id and command_epoch isolation (reject delayed commands from prior sessions/epochs)
    const cmdSessionId = cmd.sessionId ?? cmd.session_id ?? null;
    if (ec.sessionId !== null && cmdSessionId !== ec.sessionId) {
      ec.commandsRejectedEpoch += 1;
      return { accepted: false, reason: `session_id_mismatch:${cmdSessionId}` };
    }
    const cmdEpoch = cmd.commandEpoch ?? cmd.command_epoch ?? null;
    if (cmdEpoch !== null) {
      if (typeof cmdEpoch === 'boolean' || !Number.isInteger(Number(cmdEpoch)) || Number(cmdEpoch) !== ec.commandEpoch) {
        ec.commandsRejectedEpoch += 1;
        return { accepted: false, reason: `command_epoch_mismatch:${cmdEpoch}!=${ec.commandEpoch}` };
      }
    } else if (ec.sessionId !== null) {
      ec.commandsRejectedEpoch += 1;
      return { accepted: false, reason: 'missing_command_epoch' };
    }

    const rawLx = cmd.linearX ?? cmd.linear_x ?? 0;
    const rawAz = cmd.angularZ ?? cmd.angular_z ?? 0;
    if (typeof rawLx === 'boolean' || typeof rawAz === 'boolean') {
      ec.commandsRejectedInvalid += 1;
      return { accepted: false, reason: 'boolean_velocity' };
    }
    const lx = Number(rawLx);
    const az = Number(rawAz);
    if (!Number.isFinite(lx) || !Number.isFinite(az)) {
      ec.commandsRejectedInvalid += 1;
      return { accepted: false, reason: 'non_finite_velocity' };
    }

    if (cmd.seq !== undefined && cmd.seq !== null) {
      if (typeof cmd.seq === 'boolean' || !Number.isInteger(Number(cmd.seq)) || Number(cmd.seq) < 0) {
        ec.commandsRejectedInvalid += 1;
        return { accepted: false, reason: 'invalid_seq' };
      }
      const seqNum = Number(cmd.seq);
      if (seqNum <= ec.lastSeq) {
        ec.commandsRejectedStale += 1;
        return { accepted: false, reason: 'out_of_order_seq' };
      }
      ec.lastSeq = seqNum;
    }

    const sentWall = cmd.sentWallSec ?? cmd.sent_wall_sec ?? null;
    const recvWall = cmd.receivedWallSec ?? cmd.received_wall_sec ?? null;
    const maxAge = Number(cmd.maxAgeSec ?? ec.maxCmdAgeSec);
    const maxFuture = Number(cmd.maxFutureSkewSec ?? ec.maxFutureSkewSec);
    if (sentWall !== null && recvWall !== null && !cmd.replayMode && !this.replayMode) {
      if (typeof sentWall === 'boolean' || typeof recvWall === 'boolean' || !Number.isFinite(Number(sentWall)) || !Number.isFinite(Number(recvWall))) {
        ec.commandsRejectedInvalid += 1;
        return { accepted: false, reason: 'invalid_timestamp' };
      }
      const age = Number(recvWall) - Number(sentWall);
      if (age > maxAge) {
        ec.commandsRejectedStale += 1;
        return { accepted: false, reason: `stale_command_age_${age.toFixed(3)}s` };
      }
      if (age < -maxFuture) {
        ec.commandsRejectedFuture += 1;
        return { accepted: false, reason: `future_command_skew_${(-age).toFixed(3)}s` };
      }
    }

    const policy = this.getEffectivePolicy();
    const clampedLx = Math.max(-policy.maxSpeed, Math.min(policy.maxSpeed, lx));
    const clampedAz = Math.max(-MAX_EXTERNAL_ANGULAR_VEL, Math.min(MAX_EXTERNAL_ANGULAR_VEL, az));

    const nowMono =
      cmd.receivedMonoSec !== undefined && Number.isFinite(Number(cmd.receivedMonoSec))
        ? Number(cmd.receivedMonoSec)
        : getMonotonicNowSec();

    ec.targetLinearX = clampedLx;
    ec.targetAngularZ = clampedAz;
    ec.lastCmdMonoSec = nowMono;
    ec.lastHeartbeatMonoSec = nowMono;
    ec.replayMode = Boolean(cmd.replayMode || this.replayMode);
    ec.replayCmdTick = ec.replayMode ? this.tickCount : null;
    if (recvWall !== null && Number.isFinite(recvWall)) {
      ec.lastCmdWallSec = recvWall;
    }
    ec.cmdTimedOut = false;
    ec.commandsAccepted += 1;
    return {
      accepted: true,
      reason: 'ok',
      linearX: clampedLx,
      angularZ: clampedAz,
      commandEpoch: ec.commandEpoch,
    };
  }

  recordBridgeHeartbeat(robotId, nowMonoSec = null) {
    const robot = this.getRobotById(robotId);
    if (!robot) return false;
    const mono = nowMonoSec !== null && Number.isFinite(Number(nowMonoSec))
      ? Number(nowMonoSec)
      : getMonotonicNowSec();
    robot.externalControl.lastHeartbeatMonoSec = mono;
    return true;
  }

  evaluateLiveWatchdogs(nowMonoSec = null) {
    if (this.replayMode) return [];
    const mono = nowMonoSec !== null && Number.isFinite(Number(nowMonoSec))
      ? Number(nowMonoSec)
      : getMonotonicNowSec();
    const results = [];
    for (const r of this.robots) {
      if (!r.active || r.controlMode !== 'external') continue;
      const ec = r.externalControl;
      if (ec.replayMode) continue;

      if (
        ec.lastHeartbeatMonoSec !== null &&
        mono - ec.lastHeartbeatMonoSec > ec.heartbeatTimeoutSec &&
        !ec.estopActive
      ) {
        this.triggerEmergencyStop(r.id, 'heartbeat_timeout', mono);
      }

      if (!ec.estopActive) {
        const wasTimedOut = ec.cmdTimedOut;
        const timedOut =
          ec.lastCmdMonoSec === null || (mono - ec.lastCmdMonoSec) > ec.cmdTimeoutSec + 1e-9;
        ec.cmdTimedOut = timedOut;
        if (timedOut) {
          ec.targetLinearX = 0;
          ec.targetAngularZ = 0;
        }
        if (timedOut !== wasTimedOut) {
          this._emitAudit('watchdog_cmd_timeout', {
            robot_id: r.id,
            cmd_timed_out: timedOut,
            reason: timedOut ? 'wall_clock_cmd_timeout' : 'cmd_active',
            session_id: ec.sessionId,
            command_epoch: ec.commandEpoch,
            replayable: true,
          });
        }
      }
      results.push({
        robotId: r.id,
        estopActive: ec.estopActive,
        cmdTimedOut: ec.cmdTimedOut,
      });
    }
    return results;
  }

  triggerEmergencyStop(robotId, reason = 'manual_estop', nowMonoSec = null) {
    const robot = this.getRobotById(robotId);
    if (!robot) return false;
    const ec = robot.externalControl;
    const mono = nowMonoSec !== null && Number.isFinite(Number(nowMonoSec))
      ? Number(nowMonoSec)
      : getMonotonicNowSec();
    const wasActive = ec.estopActive;
    ec.estopActive = true;
    ec.estopReason = String(reason || 'estop');
    if (!wasActive) {
      ec.estopLatchedMonoSec = mono;
      this._bumpCommandEpoch(robot);
    }
    this.persistentEstopByRobot.set(robot.id, {
      active: true,
      reason: ec.estopReason,
      latchedAtMonoSec: ec.estopLatchedMonoSec,
    });
    ec.targetLinearX = 0;
    ec.targetAngularZ = 0;
    ec.appliedLinearX = 0;
    ec.appliedAngularZ = 0;
    ec.lastCmdMonoSec = null;
    robot.speed = 0;
    robot.vx = 0;
    robot.vz = 0;
    robot.angularVel = 0;
    robot.stateLabel = `E-STOP LATCHED (${ec.estopReason})`;
    robot.boundaryStatus = 'fault';
    this._log(`${robot.id} persistent E-STOP latched (${ec.estopReason})`, 'fault');
    this._emitAudit('estop_latched', {
      robot_id: robot.id,
      reason: ec.estopReason,
      session_id: ec.sessionId,
      command_epoch: ec.commandEpoch,
      replayable: true,
    });
    return true;
  }

  clearEmergencyStop(robotId, { authorizedBy = '', confirmation = '' } = {}) {
    const robot = this.getRobotById(robotId);
    if (!robot) return { cleared: false, reason: 'unknown_robot' };
    const actor = String(authorizedBy || '').trim();
    if (!actor || confirmation !== ESTOP_RESET_CONFIRMATION) {
      this._log(`${robot.id} unauthorized E-STOP clear rejected`, 'fault');
      return { cleared: false, reason: 'unauthorized_estop_reset' };
    }
    const ec = robot.externalControl;
    ec.estopActive = false;
    ec.estopReason = '';
    ec.estopLatchedMonoSec = null;
    ec.lastEstopResetBy = actor;
    this.persistentEstopByRobot.delete(robot.id);
    ec.targetLinearX = 0;
    ec.targetAngularZ = 0;
    ec.lastCmdMonoSec = null;
    ec.lastSeq = -1;
    const epoch = this._bumpCommandEpoch(robot);
    if (robot.controlMode === 'external') {
      robot.stateLabel = 'ROS 2 External · Ready';
      robot.boundaryStatus = 'clear';
    } else {
      robot.stateLabel = robot.rejoiningGraph ? `Rejoining Graph (${robot.rejoinTargetNode})` : 'Internal Control Resumed';
      robot.boundaryStatus = 'clear';
    }
    this._log(`${robot.id} E-STOP explicitly cleared by ${actor} (epoch ${epoch})`, 'recover');
    this._emitAudit('estop_cleared', {
      robot_id: robot.id,
      authorized_by: actor,
      session_id: ec.sessionId,
      command_epoch: epoch,
      replayable: true,
    });
    return { cleared: true, reason: 'ok', commandEpoch: epoch };
  }

  onBridgeDisconnected(robotId, reason = 'websocket_disconnected', nowMonoSec = null, { suppressEstop = false } = {}) {
    const robot = this.getRobotById(robotId);
    if (!robot) return false;
    const ec = robot.externalControl;
    const oldSid = ec.sessionId;
    ec.sessionId = null;
    ec.targetLinearX = 0;
    ec.targetAngularZ = 0;
    ec.lastCmdMonoSec = null;
    ec.lastHeartbeatMonoSec = null;
    const epoch = this._bumpCommandEpoch(robot);
    this._emitAudit('bridge_disconnected', {
      robot_id: robot.id,
      previous_session_id: oldSid,
      command_epoch: epoch,
      reason,
      will_trigger_estop: robot.controlMode === 'external' && !suppressEstop,
      replayable: true,
    });
    if (robot.controlMode === 'external' && !suppressEstop) {
      this.triggerEmergencyStop(robotId, `connection_loss:${reason}`, nowMonoSec);
      return true;
    }
    return false;
  }

  _getDynamicBarricadeBoxes() {
    const boxes = [];
    for (const blk of this.activeBlockages.values()) {
      boxes.push({
        id: `barricade_${blk.key}`,
        kind: 'barricade',
        cx: blk.x,
        cz: blk.z,
        width: 1.5,
        depth: 0.85,
      });
    }
    return boxes;
  }

  computeRobotLaserScan(robotId, options = {}) {
    const robot = this.getRobotById(robotId);
    if (!robot || !robot.active) return null;

    const numRays = Math.max(16, Math.min(720, Math.floor(Number(options.numRays ?? 180))));
    const rangeMin = Number(options.rangeMin ?? 0.15);
    const rangeMax = Number(options.rangeMax ?? 18.0);
    const angleMin = Number(options.angleMin ?? -Math.PI);
    const fullSpan = Number(options.angleSpan ?? Math.PI * 2);
    const angleIncrement = fullSpan / numRays;
    const angleMax = angleMin + angleIncrement * (numRays - 1);

    const originX = robot.x + Math.sin(robot.yaw) * LIDAR_MOUNT_OFFSET_FORWARD_M;
    const originZ = robot.z + Math.cos(robot.yaw) * LIDAR_MOUNT_OFFSET_FORWARD_M;
    const thetaRos = threeYawToRosYaw(robot.yaw);

    const barricades = this._getDynamicBarricadeBoxes();
    const otherRobots = this._canonicalActiveRobots().filter((o) => o.id !== robot.id);

    const ranges = new Array(numRays);
    const hitPointsThree = options.includeHitPoints ? new Array(numRays) : null;

    for (let i = 0; i < numRays; i++) {
      const relAngleRos = angleMin + i * angleIncrement;
      const worldAngleRos = thetaRos + relAngleRos;
      const dx = Math.cos(worldAngleRos);
      const dz = -Math.sin(worldAngleRos);

      let best = rayIntersectWarehouseWalls2D(originX, originZ, dx, dz, rangeMax);

      for (let k = 0; k < WAREHOUSE_STATIC_OBSTACLES.length; k++) {
        const b = WAREHOUSE_STATIC_OBSTACLES[k];
        const t = rayIntersectAabb2D(
          originX,
          originZ,
          dx,
          dz,
          b.cx - b.width * 0.5,
          b.cx + b.width * 0.5,
          b.cz - b.depth * 0.5,
          b.cz + b.depth * 0.5,
          Math.min(best, rangeMax)
        );
        if (t < best) best = t;
      }

      for (let k = 0; k < barricades.length; k++) {
        const b = barricades[k];
        const t = rayIntersectAabb2D(
          originX,
          originZ,
          dx,
          dz,
          b.cx - b.width * 0.5,
          b.cx + b.width * 0.5,
          b.cz - b.depth * 0.5,
          b.cz + b.depth * 0.5,
          Math.min(best, rangeMax)
        );
        if (t < best) best = t;
      }

      for (let k = 0; k < otherRobots.length; k++) {
        const o = otherRobots[k];
        const t = rayIntersectObb2D(
          originX,
          originZ,
          dx,
          dz,
          o.x,
          o.z,
          o.yaw,
          ROBOT_FOOTPRINT.halfWidth,
          ROBOT_FOOTPRINT.halfLength,
          Math.min(best, rangeMax)
        );
        if (t < best) best = t;
      }

      if (best < rangeMin || best > rangeMax || !Number.isFinite(best)) {
        ranges[i] = null;
        if (hitPointsThree) {
          hitPointsThree[i] = [originX + dx * rangeMax, originZ + dz * rangeMax, false];
        }
      } else {
        const rVal = Number(best.toFixed(4));
        ranges[i] = rVal;
        if (hitPointsThree) {
          hitPointsThree[i] = [originX + dx * rVal, originZ + dz * rVal, true];
        }
      }
    }

    return {
      origin_three: { x: originX, y: LIDAR_MOUNT_HEIGHT_M, z: originZ },
      angle_min: angleMin,
      angle_max: angleMax,
      angle_increment: angleIncrement,
      time_increment: 0.0,
      scan_time: FIXED_DT,
      range_min: rangeMin,
      range_max: rangeMax,
      ranges,
      ...(hitPointsThree ? { hit_points_three: hitPointsThree } : {}),
    };
  }

  /**
   * Apply an authoritative physics state received from Gazebo Harmonic (via ros_gz_bridge + simulacra_bridge).
   * Only accepted when robot.controlMode === 'gazebo'. The JS engine NEVER integrates motion for this robot.
   */
  applyAuthoritativeGazeboState(robotId, state = {}) {
    const robot = this.getRobotById(robotId);
    if (!robot) return { accepted: false, reason: 'unknown_robot' };
    if (robot.controlMode !== 'gazebo') {
      return { accepted: false, reason: 'robot_not_in_gazebo_mode' };
    }
    const gs = robot.gazeboState;

    // Reject prior-session telemetry when an active bridge session is established
    if (
      state.session_id &&
      robot.externalControl.sessionId &&
      state.session_id !== robot.externalControl.sessionId
    ) {
      gs.rejectedFrames = (gs.rejectedFrames || 0) + 1;
      return { accepted: false, reason: 'prior_session_telemetry' };
    }

    // Reject out-of-order or duplicate monotonic Gazebo frames
    if (Number.isInteger(state.frame_seq)) {
      if (gs.lastFrameSeq && state.frame_seq <= gs.lastFrameSeq) {
        gs.rejectedFrames = (gs.rejectedFrames || 0) + 1;
        return { accepted: false, reason: 'out_of_order_frame_seq' };
      }
      gs.lastFrameSeq = state.frame_seq;
    }

    const overallState = typeof state.telemetry_overall_state === 'string'
      ? state.telemetry_overall_state
      : (state.pose_ros === null ? 'stale' : 'live');
    const clockState = typeof state.clock_state === 'string'
      ? state.clock_state
      : (overallState === 'paused' ? 'paused' : 'running');

    // Update metadata/freshness even if pose_ros is null (paused/stale/unavailable)
    gs.active = true;
    gs.telemetryOverallState = overallState;
    gs.clockState = clockState;
    gs.controlAuthority = String(state.control_authority || 'gazebo_cmd_vel_gateway');
    gs.browserRole = String(state.browser_role || 'telemetry_monitor_and_operator_estop');
    gs.telemetrySource = String(state.telemetry_source || 'gazebo_harmonic');
    if (Number.isFinite(Number(state.sim_time_sec))) {
      gs.simTimeSec = Number(state.sim_time_sec);
    }
    gs.lastUpdateMonoSec = getMonotonicNowSec();
    if (Number.isFinite(Number(state.physical_contacts))) {
      gs.physicalContacts = Number(state.physical_contacts);
    }
    if (state.contacts && typeof state.contacts === 'object') {
      gs.contacts = state.contacts;
      if (Number.isFinite(Number(state.contacts.chassis_collisions))) {
        gs.physicalContacts = Number(state.contacts.chassis_collisions);
      }
    }
    if (state.streams && typeof state.streams === 'object') {
      gs.streams = state.streams;
    }
    if (state.gateway !== undefined) {
      gs.gateway = state.gateway;
    }
    if (state.estop_active === true && !robot.externalControl.estopActive) {
      this.triggerEmergencyStop(robotId, state.estop_reason || 'gazebo_gateway_estop');
    }
    gs.amclPoseRos = (state.amcl_pose_ros && typeof state.amcl_pose_ros === 'object') ? state.amcl_pose_ros : null;
    if (typeof state.nav2_status === 'string') {
      gs.nav2Status = state.nav2_status;
    }
    if (state.nav2_goal !== undefined) {
      gs.nav2Goal = state.nav2_goal;
    }
    if (Array.isArray(state.plan_points_ros)) {
      gs.planPointsRos = state.plan_points_ros;
    }
    // Never retain stale cached LiDAR scans when scan is nulled out
    gs.lastScanRos = (state.scan && typeof state.scan === 'object') ? state.scan : null;

    // Explicit non-live frame (paused/stale/unavailable with pose_ros === null)
    if (state.pose_ros === null) {
      robot.vx = 0;
      robot.vz = 0;
      robot.speed = 0;
      robot.angularVel = 0;
      this.activeBackend = 'gazebo_harmonic';
      this.telemetrySource = gs.telemetrySource;
      robot.stateLabel = robot.externalControl.estopActive
        ? `E-STOP LATCHED (${robot.externalControl.estopReason || 'engaged'})`
        : `Gazebo Telemetry · ${overallState.toUpperCase()}`;
      return {
        accepted: true,
        reason: `telemetry_${overallState}`,
        poseUpdated: false,
        telemetryOverallState: overallState,
        framesReceived: gs.framesReceived,
      };
    }

    const poseRos = state.pose_ros || state.pose || state;
    const xRos = Number(poseRos.x);
    const yRos = Number(poseRos.y);
    const yawRos = Number(poseRos.yaw ?? 0);
    if (!Number.isFinite(xRos) || !Number.isFinite(yRos) || !Number.isFinite(yawRos)) {
      gs.rejectedFrames = (gs.rejectedFrames || 0) + 1;
      return { accepted: false, reason: 'non_finite_gazebo_pose' };
    }

    const threePos = rosPositionToThree(xRos, yRos, 0);
    const threeYaw = rosYawToThreeYaw(yawRos);
    const linX = Number.isFinite(Number(state.linear_x)) ? Number(state.linear_x) : 0;
    const angZ = Number.isFinite(Number(state.angular_z)) ? Number(state.angular_z) : 0;
    const velThree = rosBodyTwistToThreeWorldVel(linX, 0, angZ, threeYaw);

    const prevX = robot.x;
    const prevZ = robot.z;
    const stepDist = gs.framesReceived > 0 ? Math.hypot(threePos.x - prevX, threePos.z - prevZ) : 0;

    robot.x = threePos.x;
    robot.z = threePos.z;
    robot.yaw = threeYaw;
    robot.vx = velThree.vx;
    robot.vz = velThree.vz;
    robot.speed = Math.abs(linX);
    robot.angularVel = velThree.omega;
    if (stepDist > 0.0002 && stepDist < 3.0) {
      robot.distanceTraveled += stepDist;
      this.metrics.totalDistanceM += stepDist;
    }
    gs.framesReceived += 1;

    this.activeBackend = 'gazebo_harmonic';
    this.telemetrySource = gs.telemetrySource;
    robot.boundaryStatus = gs.physicalContacts > 0 ? 'fault' : 'clear';
    robot.missionLabel = gs.nav2Goal
      ? `Nav2 -> ${gs.nav2Goal} (Gazebo)`
      : 'Gazebo Harmonic + Nav2 (Authoritative)';
    robot.stateLabel = robot.externalControl.estopActive
      ? `E-STOP LATCHED (${robot.externalControl.estopReason || 'engaged'})`
      : (robot.speed > 0.04 || Math.abs(angZ) > 0.04 ? 'Gazebo Physics · Moving' : 'Gazebo Physics · Ready');

    return {
      accepted: true,
      reason: 'ok',
      poseUpdated: true,
      telemetryOverallState: overallState,
      xThree: robot.x,
      zThree: robot.z,
      yawThree: robot.yaw,
      framesReceived: gs.framesReceived,
    };
  }

  getRobotBridgeTelemetry(robotId = 'AMR-01', { includeScan = true, scanRays = 180 } = {}) {
    const robot = this.getRobotById(robotId);
    if (!robot) return null;
    const ec = robot.externalControl;
    const payload = {
      robot_id: robot.id,
      sim_time_sec: Number(this.simTime.toFixed(4)),
      robot: {
        id: robot.id,
        active: robot.active,
        x: robot.x,
        z: robot.z,
        yaw: robot.yaw,
        vx: robot.vx,
        vz: robot.vz,
        speed_mps: Number(robot.speed.toFixed(4)),
        angular_vel: Number((robot.angularVel || 0).toFixed(4)),
        battery_pct: Number(robot.battery.toFixed(1)),
        control_mode: robot.controlMode,
        session_id: ec.sessionId,
        command_epoch: ec.commandEpoch,
        rejoining_graph: robot.rejoiningGraph,
        state_label: robot.stateLabel,
        boundary_status: robot.boundaryStatus,
        faulted: robot.faulted,
        estop_active: ec.estopActive,
        estop_reason: ec.estopReason,
        external_cmd_timed_out: ec.cmdTimedOut,
        collision_blocked: ec.collisionBlocked,
        collision_obstacle_id: ec.collisionObstacleId,
      },
    };
    if (includeScan && robot.active) {
      payload.scan = this.computeRobotLaserScan(robotId, { numRays: scanRays });
    }
    return payload;
  }

  step(dt = FIXED_DT, nowMonoSec = null) {
    this._inStep = true;
    try {
      this._stepBody(dt, nowMonoSec);
    } finally {
      this._inStep = false;
    }
  }

  _stepBody(dt = FIXED_DT, nowMonoSec = null) {
    const monoNow = nowMonoSec !== null && Number.isFinite(Number(nowMonoSec))
      ? Number(nowMonoSec)
      : null;
    this.simTime += dt;
    this.tickCount += 1;

    // 0a. Release shared timestamped exogenous orders & check SLA expirations
    this._releaseDueOrders(this.simTime);

    // 0b. Fire deterministic exogenous failure events (strict: zero silent policy substitution)
    if (this.useScenarioSchedule) {
      for (const ev of this.scheduledEvents) {
        if (!ev.fired && this.simTime >= ev.time) {
          ev.fired = true;
          if (ev.type === 'block_aisle') {
            this.injectAisleBlockage(ev.durationSec, ev.corridorIdx, true);
          } else if (ev.type === 'robot_fault') {
            this.triggerRobotBreakdown(null, ev.repairSec, ev.robotIdx, true);
          }
        }
      }
    }

    // 0c. Auto-clear timed aisle blockages
    for (const blk of this.activeBlockages.values()) {
      if (blk.autoClearAt !== null && this.simTime >= blk.autoClearAt) {
        this.removeAisleBlockage(blk.key, true);
      }
    }

    // 0d. Interactive Auto-Fault Stress Mode (Live 3D mode only)
    if (!this.useScenarioSchedule && this.autoFaultMode) {
      this.autoFaultTimer -= dt;
      if (this.autoFaultTimer <= 0) {
        this.autoFaultTimer = 14.0;
        const activeFaulted = this.robots.filter((r) => r.active && r.faulted).length;
        if (this.rng() > 0.45 || activeFaulted >= 1) {
          this.injectAisleBlockage(22.0, null, false);
        } else {
          this.triggerRobotBreakdown(null, ROBOT_AUTO_REPAIR_SEC, null, false);
        }
      }
    }

    // ========================================================================
    // PHASE 0: IMMUTABLE SHARED STATE SNAPSHOT (Eliminates update-order bias)
    // ========================================================================
    // Canonical stable robot.id ordering eliminates ALL array-order bias even if
    // this.robots is externally reversed or permuted.
    const activeRobots = this._canonicalActiveRobots();
    const snapById = new Map();
    const snapList = [];
    for (const r of activeRobots) {
      const snap = {
        id: r.id,
        priority: r.priority,
        active: true,
        x: r.x,
        z: r.z,
        vx: r.vx,
        vz: r.vz,
        yaw: r.yaw,
        speed: r.speed,
        stage: r.stage,
        controlMode: r.controlMode,
        currentNode: r.currentNode,
        prevNode: r.prevNode,
        nextNode: r.nextNode,
        isYielding: r.isYielding,
        faulted: r.faulted,
        faultEdgeKey: r.faultEdgeKey,
        dwellTimer: r.dwellTimer,
        collisionPauseTimer: r.collisionPauseTimer,
        deadlockRecovering: r.deadlockRecovering,
        routeUnreachable: r.routeUnreachable,
      };
      snapById.set(r.id, snap);
      snapList.push(snap);
    }

    const policy = this.getEffectivePolicy();
    const dwellDuration = this.scenario.dwellSec;

    // ========================================================================
    // PHASE 1: COMPUTE PROPOSED MOVEMENTS FROM SHARED SNAPSHOT
    // ========================================================================
    const proposals = new Map();

    for (const r of activeRobots) {
      if (r.rerouteFlashTimer > 0) r.rerouteFlashTimer = Math.max(0, r.rerouteFlashTimer - dt);
      if (r.rerouteCooldown > 0) r.rerouteCooldown = Math.max(0, r.rerouteCooldown - dt);
      if (r.yieldCooldown > 0) r.yieldCooldown = Math.max(0, r.yieldCooldown - dt);

      const s = snapById.get(r.id);
      const prop = {
        robot: r,
        snap: s,
        x: s.x,
        z: s.z,
        yaw: s.yaw,
        speed: 0,
        stepDist: 0,
        dirX: 0,
        dirZ: 0,
        boundaryStatus: 'clear',
        blockerId: null,
        inStationQueue: false,
        stateBucket: 'idle',
        stateLabel: r.stateLabel,
        canMove: false,
        arrivedAtNext: false,
        isExternal: r.controlMode === 'external',
        isGazebo: r.controlMode === 'gazebo',
        collisionBlocked: false,
        collisionObstacleId: null,
        appliedLinearX: 0,
        appliedAngularZ: 0,
      };
      proposals.set(r.id, prop);

      // 1a. Hardware breakdown countdown
      if (r.faulted) {
        r.faultTimer -= dt;
        prop.boundaryStatus = 'fault';
        prop.stateBucket = 'fault';
        prop.stateLabel = `FAULT (${Math.max(0, Math.ceil(r.faultTimer))}s)`;
        if (r.faultTimer <= 0) {
          this.repairRobot(r, true);
        }
        continue;
      }

      // 1a-gz. Authoritative Gazebo Harmonic Physics Mode — ZERO JS motion integration.
      // Pose, orientation, and velocities are updated solely by applyAuthoritativeGazeboState().
      if (r.controlMode === 'gazebo') {
        prop.x = s.x;
        prop.z = s.z;
        prop.yaw = s.yaw;
        prop.speed = r.speed;
        prop.stepDist = 0;
        prop.canMove = false;
        prop.boundaryStatus = r.boundaryStatus;
        prop.stateBucket = r.speed > 0.04 || Math.abs(r.angularVel || 0) > 0.04 ? 'productive' : 'idle';
        prop.stateLabel = r.stateLabel;
        continue;
      }

      // 1a-ext. Mutually Exclusive External ROS 2 Control Mode
      // Completely bypasses internal waypoint graph, A* pathing, and mission transitions.
      if (r.controlMode === 'external') {
        const ec = r.externalControl;
        ec.collisionBlocked = false;
        ec.collisionObstacleId = null;

        if (!this.replayMode && !ec.replayMode) {
          const evalMono = monoNow !== null ? monoNow : getMonotonicNowSec();
          if (
            ec.lastHeartbeatMonoSec !== null &&
            evalMono - ec.lastHeartbeatMonoSec > ec.heartbeatTimeoutSec &&
            !ec.estopActive
          ) {
            this.triggerEmergencyStop(r.id, 'heartbeat_timeout', evalMono);
          }
        }

        if (ec.estopActive) {
          ec.appliedLinearX = 0;
          ec.appliedAngularZ = 0;
          prop.boundaryStatus = 'fault';
          prop.stateBucket = 'fault';
          prop.stateLabel = `E-STOP LATCHED (${ec.estopReason || 'engaged'})`;
          continue;
        }

        let timedOut = false;
        if (this.replayMode || ec.replayMode) {
          // Replay is strictly independent of real-time wall-clock watchdogs;
          // timeout state is reproduced exclusively from recorded tick-indexed watchdog events.
          timedOut = Boolean(ec.cmdTimedOut);
        } else {
          const prevTimedOut = Boolean(ec.cmdTimedOut);
          const evalMono = monoNow !== null ? monoNow : getMonotonicNowSec();
          timedOut =
            ec.lastCmdMonoSec === null || (evalMono - ec.lastCmdMonoSec) > ec.cmdTimeoutSec + 1e-9;
          if (timedOut !== prevTimedOut) {
            this._emitAudit('watchdog_cmd_timeout', {
              robot_id: r.id,
              cmd_timed_out: timedOut,
              reason: timedOut ? 'wall_clock_cmd_timeout' : 'cmd_active',
              session_id: ec.sessionId,
              command_epoch: ec.commandEpoch,
              in_step: true,
              step_tick: Math.max(0, this.tickCount - 1),
              replayable: true,
            });
          }
        }
        ec.cmdTimedOut = timedOut;
        const desLin = timedOut ? 0 : Math.max(-policy.maxSpeed, Math.min(policy.maxSpeed, ec.targetLinearX));
        const desAng = timedOut ? 0 : Math.max(-MAX_EXTERNAL_ANGULAR_VEL, Math.min(MAX_EXTERNAL_ANGULAR_VEL, ec.targetAngularZ));

        const curLin = ec.appliedLinearX;
        let nextLin;
        const deltaLin = desLin - curLin;
        const isBraking = Math.abs(desLin) < Math.abs(curLin) || (desLin * curLin < 0);
        const maxDelta = (isBraking ? policy.maxDecel : policy.maxAccel) * dt;
        if (Math.abs(deltaLin) <= maxDelta) nextLin = desLin;
        else nextLin = curLin + Math.sign(deltaLin) * maxDelta;

        const nextAng = desAng;
        const midYaw = wrapAngleDelta(s.yaw + 0.5 * nextAng * dt);
        const candX = s.x + nextLin * Math.sin(midYaw) * dt;
        const candZ = s.z + nextLin * Math.cos(midYaw) * dt;
        const candYaw = wrapAngleDelta(s.yaw + nextAng * dt);

        const barricades = this._getDynamicBarricadeBoxes();
        const staticHit = sweptObbStaticCollides(s, { x: candX, z: candZ, yaw: candYaw }, barricades, 0.02);

        if (!staticHit.collides) {
          prop.x = candX;
          prop.z = candZ;
          prop.yaw = candYaw;
          prop.speed = Math.abs(nextLin);
          prop.stepDist = Math.hypot(candX - s.x, candZ - s.z);
          prop.appliedLinearX = nextLin;
          prop.appliedAngularZ = nextAng;
          prop.canMove = true;
          prop.boundaryStatus = 'clear';
          prop.stateBucket = Math.abs(nextLin) > 0.02 || Math.abs(nextAng) > 0.02 ? 'productive' : 'idle';
          prop.stateLabel = timedOut
            ? 'ROS 2 · Cmd Timeout Hold'
            : (prop.speed > 0.02 || Math.abs(nextAng) > 0.02 ? 'ROS 2 External Active' : 'ROS 2 External · Ready');
        } else {
          const rotOnlyHit =
            Math.abs(nextAng) > 1e-4
              ? sweptObbStaticCollides(s, { x: s.x, z: s.z, yaw: candYaw }, barricades, 0.02)
              : { collides: true, obstacleId: staticHit.obstacleId };
          if (!rotOnlyHit.collides) {
            prop.x = s.x;
            prop.z = s.z;
            prop.yaw = candYaw;
            prop.speed = 0;
            prop.stepDist = 0;
            prop.appliedLinearX = 0;
            prop.appliedAngularZ = nextAng;
            prop.canMove = true;
            prop.collisionBlocked = true;
            prop.collisionObstacleId = staticHit.obstacleId;
            prop.boundaryStatus = 'stop';
            prop.stateBucket = 'congestion';
            prop.stateLabel = `ROS 2 · Blocked (${staticHit.obstacleId})`;
          } else {
            prop.x = s.x;
            prop.z = s.z;
            prop.yaw = s.yaw;
            prop.speed = 0;
            prop.stepDist = 0;
            prop.appliedLinearX = 0;
            prop.appliedAngularZ = 0;
            prop.canMove = false;
            prop.collisionBlocked = true;
            prop.collisionObstacleId = staticHit.obstacleId;
            prop.boundaryStatus = 'stop';
            prop.stateBucket = 'congestion';
            prop.stateLabel = `ROS 2 · Blocked (${staticHit.obstacleId})`;
          }
        }
        continue;
      }

      // 1a-estop. Persistent E-STOP halts INTERNAL autonomy too until explicitly cleared
      if (r.externalControl && r.externalControl.estopActive) {
        prop.boundaryStatus = 'fault';
        prop.stateBucket = 'fault';
        prop.stateLabel = `E-STOP LATCHED (${r.externalControl.estopReason || 'engaged'})`;
        continue;
      }

      // 1a-rejoin. Safe collision-free transition from external free-space back to waypoint graph
      if (r.rejoiningGraph && r.rejoinTargetNode && NODES[r.rejoinTargetNode]) {
        const target = NODES[r.rejoinTargetNode];
        const dx = target.x - s.x;
        const dz = target.z - s.z;
        const dist = Math.hypot(dx, dz);
        const barricades = this._getDynamicBarricadeBoxes();
        if (dist <= 0.12) {
          r.rejoiningGraph = false;
          const joinedId = r.rejoinTargetNode;
          r.rejoinTargetNode = null;
          r.currentNode = joinedId;
          r.prevNode = joinedId;
          prop.x = target.x;
          prop.z = target.z;
          prop.yaw = s.yaw;
          prop.stateBucket = 'productive';
          prop.stateLabel = 'Graph Rejoined';
          if (r.goalNode && r.stage !== 'idle' && r.stage !== 'charging') {
            const p = this.findPath(joinedId, r.goalNode);
            if (p !== null) {
              r.path = p.slice(1);
              r.nextNode = r.path[0] || null;
            } else {
              this._setRobotUnreachable(r, `post-rejoin path to ${r.goalNode} blocked`);
            }
          } else {
            this._assignNextMission(r, false);
          }
          continue;
        }
        const stepSpd = Math.min(policy.maxSpeed * 0.7, dist / dt);
        const stepLen = stepSpd * dt;
        const candYaw = Math.atan2(dx, dz);
        const candX = s.x + (dx / dist) * stepLen;
        const candZ = s.z + (dz / dist) * stepLen;
        const hit = sweptObbStaticCollides(s, { x: candX, z: candZ, yaw: candYaw }, barricades, 0.02);
        if (!hit.collides) {
          prop.x = candX;
          prop.z = candZ;
          prop.yaw = candYaw;
          prop.speed = stepSpd;
          prop.stepDist = stepLen;
          prop.dirX = dx / dist;
          prop.dirZ = dz / dist;
          prop.canMove = true;
          prop.boundaryStatus = 'clear';
          prop.stateBucket = 'productive';
          prop.stateLabel = `Rejoining Graph (${r.rejoinTargetNode})`;
        } else {
          prop.boundaryStatus = 'stop';
          prop.stateBucket = 'congestion';
          prop.stateLabel = `Rejoin Blocked (${hit.obstacleId})`;
        }
        continue;
      }

      // 1b. Overlap safety pause timer
      if (r.collisionPauseTimer > 0) {
        r.collisionPauseTimer = Math.max(0, r.collisionPauseTimer - dt);
        prop.boundaryStatus = 'stop';
        prop.stateBucket = 'congestion';
        prop.stateLabel = 'Overlap Hold';
        continue;
      }

      // 1c. Explicit route-unreachable holding / safe pull-out parking / periodic retry
      if (r.routeUnreachable) {
        r.unreachableTimer += dt;
        r.routeRetryTimer -= dt;
        prop.boundaryStatus = 'unreachable';
        prop.stateBucket = 'unreachable';
        prop.stateLabel = 'Route Blocked · Holding';

        // Fail order cleanly if robot remains unreachable past UNREACHABLE_ORDER_FAIL_SEC
        if (r.activeOrder && r.unreachableTimer >= UNREACHABLE_ORDER_FAIL_SEC) {
          r.activeOrder.status = 'failed_unreachable';
          r.activeOrder.failedAt = Number(this.simTime.toFixed(2));
          r.activeOrder.failureReason = 'route_unreachable_timeout';
          this.metrics.ordersFailedUnreachable += 1;
          this.metrics.ordersFailed += 1;
          this._log(`${r.activeOrder.orderId} failed (${r.id} unreachable >= ${UNREACHABLE_ORDER_FAIL_SEC}s)`, 'fault');
          r.activeOrder = null;
          r.carrying = false;
          r.routeUnreachable = false;
          r.unreachableTimer = 0;
          r.stage = 'idle';
          this._assignNextMission(r, false, snapList);
          continue;
        }

        // Periodic A* retry
        if (r.routeRetryTimer <= 0 && r.goalNode) {
          const retryPath = this.findPath(r.currentNode, r.goalNode, null, snapList);
          if (retryPath !== null) {
            r.routeUnreachable = false;
            r.unreachableTimer = 0;
            r.routeRetryTimer = 0;
            r.parkingTargetNode = null;
            r.path = retryPath.slice(1);
            r.prevNode = r.currentNode;
            r.nextNode = r.path[0] || null;
            prop.stateLabel = 'Route Restored';
            this._log(`${r.id} route restored to ${r.goalNode}`, 'recover');
            continue;
          }
          r.routeRetryTimer = UNREACHABLE_RETRY_INTERVAL_SEC;
        }

        // Safe pull-out parking movement back to clear anchor node if mid-edge
        if (r.parkingTargetNode && NODES[r.parkingTargetNode]) {
          const pk = NODES[r.parkingTargetNode];
          const dx = pk.x - s.x;
          const dz = pk.z - s.z;
          const d = Math.hypot(dx, dz);
          if (d < 0.24) {
            r.parkingTargetNode = null;
            r.nextNode = null;
          } else {
            const pSpeed = Math.min(policy.maxSpeed * 0.5, s.speed + policy.maxAccel * dt);
            const stepD = Math.min(d, pSpeed * dt);
            prop.dirX = dx / d;
            prop.dirZ = dz / d;
            prop.speed = pSpeed;
            prop.stepDist = stepD;
            prop.x = s.x + prop.dirX * stepD;
            prop.z = s.z + prop.dirZ * stepD;
            prop.canMove = true;
            prop.stateLabel = 'Parking Safely';
          }
        }
        continue;
      }

      // 1d. Station loading / charging dwell
      if (r.dwellTimer > 0) {
        r.dwellTimer = Math.max(0, r.dwellTimer - dt);
        prop.boundaryStatus = 'clear';
        if (r.stage === 'charging') {
          r.battery = Math.min(100, r.battery + dt * 15);
          prop.stateBucket = 'charging';
          prop.stateLabel = 'Charging';
        } else {
          prop.stateBucket = 'productive';
          prop.stateLabel = 'Loading / Transfer';
        }
        if (r.dwellTimer <= 0) {
          this._assignNextMission(r, false, snapList);
        }
        continue;
      }

      // 1e. Idle robot checking for newly released exogenous orders
      if (r.stage === 'idle') {
        if (this.pendingOrderQueue.length > 0 || r.battery < 26) {
          this._assignNextMission(r, false, snapList);
        }
        prop.stateBucket = 'idle';
        prop.stateLabel = 'Idle · Awaiting Order';
        continue;
      }

      if (!r.nextNode) {
        this._assignNextMission(r, false, snapList);
        prop.stateBucket = r.routeUnreachable ? 'unreachable' : (r.stage === 'idle' ? 'idle' : 'productive');
        continue;
      }

      const target = NODES[r.nextNode];
      const dx = target.x - s.x;
      const dz = target.z - s.z;
      const distToNext = Math.hypot(dx, dz);

      // Waypoint arrival check
      if (distToNext < 0.24) {
        prop.arrivedAtNext = true;
        prop.stateBucket = r.deadlockRecovering ? 'deadlock' : (r.stage === 'to_charge' ? 'charging' : 'productive');
        continue;
      }

      const dirX = dx / distToNext;
      const dirZ = dz / distToNext;
      prop.dirX = dirX;
      prop.dirZ = dirZ;

      // Proactive guard against active aisle barricades ahead
      if (r.rerouteCooldown <= 0) {
        for (const blk of this.activeBlockages.values()) {
          const bx = blk.x - s.x;
          const bz = blk.z - s.z;
          const bDist = Math.hypot(bx, bz);
          const bDot = (bx * dirX + bz * dirZ) / Math.max(bDist, 0.001);
          if (bDist < 2.35 && bDot > 0.25) {
            if (this._recalculateRobotRoute(r, blk.key, blk.x, blk.z, snapList)) {
              r.rerouteCooldown = 1.8;
            }
            break;
          }
        }
        if (r.routeUnreachable) {
          prop.boundaryStatus = 'unreachable';
          prop.stateBucket = 'unreachable';
          prop.stateLabel = 'Route Blocked · Holding';
          continue;
        }
      }

      // Evaluate pairwise yielding/stopping against SHARED SNAPSHOT ONLY
      let speedFactor = 1.0;
      let boundaryStatus = 'clear';
      let blockerId = null;
      let blockerIsStationQueue = false;

      for (const otherSnap of snapById.values()) {
        if (otherSnap.id === r.id) continue;
        const ox = otherSnap.x - s.x;
        const oz = otherSnap.z - s.z;
        const dist = Math.hypot(ox, oz);
        const curObbClearance = obbMinDistance(s.x, s.z, s.yaw, otherSnap.x, otherSnap.z, otherSnap.yaw);

        const inChargerBay = otherSnap.stage === 'charging' || s.stage === 'to_charge';
        const effYieldObb = otherSnap.faulted || otherSnap.routeUnreachable
          ? Math.max(policy.yieldObbClearanceM, 1.6)
          : inChargerBay
            ? Math.min(policy.yieldObbClearanceM, 0.65)
            : policy.yieldObbClearanceM;
        const effSafetyObb = otherSnap.faulted || otherSnap.routeUnreachable
          ? Math.max(policy.safetyObbClearanceM, 0.65)
          : inChargerBay
            ? Math.min(policy.safetyObbClearanceM, 0.2)
            : policy.safetyObbClearanceM;
        // Turn-safe stopping distance (> enclosingDiameter 1.496m) prevents two halted robots
        // from entering a rotational-lock zone where corners cannot pivot without colliding.
        const effTurnSafeDist = policy.enforcesPreOverlapStop
          ? (inChargerBay ? ENCLOSING_DIAMETER + 0.08 : policy.safetyRadius)
          : 0;

        if (curObbClearance < effYieldObb || (effTurnSafeDist > 0 && dist < effTurnSafeDist + 0.8)) {
          const dot = (ox * dirX + oz * dirZ) / Math.max(dist, 0.001);

          if (otherSnap.faulted && dot > 0.25 && r.rerouteCooldown <= 0) {
            if (
              this._recalculateRobotRoute(
                r,
                otherSnap.faultEdgeKey || edgeKey(r.prevNode, r.nextNode),
                otherSnap.x,
                otherSnap.z,
                snapList
              )
            ) {
              r.rerouteCooldown = 2.0;
            }
          }

          const shouldYield = otherSnap.faulted || otherSnap.routeUnreachable
            ? dot > 0.15
            : dot > policy.yieldDotThreshold ||
              (policy.sidePriorityYield &&
                !s.deadlockRecovering &&
                dot > 0.05 &&
                (curObbClearance < effSafetyObb || dist < effTurnSafeDist) &&
                s.priority > otherSnap.priority);

          if (shouldYield) {
            blockerId = otherSnap.id;
            blockerIsStationQueue = otherSnap.dwellTimer > 0 && STATION_NODES.has(otherSnap.currentNode);
            if (curObbClearance < effSafetyObb || (dot > 0.15 && dist < effTurnSafeDist)) {
              speedFactor = 0.0;
              boundaryStatus = 'stop';
            } else {
              speedFactor = Math.min(speedFactor, 0.25);
              if (boundaryStatus !== 'stop') boundaryStatus = 'yield';
            }
          }
        }
      }

      // Compute acceleration/deceleration-limited proposed speed
      const desiredSpeed = policy.maxSpeed * speedFactor;
      let nextSpeed;
      if (desiredSpeed >= s.speed) {
        nextSpeed = Math.min(desiredSpeed, s.speed + policy.maxAccel * dt);
      } else {
        // Immediate hard stop inside safety radius for safety-enforcing policies, ramped decel for slowdowns
        nextSpeed = boundaryStatus === 'stop' && policy.enforcesPreOverlapStop
          ? 0
          : Math.max(desiredSpeed, s.speed - policy.maxDecel * dt);
      }

      const stepDist = Math.min(distToNext, nextSpeed * dt);
      const desiredYaw = Math.atan2(dirX, dirZ);
      let yawDiff = desiredYaw - s.yaw;
      while (yawDiff > Math.PI) yawDiff -= Math.PI * 2;
      while (yawDiff < -Math.PI) yawDiff += Math.PI * 2;

      prop.speed = nextSpeed;
      prop.stepDist = stepDist;
      prop.x = s.x + dirX * stepDist;
      prop.z = s.z + dirZ * stepDist;
      // Only rotate chassis when actually advancing (prevents stationary corner-swing collisions)
      prop.yaw = stepDist > 1e-4 ? s.yaw + yawDiff * Math.min(1, dt * 8.5) : s.yaw;
      prop.boundaryStatus = boundaryStatus;
      prop.blockerId = blockerId;
      prop.inStationQueue = blockerIsStationQueue;
      prop.canMove = true;
    }

    // ========================================================================
    // PHASE 2: FIXED-POINT PAIRWISE OBB CONFLICT RESOLUTION & SWEPT OBB CCD
    // ========================================================================
    // 2.0 Fixed-point iterative resolver for safety-enforcing policies (Balanced & Strict)
    // Guarantees zero rectangular OBB overlaps across both translation AND rotation,
    // with canonical robot-ID pair order and multi-robot chain convergence.
    const hasExternalRobot = activeRobots.some((r) => r.controlMode === 'external' || r.rejoiningGraph);
    if (policy.enforcesPreOverlapStop || hasExternalRobot) {
      const minClearanceReq = policy.minObbClearanceM ?? 0.02;
      for (let pass = 0; pass < 6; pass++) {
        let anyReverted = false;
        for (let i = 0; i < activeRobots.length; i++) {
          for (let j = i + 1; j < activeRobots.length; j++) {
            const ra = activeRobots[i];
            const rb = activeRobots[j];
            const involvesExternal =
              ra.controlMode === 'external' || rb.controlMode === 'external' || ra.rejoiningGraph || rb.rejoiningGraph;
            if (!policy.enforcesPreOverlapStop && !involvesExternal) continue;
            const pa = proposals.get(ra.id);
            const pb = proposals.get(rb.id);
            const sa = pa.snap;
            const sb = pb.snap;

            const swept = sweptObbCheck(sa, pa, sb, pb);
            if (!swept.overlaps && swept.minClearance >= minClearanceReq) continue;

            // Do not freeze robots that started already overlapping from an external test placement
            if (swept.startClearance === 0) continue;

            // Allow non-overlapping separation moves that strictly increase OBB clearance
            if (!swept.overlaps && swept.endClearance > swept.startClearance + 1e-4) continue;

            const aMoved = pa.stepDist > 1e-6 || Math.abs(wrapAngleDelta(pa.yaw - sa.yaw)) > 1e-6;
            const bMoved = pb.stepDist > 1e-6 || Math.abs(wrapAngleDelta(pb.yaw - sb.yaw)) > 1e-6;
            if (!aMoved && !bMoved) continue;

            // If holding yaw lets a departing robot translate cleanly away without swinging corners,
            // prefer yaw-held translation over full stop.
            if (pa.stepDist > 1e-6 && Math.abs(wrapAngleDelta(pa.yaw - sa.yaw)) > 1e-6) {
              const holdA = sweptObbCheck(sa, { x: pa.x, z: pa.z, yaw: sa.yaw }, sb, pb);
              if (!holdA.overlaps && (holdA.minClearance >= minClearanceReq || holdA.endClearance > holdA.startClearance + 1e-4)) {
                pa.yaw = sa.yaw;
                continue;
              }
            }
            if (pb.stepDist > 1e-6 && Math.abs(wrapAngleDelta(pb.yaw - sb.yaw)) > 1e-6) {
              const holdB = sweptObbCheck(sa, pa, sb, { x: pb.x, z: pb.z, yaw: sb.yaw });
              if (!holdB.overlaps && (holdB.minClearance >= minClearanceReq || holdB.endClearance > holdB.startClearance + 1e-4)) {
                pb.yaw = sb.yaw;
                continue;
              }
            }

            const revertProp = (prop, blockerId) => {
              prop.x = prop.snap.x;
              prop.z = prop.snap.z;
              prop.yaw = prop.snap.yaw;
              prop.speed = 0;
              prop.stepDist = 0;
              prop.appliedLinearX = 0;
              prop.appliedAngularZ = 0;
              if (prop.isExternal) {
                prop.collisionBlocked = true;
                prop.collisionObstacleId = blockerId;
              }
              prop.boundaryStatus = 'stop';
              prop.blockerId = blockerId;
              anyReverted = true;
            };

            if (aMoved && bMoved) {
              const bYieldsFirst =
                rb.priority !== ra.priority ? rb.priority > ra.priority : rb.id > ra.id;
              if (bYieldsFirst) revertProp(pb, ra.id);
              else revertProp(pa, rb.id);
            } else if (aMoved) {
              revertProp(pa, rb.id);
            } else {
              revertProp(pb, ra.id);
            }

            const recheck = sweptObbCheck(sa, pa, sb, pb);
            if (recheck.overlaps || recheck.minClearance < minClearanceReq) {
              if (pa.stepDist > 1e-6 || Math.abs(wrapAngleDelta(pa.yaw - sa.yaw)) > 1e-6) {
                revertProp(pa, rb.id);
              }
              if (pb.stepDist > 1e-6 || Math.abs(wrapAngleDelta(pb.yaw - sb.yaw)) > 1e-6) {
                revertProp(pb, ra.id);
              }
            }
          }
        }
        if (!anyReverted) break;
      }
    }

    // 2.1 Policy-independent exact swept OBB telemetry classification (zero cooldown masking)
    for (let i = 0; i < activeRobots.length; i++) {
      for (let j = i + 1; j < activeRobots.length; j++) {
        const ra = activeRobots[i];
        const rb = activeRobots[j];
        const pa = proposals.get(ra.id);
        const pb = proposals.get(rb.id);
        const sa = pa.snap;
        const sb = pb.snap;

        const swept = sweptObbCheck(sa, pa, sb, pb);
        const startDist = Math.hypot(sb.x - sa.x, sb.z - sa.z);
        const endDist = Math.hypot(pb.x - pa.x, pb.z - pa.z);
        const closingRate = (startDist - endDist) / dt;
        const pKey = pairKeyOf(ra.id, rb.id);

        // 2a. Exact Rectangular OBB Physical Overlap Tracking (NO cooldown masking!)
        const isOverlappingNow = swept.overlaps || swept.endClearance === 0;
        if (isOverlappingNow) {
          if (!this.activeOverlapPairs.has(pKey)) {
            this.activeOverlapPairs.add(pKey);
            this.metrics.overlapEvents += 1;
            if (!ra.faulted && ra.stage !== 'charging') ra.collisionPauseTimer = Math.max(ra.collisionPauseTimer, 0.75);
            if (!rb.faulted && rb.stage !== 'charging') rb.collisionPauseTimer = Math.max(rb.collisionPauseTimer, 0.75);
            this._log(`OBB overlap: ${ra.id} & ${rb.id} (center ${endDist.toFixed(2)}m)`, 'fault');
          }
          // Every tick of continuing physical OBB overlap is measured transparently
          this.metrics.overlapDurationSec += dt;
          this.metrics.overlapPairTicks += 1;
        } else if (this.activeOverlapPairs.has(pKey) && swept.endClearance >= OVERLAP_OBB_EXIT_CLEARANCE_M) {
          this.activeOverlapPairs.delete(pKey);
        }

        // 2b. Safety Boundary Violations (non-overlap OBB clearance < 0.35m)
        const inSafetyZone = !isOverlappingNow && swept.minClearance < SAFETY_OBB_CLEARANCE_M;
        if (inSafetyZone) {
          if (!this.activeSafetyPairs.has(pKey)) {
            this.activeSafetyPairs.add(pKey);
            this.metrics.safetyBoundaryViolations += 1;
          }
        } else if (this.activeSafetyPairs.has(pKey) && swept.endClearance >= SAFETY_OBB_EXIT_CLEARANCE_M) {
          this.activeSafetyPairs.delete(pKey);
        }

        // 2c. Near Misses (closing approach inside 0.35m <= OBB clearance < 0.85m)
        const inNearMissZone =
          !isOverlappingNow &&
          !inSafetyZone &&
          swept.minClearance < NEAR_MISS_OBB_CLEARANCE_M &&
          closingRate > 0.15;
        if (inNearMissZone) {
          if (!this.activeNearMissPairs.has(pKey)) {
            this.activeNearMissPairs.add(pKey);
            this.metrics.nearMissEvents += 1;
          }
        } else if (this.activeNearMissPairs.has(pKey) && swept.endClearance >= NEAR_MISS_OBB_EXIT_CLEARANCE_M) {
          this.activeNearMissPairs.delete(pKey);
        }
      }
    }

    // ========================================================================
    // PHASE 3: ATOMIC COMMIT & MUTUALLY EXCLUSIVE STATE-TIME ACCOUNTING
    // ========================================================================
    for (const r of activeRobots) {
      const p = proposals.get(r.id);

      // Handle waypoint arrival transitions
      if (p.isGazebo) {
        // Gazebo Harmonic is the sole authoritative physics source; do not zero or overwrite velocities.
        this._chargeStateBucket(p.stateBucket, dt);
        continue;
      }

      if (p.arrivedAtNext) {
        r.prevNode = r.currentNode;
        r.currentNode = r.nextNode;
        r.path.shift();
        r.nextNode = r.path[0] || null;
        r.vx = 0;
        r.vz = 0;

        if (r.deadlockRecovering && r.currentNode === r.deadlockEscapeNode) {
          const dlTime = Math.max(FIXED_DT, this.simTime - r.deadlockStartTime);
          r.deadlockRecovering = false;
          r.deadlockEscapeNode = null;
          this.metrics.deadlocksResolved += 1;
          this._recordRecovery('deadlock', dlTime, r);
          this._log(`Deadlock cycle resolved · ${r.id} resumed (${dlTime.toFixed(1)}s)`, 'recover');

          const detour = this.findPath(r.currentNode, r.goalNode);
          if (detour === null) {
            this._setRobotUnreachable(r, `post-deadlock route to ${r.goalNode} blocked`);
          } else {
            r.path = detour.slice(1);
            r.nextNode = r.path[0] || null;
          }
        } else if (r.prolongedStandoffRecovering && r.currentNode === r.deadlockEscapeNode) {
          r.prolongedStandoffRecovering = false;
          r.deadlockEscapeNode = null;
          const detour = this.findPath(r.currentNode, r.goalNode);
          if (detour === null) {
            this._setRobotUnreachable(r, `post-standoff route to ${r.goalNode} blocked`);
          } else {
            r.path = detour.slice(1);
            r.nextNode = r.path[0] || null;
          }
        } else if (!r.nextNode) {
          r.dwellTimer = r.stage === 'to_charge' ? 0.1 : dwellDuration;
        }
        this._chargeStateBucket(p.stateBucket, dt);
        continue;
      }

      // Commit coordinates & kinematics
      if (p.canMove) {
        r.vx = (p.x - r.x) / dt;
        r.vz = (p.z - r.z) / dt;
        r.angularVel = wrapAngleDelta(p.yaw - r.yaw) / dt;
        r.x = p.x;
        r.z = p.z;
        r.yaw = p.yaw;
        r.speed = p.speed;
        r.distanceTraveled += p.stepDist;
        this.metrics.totalDistanceM += p.stepDist;
        r.battery = Math.max(
          12,
          r.battery - dt * (SHARED_HARDWARE.batteryDrainBase + p.speed * SHARED_HARDWARE.batteryDrainSpeedCoeff)
        );
      } else {
        r.speed = 0;
        r.vx = 0;
        r.vz = 0;
        r.angularVel = 0;
      }

      r.blockedBy = p.blockerId;
      r.boundaryStatus = p.boundaryStatus;

      if (p.isExternal) {
        r.externalControl.appliedLinearX = p.appliedLinearX;
        r.externalControl.appliedAngularZ = p.appliedAngularZ;
        r.externalControl.collisionBlocked = p.collisionBlocked;
        r.externalControl.collisionObstacleId = p.collisionObstacleId;
        r.isYielding = p.boundaryStatus !== 'clear';
        r.inStationQueue = false;
        r.stateLabel = p.collisionBlocked && p.collisionObstacleId
          ? `ROS 2 · Blocked (${p.collisionObstacleId})`
          : p.stateLabel;
        this._chargeStateBucket(p.stateBucket, dt);
        continue;
      }

      // Update yield / stuck / station-queue / reroute-recovery transitions
      if (p.canMove && !r.routeUnreachable) {
        if (p.boundaryStatus !== 'clear') {
          if (!r.isYielding && r.yieldCooldown <= 0) {
            this.metrics.yieldEvents += 1;
            r.yieldCooldown = 2.6;
          }
          if (p.inStationQueue) {
            if (!r.inStationQueue) this.metrics.stationQueueEvents += 1;
            r.inStationQueue = true;
            this.metrics.stationQueueWaitSec += dt;
          } else {
            r.inStationQueue = false;
          }
          r.isYielding = true;
          r.stuckTimer += dt;
        } else {
          r.isYielding = false;
          r.inStationQueue = false;
          r.stuckTimer = Math.max(0, r.stuckTimer - dt * 2);

          if (r.disruptionStartTime !== null && r.speed > policy.maxSpeed * 0.65 && !r.prolongedStandoffRecovering) {
            const recTime = Math.max(FIXED_DT, this.simTime - r.disruptionStartTime);
            this._recordRecovery('reroute', recTime, r);
            r.disruptionStartTime = null;
          }
        }

        // Determine SINGLE mutually exclusive state bucket for moving/waiting robot
        if (r.deadlockRecovering) {
          p.stateBucket = 'deadlock';
          r.stateLabel = 'Deadlock Recovery';
        } else if (p.boundaryStatus === 'stop') {
          p.stateBucket = 'congestion';
          r.stateLabel = p.inStationQueue ? 'Station Queue' : 'Safety Hold';
        } else if (p.boundaryStatus === 'yield') {
          p.stateBucket = 'congestion';
          r.stateLabel = p.inStationQueue ? 'Station Queue' : 'Yielding';
        } else if (r.stage === 'to_charge') {
          p.stateBucket = 'charging';
          r.stateLabel = 'Return to Charger';
        } else {
          p.stateBucket = 'productive';
          r.stateLabel = r.rerouteFlashTimer > 0
            ? 'Rerouted Detour'
            : (r.carrying ? 'Carrying Load' : 'En Route');
        }
      } else {
        r.isYielding = false;
        r.inStationQueue = false;
        r.stateLabel = p.stateLabel;
      }

      // Charge EXACTLY dt to ONE mutually exclusive state bucket
      this._chargeStateBucket(p.stateBucket, dt);
    }

    // 4. Periodic wait-for cycle & prolonged congestion detector (4 Hz)
    this.deadlockCheckAccum += dt;
    if (this.deadlockCheckAccum >= 0.25) {
      this.deadlockCheckAccum -= 0.25;
      this._detectAndResolveDeadlocks();
    }

    // 5. Smooth edge congestion tracking (for 3D graph visualization)
    const occ = this.getLiveEdgeOccupancy();
    for (const k of Object.keys(this.edgeCongestion)) {
      this.edgeCongestion[k] = this.edgeCongestion[k] * 0.88 + (occ[k] || 0) * 0.12;
    }

    // 6. Sample throughput timeline every 10 simulated seconds
    if (this.simTime + 1e-6 >= this.nextSampleSec) {
      const tSec = this.nextSampleSec;
      this.timeline.push({
        timeSec: tSec,
        tasksCompleted: this.metrics.tasksCompleted,
        throughputPerMin: (this.metrics.tasksCompleted / tSec) * 60,
        congestionWaitSec: this.metrics.congestionWaitSec,
      });
      this.nextSampleSec += 10;
    }
  }

  _chargeStateBucket(bucket, dt) {
    switch (bucket) {
      case 'productive':
        this.metrics.productiveSec += dt;
        break;
      case 'congestion':
        this.metrics.congestionWaitSec += dt;
        break;
      case 'deadlock':
        this.metrics.deadlockRecoverySec += dt;
        break;
      case 'unreachable':
        this.metrics.unreachableWaitSec += dt;
        break;
      case 'fault':
        this.metrics.faultDowntimeSec += dt;
        break;
      case 'charging':
        this.metrics.chargingSec += dt;
        break;
      default:
        this.metrics.idleSec += dt;
        break;
    }
  }

  // Finalized standardized metrics snapshot
  getMetricsSummary(durationOverride = null) {
    const dur = Math.max(FIXED_DT, durationOverride ?? this.simTime);
    const m = this.metrics;
    const meanOf = (arr) => (arr.length > 0 ? arr.reduce((a, b) => a + b, 0) / arr.length : 0);
    const maxOf = (arr) => (arr.length > 0 ? Math.max(...arr) : 0);
    const percentileOf = (arr, p) => {
      if (arr.length === 0) return 0;
      const sorted = [...arr].sort((a, b) => a - b);
      const idx = Math.min(sorted.length - 1, Math.max(0, Math.ceil((p / 100) * sorted.length) - 1));
      return sorted[idx];
    };

    const activeRobots = this._canonicalActiveRobots();
    const hardwareRepairsUnresolved = activeRobots.filter((r) => r.faulted).length;
    const deadlocksUnresolved = activeRobots.filter((r) => r.deadlockRecovering).length;
    const rerouteRecoveriesUnresolved = activeRobots.filter((r) => r.disruptionStartTime !== null).length;

    const ordersInProgress = activeRobots.filter((r) => r.activeOrder !== null).length;
    const ordersPending = this.pendingOrderQueue.length;
    const ordersOutstanding = ordersInProgress + ordersPending;
    const ordersOutstandingOverdue = activeRobots.filter(
      (r) => r.activeOrder !== null && dur > r.activeOrder.deadlineSec + 1e-9
    ).length;
    const resolvedOrders = m.ordersCompletedOnTime + m.ordersCompletedLate + m.ordersFailed;

    const totalRobotSec = this.fleetSize * dur;
    const stateTimeSumSec =
      m.productiveSec +
      m.congestionWaitSec +
      m.deadlockRecoverySec +
      m.unreachableWaitSec +
      m.faultDowntimeSec +
      m.chargingSec +
      m.idleSec;

    return {
      // Order lifecycle & SLA accounting
      // Conserved: ordersReleased === ordersCompletedOnTime + ordersCompletedLate + ordersFailed + ordersOutstanding
      ordersReleased: m.ordersReleased,
      ordersAssigned: m.ordersAssigned,
      tasksCompleted: m.tasksCompleted,
      ordersCompletedOnTime: m.ordersCompletedOnTime,
      ordersCompletedLate: m.ordersCompletedLate,
      ordersFailedDeadline: m.ordersFailedDeadline,
      ordersFailedUnreachable: m.ordersFailedUnreachable,
      ordersInProgress,
      ordersPending,
      ordersOutstanding,
      ordersOutstandingOverdue,
      ordersFailed: m.ordersFailed,
      throughputPerMin: Number(((m.tasksCompleted / dur) * 60).toFixed(4)),
      taskCompletionRatePct: Number(
        (m.ordersReleased > 0 ? (m.tasksCompleted / m.ordersReleased) * 100 : 0).toFixed(2)
      ),
      onTimeCompletionRatePct: Number(
        (m.ordersReleased > 0 ? (m.ordersCompletedOnTime / m.ordersReleased) * 100 : 0).toFixed(2)
      ),
      slaAdherencePct: Number(
        (resolvedOrders > 0 ? (m.ordersCompletedOnTime / resolvedOrders) * 100 : 0).toFixed(2)
      ),
      orderLeadTimeMeanSec: Number(meanOf(m.orderLeadTimeSamples).toFixed(2)),
      orderLeadTimeP95Sec: Number(percentileOf(m.orderLeadTimeSamples, 95).toFixed(2)),
      orderLatenessMeanSec: Number(meanOf(m.lateOrderLatenessSamples).toFixed(2)),
      orderLatenessMaxSec: Number(maxOf(m.lateOrderLatenessSamples).toFixed(2)),

      // Distance
      totalDistanceM: Number(m.totalDistanceM.toFixed(2)),
      avgDistanceM: Number((m.totalDistanceM / this.fleetSize).toFixed(2)),

      // Mutually exclusive state-time breakdown
      robotUtilisationPct: Number(((m.productiveSec / totalRobotSec) * 100).toFixed(2)),
      productiveSec: Number(m.productiveSec.toFixed(2)),
      congestionWaitSec: Number(m.congestionWaitSec.toFixed(2)),
      deadlockRecoverySec: Number(m.deadlockRecoverySec.toFixed(2)),
      unreachableWaitSec: Number(m.unreachableWaitSec.toFixed(2)),
      faultDowntimeSec: Number(m.faultDowntimeSec.toFixed(2)),
      chargingSec: Number(m.chargingSec.toFixed(2)),
      idleSec: Number(m.idleSec.toFixed(2)),
      stateTimeSumSec: Number(stateTimeSumSec.toFixed(2)),
      stationQueueWaitSec: Number(m.stationQueueWaitSec.toFixed(2)),
      stationQueueEvents: m.stationQueueEvents,

      // Safety & interaction (non-masked)
      yieldEvents: m.yieldEvents,
      overlapEvents: m.overlapEvents,
      collisionEvents: m.overlapEvents, // Alias for backward readability
      overlapDurationSec: Number(m.overlapDurationSec.toFixed(2)),
      overlapPairTicks: m.overlapPairTicks,
      safetyBoundaryViolations: m.safetyBoundaryViolations,
      nearMissEvents: m.nearMissEvents,

      // Routing, deadlocks & reachability
      rerouteEvents: m.rerouteEvents,
      deadlocksDetected: m.deadlocksDetected,
      deadlocksResolved: m.deadlocksResolved,
      prolongedCongestionEvents: m.prolongedCongestionEvents,
      unreachableEvents: m.unreachableEvents,

      // Split recovery metrics + unresolved/aborted
      hardwareRepairsCompleted: m.hardwareRepairSamples.length,
      hardwareRepairMeanSec: Number(meanOf(m.hardwareRepairSamples).toFixed(3)),
      hardwareRepairsUnresolved,
      deadlockRecoveryMeanSec: Number(meanOf(m.deadlockRecoverySamples).toFixed(3)),
      deadlocksUnresolved,
      deadlocksAborted: m.deadlocksAborted,
      rerouteRecoveriesCompleted: m.rerouteRecoverySamples.length,
      rerouteRecoveryMeanSec: Number(meanOf(m.rerouteRecoverySamples).toFixed(3)),
      rerouteRecoveriesUnresolved,
      rerouteRecoveriesAborted: m.rerouteRecoveriesAborted,
      unresolvedRecoveriesTotal: hardwareRepairsUnresolved + deadlocksUnresolved + rerouteRecoveriesUnresolved,
      abortedRecoveriesTotal: m.deadlocksAborted + m.rerouteRecoveriesAborted,

      // Exogenous failure schedule integrity
      scheduleDivergenceCount: this.failureScheduleAudit.skippedOrDiverged.length,
    };
  }
}

// ============================================================================
// HEADLESS BENCHMARK EXECUTION & STATISTICAL AGGREGATION
// ============================================================================
export function runSingleTrialHeadless({
  fleetSize,
  policyKey,
  benchmarkProfile = 'fair',
  scenarioKey,
  durationSec,
  baseSeed,
  trialNumber,
}) {
  validateSimulationConfig({ fleetSize, policyKey, benchmarkProfile, scenarioKey, durationSec });
  const safeBaseSeed = parseSeed(baseSeed, 42);
  const trialSeed = deriveTrialSeed(safeBaseSeed, trialNumber);
  const engine = new WarehouseSimEngine({
    fleetSize,
    policyKey,
    benchmarkProfile,
    scenarioKey,
    seed: trialSeed,
    durationSec,
    useScenarioSchedule: true,
  });

  const totalSteps = Math.round(durationSec / FIXED_DT);
  for (let i = 0; i < totalSteps; i++) {
    engine.step(FIXED_DT);
  }

  return {
    policyKey,
    policyLabel: POLICIES[policyKey].label,
    benchmarkProfile,
    effectiveMaxSpeedMps: engine.getEffectivePolicy().maxSpeed,
    trialNumber,
    baseSeed: safeBaseSeed,
    trialSeed,
    fleetSize,
    scenarioKey,
    durationSec,
    timestepSec: FIXED_DT,
    metrics: engine.getMetricsSummary(durationSec),
    failureScheduleAudit: engine.failureScheduleAudit,
    timeline: engine.timeline,
  };
}

export function computeMetricStats(values) {
  const n = values.length;
  if (n === 0) return { mean: 0, stdDev: 0, min: 0, max: 0 };
  const mean = values.reduce((a, b) => a + b, 0) / n;
  const variance = n > 1 ? values.reduce((acc, v) => acc + (v - mean) ** 2, 0) / (n - 1) : 0;
  return {
    mean,
    stdDev: Math.sqrt(variance),
    min: Math.min(...values),
    max: Math.max(...values),
  };
}

export function aggregatePolicyTrials(policyKey, trialRecords, benchmarkProfile = 'fair') {
  const summary = {};
  for (const def of METRIC_DEFINITIONS) {
    const vals = trialRecords.map((t) => t.metrics[def.key]);
    summary[def.key] = computeMetricStats(vals);
  }

  const timelineLen = trialRecords[0]?.timeline?.length || 0;
  const avgTimeline = [];
  for (let i = 0; i < timelineLen; i++) {
    const timeSec = trialRecords[0].timeline[i].timeSec;
    const tpMean =
      trialRecords.reduce((acc, t) => acc + (t.timeline[i]?.throughputPerMin || 0), 0) /
      trialRecords.length;
    const tasksMean =
      trialRecords.reduce((acc, t) => acc + (t.timeline[i]?.tasksCompleted || 0), 0) /
      trialRecords.length;
    const waitMean =
      trialRecords.reduce((acc, t) => acc + (t.timeline[i]?.congestionWaitSec || 0), 0) /
      trialRecords.length;
    avgTimeline.push({ timeSec, throughputPerMin: tpMean, tasksCompleted: tasksMean, congestionWaitSec: waitMean });
  }

  return {
    policyKey,
    policyLabel: POLICIES[policyKey].label,
    color: POLICIES[policyKey].color,
    benchmarkProfile,
    effectiveMaxSpeedMps: getEffectivePolicy(policyKey, benchmarkProfile).maxSpeed,
    trialCount: trialRecords.length,
    summary,
    avgTimeline,
    trials: trialRecords,
  };
}

export async function runBenchmarkSuite(config, onProgress = null) {
  const validated = validateSimulationConfig(
    {
      fleetSize: config.fleetSize !== undefined ? config.fleetSize : 5,
      durationSec: config.durationSec !== undefined ? config.durationSec : 120,
      trials: config.trials !== undefined ? config.trials : 1,
      scenarioKey: config.scenarioKey !== undefined ? config.scenarioKey : 'normal',
      benchmarkProfile: config.benchmarkProfile !== undefined ? config.benchmarkProfile : 'fair',
      policyMode: config.policyMode !== undefined ? config.policyMode : 'compare_all',
    },
    { allowCompareAll: true }
  );
  const fleetSize = validated.fleetSize;
  const durationSec = validated.durationSec;
  const trials = validated.trials;
  const baseSeed = parseSeed(config.seed, 42);
  const scenarioKey = validated.scenarioKey;
  const benchmarkProfile = validated.benchmarkProfile;
  const policies =
    validated.policyMode === 'compare_all'
      ? [...POLICY_ORDER]
      : [validated.policyMode];

  const experimentId = `SIM-${scenarioKey.toUpperCase()}-${benchmarkProfile.toUpperCase()}-F${fleetSize}-S${baseSeed}-${Date.now().toString(36).toUpperCase()}`;
  const startedAt = new Date().toISOString();
  const totalRuns = policies.length * trials;
  let completedRuns = 0;

  const byPolicy = {};
  const allTrials = [];

  for (const policyKey of policies) {
    const policyTrials = [];
    for (let trialNumber = 1; trialNumber <= trials; trialNumber++) {
      if (onProgress) {
        onProgress({
          completedRuns,
          totalRuns,
          policyLabel: POLICIES[policyKey].label,
          trialNumber,
          trials,
        });
      }
      await new Promise((resolve) => setTimeout(resolve, 0));

      const result = runSingleTrialHeadless({
        fleetSize,
        policyKey,
        benchmarkProfile,
        scenarioKey,
        durationSec,
        baseSeed,
        trialNumber,
      });
      policyTrials.push(result);
      allTrials.push(result);
      completedRuns += 1;
    }
    byPolicy[policyKey] = aggregatePolicyTrials(policyKey, policyTrials, benchmarkProfile);
  }

  if (onProgress) {
    onProgress({
      completedRuns: totalRuns,
      totalRuns,
      policyLabel: 'Complete',
      trialNumber: trials,
      trials,
    });
  }

  return {
    experimentId,
    simulationVersion: SIM_VERSION,
    timestamp: startedAt,
    config: {
      fleetSize,
      policyMode: config.policyMode,
      policiesTested: policies,
      benchmarkProfile,
      benchmarkProfileLabel: BENCHMARK_PROFILES[benchmarkProfile].label,
      scenarioKey,
      scenarioLabel: SCENARIOS[scenarioKey].label,
      durationSec,
      timestepSec: FIXED_DT,
      baseSeed,
      trials,
    },
    byPolicy,
    allTrials,
  };
}
