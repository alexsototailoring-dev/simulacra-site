/**
 * Simulacra Warehouse Twin v0.8 — Scalable Warehouse Templates & Exact-Clearance Compiler
 *
 * Pure ES module (zero DOM, zero Three.js dependencies).
 * Fully compatible with `simulacra.warehouse.v1` JSON configurations from v0.7,
 * extended with explicit station service bay capacities (`slots`, `serviceTimeSec`),
 * exact physical OBB clearance (no silent clearance down-scaling), and deterministic
 * geometric spawn feasibility auditing for fleets of 1 to 250 AMRs.
 */

export const WAREHOUSE_SCHEMA_VERSION = 'simulacra.warehouse.v1';
export const V08_ENGINE_VERSION = '0.8.0';

export const TARGET_FLEET_SIZES = Object.freeze([
  1, 5, 10, 15, 25, 35, 50, 75, 100, 150, 200, 250,
]);

export const SOLID_ELEMENT_TYPES = new Set(['rack', 'wall', 'column', 'obstacle']);
export const STATION_ELEMENT_TYPES = new Set(['inbound', 'outbound', 'packing', 'charging']);

export const DEFAULT_AMR_PROFILE = Object.freeze({
  profileId: 'generic_standard_amr',
  profileLabel: 'Generic Standard Warehouse AMR (Estimated)',
  profileClassification: 'generic_estimated_profile',
  profileDisclaimer:
    'Generic estimated engineering profile (0.92 x 1.18 m, 2.85 m/s max) — not a validated commercial manufacturer model.',
  chassis: { widthM: 0.92, lengthM: 1.18, heightM: 0.50 },
  dynamics: { maxVelocityMs: 2.85, maxAccelMs2: 2.40, maxDecelMs2: 3.60 },
  payloadCapacityKg: 300,
  battery: {
    capacityWh: 1200,
    drainBaseW: 90,
    drainMoveCoeff: 0.16,
    chargeRateW: 480,
    lowBatteryPct: 24,
    targetChargePct: 88,
  },
  safetyClearanceM: 0.35,
});

export function deepClone(obj) {
  return JSON.parse(JSON.stringify(obj));
}

export function getElementAabb(el) {
  const rad = ((Number(el.rotationDeg) || 0) * Math.PI) / 180;
  const c = Math.abs(Math.cos(rad));
  const s = Math.abs(Math.sin(rad));
  const w = Number(el.width) || 0;
  const d = Number(el.depth) || 0;
  const effW = w * c + d * s;
  const effD = w * s + d * c;
  const cx = Number(el.x) || 0;
  const cz = Number(el.z) || 0;
  return {
    cx,
    cz,
    width: effW,
    depth: effD,
    minX: cx - effW / 2,
    maxX: cx + effW / 2,
    minZ: cz - effD / 2,
    maxZ: cz + effD / 2,
  };
}

function pointInAabb(x, z, box, margin = 0) {
  return (
    x >= box.minX - margin &&
    x <= box.maxX + margin &&
    z >= box.minZ - margin &&
    z <= box.maxZ + margin
  );
}

function segmentIntersectsAabb(x0, z0, x1, z1, box, margin = 0) {
  const minX = box.minX - margin;
  const maxX = box.maxX + margin;
  const minZ = box.minZ - margin;
  const maxZ = box.maxZ + margin;
  let t0 = 0;
  let t1 = 1;
  const dx = x1 - x0;
  const dz = z1 - z0;
  const checks = [
    [-dx, x0 - minX],
    [dx, maxX - x0],
    [-dz, z0 - minZ],
    [dz, maxZ - z0],
  ];
  for (let i = 0; i < 4; i++) {
    const p = checks[i][0];
    const q = checks[i][1];
    if (Math.abs(p) < 1e-10) {
      if (q < 0) return false;
    } else {
      const r = q / p;
      if (p < 0) {
        if (r > t1) return false;
        if (r > t0) t0 = r;
      } else {
        if (r < t0) return false;
        if (r < t1) t1 = r;
      }
    }
  }
  return t0 <= t1;
}

/**
 * 1. Small Distribution Warehouse (v0.7 compatible, 32 x 22 m, 704 m^2)
 */
export function createSmallDistributionWarehouse(fleetCount = 10) {
  return {
    schemaVersion: WAREHOUSE_SCHEMA_VERSION,
    metadata: {
      projectId: 'small_distribution_v07',
      shortLabel: 'Small Distribution (32 × 22 m)',
      name: 'Small Distribution Warehouse (Fictional v0.7 Template)',
      sizeClass: 'small',
      floorAreaM2: 704,
      isFictionalTemplate: true,
      disclaimer:
        'Fictional ~704 m² regional SME distribution unit (v0.7 compatible). Simulated estimates only — not an existing customer facility.',
      defaultFixedRatePerHr: 210,
      defaultPeakBaseRatePerHr: 190,
      defaultPeakMultiplier: 2.2,
      recommendedGridPitchM: 1.75,
    },
    dimensions: {
      lengthM: 32,
      widthM: 22,
      wallHeightM: 5.0,
      defaultAisleWidthM: 3.6,
      gridSnapM: 0.5,
    },
    stationDefaults: {
      inbound: { slots: 1, serviceTimeSec: 12.0 },
      packing: { slots: 1, serviceTimeSec: 16.0 },
      outbound: { slots: 1, serviceTimeSec: 11.0 },
      charging: { slots: 1, serviceTimeSec: 0 },
    },
    layout: {
      elements: [
        { id: 'rack_01', type: 'rack', label: 'Aisle Rack A', x: -4.5, z: -4, width: 1.8, depth: 6, rotationDeg: 0, levels: 3 },
        { id: 'rack_02', type: 'rack', label: 'Aisle Rack B', x: 1, z: -4, width: 1.8, depth: 6, rotationDeg: 0, levels: 3 },
        { id: 'rack_03', type: 'rack', label: 'Aisle Rack C', x: 6.5, z: -4, width: 1.8, depth: 6, rotationDeg: 0, levels: 3 },
        { id: 'rack_04', type: 'rack', label: 'Bulk Rack D', x: 1, z: 3.5, width: 8, depth: 1.8, rotationDeg: 0, levels: 2 },
        { id: 'col_01', type: 'column', label: 'Column NW', x: -8.5, z: -8, width: 0.6, depth: 0.6, rotationDeg: 0 },
        { id: 'col_02', type: 'column', label: 'Column NE', x: 10.5, z: -8, width: 0.6, depth: 0.6, rotationDeg: 0 },
        { id: 'obs_01', type: 'obstacle', label: 'Pallet Wrapper', x: -8.5, z: 4, width: 1.8, depth: 1.8, rotationDeg: 0 },
        { id: 'rest_01', type: 'restricted', label: 'Pedestrian Walkway (No AMR)', x: 1, z: -9.8, width: 12, depth: 1.6, rotationDeg: 0 },
        { id: 'lane_01', type: 'one_way_lane', label: 'Northbound Trunk', x: -1.75, z: -4, width: 2.6, depth: 6.2, rotationDeg: 0, direction: 'north' },
        { id: 'lane_02', type: 'one_way_lane', label: 'Southbound Trunk', x: 3.75, z: -4, width: 2.6, depth: 6.2, rotationDeg: 0, direction: 'south' },
        { id: 'IN_1', type: 'inbound', label: 'Goods-In Bay 1', x: -14, z: -4.5, width: 2.6, depth: 3, rotationDeg: 0, slots: 1, serviceTimeSec: 12 },
        { id: 'IN_2', type: 'inbound', label: 'Goods-In Bay 2', x: -14, z: 1.5, width: 2.6, depth: 3, rotationDeg: 0, slots: 1, serviceTimeSec: 12 },
        { id: 'OUT_1', type: 'outbound', label: 'Dispatch Bay 1', x: 14, z: -4.5, width: 2.6, depth: 3, rotationDeg: 0, slots: 1, serviceTimeSec: 11 },
        { id: 'OUT_2', type: 'outbound', label: 'Dispatch Bay 2', x: 14, z: 1.5, width: 2.6, depth: 3, rotationDeg: 0, slots: 1, serviceTimeSec: 11 },
        { id: 'PK_1', type: 'packing', label: 'Pack Bench 1', x: -2, z: 9, width: 3.2, depth: 2.2, rotationDeg: 0, slots: 1, serviceTimeSec: 16 },
        { id: 'PK_2', type: 'packing', label: 'Pack Bench 2', x: 5, z: 9, width: 3.2, depth: 2.2, rotationDeg: 0, slots: 1, serviceTimeSec: 16 },
        { id: 'CH_1', type: 'charging', label: 'Charger 1', x: -13.5, z: 9.2, width: 1.6, depth: 1.4, rotationDeg: 0, slots: 1 },
        { id: 'CH_2', type: 'charging', label: 'Charger 2', x: -10.5, z: 9.2, width: 1.6, depth: 1.4, rotationDeg: 0, slots: 1 },
        { id: 'CH_3', type: 'charging', label: 'Charger 3', x: -7.5, z: 9.2, width: 1.6, depth: 1.4, rotationDeg: 0, slots: 1 },
      ],
    },
    fleet: { ...deepClone(DEFAULT_AMR_PROFILE), robotCount: fleetCount },
  };
}

/**
 * 2. Medium Scottish Central Belt Distribution Centre (v0.7 Medium Multi-Zone compatible, 56 x 38 m, 2,128 m^2)
 */
export function createMediumScottishDCWarehouse(fleetCount = 25) {
  return {
    schemaVersion: WAREHOUSE_SCHEMA_VERSION,
    metadata: {
      projectId: 'medium_scottish_dc_v08',
      shortLabel: 'Medium Scottish DC (56 × 38 m)',
      name: 'Scottish Central Belt Distribution Centre (Fictional Study — v0.7 Medium Layout)',
      sizeClass: 'medium',
      floorAreaM2: 2128,
      isFictionalTemplate: true,
      disclaimer:
        'Fictional ~2,128 m² Scottish Central Belt multi-zone distribution centre (built on v0.7 Medium Multi-Zone geometry). Simulated results only — not an existing customer site.',
      defaultFixedRatePerHr: 420,
      defaultPeakBaseRatePerHr: 380,
      defaultPeakMultiplier: 2.2,
      recommendedGridPitchM: 2.0,
    },
    dimensions: {
      lengthM: 56,
      widthM: 38,
      wallHeightM: 6.2,
      defaultAisleWidthM: 4.0,
      gridSnapM: 0.5,
    },
    stationDefaults: {
      inbound: { slots: 2, serviceTimeSec: 14.0 },
      packing: { slots: 2, serviceTimeSec: 18.0 },
      outbound: { slots: 2, serviceTimeSec: 12.0 },
      charging: { slots: 2, serviceTimeSec: 0 },
    },
    layout: {
      elements: [
        { id: 'rack_a1', type: 'rack', label: 'Fast-Pick A1', x: -14, z: -9, width: 2, depth: 8, rotationDeg: 0, levels: 3 },
        { id: 'rack_a2', type: 'rack', label: 'Fast-Pick A2', x: -8, z: -9, width: 2, depth: 8, rotationDeg: 0, levels: 3 },
        { id: 'rack_b1', type: 'rack', label: 'Reserve B1', x: 2, z: -9, width: 2, depth: 8, rotationDeg: 0, levels: 4 },
        { id: 'rack_b2', type: 'rack', label: 'Reserve B2', x: 8, z: -9, width: 2, depth: 8, rotationDeg: 0, levels: 4 },
        { id: 'rack_b3', type: 'rack', label: 'Reserve B3', x: 14, z: -9, width: 2, depth: 8, rotationDeg: 0, levels: 4 },
        { id: 'rack_c1', type: 'rack', label: 'Staging C1', x: -11, z: 4, width: 2, depth: 6, rotationDeg: 0, levels: 2 },
        { id: 'rack_c2', type: 'rack', label: 'Staging C2', x: 5, z: 4, width: 2, depth: 6, rotationDeg: 0, levels: 2 },
        { id: 'rack_c3', type: 'rack', label: 'Staging C3', x: 11, z: 4, width: 2, depth: 6, rotationDeg: 0, levels: 2 },
        { id: 'wall_01', type: 'wall', label: 'Zone Divider Wall', x: -3, z: -9, width: 0.6, depth: 7, rotationDeg: 0 },
        { id: 'col_01', type: 'column', label: 'Column C-W', x: -18.5, z: -1.5, width: 0.7, depth: 0.7, rotationDeg: 0 },
        { id: 'col_02', type: 'column', label: 'Column C-M', x: -3, z: 4, width: 0.7, depth: 0.7, rotationDeg: 0 },
        { id: 'col_03', type: 'column', label: 'Column C-E', x: 18.5, z: -1.5, width: 0.7, depth: 0.7, rotationDeg: 0 },
        { id: 'obs_01', type: 'obstacle', label: 'Weigh Scale', x: -18.5, z: 6, width: 2, depth: 2, rotationDeg: 0 },
        { id: 'rest_01', type: 'restricted', label: 'QA Lab (Restricted)', x: -3, z: -16.8, width: 7, depth: 2.2, rotationDeg: 0 },
        { id: 'rest_02', type: 'restricted', label: 'Forklift Bay (No AMR)', x: 18.5, z: 6.5, width: 3, depth: 4, rotationDeg: 0 },
        { id: 'lane_01', type: 'one_way_lane', label: 'Eastbound Spine', x: 0, z: -1.5, width: 24, depth: 2.6, rotationDeg: 0, direction: 'east' },
        { id: 'lane_02', type: 'one_way_lane', label: 'Westbound Return', x: 0, z: 10.5, width: 24, depth: 2.6, rotationDeg: 0, direction: 'west' },
        { id: 'IN_1', type: 'inbound', label: 'Inbound Dock 1', x: -25.5, z: -10.5, width: 3, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 14 },
        { id: 'IN_2', type: 'inbound', label: 'Inbound Dock 2', x: -25.5, z: -3.5, width: 3, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 14 },
        { id: 'IN_3', type: 'inbound', label: 'Inbound Dock 3', x: -25.5, z: 3.5, width: 3, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 14 },
        { id: 'OUT_1', type: 'outbound', label: 'Outbound Dock 1', x: 25.5, z: -10.5, width: 3, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 12 },
        { id: 'OUT_2', type: 'outbound', label: 'Outbound Dock 2', x: 25.5, z: -3.5, width: 3, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 12 },
        { id: 'OUT_3', type: 'outbound', label: 'Outbound Dock 3', x: 25.5, z: 3.5, width: 3, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 12 },
        { id: 'PK_1', type: 'packing', label: 'Packing Line 1', x: -10, z: 16.2, width: 3.8, depth: 2.6, rotationDeg: 0, slots: 2, serviceTimeSec: 18 },
        { id: 'PK_2', type: 'packing', label: 'Packing Line 2', x: -3, z: 16.2, width: 3.8, depth: 2.6, rotationDeg: 0, slots: 2, serviceTimeSec: 18 },
        { id: 'PK_3', type: 'packing', label: 'Packing Line 3', x: 4, z: 16.2, width: 3.8, depth: 2.6, rotationDeg: 0, slots: 2, serviceTimeSec: 18 },
        { id: 'PK_4', type: 'packing', label: 'QC & Pack Line 4', x: 11, z: 16.2, width: 3.8, depth: 2.6, rotationDeg: 0, slots: 2, serviceTimeSec: 18 },
        { id: 'CH_1', type: 'charging', label: 'Charger Bank 1', x: -25, z: 16.5, width: 1.8, depth: 1.6, rotationDeg: 0, slots: 2 },
        { id: 'CH_2', type: 'charging', label: 'Charger Bank 2', x: -22.2, z: 16.5, width: 1.8, depth: 1.6, rotationDeg: 0, slots: 2 },
        { id: 'CH_3', type: 'charging', label: 'Charger Bank 3', x: -19.4, z: 16.5, width: 1.8, depth: 1.6, rotationDeg: 0, slots: 2 },
        { id: 'CH_4', type: 'charging', label: 'Charger Bank 4', x: -16.6, z: 16.5, width: 1.8, depth: 1.6, rotationDeg: 0, slots: 2 },
        { id: 'CH_5', type: 'charging', label: 'Charger Bank 5', x: -13.8, z: 16.5, width: 1.8, depth: 1.6, rotationDeg: 0, slots: 2 },
      ],
    },
    fleet: { ...deepClone(DEFAULT_AMR_PROFILE), robotCount: fleetCount },
  };
}

/**
 * 3. Large Regional Fulfilment Hub (New v0.8 Fictional Layout, 110 x 72 m, 7,920 m^2)
 * Geometrically engineered to accommodate up to 250 standard AMRs with full physical OBB clearance.
 */
export function createLargeRegionalHubWarehouse(fleetCount = 100) {
  const elements = [];

  // 4 rack quadrants: 2 rows (north z=-18, south z=+10) x 6 columns across x=-34..+34
  const rackXs = [-34, -22, -10, 10, 22, 34];
  const rackZs = [-18, 8];
  let rIdx = 1;
  for (const rz of rackZs) {
    for (const rx of rackXs) {
      elements.push({
        id: `rack_${String(rIdx++).padStart(2, '0')}`,
        type: 'rack',
        label: `High-Bay ${rz < 0 ? 'N' : 'S'}-${rIdx - 1}`,
        x: rx,
        z: rz,
        width: 2.6,
        depth: 14,
        rotationDeg: 0,
        levels: 5,
      });
    }
  }

  // Structural columns & central restricted control island
  for (const cx of [-42, 0, 42]) {
    for (const cz of [-28, -5, 21]) {
      if (cx === 0 && cz === -5) continue;
      elements.push({
        id: `col_${cx}_${cz}`,
        type: 'column',
        label: `Col (${cx},${cz})`,
        x: cx,
        z: cz,
        width: 0.8,
        depth: 0.8,
        rotationDeg: 0,
      });
    }
  }
  elements.push({
    id: 'rest_control',
    type: 'restricted',
    label: 'Supervisor Pedestrian Island (No AMR)',
    x: 0,
    z: -32.5,
    width: 14,
    depth: 3.0,
    rotationDeg: 0,
  });

  // Directional trunk highways to test lane discipline at 100-250 robots
  elements.push(
    { id: 'lane_east_mid', type: 'one_way_lane', label: 'Central Eastbound Highway', x: 0, z: -5, width: 72, depth: 3.6, rotationDeg: 0, direction: 'east' },
    { id: 'lane_west_south', type: 'one_way_lane', label: 'South Westbound Return', x: 0, z: 21, width: 72, depth: 3.6, rotationDeg: 0, direction: 'west' },
    { id: 'lane_north_west', type: 'one_way_lane', label: 'West Northbound Collector', x: -45, z: -4, width: 3.6, depth: 42, rotationDeg: 0, direction: 'north' },
    { id: 'lane_south_east', type: 'one_way_lane', label: 'East Southbound Collector', x: 45, z: -4, width: 3.6, depth: 42, rotationDeg: 0, direction: 'south' },
  );

  // 6 Inbound Docks along West Wall (3 slots each = 18 bays @ 12s)
  const dockZs = [-25, -16, -7, 2, 11, 20];
  dockZs.forEach((dz, i) => {
    elements.push({
      id: `IN_${i + 1}`,
      type: 'inbound',
      label: `Inbound Dock ${i + 1}`,
      x: -51.5,
      z: dz,
      width: 3.4,
      depth: 4.0,
      rotationDeg: 0,
      slots: 3,
      serviceTimeSec: 12,
    });
    elements.push({
      id: `OUT_${i + 1}`,
      type: 'outbound',
      label: `Outbound Dock ${i + 1}`,
      x: 51.5,
      z: dz,
      width: 3.4,
      depth: 4.0,
      rotationDeg: 0,
      slots: 3,
      serviceTimeSec: 11,
    });
  });

  // 8 Packing Zones along South Wall (3 slots each = 24 bays @ 16s)
  const packXs = [-32, -22, -12, -2, 8, 18, 28, 38];
  packXs.forEach((px, i) => {
    elements.push({
      id: `PK_${i + 1}`,
      type: 'packing',
      label: `Pack Station ${i + 1}`,
      x: px,
      z: 32.5,
      width: 4.4,
      depth: 3.0,
      rotationDeg: 0,
      slots: 3,
      serviceTimeSec: 16,
    });
  });

  // 8 Charging Banks along North-West & North-East perimeter (4 slots each = 32 bays)
  const chXs = [-42, -34, -26, -18, 18, 26, 34, 42];
  chXs.forEach((cx, i) => {
    elements.push({
      id: `CH_${i + 1}`,
      type: 'charging',
      label: `Charger Bank ${i + 1}`,
      x: cx,
      z: -32.8,
      width: 2.8,
      depth: 2.0,
      rotationDeg: 0,
      slots: 4,
    });
  });

  return {
    schemaVersion: WAREHOUSE_SCHEMA_VERSION,
    metadata: {
      projectId: 'large_regional_hub_v08',
      shortLabel: 'Large Regional Hub (110 × 72 m)',
      name: 'Large High-Bay Regional Fulfilment Hub (Fictional v0.8 Benchmark)',
      sizeClass: 'large',
      floorAreaM2: 7920,
      isFictionalTemplate: true,
      disclaimer:
        'Fictional ~7,920 m² regional fulfilment hub designed to evaluate large fleets up to 250 AMRs with physical OBB clearance. Simulated results only.',
      defaultFixedRatePerHr: 1200,
      defaultPeakBaseRatePerHr: 1050,
      defaultPeakMultiplier: 2.1,
      recommendedGridPitchM: 2.5,
    },
    dimensions: {
      lengthM: 110,
      widthM: 72,
      wallHeightM: 9.5,
      defaultAisleWidthM: 5.0,
      gridSnapM: 0.5,
    },
    stationDefaults: {
      inbound: { slots: 3, serviceTimeSec: 12.0 },
      packing: { slots: 3, serviceTimeSec: 16.0 },
      outbound: { slots: 3, serviceTimeSec: 11.0 },
      charging: { slots: 4, serviceTimeSec: 0 },
    },
    layout: { elements },
    fleet: { ...deepClone(DEFAULT_AMR_PROFILE), robotCount: fleetCount },
  };
}

/**
 * 4. Reference Warehouse (v0.7 Compatible 48 x 34 m, 1,632 m^2)
 */
export function createReferenceCompatibleWarehouse(fleetCount = 15) {
  return {
    schemaVersion: WAREHOUSE_SCHEMA_VERSION,
    metadata: {
      projectId: 'reference_compatible_v07',
      shortLabel: 'Reference Layout (48 × 34 m)',
      name: 'Simulacra Reference Warehouse (48 × 34 m Compatible Layout)',
      sizeClass: 'reference',
      floorAreaM2: 1632,
      isFictionalTemplate: true,
      disclaimer:
        'Compatible 48 × 34 m Simulacra reference geometry evaluated with the v0.8 scalable station-capacity engine. Preserves frozen v0.3.2/v0.7 baselines separately.',
      defaultFixedRatePerHr: 320,
      defaultPeakBaseRatePerHr: 290,
      defaultPeakMultiplier: 2.2,
      recommendedGridPitchM: 2.0,
    },
    dimensions: {
      lengthM: 48,
      widthM: 34,
      wallHeightM: 5.6,
      defaultAisleWidthM: 4.35,
      gridSnapM: 0.5,
    },
    stationDefaults: {
      inbound: { slots: 2, serviceTimeSec: 13.0 },
      packing: { slots: 2, serviceTimeSec: 17.0 },
      outbound: { slots: 2, serviceTimeSec: 11.0 },
      charging: { slots: 2, serviceTimeSec: 0 },
    },
    layout: {
      elements: [
        { id: 'rack_r1', type: 'rack', label: 'Rack Row 1', x: -11, z: -6, width: 2.1, depth: 9, rotationDeg: 0, levels: 3 },
        { id: 'rack_r2', type: 'rack', label: 'Rack Row 2', x: -3.5, z: -6, width: 2.1, depth: 9, rotationDeg: 0, levels: 3 },
        { id: 'rack_r3', type: 'rack', label: 'Rack Row 3', x: 4, z: -6, width: 2.1, depth: 9, rotationDeg: 0, levels: 3 },
        { id: 'rack_r4', type: 'rack', label: 'Rack Row 4', x: 11.5, z: -6, width: 2.1, depth: 9, rotationDeg: 0, levels: 3 },
        { id: 'rack_r5', type: 'rack', label: 'Cross-Dock Rack', x: 0, z: 5.5, width: 14, depth: 2.0, rotationDeg: 0, levels: 2 },
        { id: 'IN_1', type: 'inbound', label: 'Inbound A', x: -21.5, z: -7.5, width: 2.8, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 13 },
        { id: 'IN_2', type: 'inbound', label: 'Inbound B', x: -21.5, z: 2.5, width: 2.8, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 13 },
        { id: 'OUT_1', type: 'outbound', label: 'Outbound A', x: 21.5, z: -7.5, width: 2.8, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 11 },
        { id: 'OUT_2', type: 'outbound', label: 'Outbound B', x: 21.5, z: 2.5, width: 2.8, depth: 3.4, rotationDeg: 0, slots: 2, serviceTimeSec: 11 },
        { id: 'PK_1', type: 'packing', label: 'Packing A', x: -7, z: 14.2, width: 3.6, depth: 2.4, rotationDeg: 0, slots: 2, serviceTimeSec: 17 },
        { id: 'PK_2', type: 'packing', label: 'Packing B', x: 2, z: 14.2, width: 3.6, depth: 2.4, rotationDeg: 0, slots: 2, serviceTimeSec: 17 },
        { id: 'PK_3', type: 'packing', label: 'Packing C', x: 11, z: 14.2, width: 3.6, depth: 2.4, rotationDeg: 0, slots: 2, serviceTimeSec: 17 },
        { id: 'CH_1', type: 'charging', label: 'Charge Bay 1', x: -20, z: 14.5, width: 1.8, depth: 1.6, rotationDeg: 0, slots: 2 },
        { id: 'CH_2', type: 'charging', label: 'Charge Bay 2', x: -16.5, z: 14.5, width: 1.8, depth: 1.6, rotationDeg: 0, slots: 2 },
        { id: 'CH_3', type: 'charging', label: 'Charge Bay 3', x: -13, z: 14.5, width: 1.8, depth: 1.6, rotationDeg: 0, slots: 2 },
      ],
    },
    fleet: { ...deepClone(DEFAULT_AMR_PROFILE), robotCount: fleetCount },
  };
}

export const V08_WAREHOUSE_FACTORIES = Object.freeze({
  small_distribution_v07: createSmallDistributionWarehouse,
  medium_scottish_dc_v08: createMediumScottishDCWarehouse,
  large_regional_hub_v08: createLargeRegionalHubWarehouse,
  reference_compatible_v07: createReferenceCompatibleWarehouse,
});

export function getWarehouseConfig(warehouseId, fleetCount = 10) {
  const fn = V08_WAREHOUSE_FACTORIES[warehouseId];
  if (!fn) throw new Error(`Unknown v0.8 warehouse ID: ${warehouseId}`);
  return fn(fleetCount);
}

/**
 * Compiles any `simulacra.warehouse.v1` layout into integer-indexed graph arrays,
 * exact static obstacle clearance geometry, realistic station bay capacities,
 * and exact maximal-spacing geometric fleet spawn audit.
 */
export function compileWarehouseV08(config) {
  const lengthM = Number(config.dimensions.lengthM);
  const widthM = Number(config.dimensions.widthM);
  const halfL = lengthM / 2;
  const halfW = widthM / 2;
  const wallInset = 0.25;
  const bounds = {
    minX: -halfL + wallInset,
    maxX: halfL - wallInset,
    minZ: -halfW + wallInset,
    maxZ: halfW - wallInset,
  };

  const fleet = config.fleet || DEFAULT_AMR_PROFILE;
  const chassisW = Number(fleet.chassis?.widthM ?? DEFAULT_AMR_PROFILE.chassis.widthM);
  const chassisL = Number(fleet.chassis?.lengthM ?? DEFAULT_AMR_PROFILE.chassis.lengthM);
  const halfWidth = chassisW / 2;
  const halfLength = chassisL / 2;
  const enclosingRadius = Math.hypot(halfWidth, halfLength);
  const enclosingDiameter = enclosingRadius * 2;
  const safetyClearanceM = Number(fleet.safetyClearanceM ?? DEFAULT_AMR_PROFILE.safetyClearanceM);

  const footprint = {
    width: chassisW,
    length: chassisL,
    halfWidth,
    halfLength,
    enclosingRadius,
    enclosingDiameter,
    safetyClearanceM,
  };

  // Physical clearance: node margin ensures enclosing radius + operational wall/rack clearance
  // Both nodes AND edges strictly exceed enclosingRadius so rotating 0.92x1.18 m OBBs never clip racks/walls.
  const nodeClearanceMargin = enclosingRadius + 0.12;
  const edgeClearanceMargin = enclosingRadius + 0.06;

  const elements = Array.isArray(config.layout?.elements) ? config.layout.elements : [];
  const staticObstacles = [];
  const restrictedZones = [];
  const oneWayLanes = [];
  const stationElements = [];

  for (const el of elements) {
    const aabb = getElementAabb(el);
    if (SOLID_ELEMENT_TYPES.has(el.type)) {
      staticObstacles.push({
        id: el.id,
        kind: el.type,
        label: el.label || el.id,
        ...aabb,
        levels: el.levels || 3,
        rotationDeg: Number(el.rotationDeg) || 0,
      });
    } else if (el.type === 'restricted') {
      restrictedZones.push({ id: el.id, label: el.label || el.id, ...aabb });
    } else if (el.type === 'one_way_lane') {
      oneWayLanes.push({
        id: el.id,
        label: el.label || el.id,
        direction: el.direction || 'east',
        ...aabb,
      });
    } else if (STATION_ELEMENT_TYPES.has(el.type)) {
      stationElements.push({ ...el, aabb });
    }
  }

  const noGoBoxes = [...staticObstacles, ...restrictedZones];

  function isPointClear(x, z, margin = nodeClearanceMargin) {
    if (
      x < bounds.minX + margin ||
      x > bounds.maxX - margin ||
      z < bounds.minZ + margin ||
      z > bounds.maxZ - margin
    ) {
      return false;
    }
    for (let i = 0; i < noGoBoxes.length; i++) {
      if (pointInAabb(x, z, noGoBoxes[i], margin)) return false;
    }
    return true;
  }

  function isSegmentClear(x0, z0, x1, z1, margin = edgeClearanceMargin) {
    for (let i = 0; i < noGoBoxes.length; i++) {
      if (segmentIntersectsAabb(x0, z0, x1, z1, noGoBoxes[i], margin)) return false;
    }
    return true;
  }

  // Deterministic navigation grid pitch tuned to warehouse scale
  const pitch = Number(config.metadata?.recommendedGridPitchM) ||
    Math.round(Math.max(1.75, Math.min(2.5, Math.max(lengthM, widthM) / 28)) * 4) / 4;

  const nodes = [];
  const nodeIdToIdx = new Map();
  const gridIndex = new Map();

  const startX = -Math.floor((halfL - wallInset - nodeClearanceMargin) / pitch) * pitch;
  const endX = Math.floor((halfL - wallInset - nodeClearanceMargin) / pitch) * pitch;
  const startZ = -Math.floor((halfW - wallInset - nodeClearanceMargin) / pitch) * pitch;
  const endZ = Math.floor((halfW - wallInset - nodeClearanceMargin) / pitch) * pitch;

  const xCoords = [];
  const zCoords = [];
  for (let x = startX; x <= endX + 1e-6; x += pitch) xCoords.push(Number(x.toFixed(3)));
  for (let z = startZ; z <= endZ + 1e-6; z += pitch) zCoords.push(Number(z.toFixed(3)));

  for (let ix = 0; ix < xCoords.length; ix++) {
    for (let iz = 0; iz < zCoords.length; iz++) {
      const x = xCoords[ix];
      const z = zCoords[iz];
      if (isPointClear(x, z, nodeClearanceMargin)) {
        const idx = nodes.length;
        const id = `G_${ix}_${iz}`;
        nodes.push({ idx, id, x, z, ix, iz, kind: 'corridor', isIntersection: false });
        nodeIdToIdx.set(id, idx);
        gridIndex.set(`${ix},${iz}`, idx);
      }
    }
  }

  // Build directed adjacency with one-way lane enforcement
  const adj = Array.from({ length: nodes.length }, () => []);
  const dirs = [
    [1, 0, 'east'],
    [-1, 0, 'west'],
    [0, 1, 'south'],
    [0, -1, 'north'],
  ];

  function edgeAllowedByOneWay(nA, nB, moveDir) {
    const mx = (nA.x + nB.x) * 0.5;
    const mz = (nA.z + nB.z) * 0.5;
    for (let i = 0; i < oneWayLanes.length; i++) {
      const lane = oneWayLanes[i];
      if (pointInAabb(mx, mz, lane, 0.05)) {
        const opp =
          (lane.direction === 'east' && moveDir === 'west') ||
          (lane.direction === 'west' && moveDir === 'east') ||
          (lane.direction === 'north' && moveDir === 'south') ||
          (lane.direction === 'south' && moveDir === 'north');
        if (opp) return false;
      }
    }
    return true;
  }

  for (let i = 0; i < nodes.length; i++) {
    const nA = nodes[i];
    for (let d = 0; d < 4; d++) {
      const nbIdx = gridIndex.get(`${nA.ix + dirs[d][0]},${nA.iz + dirs[d][1]}`);
      if (nbIdx === undefined) continue;
      const nB = nodes[nbIdx];
      if (!edgeAllowedByOneWay(nA, nB, dirs[d][2])) continue;
      if (!isSegmentClear(nA.x, nA.z, nB.x, nB.z, edgeClearanceMargin)) continue;
      const dist = Math.hypot(nB.x - nA.x, nB.z - nA.z);
      adj[i].push({ to: nbIdx, dist, edgeId: i < nbIdx ? `${i}_${nbIdx}` : `${nbIdx}_${i}` });
    }
  }

  // Keep only the largest strongly connected component (or reachable main component) so no robot spawns in an isolated pocket
  // Exact Kosaraju Strongly Connected Component (SCC) so every node is mutually reachable despite one-way lanes
  let mainComponent = new Set();
  if (nodes.length > 0) {
    const V = nodes.length;
    const revAdj = Array.from({ length: V }, () => []);
    for (let u = 0; u < V; u++) {
      for (const e of adj[u]) revAdj[e.to].push(u);
    }
    const vis = new Uint8Array(V);
    const order = [];
    for (let s = 0; s < V; s++) {
      if (vis[s]) continue;
      const stack = [[s, 0]];
      vis[s] = 1;
      while (stack.length > 0) {
        const top = stack[stack.length - 1];
        const u = top[0];
        if (top[1] < adj[u].length) {
          const nxt = adj[u][top[1]++].to;
          if (!vis[nxt]) {
            vis[nxt] = 1;
            stack.push([nxt, 0]);
          }
        } else {
          order.push(u);
          stack.pop();
        }
      }
    }
    vis.fill(0);
    for (let k = order.length - 1; k >= 0; k--) {
      const s = order[k];
      if (vis[s]) continue;
      const comp = [];
      const q = [s];
      vis[s] = 1;
      for (let qi = 0; qi < q.length; qi++) {
        const u = q[qi];
        comp.push(u);
        for (const pv of revAdj[u]) {
          if (!vis[pv]) {
            vis[pv] = 1;
            q.push(pv);
          }
        }
      }
      if (comp.length > mainComponent.size) {
        mainComponent = new Set(comp);
      }
    }
    // Prune edges leading outside the main SCC so A* never enters a one-way trap
    for (let u = 0; u < V; u++) {
      if (!mainComponent.has(u)) {
        adj[u] = [];
      } else {
        adj[u] = adj[u].filter((e) => mainComponent.has(e.to));
      }
    }
  }

  // Identify intersection reservation zones (degree >= 3 in main component)
  const isIntersectionNode = new Uint8Array(nodes.length);
  const reservationZoneNodeIdxs = [];
  for (let i = 0; i < nodes.length; i++) {
    if (!mainComponent.has(i)) continue;
    const n = nodes[i];
    if (adj[i].length >= 3 && (n.ix % 2 === 0) && (n.iz % 2 === 0)) {
      nodes[i].isIntersection = true;
      isIntersectionNode[i] = 1;
      reservationZoneNodeIdxs.push(i);
    }
  }

  // Map stations to nearest main-component traversable node with realistic bay capacity & service time
  const stDefaults = config.stationDefaults || {
    inbound: { slots: 1, serviceTimeSec: 12 },
    packing: { slots: 1, serviceTimeSec: 16 },
    outbound: { slots: 1, serviceTimeSec: 11 },
    charging: { slots: 1, serviceTimeSec: 0 },
  };
  const stations = { inbound: [], outbound: [], packing: [], charging: [], storage: [] };
  const allStations = [];

  function findNearestMainNode(x, z) {
    let bestIdx = -1;
    let bestDist = Infinity;
    for (const idx of mainComponent) {
      const n = nodes[idx];
      const d = Math.hypot(n.x - x, n.z - z);
      if (d < bestDist || (d === bestDist && idx < bestIdx)) {
        bestDist = d;
        bestIdx = idx;
      }
    }
    return bestIdx;
  }

  for (const el of stationElements) {
    const nodeIdx = findNearestMainNode(el.x, el.z);
    if (nodeIdx < 0) continue;
    const def = stDefaults[el.type] || { slots: 1, serviceTimeSec: 12 };
    const stObj = {
      id: el.id,
      type: el.type,
      label: el.label || el.id,
      x: el.x,
      z: el.z,
      nodeIdx,
      nodeX: nodes[nodeIdx].x,
      nodeZ: nodes[nodeIdx].z,
      slots: Math.max(1, Number(el.slots ?? def.slots) || 1),
      serviceTimeSec: Math.max(0, Number(el.serviceTimeSec ?? def.serviceTimeSec) || 0),
    };
    stations[el.type].push(stObj);
    allStations.push(stObj);
  }

  // Storage pick nodes adjacent to rack faces
  const rackElems = staticObstacles.filter((o) => o.kind === 'rack');
  for (const rk of rackElems) {
    const samplePts = [
      [rk.minX - 1.2, rk.cz],
      [rk.maxX + 1.2, rk.cz],
      [rk.cx, rk.minZ - 1.2],
      [rk.cx, rk.maxZ + 1.2],
    ];
    for (const [sx, sz] of samplePts) {
      const nIdx = findNearestMainNode(sx, sz);
      if (nIdx >= 0 && Math.hypot(nodes[nIdx].x - sx, nodes[nIdx].z - sz) < 2.2) {
        if (!stations.storage.includes(nIdx)) stations.storage.push(nIdx);
      }
    }
  }

  // Identify blockable trunk corridors (edges near central spine / high-degree aisles)
  const blockableCorridors = [];
  const seenEdges = new Set();
  for (const idx of mainComponent) {
    const nA = nodes[idx];
    for (const e of adj[idx]) {
      if (seenEdges.has(e.edgeId)) continue;
      const nB = nodes[e.to];
      const mx = (nA.x + nB.x) * 0.5;
      const mz = (nA.z + nB.z) * 0.5;
      // Avoid blocking immediate station access nodes
      let nearStation = false;
      for (const st of allStations) {
        if (st.nodeIdx === idx || st.nodeIdx === e.to) {
          nearStation = true;
          break;
        }
      }
      if (!nearStation && Math.abs(mx) < halfL * 0.65 && Math.abs(mz) < halfW * 0.65) {
        seenEdges.add(e.edgeId);
        blockableCorridors.push({
          edgeId: e.edgeId,
          a: idx,
          b: e.to,
          mx,
          mz,
          name: `Corridor (${mx.toFixed(1)}, ${mz.toFixed(1)})`,
        });
      }
    }
  }

  // Exact deterministic maximal-spacing geometric spawn placement!
  // Every spawned robot must have full non-overlapping enclosing-diameter + safetyClearanceM
  // separation from every other spawned robot AND stand strictly clear of all static obstacles,
  // restricted zones, and station service bays.
  const minSpawnSpacingM = enclosingDiameter + safetyClearanceM; // 1.497 + 0.35 = 1.847 m
  const spawnCandidates = [];
  // Generate fine deterministic candidate grid (0.95 m pitch) inside clear navigable floor
  const candPitch = 0.95;
  const cStartX = bounds.minX + nodeClearanceMargin + 0.1;
  const cEndX = bounds.maxX - nodeClearanceMargin - 0.1;
  const cStartZ = bounds.minZ + nodeClearanceMargin + 0.1;
  const cEndZ = bounds.maxZ - nodeClearanceMargin - 0.1;

  for (let x = cStartX; x <= cEndX; x += candPitch) {
    for (let z = cStartZ; z <= cEndZ; z += candPitch) {
      if (!isPointClear(x, z, nodeClearanceMargin)) continue;
      // Must be close enough to a main-component graph node to join traffic cleanly
      const nearestNode = findNearestMainNode(x, z);
      if (nearestNode < 0) continue;
      if (Math.hypot(nodes[nearestNode].x - x, nodes[nearestNode].z - z) > pitch * 1.1) continue;
      // Keep station service nodes clear at t=0
      let onStation = false;
      for (const st of allStations) {
        if (Math.hypot(st.nodeX - x, st.nodeZ - z) < 1.35) {
          onStation = true;
          break;
        }
      }
      if (onStation) continue;
      spawnCandidates.push({
        x: Number(x.toFixed(3)),
        z: Number(z.toFixed(3)),
        nodeIdx: nearestNode,
      });
    }
  }

  // Deterministic greedy packing respecting minSpawnSpacingM
  const maxSpawns = [];
  const minSq = minSpawnSpacingM * minSpawnSpacingM;
  for (let i = 0; i < spawnCandidates.length; i++) {
    const c = spawnCandidates[i];
    let ok = true;
    for (let j = 0; j < maxSpawns.length; j++) {
      const dx = c.x - maxSpawns[j].x;
      const dz = c.z - maxSpawns[j].z;
      if (dx * dx + dz * dz < minSq) {
        ok = false;
        break;
      }
    }
    if (ok) {
      maxSpawns.push(c);
    }
  }

  // Spread selected N spawns evenly across maxSpawns so small fleets are well-distributed
  const requestedCount = Math.max(1, Number(fleet.robotCount) || 1);
  const geometricallyFeasible = requestedCount <= maxSpawns.length;
  const selectedSpawns = [];
  if (geometricallyFeasible) {
    const stride = maxSpawns.length / requestedCount;
    for (let i = 0; i < requestedCount; i++) {
      const pick = maxSpawns[Math.min(maxSpawns.length - 1, Math.floor(i * stride))];
      selectedSpawns.push({
        id: `AMR-${String(i + 1).padStart(3, '0')}`,
        index: i,
        x: pick.x,
        z: pick.z,
        yaw: 0,
        nodeIdx: pick.nodeIdx,
        battery: Number((70 + ((i * 17) % 28)).toFixed(1)),
      });
    }
  }

  // Compute approximate navigable floor area for density metrics
  const freeFloorAreaM2 = Number((spawnCandidates.length * candPitch * candPitch).toFixed(1));

  // Pre-build static obstacle spatial grid (cellSize = 4.0 m) for O(1) static collision checks
  const obsCellSize = 4.0;
  const obsCols = Math.max(1, Math.ceil(lengthM / obsCellSize));
  const obsRows = Math.max(1, Math.ceil(widthM / obsCellSize));
  const obsGrid = Array.from({ length: obsCols * obsRows }, () => []);
  for (let oi = 0; oi < staticObstacles.length; oi++) {
    const o = staticObstacles[oi];
    const c0 = Math.max(0, Math.floor((o.minX + halfL - 1.2) / obsCellSize));
    const c1 = Math.min(obsCols - 1, Math.floor((o.maxX + halfL + 1.2) / obsCellSize));
    const r0 = Math.max(0, Math.floor((o.minZ + halfW - 1.2) / obsCellSize));
    const r1 = Math.min(obsRows - 1, Math.floor((o.maxZ + halfW + 1.2) / obsCellSize));
    for (let r = r0; r <= r1; r++) {
      for (let c = c0; c <= c1; c++) {
        obsGrid[r * obsCols + c].push(o);
      }
    }
  }

  return {
    warehouseId: config.metadata?.projectId || 'custom',
    name: config.metadata?.name || 'Custom Warehouse',
    sizeClass: config.metadata?.sizeClass || 'custom',
    lengthM,
    widthM,
    halfL,
    halfW,
    floorAreaM2: lengthM * widthM,
    freeFloorAreaM2,
    bounds,
    pitch,
    footprint,
    nodes,
    nodeIdToIdx,
    adj,
    mainComponentCount: mainComponent.size,
    isIntersectionNode,
    reservationZoneCount: reservationZoneNodeIdxs.length,
    staticObstacles,
    obsSpatial: { cellSize: obsCellSize, cols: obsCols, rows: obsRows, grid: obsGrid, halfL, halfW },
    restrictedZones,
    oneWayLanes,
    stations,
    allStations,
    blockableCorridors,
    geometricAudit: {
      requestedFleetSize: requestedCount,
      maxGeometricallyFeasibleRobots: maxSpawns.length,
      geometricallyFeasible,
      minSpawnSpacingM: Number(minSpawnSpacingM.toFixed(3)),
      nodeClearanceMarginM: Number(nodeClearanceMargin.toFixed(3)),
      edgeClearanceMarginM: Number(edgeClearanceMargin.toFixed(3)),
      freeFloorAreaM2,
      areaPerRobotM2: Number((freeFloorAreaM2 / requestedCount).toFixed(2)),
    },
    spawns: selectedSpawns,
  };
}
