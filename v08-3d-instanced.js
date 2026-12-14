/**
 * Simulacra Warehouse Twin v0.8 — Instanced 3D Large-Fleet Renderer + 2D Fallback
 *
 * Renders up to 250 moving AMRs smoothly in 4 GPU draw calls via THREE.InstancedMesh,
 * plus instanced storage racks, colour-coded dock bays, dynamic aisle blockages,
 * and a toggleable floor congestion heatmap texture. Automatically falls back to a
 * crisp 2D Canvas renderer if WebGL is unavailable.
 */

const STATE_COLORS = {
  moving: 0x00d4ff,
  station_service: 0x22c55e,
  station_queue: 0xf59e0b,
  congestion: 0xef4444,
  charging: 0xa855f7,
  idle: 0x64748b,
  fault: 0xec4899,
  unreachable: 0xf97316,
};

const STATE_HEX = {
  moving: '#00d4ff',
  station_service: '#22c55e',
  station_queue: '#f59e0b',
  congestion: '#ef4444',
  charging: '#a855f7',
  idle: '#64748b',
  fault: '#ec4899',
  unreachable: '#f97316',
};

export class WarehouseFleetViewport {
  constructor(containerEl) {
    this.container = containerEl;
    this.mode = 'none'; // 'webgl' | '2d'
    this.THREE = null;
    this.OrbitControls = null;
    this.scene = null;
    this.camera = null;
    this.renderer = null;
    this.controls = null;
    this.canvas2d = null;
    this.ctx2d = null;
    this.compiled = null;
    this.showHeatmap = true;
    this.maxInstances = 260;

    // InstancedMeshes for AMRs (4 draw calls total for up to 250 AMRs!)
    this.chassisMesh = null;
    this.beaconMesh = null;
    this.toteMesh = null;
    this.arrowMesh = null;
    this.heatmapPlane = null;
    this.heatmapCanvas = null;
    this.heatmapTex = null;
    this.blockageGroup = null;
    this.worldGroup = null;

    this._dummy = null;
    this._color = null;
    this._resizeObserver = null;
  }

  async init() {
    try {
      const THREE = await import('./vendor/three/three.module.min.js');
      const { OrbitControls } = await import('./vendor/three/addons/controls/OrbitControls.js');
      this.THREE = THREE;
      this.OrbitControls = OrbitControls;

      const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setClearColor(0x070d19, 1);
      const rect = this.container.getBoundingClientRect();
      const w = Math.max(320, rect.width || 800);
      const h = Math.max(260, rect.height || 460);
      renderer.setSize(w, h);
      this.container.innerHTML = '';
      this.container.appendChild(renderer.domElement);
      renderer.domElement.style.display = 'block';
      renderer.domElement.style.width = '100%';
      renderer.domElement.style.height = '100%';

      this.renderer = renderer;
      this.scene = new THREE.Scene();
      this.scene.fog = new THREE.FogExp2(0x070d19, 0.0045);

      this.camera = new THREE.PerspectiveCamera(44, w / h, 0.5, 450);
      this.controls = new OrbitControls(this.camera, renderer.domElement);
      this.controls.enableDamping = true;
      this.controls.dampingFactor = 0.08;
      this.controls.maxPolarAngle = Math.PI * 0.485;

      // Clean industrial lighting
      const hemi = new THREE.HemisphereLight(0xbbe6ff, 0x162238, 0.95);
      this.scene.add(hemi);
      const dir = new THREE.DirectionalLight(0xffffff, 0.85);
      dir.position.set(45, 75, 35);
      this.scene.add(dir);
      const fill = new THREE.DirectionalLight(0x38bdf8, 0.35);
      fill.position.set(-40, 35, -35);
      this.scene.add(fill);

      this._dummy = new THREE.Object3D();
      this._color = new THREE.Color();
      this.worldGroup = new THREE.Group();
      this.blockageGroup = new THREE.Group();
      this.scene.add(this.worldGroup);
      this.scene.add(this.blockageGroup);

      this._buildRobotInstancedMeshes();
      this.mode = 'webgl';
    } catch (err) {
      // Automatic 2D Canvas Fallback
      console.warn('[v0.8 Viewport] WebGL unavailable, activating 2D high-density fallback:', err?.message);
      this._init2DFallback();
    }

    if (typeof ResizeObserver !== 'undefined') {
      this._resizeObserver = new ResizeObserver(() => this.resize());
      this._resizeObserver.observe(this.container);
    }
    window.addEventListener('resize', () => this.resize());
    return this.mode;
  }

  _init2DFallback() {
    this.container.innerHTML = '';
    const cv = document.createElement('canvas');
    cv.style.width = '100%';
    cv.style.height = '100%';
    cv.style.display = 'block';
    this.container.appendChild(cv);
    this.canvas2d = cv;
    this.ctx2d = cv.getContext('2d');
    this.mode = '2d';
    this.resize();
  }

  _buildRobotInstancedMeshes() {
    const THREE = this.THREE;
    const cap = this.maxInstances;

    const chassisGeo = new THREE.BoxGeometry(0.92, 0.34, 1.18);
    const chassisMat = new THREE.MeshStandardMaterial({
      color: 0xffffff,
      roughness: 0.38,
      metalness: 0.45,
    });
    this.chassisMesh = new THREE.InstancedMesh(chassisGeo, chassisMat, cap);
    this.chassisMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.chassisMesh.count = 0;

    const beaconGeo = new THREE.CylinderGeometry(0.14, 0.14, 0.14, 10);
    const beaconMat = new THREE.MeshBasicMaterial({ color: 0xffffff });
    this.beaconMesh = new THREE.InstancedMesh(beaconGeo, beaconMat, cap);
    this.beaconMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.beaconMesh.count = 0;

    const toteGeo = new THREE.BoxGeometry(0.68, 0.24, 0.78);
    const toteMat = new THREE.MeshStandardMaterial({
      color: 0xd97706,
      roughness: 0.65,
      metalness: 0.1,
    });
    this.toteMesh = new THREE.InstancedMesh(toteGeo, toteMat, cap);
    this.toteMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.toteMesh.count = 0;

    const arrowGeo = new THREE.ConeGeometry(0.16, 0.34, 4);
    arrowGeo.rotateX(Math.PI / 2);
    const arrowMat = new THREE.MeshBasicMaterial({ color: 0xe2e8f0 });
    this.arrowMesh = new THREE.InstancedMesh(arrowGeo, arrowMat, cap);
    this.arrowMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.arrowMesh.count = 0;

    this.scene.add(this.chassisMesh, this.beaconMesh, this.toteMesh, this.arrowMesh);
  }

  loadWarehouse(compiled) {
    this.compiled = compiled;
    if (this.mode !== 'webgl') return;

    const THREE = this.THREE;
    // Clear previous static scene meshes
    while (this.worldGroup.children.length > 0) {
      const ch = this.worldGroup.children.pop();
      if (ch.geometry) ch.geometry.dispose();
      if (ch.material) {
        if (Array.isArray(ch.material)) ch.material.forEach((m) => m.dispose());
        else ch.material.dispose();
      }
    }

    const L = compiled.lengthM;
    const W = compiled.widthM;

    // Industrial warehouse floor slab
    const floorGeo = new THREE.PlaneGeometry(L, W);
    const floorMat = new THREE.MeshStandardMaterial({ color: 0x0f1a2d, roughness: 0.88, metalness: 0.08 });
    const floor = new THREE.Mesh(floorGeo, floorMat);
    floor.rotation.x = -Math.PI / 2;
    this.worldGroup.add(floor);

    // Subtle metric grid
    const grid = new THREE.GridHelper(Math.max(L, W), Math.round(Math.max(L, W) / 2), 0x1e3a5f, 0x132540);
    grid.position.y = 0.015;
    grid.scale.set(L / Math.max(L, W), 1, W / Math.max(L, W));
    this.worldGroup.add(grid);

    // Perimeter low walls (semi-transparent architectural frame)
    const wallMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.8, metalness: 0.2, transparent: true, opacity: 0.55 });
    const wallH = 1.4;
    const walls = [
      [L, wallH, 0.3, 0, wallH / 2, -W / 2],
      [L, wallH, 0.3, 0, wallH / 2, W / 2],
      [0.3, wallH, W, -L / 2, wallH / 2, 0],
      [0.3, wallH, W, L / 2, wallH / 2, 0],
    ];
    for (const [bw, bh, bd, bx, by, bz] of walls) {
      const wm = new THREE.Mesh(new THREE.BoxGeometry(bw, bh, bd), wallMat);
      wm.position.set(bx, by, bz);
      this.worldGroup.add(wm);
    }

    // Static obstacles (racks, walls, columns, obstacles)
    const rackMat = new THREE.MeshStandardMaterial({ color: 0x254063, roughness: 0.6, metalness: 0.35 });
    const rackTopMat = new THREE.MeshStandardMaterial({ color: 0x3b82f6, roughness: 0.5, metalness: 0.25 });
    const wallIntMat = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.7 });
    const colMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.5, metalness: 0.5 });

    for (const obs of compiled.staticObstacles) {
      const h = obs.kind === 'rack' ? Math.min(5.2, (obs.levels || 3) * 1.15) :
                obs.kind === 'wall' ? 3.2 : obs.kind === 'column' ? 4.5 : 1.5;
      const mat = obs.kind === 'rack' ? rackMat : obs.kind === 'column' ? colMat : wallIntMat;
      const mesh = new THREE.Mesh(new THREE.BoxGeometry(obs.width, h, obs.depth), mat);
      mesh.position.set(obs.cx, h / 2, obs.cz);
      this.worldGroup.add(mesh);

      if (obs.kind === 'rack') {
        const cap = new THREE.Mesh(new THREE.BoxGeometry(obs.width + 0.06, 0.12, obs.depth + 0.06), rackTopMat);
        cap.position.set(obs.cx, h + 0.06, obs.cz);
        this.worldGroup.add(cap);
      }
    }

    // Restricted zones
    const restMat = new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.22 });
    for (const rz of compiled.restrictedZones) {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(rz.width, rz.depth), restMat);
      m.rotation.x = -Math.PI / 2;
      m.position.set(rz.cx, 0.03, rz.cz);
      this.worldGroup.add(m);
    }

    // One-way lanes
    const laneMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.11 });
    for (const ln of compiled.oneWayLanes) {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(ln.width, ln.depth), laneMat);
      m.rotation.x = -Math.PI / 2;
      m.position.set(ln.cx, 0.025, ln.cz);
      this.worldGroup.add(m);
    }

    // Station pads (Inbound cyan, Packing amber, Outbound emerald, Charging violet)
    const stColors = { inbound: 0x06b6d4, packing: 0xf59e0b, outbound: 0x10b981, charging: 0xa855f7 };
    for (const st of compiled.allStations) {
      const col = stColors[st.type] || 0x38bdf8;
      const pad = new THREE.Mesh(
        new THREE.BoxGeometry(2.6, 0.08, 2.6),
        new THREE.MeshStandardMaterial({ color: col, roughness: 0.5, metalness: 0.2, transparent: true, opacity: 0.78 })
      );
      pad.position.set(st.x, 0.04, st.z);
      this.worldGroup.add(pad);
    }

    // Floor Congestion Heatmap Plane
    this.heatmapCanvas = document.createElement('canvas');
    this.heatmapCanvas.width = 128;
    this.heatmapCanvas.height = 128;
    this.heatmapTex = new THREE.CanvasTexture(this.heatmapCanvas);
    this.heatmapTex.minFilter = THREE.LinearFilter;
    this.heatmapTex.magFilter = THREE.LinearFilter;
    const hmGeo = new THREE.PlaneGeometry(L, W);
    const hmMat = new THREE.MeshBasicMaterial({
      map: this.heatmapTex,
      transparent: true,
      opacity: 0.62,
      depthWrite: false,
    });
    this.heatmapPlane = new THREE.Mesh(hmGeo, hmMat);
    this.heatmapPlane.rotation.x = -Math.PI / 2;
    this.heatmapPlane.position.y = 0.06;
    this.heatmapPlane.visible = this.showHeatmap;
    this.worldGroup.add(this.heatmapPlane);

    this.setCameraPreset('overview');
  }

  setCameraPreset(preset) {
    if (this.mode !== 'webgl' || !this.compiled) return;
    const span = Math.max(this.compiled.lengthM, this.compiled.widthM);
    if (preset === 'top') {
      this.camera.position.set(0, span * 1.15, 0.01);
      this.controls.target.set(0, 0, 0);
    } else if (preset === 'bottleneck') {
      this.camera.position.set(span * 0.28, span * 0.34, span * 0.38);
      this.controls.target.set(0, 0, this.compiled.widthM * 0.18);
    } else {
      // overview auto-fit
      this.camera.position.set(0, span * 0.72, span * 0.78);
      this.controls.target.set(0, 0, 0);
    }
    this.controls.update();
  }

  setHeatmapVisible(visible) {
    this.showHeatmap = Boolean(visible);
    if (this.heatmapPlane) this.heatmapPlane.visible = this.showHeatmap;
  }

  updateHeatmap(heatmapData) {
    if (!heatmapData || !this.heatmapCanvas || !this.heatmapTex) return;
    const { cols, rows, waitSec } = heatmapData;
    const cv = this.heatmapCanvas;
    if (cv.width !== cols || cv.height !== rows) {
      cv.width = cols;
      cv.height = rows;
    }
    const ctx = cv.getContext('2d');
    ctx.clearRect(0, 0, cols, rows);
    let maxV = 0;
    for (let i = 0; i < waitSec.length; i++) {
      if (waitSec[i] > maxV) maxV = waitSec[i];
    }
    if (maxV <= 0.01) {
      this.heatmapTex.needsUpdate = true;
      return;
    }
    for (let r = 0; r < rows; r++) {
      for (let c = 0; c < cols; c++) {
        const v = waitSec[r * cols + c];
        if (v <= 0.05) continue;
        const t = Math.min(1, Math.pow(v / maxV, 0.55));
        const R = Math.round(255 * Math.min(1, t * 1.8));
        const G = Math.round(220 * Math.max(0, 1 - Math.abs(t - 0.45) * 2.1));
        const B = Math.round(240 * Math.max(0, 1 - t * 2.2));
        const A = (0.18 + t * 0.72).toFixed(2);
        ctx.fillStyle = `rgba(${R},${G},${B},${A})`;
        ctx.fillRect(c, r, 1, 1);
      }
    }
    this.heatmapTex.needsUpdate = true;
  }

  renderEngineState(engine, heatmapOverride = null) {
    if (!engine || !engine.compiled) return;
    if (!this.compiled || this.compiled.warehouseId !== engine.compiled.warehouseId) {
      this.loadWarehouse(engine.compiled);
    }

    const hm = heatmapOverride || (engine.heatmapWaitSec ? {
      cols: engine.hmCols,
      rows: engine.hmRows,
      waitSec: engine.heatmapWaitSec,
    } : null);

    if (this.mode === '2d') {
      this._render2D(engine, hm);
      return;
    }

    if (this.showHeatmap && hm) {
      this.updateHeatmap(hm);
    }

    const robots = engine.robots || [];
    const n = Math.min(robots.length, this.maxInstances);
    const dummy = this._dummy;
    const col = this._color;
    let toteCount = 0;

    this.chassisMesh.count = n;
    this.beaconMesh.count = n;
    this.arrowMesh.count = n;

    for (let i = 0; i < n; i++) {
      const r = robots[i];
      const visualState =
        r.state === 'moving' && (engine.propHeld?.[i] || r.inDeadlockRecovery)
          ? 'congestion'
          : r.state;
      const hex = STATE_COLORS[visualState] ?? STATE_COLORS.moving;
      col.setHex(hex);

      // Chassis
      dummy.position.set(r.x, 0.22, r.z);
      dummy.rotation.set(0, r.yaw, 0);
      dummy.scale.set(1, 1, 1);
      dummy.updateMatrix();
      this.chassisMesh.setMatrixAt(i, dummy.matrix);
      this.chassisMesh.setColorAt(i, col);

      // Status beacon
      dummy.position.set(r.x, 0.46, r.z);
      dummy.updateMatrix();
      this.beaconMesh.setMatrixAt(i, dummy.matrix);
      this.beaconMesh.setColorAt(i, col);

      // Heading cone
      dummy.position.set(r.x + Math.sin(r.yaw) * 0.48, 0.41, r.z + Math.cos(r.yaw) * 0.48);
      dummy.rotation.set(0, r.yaw, 0);
      dummy.updateMatrix();
      this.arrowMesh.setMatrixAt(i, dummy.matrix);

      // Payload tote when carrying order past inbound
      if (r.mission && r.mission.kind === 'order' && r.mission.legIdx >= 1) {
        dummy.position.set(r.x, 0.51, r.z);
        dummy.rotation.set(0, r.yaw, 0);
        dummy.updateMatrix();
        this.toteMesh.setMatrixAt(toteCount++, dummy.matrix);
      }
    }

    this.toteMesh.count = toteCount;
    this.chassisMesh.instanceMatrix.needsUpdate = true;
    if (this.chassisMesh.instanceColor) this.chassisMesh.instanceColor.needsUpdate = true;
    this.beaconMesh.instanceMatrix.needsUpdate = true;
    if (this.beaconMesh.instanceColor) this.beaconMesh.instanceColor.needsUpdate = true;
    this.arrowMesh.instanceMatrix.needsUpdate = true;
    this.toteMesh.instanceMatrix.needsUpdate = true;

    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  _render2D(engine, hm) {
    const cv = this.canvas2d;
    const ctx = this.ctx2d;
    if (!cv || !ctx || !this.compiled) return;
    const w = cv.width;
    const h = cv.height;
    ctx.fillStyle = '#070d19';
    ctx.fillRect(0, 0, w, h);

    const pad = 20;
    const scale = Math.min((w - pad * 2) / this.compiled.lengthM, (h - pad * 2) / this.compiled.widthM);
    const ox = w / 2;
    const oz = h / 2;
    const sx = (x) => ox + x * scale;
    const sz = (z) => oz + z * scale;

    // Floor
    ctx.fillStyle = '#0f1a2d';
    ctx.strokeStyle = '#334155';
    ctx.lineWidth = 1.5;
    ctx.fillRect(sx(-this.compiled.halfL), sz(-this.compiled.halfW), this.compiled.lengthM * scale, this.compiled.widthM * scale);
    ctx.strokeRect(sx(-this.compiled.halfL), sz(-this.compiled.halfW), this.compiled.lengthM * scale, this.compiled.widthM * scale);

    // Heatmap overlay
    if (this.showHeatmap && hm && hm.waitSec) {
      let maxV = 0;
      for (let i = 0; i < hm.waitSec.length; i++) if (hm.waitSec[i] > maxV) maxV = hm.waitSec[i];
      if (maxV > 0.05) {
        const cw = (this.compiled.lengthM / hm.cols) * scale;
        const ch = (this.compiled.widthM / hm.rows) * scale;
        for (let r = 0; r < hm.rows; r++) {
          for (let c = 0; c < hm.cols; c++) {
            const v = hm.waitSec[r * hm.cols + c];
            if (v <= 0.05) continue;
            const t = Math.min(1, Math.pow(v / maxV, 0.55));
            ctx.fillStyle = `rgba(239, 68, 68, ${(0.12 + t * 0.65).toFixed(2)})`;
            ctx.fillRect(sx(-this.compiled.halfL) + c * cw, sz(-this.compiled.halfW) + r * ch, cw + 0.5, ch + 0.5);
          }
        }
      }
    }

    // Obstacles
    for (const obs of this.compiled.staticObstacles) {
      ctx.fillStyle = obs.kind === 'rack' ? '#254063' : '#475569';
      ctx.fillRect(sx(obs.minX), sz(obs.minZ), obs.width * scale, obs.depth * scale);
    }

    // Stations
    const stHex = { inbound: '#06b6d4', packing: '#f59e0b', outbound: '#10b981', charging: '#a855f7' };
    for (const st of this.compiled.allStations) {
      ctx.fillStyle = stHex[st.type] || '#38bdf8';
      ctx.fillRect(sx(st.x - 1.2), sz(st.z - 1.2), 2.4 * scale, 2.4 * scale);
    }

    // Robots
    for (let i = 0; i < (engine.robots || []).length; i++) {
      const r = engine.robots[i];
      const vs = r.state === 'moving' && (engine.propHeld?.[i] || r.inDeadlockRecovery) ? 'congestion' : r.state;
      ctx.save();
      ctx.translate(sx(r.x), sz(r.z));
      ctx.rotate(-r.yaw);
      ctx.fillStyle = STATE_HEX[vs] || '#00d4ff';
      ctx.fillRect(-0.46 * scale, -0.59 * scale, 0.92 * scale, 1.18 * scale);
      ctx.restore();
    }
  }

  resize() {
    const rect = this.container.getBoundingClientRect();
    const w = Math.max(280, Math.floor(rect.width || 640));
    const h = Math.max(240, Math.floor(rect.height || 420));
    if (this.mode === 'webgl' && this.renderer && this.camera) {
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(w, h);
    } else if (this.mode === '2d' && this.canvas2d) {
      this.canvas2d.width = w;
      this.canvas2d.height = h;
    }
  }
}
