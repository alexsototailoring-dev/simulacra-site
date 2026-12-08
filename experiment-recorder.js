/**
 * Simulacra Twin v0.4.2 — External ROS 2 Experiment Recorder & Deterministic Replayer
 *
 * Explicitly distinguishes recorded external ROS 2 experiments (`external_ros2_recorded`)
 * from internal deterministic benchmarks (`internal_deterministic_benchmark`).
 *
 * v0.4.2 Replay Integrity Upgrades:
 *  - Captures and restores the COMPLETE initial simulation state (`initialStateSnapshot`),
 *    including all robots, mission states, orders & backlog, battery levels, active obstacles,
 *    pair trackers, persistent E-STOP latches, command epochs, Mulberry32 PRNG state, and sim clock.
 *  - Records every state-changing event and command with a unified monotonic `event_seq` and exact
 *    `step_index` (control-mode transitions, session establishment, epoch syncs, E-STOP activation
 *    and clearance, watchdog cmd_timed_out transitions, disconnects, aisle blockages, robot faults,
 *    manual repairs, policy/fleet/profile changes).
 *  - Keeps replay strictly independent of real-time communication watchdogs; reproduces recorded
 *    watchdog decisions exclusively from the original tick-indexed events.
 *  - Computes orientation errors using shortest-arc wrapped angular distance in [0, PI].
 *  - Validates position, wrapped orientation, applied linear & angular velocity, robot state,
 *    collision events, and fleet-wide behavior across all active robots throughout genuine engine
 *    execution (never substitutes stored positions for running the simulation engine).
 */

import {
  ESTOP_RESET_CONFIRMATION,
  FIXED_DT,
  SIM_VERSION,
  threePoseToRos,
  WarehouseSimEngine,
  wrappedAngularDistance,
} from './sim-engine.js?v=0.6.1-public.1';

export const EXPERIMENT_RECORD_SCHEMA = 'simulacra-external-experiment/v0.4.2';
export const EXPERIMENT_TYPE_EXTERNAL = 'external_ros2_recorded';

export const REPLAYABLE_EVENT_TYPES = Object.freeze(
  new Set([
    'session_established',
    'control_mode_changed',
    'epoch_synced',
    'watchdog_cmd_timeout',
    'estop_latched',
    'estop_cleared',
    'bridge_disconnected',
    'aisle_blockage_injected',
    'aisle_blockage_removed',
    'robot_breakdown_triggered',
    'robot_repaired',
    'all_faults_cleared',
    'policy_changed',
    'fleet_size_changed',
    'benchmark_profile_changed',
  ])
);

function summarizeScan(scan) {
  if (!scan || !Array.isArray(scan.ranges) || scan.ranges.length === 0) {
    return { lidar_min_m: null, lidar_mean_m: null, lidar_valid_rays: 0, lidar_ray_count: 0 };
  }
  let minR = Infinity;
  let sumR = 0;
  let valid = 0;
  for (const r of scan.ranges) {
    if (typeof r === 'number' && Number.isFinite(r) && r >= scan.range_min && r <= scan.range_max) {
      if (r < minR) minR = r;
      sumR += r;
      valid += 1;
    }
  }
  return {
    lidar_min_m: valid > 0 ? Number(minR.toFixed(4)) : null,
    lidar_mean_m: valid > 0 ? Number((sumR / valid).toFixed(4)) : null,
    lidar_valid_rays: valid,
    lidar_ray_count: scan.ranges.length,
  };
}

function captureFleetSnapshot(engine) {
  return engine._canonicalRobots().map((r) => ({
    id: r.id,
    active: Boolean(r.active),
    x: r.x,
    z: r.z,
    yaw: r.yaw,
    speed: r.speed,
    battery: r.battery,
    stage: r.stage,
    control_mode: r.controlMode,
    state_label: r.stateLabel,
    faulted: Boolean(r.faulted),
    boundary_status: r.boundaryStatus,
    carrying: Boolean(r.carrying),
    active_order_id: r.activeOrder ? r.activeOrder.orderId : null,
  }));
}

function captureFleetMetrics(engine) {
  const m = engine.metrics;
  return {
    tasks_completed: m.tasksCompleted,
    orders_released: m.ordersReleased,
    orders_assigned: m.ordersAssigned,
    reroute_events: m.rerouteEvents,
    yield_events: m.yieldEvents,
    overlap_events: m.overlapEvents,
    overlap_pair_ticks: m.overlapPairTicks,
    safety_boundary_violations: m.safetyBoundaryViolations,
    deadlocks_resolved: m.deadlocksResolved,
    active_blockages_count: engine.activeBlockages.size,
    total_distance_m: m.totalDistanceM,
  };
}

export class ExternalExperimentRecorder {
  constructor(engine, options = {}) {
    this.engine = engine;
    this.robotId = options.robotId || 'AMR-01';
    this.includeFullLidar = options.includeFullLidar !== false;
    this.lidarRays = Number(options.lidarRays ?? 90);
    this.recording = false;
    this.startedIso = null;
    this.stoppedIso = null;
    this.initialConfig = null;
    this.initialRobotPose = null;
    this.initialStateSnapshot = null;
    this.startTick = 0;
    this._eventSeq = 0;
    this.commands = [];
    this.ticks = [];
    this.events = [];
    this._lastCollisionBlocked = false;
    this._lastCollisionObstacle = null;
  }

  start({ sessionId = null } = {}) {
    const robot = this.engine.getRobotById(this.robotId);
    if (!robot) throw new RangeError(`Unknown robotId "${this.robotId}"`);

    this.recording = true;
    this.startedIso = new Date().toISOString();
    this.stoppedIso = null;
    this.startTick = this.engine.tickCount;
    this._eventSeq = 0;
    this.commands = [];
    this.ticks = [];
    this.events = [];
    this._lastCollisionBlocked = Boolean(robot.externalControl?.collisionBlocked);
    this._lastCollisionObstacle = robot.externalControl?.collisionObstacleId || null;

    this.initialStateSnapshot = this.engine.exportStateSnapshot();
    this.initialConfig = { ...this.initialStateSnapshot.config };
    this.initialRobotPose = {
      id: robot.id,
      x: robot.x,
      z: robot.z,
      yaw: robot.yaw,
      controlMode: robot.controlMode,
      sessionId: sessionId ?? robot.externalControl.sessionId,
      commandEpoch: robot.externalControl.commandEpoch,
    };

    this.recordEvent({
      type: 'recording_started',
      tick: this.engine.tickCount,
      step_tick: this.engine.tickCount,
      sim_time_sec: Number(this.engine.simTime.toFixed(4)),
      wall_sec: Date.now() / 1000,
      robot_id: this.robotId,
      session_id: sessionId ?? robot.externalControl.sessionId,
      control_mode: robot.controlMode,
      replayable: false,
    });
    return true;
  }

  stop() {
    if (!this.recording) return this.buildArtifact();
    this.stoppedIso = new Date().toISOString();
    this.recordEvent({
      type: 'recording_stopped',
      tick: this.engine.tickCount,
      step_tick: this.engine.tickCount,
      sim_time_sec: Number(this.engine.simTime.toFixed(4)),
      wall_sec: Date.now() / 1000,
      robot_id: this.robotId,
      replayable: false,
    });
    this.recording = false;
    return this.buildArtifact();
  }

  recordCommand(cmdEvent) {
    if (!this.recording) return;
    const rawTick = cmdEvent.tick ?? this.engine.tickCount;
    const stepIndex = Math.max(0, rawTick - this.startTick);
    this._eventSeq += 1;
    this.commands.push({
      event_seq: this._eventSeq,
      step_index: stepIndex,
      rel_tick: stepIndex,
      tick: rawTick,
      sim_time_sec: cmdEvent.sim_time_sec ?? Number(this.engine.simTime.toFixed(4)),
      wall_sec: cmdEvent.wall_sec ?? Date.now() / 1000,
      robot_id: cmdEvent.robot_id || this.robotId,
      session_id: cmdEvent.session_id ?? null,
      command_epoch: cmdEvent.command_epoch ?? null,
      seq: cmdEvent.seq ?? null,
      linear_x: Number(cmdEvent.linear_x ?? 0),
      angular_z: Number(cmdEvent.angular_z ?? 0),
      accepted: Boolean(cmdEvent.accepted),
      reason: String(cmdEvent.reason || 'ok'),
    });
  }

  recordEvent(ev) {
    if (!this.recording) return;
    const rawTick = ev.tick ?? this.engine.tickCount;
    const stepTick =
      ev.step_tick !== undefined
        ? Number(ev.step_tick)
        : (ev.in_step ? Math.max(0, rawTick - 1) : rawTick);
    const stepIndex = Math.max(0, stepTick - this.startTick);
    this._eventSeq += 1;
    const replayable =
      ev.replayable !== undefined
        ? Boolean(ev.replayable)
        : REPLAYABLE_EVENT_TYPES.has(ev.type) && ev.source !== 'engine_internal';
    this.events.push({
      event_seq: this._eventSeq,
      step_index: stepIndex,
      rel_tick: stepIndex,
      tick: rawTick,
      step_tick: stepTick,
      sim_time_sec: ev.sim_time_sec ?? Number(this.engine.simTime.toFixed(4)),
      wall_sec: ev.wall_sec ?? Date.now() / 1000,
      replayable,
      ...ev,
    });
  }

  recordTick(scanOverride = null) {
    if (!this.recording) return;
    const robot = this.engine.getRobotById(this.robotId);
    if (!robot) return;
    const ec = robot.externalControl;
    const rosPose = threePoseToRos(robot.x, robot.z, robot.yaw);
    const scan =
      scanOverride ||
      this.engine.computeRobotLaserScan(this.robotId, { numRays: this.lidarRays });
    const scanSummary = summarizeScan(scan);

    const relTick = Math.max(0, this.engine.tickCount - this.startTick);
    const row = {
      rel_tick: relTick,
      tick: this.engine.tickCount,
      sim_time_sec: this.engine.simTime,
      wall_sec: Number((Date.now() / 1000).toFixed(4)),
      control_mode: robot.controlMode,
      session_id: ec.sessionId,
      command_epoch: ec.commandEpoch,
      estop_active: Boolean(ec.estopActive),
      estop_reason: ec.estopReason || '',
      cmd_timed_out: Boolean(ec.cmdTimedOut),
      rejoining_graph: Boolean(robot.rejoiningGraph),
      faulted: Boolean(robot.faulted),
      state_label: robot.stateLabel,
      stage: robot.stage,
      battery: robot.battery,
      target_linear_x: ec.targetLinearX,
      target_angular_z: ec.targetAngularZ,
      applied_linear_x: ec.appliedLinearX,
      applied_angular_z: ec.appliedAngularZ,
      x_three: robot.x,
      z_three: robot.z,
      yaw_three: robot.yaw,
      x_ros: rosPose.x,
      y_ros: rosPose.y,
      theta_ros: rosPose.yaw,
      speed_mps: robot.speed,
      angular_vel: robot.angularVel || 0,
      collision_blocked: Boolean(ec.collisionBlocked),
      collision_obstacle_id: ec.collisionObstacleId || null,
      boundary_status: robot.boundaryStatus,
      ...scanSummary,
      fleet: captureFleetSnapshot(this.engine),
      fleet_metrics: captureFleetMetrics(this.engine),
    };
    if (this.includeFullLidar && scan && Array.isArray(scan.ranges)) {
      row.lidar_ranges = scan.ranges.map((r) => (r === null ? null : Number(r.toFixed(3))));
    }
    this.ticks.push(row);

    // Emit dedicated non-replayable telemetry observation event on obstacle/boundary block entry
    if (ec.collisionBlocked && (!this._lastCollisionBlocked || ec.collisionObstacleId !== this._lastCollisionObstacle)) {
      this.recordEvent({
        type: 'collision_blocked',
        robot_id: this.robotId,
        obstacle_id: ec.collisionObstacleId,
        x_ros: row.x_ros,
        y_ros: row.y_ros,
        theta_ros: row.theta_ros,
        replayable: false,
      });
    }
    this._lastCollisionBlocked = Boolean(ec.collisionBlocked);
    this._lastCollisionObstacle = ec.collisionObstacleId || null;
  }

  buildArtifact() {
    const acceptedCmds = this.commands.filter((c) => c.accepted).length;
    const rejectedCmds = this.commands.length - acceptedCmds;
    const collisionTicks = this.ticks.filter((t) => t.collision_blocked).length;
    const replayableEvents = this.events.filter((e) => e.replayable).length;
    return {
      schema: EXPERIMENT_RECORD_SCHEMA,
      experimentType: EXPERIMENT_TYPE_EXTERNAL,
      nonBenchmarkNotice:
        'Recorded external ROS 2 experiment (not an internal deterministic Benchmark Lab trial).',
      engineVersion: SIM_VERSION,
      robotId: this.robotId,
      startTick: this.startTick,
      startedIso: this.startedIso,
      stoppedIso: this.stoppedIso || new Date().toISOString(),
      initialConfig: this.initialConfig,
      initialRobotPose: this.initialRobotPose,
      initialStateSnapshot: this.initialStateSnapshot,
      summary: {
        totalTicks: this.ticks.length,
        totalCommands: this.commands.length,
        acceptedCommands: acceptedCmds,
        rejectedCommands: rejectedCmds,
        collisionBlockedTicks: collisionTicks,
        totalAuditEvents: this.events.length,
        replayableEvents,
      },
      commands: this.commands,
      events: this.events,
      ticks: this.ticks,
    };
  }

  exportJsonString(pretty = true) {
    return JSON.stringify(this.buildArtifact(), null, pretty ? 2 : 0);
  }

  exportCsvString() {
    const headers = [
      'experiment_type',
      'rel_tick',
      'tick',
      'sim_time_sec',
      'wall_sec',
      'control_mode',
      'session_id',
      'command_epoch',
      'estop_active',
      'cmd_timed_out',
      'state_label',
      'target_linear_x',
      'target_angular_z',
      'applied_linear_x',
      'applied_angular_z',
      'x_three',
      'z_three',
      'yaw_three',
      'x_ros',
      'y_ros',
      'theta_ros',
      'speed_mps',
      'collision_blocked',
      'collision_obstacle_id',
      'lidar_min_m',
      'lidar_mean_m',
      'lidar_valid_rays',
      'fleet_tasks_completed',
      'fleet_overlap_events',
    ];
    const lines = [headers.join(',')];
    for (const row of this.ticks) {
      const fm = row.fleet_metrics || {};
      const vals = [
        EXPERIMENT_TYPE_EXTERNAL,
        row.rel_tick,
        row.tick,
        Number(row.sim_time_sec).toFixed(4),
        row.wall_sec,
        row.control_mode,
        row.session_id || '',
        row.command_epoch,
        row.estop_active,
        row.cmd_timed_out,
        row.state_label || '',
        Number(row.target_linear_x).toFixed(4),
        Number(row.target_angular_z).toFixed(4),
        Number(row.applied_linear_x).toFixed(4),
        Number(row.applied_angular_z).toFixed(4),
        Number(row.x_three).toFixed(5),
        Number(row.z_three).toFixed(5),
        Number(row.yaw_three).toFixed(5),
        Number(row.x_ros).toFixed(5),
        Number(row.y_ros).toFixed(5),
        Number(row.theta_ros).toFixed(5),
        Number(row.speed_mps).toFixed(4),
        row.collision_blocked,
        row.collision_obstacle_id || '',
        row.lidar_min_m ?? '',
        row.lidar_mean_m ?? '',
        row.lidar_valid_rays,
        fm.tasks_completed ?? '',
        fm.overlap_events ?? '',
      ];
      lines.push(vals.map((v) => `"${String(v).replace(/"/g, '""')}"`).join(','));
    }
    return lines.join('\n') + '\n';
  }
}

/**
 * Deterministic tick-indexed event & command replayer for recorded external ROS 2 experiments.
 *
 * Restores the complete initial simulation state (all robots, missions, orders, batteries,
 * obstacles, PRNG state, and simulation clock), replays all state-changing events and accepted
 * commands in exact causal `event_seq` order per tick with real-time watchdogs disabled, and
 * genuinely executes `WarehouseSimEngine.step(FIXED_DT)` on every tick.
 */
export class ExternalExperimentReplayer {
  constructor(artifact) {
    if (!artifact || artifact.experimentType !== EXPERIMENT_TYPE_EXTERNAL) {
      throw new Error('Invalid external experiment artifact (expected experimentType="external_ros2_recorded").');
    }
    this.artifact = artifact;
    this.robotId = artifact.robotId || 'AMR-01';
    this.hasFullInitialState = Boolean(
      artifact.initialStateSnapshot &&
      artifact.initialStateSnapshot.config &&
      Array.isArray(artifact.initialStateSnapshot.robots)
    );
    this.legacySchemaWarning = this.hasFullInitialState
      ? null
      : `Artifact uses legacy schema "${artifact.schema || 'unknown'}" without initialStateSnapshot or tick-indexed watchdog/epoch events; exact full-state deterministic replay requires schema "${EXPERIMENT_RECORD_SCHEMA}".`;

    this.timelineByStepIndex = new Map();
    this.commandsByRelTick = new Map(); // backward-compatible alias
    this.skippedRejectedCommandsCount = 0;

    const merged = [];
    let fallbackSeq = 0;

    for (const ev of artifact.events || []) {
      const isReplayable =
        ev.replayable !== undefined
          ? Boolean(ev.replayable)
          : REPLAYABLE_EVENT_TYPES.has(ev.type) && ev.source !== 'engine_internal';
      if (!isReplayable) continue;
      const stepIndex = Number(ev.step_index ?? ev.rel_tick ?? 0);
      const seq = Number.isFinite(Number(ev.event_seq)) ? Number(ev.event_seq) : ++fallbackSeq;
      merged.push({ kind: 'event', stepIndex, seq, payload: ev });
    }

    for (const cmd of artifact.commands || []) {
      if (!cmd.accepted) {
        this.skippedRejectedCommandsCount += 1;
        continue;
      }
      const stepIndex = Number(cmd.step_index ?? cmd.rel_tick ?? 0);
      const seq = Number.isFinite(Number(cmd.event_seq)) ? Number(cmd.event_seq) : 1_000_000 + (++fallbackSeq);
      merged.push({ kind: 'command', stepIndex, seq, payload: cmd });
      if (!this.commandsByRelTick.has(stepIndex)) this.commandsByRelTick.set(stepIndex, []);
      this.commandsByRelTick.get(stepIndex).push(cmd);
    }

    merged.sort((a, b) => a.stepIndex - b.stepIndex || a.seq - b.seq);
    for (const item of merged) {
      if (!this.timelineByStepIndex.has(item.stepIndex)) {
        this.timelineByStepIndex.set(item.stepIndex, []);
      }
      this.timelineByStepIndex.get(item.stepIndex).push(item);
    }
  }

  _initializeEngine(existingEngine = null) {
    const cfg = this.artifact.initialStateSnapshot?.config || this.artifact.initialConfig || {
      fleetSize: 5,
      policyKey: 'balanced',
      benchmarkProfile: 'fair',
      scenarioKey: 'normal',
      seed: 42,
      durationSec: 300,
      useScenarioSchedule: false,
    };
    const engine = existingEngine || new WarehouseSimEngine(cfg);
    if (this.hasFullInitialState) {
      engine.restoreStateSnapshot(this.artifact.initialStateSnapshot);
    } else {
      if (existingEngine) engine.reset(cfg);
      const robot = engine.getRobotById(this.robotId);
      const initPose = this.artifact.initialRobotPose;
      if (robot && initPose) {
        robot.x = initPose.x;
        robot.z = initPose.z;
        robot.yaw = initPose.yaw;
        if (initPose.controlMode === 'external') {
          engine.setRobotControlMode(this.robotId, 'external', {
            commandEpoch: Number.isInteger(initPose.commandEpoch) ? initPose.commandEpoch : null,
          });
        }
      }
    }
    engine.setReplayMode(true);
    return engine;
  }

  applyStepInputs(engine, stepIndex) {
    const due = this.timelineByStepIndex.get(stepIndex) || [];
    let eventsApplied = 0;
    let commandsApplied = 0;

    for (const item of due) {
      if (item.kind === 'command') {
        const cmd = item.payload;
        const targetId = cmd.robot_id || this.robotId;
        const robot = engine.getRobotById(targetId);
        if (robot && Number.isInteger(cmd.command_epoch) && cmd.command_epoch > robot.externalControl.commandEpoch) {
          // For legacy v0.4.1 recordings that omitted epoch_synced events, sync only if missing schema snapshot
          if (!this.hasFullInitialState) {
            engine.syncCommandEpoch(targetId, cmd.command_epoch, 'legacy_replay_epoch_sync');
          }
        }
        engine.setExternalVelocityCommand(targetId, {
          linearX: cmd.linear_x,
          angularZ: cmd.angular_z,
          sessionId: cmd.session_id,
          commandEpoch: cmd.command_epoch,
          seq: cmd.seq,
          replayMode: true,
        });
        commandsApplied += 1;
        continue;
      }

      const ev = item.payload;
      const targetId = ev.robot_id || this.robotId;
      eventsApplied += 1;

      switch (ev.type) {
        case 'session_established':
          if (ev.session_id) {
            engine.establishBridgeSession(targetId, {
              sessionId: ev.session_id,
              commandEpoch: Number.isInteger(ev.command_epoch) ? ev.command_epoch : null,
            });
          }
          break;

        case 'control_mode_changed':
          if (ev.control_mode === 'internal' || ev.control_mode === 'external') {
            engine.setRobotControlMode(targetId, ev.control_mode, {
              commandEpoch: Number.isInteger(ev.command_epoch) ? ev.command_epoch : null,
            });
          }
          break;

        case 'epoch_synced':
          if (Number.isInteger(ev.command_epoch)) {
            engine.syncCommandEpoch(targetId, ev.command_epoch, ev.reason || 'replay_epoch_sync');
          }
          break;

        case 'watchdog_cmd_timeout':
          engine.applyReplayWatchdogState(targetId, {
            cmdTimedOut: ev.cmd_timed_out !== undefined ? Boolean(ev.cmd_timed_out) : true,
          });
          break;

        case 'estop_latched':
          engine.triggerEmergencyStop(targetId, ev.reason || 'replayed_estop');
          if (Number.isInteger(ev.command_epoch)) {
            const r = engine.getRobotById(targetId);
            if (r && ev.command_epoch > r.externalControl.commandEpoch) {
              r.externalControl.commandEpoch = ev.command_epoch;
              engine.commandEpochByRobot.set(targetId, ev.command_epoch);
            }
          }
          break;

        case 'estop_cleared':
          engine.clearEmergencyStop(targetId, {
            authorizedBy: ev.authorized_by || 'replay_authorized_reset',
            confirmation: ESTOP_RESET_CONFIRMATION,
          });
          if (Number.isInteger(ev.command_epoch)) {
            const r = engine.getRobotById(targetId);
            if (r && ev.command_epoch > r.externalControl.commandEpoch) {
              r.externalControl.commandEpoch = ev.command_epoch;
              engine.commandEpochByRobot.set(targetId, ev.command_epoch);
            }
          }
          break;

        case 'bridge_disconnected':
          engine.onBridgeDisconnected(targetId, ev.reason || 'replayed_disconnect', null, {
            // Subsequent recorded estop_latched event handles E-STOP explicitly without double-triggering
            suppressEstop: true,
          });
          break;

        case 'aisle_blockage_injected':
          engine.injectAisleBlockage(
            ev.auto_clear_after_sec ?? null,
            ev.corridor_idx ?? null,
            Boolean(ev.strict_no_substitute)
          );
          if (ev.rng_state_after !== undefined && ev.rng_state_after !== null) {
            engine.rng.setState(ev.rng_state_after);
          }
          break;

        case 'aisle_blockage_removed':
          if (ev.corridor_key) {
            engine.removeAisleBlockage(ev.corridor_key, true);
          }
          break;

        case 'robot_breakdown_triggered': {
          const targetRobot = engine.getRobotById(targetId);
          engine.triggerRobotBreakdown(
            targetRobot,
            ev.repair_sec ?? 14.0,
            null,
            Boolean(ev.strict_no_substitute)
          );
          if (ev.rng_state_after !== undefined && ev.rng_state_after !== null) {
            engine.rng.setState(ev.rng_state_after);
          }
          break;
        }

        case 'robot_repaired': {
          const targetRobot = engine.getRobotById(targetId);
          if (targetRobot) engine.repairRobot(targetRobot, true);
          break;
        }

        case 'all_faults_cleared':
          engine.clearAllFaults();
          break;

        case 'policy_changed':
          if (ev.policy_key) engine.setPolicy(ev.policy_key);
          break;

        case 'fleet_size_changed':
          if (ev.fleet_size !== undefined) engine.setFleetSize(ev.fleet_size);
          break;

        case 'benchmark_profile_changed':
          if (ev.benchmark_profile) engine.setBenchmarkProfile(ev.benchmark_profile);
          break;

        default:
          break;
      }
    }

    return { eventsApplied, commandsApplied };
  }

  /**
   * Create a step-by-step live replay controller bound to an existing UI engine instance.
   */
  createLiveStepController(engine) {
    this._initializeEngine(engine);
    const totalTicks = (this.artifact.ticks || []).length;
    const ctrl = {
      replayer: this,
      engine,
      cursor: 0,
      totalTicks,
      finished: totalTicks === 0,
      applyNextTickInputs: () => {
        if (ctrl.cursor >= ctrl.totalTicks) {
          ctrl.finished = true;
          return false;
        }
        this.applyStepInputs(engine, ctrl.cursor);
        ctrl.cursor += 1;
        if (ctrl.cursor >= ctrl.totalTicks) ctrl.finished = true;
        return true;
      },
      finish: () => {
        engine.setReplayMode(false);
        ctrl.finished = true;
      },
    };
    return ctrl;
  }

  runDeterministicReplay() {
    const engine = this._initializeEngine(null);
    const validationErrors = [];
    const hasTicksArray = Array.isArray(this.artifact.ticks);
    const origTicks = hasTicksArray ? this.artifact.ticks : [];
    const totalTicks = origTicks.length;
    const replayedTicks = [];

    // Strict recording metadata & summary validation (v0.5.1)
    if (typeof this.artifact.schema !== 'string' || !this.artifact.schema.trim()) {
      validationErrors.push('missing_metadata_schema: recording lacks schema identifier');
    }
    if (typeof this.artifact.engineVersion !== 'string' || !this.artifact.engineVersion.trim()) {
      validationErrors.push('missing_metadata_engineVersion: recording lacks engineVersion');
    }
    if (typeof this.artifact.robotId !== 'string' || !this.artifact.robotId.trim()) {
      validationErrors.push('missing_metadata_robotId: recording lacks robotId');
    }
    if (!this.artifact.initialConfig || typeof this.artifact.initialConfig !== 'object' || Array.isArray(this.artifact.initialConfig)) {
      validationErrors.push('missing_metadata_initialConfig: recording lacks initialConfig object');
    }
    if (!this.artifact.startedIso || typeof this.artifact.startedIso !== 'string') {
      validationErrors.push('missing_metadata_startedIso: recording lacks startedIso timestamp');
    }
    if (!this.artifact.summary || typeof this.artifact.summary !== 'object' || Array.isArray(this.artifact.summary)) {
      validationErrors.push('missing_summary: recording lacks summary object');
    } else {
      for (const reqField of ['totalTicks', 'totalCommands', 'totalAuditEvents']) {
        if (!Number.isInteger(this.artifact.summary[reqField]) || this.artifact.summary[reqField] < 0) {
          validationErrors.push(`missing_or_invalid_summary_field:${reqField}`);
        }
      }
    }

    if (!Array.isArray(this.artifact.commands)) {
      validationErrors.push('missing_commands_array: recording lacks commands[]');
    } else {
      for (let i = 0; i < this.artifact.commands.length; i++) {
        const cmd = this.artifact.commands[i];
        if (!cmd || typeof cmd !== 'object' || Array.isArray(cmd)) {
          validationErrors.push(`incomplete_command_entry: index=${i} is not an object`);
          break;
        }
        const stepVal = cmd.step_index ?? cmd.rel_tick;
        if (!Number.isInteger(stepVal) || stepVal < 0) {
          validationErrors.push(`incomplete_command_step_index: index=${i}`);
          break;
        }
        if (typeof cmd.linear_x !== 'number' || !Number.isFinite(cmd.linear_x) || typeof cmd.angular_z !== 'number' || !Number.isFinite(cmd.angular_z)) {
          validationErrors.push(`incomplete_command_velocity: index=${i}`);
          break;
        }
        if (typeof cmd.accepted !== 'boolean') {
          validationErrors.push(`incomplete_command_accepted_flag: index=${i}`);
          break;
        }
        if (this.hasFullInitialState && !Number.isInteger(cmd.event_seq)) {
          validationErrors.push(`incomplete_command_event_seq: index=${i}`);
          break;
        }
      }
    }

    if (!Array.isArray(this.artifact.events)) {
      validationErrors.push('missing_events_array: recording lacks events[]');
    } else {
      for (let i = 0; i < this.artifact.events.length; i++) {
        const ev = this.artifact.events[i];
        if (!ev || typeof ev !== 'object' || Array.isArray(ev)) {
          validationErrors.push(`incomplete_event_entry: index=${i} is not an object`);
          break;
        }
        if (typeof ev.type !== 'string' || !ev.type.trim()) {
          validationErrors.push(`incomplete_event_type: index=${i}`);
          break;
        }
        const stepVal = ev.step_index ?? ev.rel_tick;
        if (!Number.isInteger(stepVal) || stepVal < 0) {
          validationErrors.push(`incomplete_event_step_index: index=${i}`);
          break;
        }
        if (this.hasFullInitialState && !Number.isInteger(ev.event_seq)) {
          validationErrors.push(`incomplete_event_event_seq: index=${i}`);
          break;
        }
      }
    }

    if (!hasTicksArray || totalTicks === 0) {
      validationErrors.push('empty_or_missing_ticks: recording contains zero simulation ticks');
    }
    if (!this.hasFullInitialState) {
      validationErrors.push('missing_initial_state_snapshot: recording lacks complete initialStateSnapshot');
    }
    if (
      this.artifact.summary &&
      Number.isFinite(this.artifact.summary.totalTicks) &&
      this.artifact.summary.totalTicks !== totalTicks
    ) {
      validationErrors.push(
        `truncated_ticks_vs_summary: summary.totalTicks=${this.artifact.summary.totalTicks} !== ticks.length=${totalTicks}`
      );
    }
    if (
      this.artifact.summary &&
      Number.isFinite(this.artifact.summary.totalCommands) &&
      Array.isArray(this.artifact.commands) &&
      this.artifact.summary.totalCommands !== this.artifact.commands.length
    ) {
      validationErrors.push(
        `truncated_commands_vs_summary: summary.totalCommands=${this.artifact.summary.totalCommands} !== commands.length=${this.artifact.commands.length}`
      );
    }
    if (
      this.artifact.summary &&
      Number.isFinite(this.artifact.summary.totalAuditEvents) &&
      Array.isArray(this.artifact.events) &&
      this.artifact.summary.totalAuditEvents !== this.artifact.events.length
    ) {
      validationErrors.push(
        `truncated_events_vs_summary: summary.totalAuditEvents=${this.artifact.summary.totalAuditEvents} !== events.length=${this.artifact.events.length}`
      );
    }
    if (this.hasFullInitialState && !this.artifact.stoppedIso) {
      validationErrors.push('incomplete_recording: missing stoppedIso termination timestamp');
    }
    for (const [stepIdx] of this.timelineByStepIndex.entries()) {
      if (stepIdx > totalTicks || (stepIdx === totalTicks && totalTicks === 0)) {
        validationErrors.push(`truncated_ticks_before_scheduled_input: step_index=${stepIdx} exceeds ticks.length=${totalTicks}`);
        break;
      }
    }

    let replayedEventsCount = 0;
    let replayedCommandsCount = 0;
    let incompleteTickCount = 0;

    let maxPositionErrorM = 0;
    let maxRosPositionErrorM = 0;
    let maxYawErrorRad = 0;
    let maxRosYawErrorRad = 0;
    let maxLinearVelErrorMps = 0;
    let maxAngularVelErrorRadS = 0;
    let robotStateMismatches = 0;
    let collisionEventMismatches = 0;
    let fleetMaxPositionErrorM = 0;
    let fleetMaxYawErrorRad = 0;
    let fleetMaxBatteryError = 0;
    let fleetStateMismatches = 0;
    let fleetMetricMismatches = 0;

    const mismatchSamples = {
      robotState: [],
      collision: [],
      fleetState: [],
      fleetMetrics: [],
    };

    for (let rt = 0; rt < totalTicks; rt++) {
      const applied = this.applyStepInputs(engine, rt);
      replayedEventsCount += applied.eventsApplied;
      replayedCommandsCount += applied.commandsApplied;

      // Genuine full two-phase swept-OBB simulation step (never copying stored positions!)
      engine.step(FIXED_DT);

      const r = engine.getRobotById(this.robotId);
      const ec = r.externalControl;
      const rosPose = threePoseToRos(r.x, r.z, r.yaw);
      const fleetSnap = captureFleetSnapshot(engine);
      const fleetMetrics = captureFleetMetrics(engine);

      const repRow = {
        rel_tick: rt + 1,
        tick: engine.tickCount,
        sim_time_sec: engine.simTime,
        control_mode: r.controlMode,
        session_id: ec.sessionId,
        command_epoch: ec.commandEpoch,
        estop_active: Boolean(ec.estopActive),
        estop_reason: ec.estopReason || '',
        cmd_timed_out: Boolean(ec.cmdTimedOut),
        rejoining_graph: Boolean(r.rejoiningGraph),
        faulted: Boolean(r.faulted),
        state_label: r.stateLabel,
        stage: r.stage,
        battery: r.battery,
        x_three: r.x,
        z_three: r.z,
        yaw_three: r.yaw,
        x_ros: rosPose.x,
        y_ros: rosPose.y,
        theta_ros: rosPose.yaw,
        applied_linear_x: ec.appliedLinearX,
        applied_angular_z: ec.appliedAngularZ,
        collision_blocked: Boolean(ec.collisionBlocked),
        collision_obstacle_id: ec.collisionObstacleId || null,
        boundary_status: r.boundaryStatus,
        fleet: fleetSnap,
        fleet_metrics: fleetMetrics,
      };
      replayedTicks.push(repRow);

      // Compare against original recorded tick
      const o = origTicks[rt];
      if (!o || typeof o !== 'object') {
        incompleteTickCount += 1;
        if (validationErrors.length < 10) validationErrors.push(`missing_tick_object: rel_tick=${rt + 1}`);
        continue;
      }

      // Structural completeness checks on every tick row
      const tickIssues = [];
      if (o.rel_tick !== undefined && o.rel_tick !== rt + 1) {
        tickIssues.push(`non_contiguous_rel_tick:${o.rel_tick}!=${rt + 1}`);
      }
      if (o.tick !== undefined && o.tick !== engine.tickCount) {
        tickIssues.push(`tick_index_gap:${o.tick}!=${engine.tickCount}`);
      }
      const requiredNumeric = [
        'x_three',
        'z_three',
        'yaw_three',
        'x_ros',
        'y_ros',
        'theta_ros',
        'applied_linear_x',
        'applied_angular_z',
      ];
      for (const nf of requiredNumeric) {
        if (typeof o[nf] !== 'number' || !Number.isFinite(o[nf])) {
          tickIssues.push(`invalid_${nf}:${o[nf]}`);
        }
      }
      if (this.hasFullInitialState) {
        if (!Array.isArray(o.fleet) || o.fleet.length !== engine.robots.length) {
          tickIssues.push(`incomplete_fleet_snapshot:${Array.isArray(o.fleet) ? o.fleet.length : 'missing'}!=${engine.robots.length}`);
        }
        if (!o.fleet_metrics || typeof o.fleet_metrics !== 'object') {
          tickIssues.push('missing_fleet_metrics');
        }
      }
      if (tickIssues.length > 0) {
        incompleteTickCount += 1;
        if (validationErrors.length < 10) {
          validationErrors.push(`incomplete_tick_${rt + 1}:${tickIssues.join(',')}`);
        }
      }

      const posErr = Math.hypot((repRow.x_three || 0) - (o.x_three || 0), (repRow.z_three || 0) - (o.z_three || 0));
      const rosPosErr = Math.hypot((repRow.x_ros || 0) - (o.x_ros || 0), (repRow.y_ros || 0) - (o.y_ros || 0));
      const yawErr = wrappedAngularDistance(repRow.yaw_three || 0, o.yaw_three || 0);
      const rosYawErr = wrappedAngularDistance(repRow.theta_ros || 0, o.theta_ros || 0);
      const linErr = Math.abs((repRow.applied_linear_x || 0) - (o.applied_linear_x || 0));
      const angErr = Math.abs((repRow.applied_angular_z || 0) - (o.applied_angular_z || 0));

      if (posErr > maxPositionErrorM) maxPositionErrorM = posErr;
      if (rosPosErr > maxRosPositionErrorM) maxRosPositionErrorM = rosPosErr;
      if (yawErr > maxYawErrorRad) maxYawErrorRad = yawErr;
      if (rosYawErr > maxRosYawErrorRad) maxRosYawErrorRad = rosYawErr;
      if (linErr > maxLinearVelErrorMps) maxLinearVelErrorMps = linErr;
      if (angErr > maxAngularVelErrorRadS) maxAngularVelErrorRadS = angErr;

      // Robot state validation
      const stateDiffs = [];
      if (o.control_mode !== undefined && repRow.control_mode !== o.control_mode) {
        stateDiffs.push(`control_mode:${repRow.control_mode}!=${o.control_mode}`);
      }
      if (o.estop_active !== undefined && repRow.estop_active !== Boolean(o.estop_active)) {
        stateDiffs.push(`estop_active:${repRow.estop_active}!=${o.estop_active}`);
      }
      if (o.estop_reason !== undefined && (repRow.estop_reason || '') !== (o.estop_reason || '')) {
        stateDiffs.push(`estop_reason:${repRow.estop_reason}!=${o.estop_reason}`);
      }
      if (o.cmd_timed_out !== undefined && repRow.cmd_timed_out !== Boolean(o.cmd_timed_out)) {
        stateDiffs.push(`cmd_timed_out:${repRow.cmd_timed_out}!=${o.cmd_timed_out}`);
      }
      if (o.rejoining_graph !== undefined && repRow.rejoining_graph !== Boolean(o.rejoining_graph)) {
        stateDiffs.push(`rejoining_graph:${repRow.rejoining_graph}!=${o.rejoining_graph}`);
      }
      if (o.faulted !== undefined && repRow.faulted !== Boolean(o.faulted)) {
        stateDiffs.push(`faulted:${repRow.faulted}!=${o.faulted}`);
      }
      if (o.state_label !== undefined && repRow.state_label !== o.state_label) {
        stateDiffs.push(`state_label:${repRow.state_label}!=${o.state_label}`);
      }
      if (o.stage !== undefined && repRow.stage !== o.stage) {
        stateDiffs.push(`stage:${repRow.stage}!=${o.stage}`);
      }
      if (o.boundary_status !== undefined && repRow.boundary_status !== o.boundary_status) {
        stateDiffs.push(`boundary_status:${repRow.boundary_status}!=${o.boundary_status}`);
      }
      if (stateDiffs.length > 0) {
        robotStateMismatches += 1;
        if (mismatchSamples.robotState.length < 5) {
          mismatchSamples.robotState.push({ rel_tick: repRow.rel_tick, diffs: stateDiffs });
        }
      }

      // Collision & obstacle validation
      const collDiffs = [];
      if (o.collision_blocked !== undefined && repRow.collision_blocked !== Boolean(o.collision_blocked)) {
        collDiffs.push(`collision_blocked:${repRow.collision_blocked}!=${o.collision_blocked}`);
      }
      if (o.collision_obstacle_id !== undefined && (repRow.collision_obstacle_id || null) !== (o.collision_obstacle_id || null)) {
        collDiffs.push(`collision_obstacle_id:${repRow.collision_obstacle_id}!=${o.collision_obstacle_id}`);
      }
      if (o.fleet_metrics) {
        if (repRow.fleet_metrics.overlap_events !== o.fleet_metrics.overlap_events) {
          collDiffs.push(`overlap_events:${repRow.fleet_metrics.overlap_events}!=${o.fleet_metrics.overlap_events}`);
        }
        if (repRow.fleet_metrics.overlap_pair_ticks !== o.fleet_metrics.overlap_pair_ticks) {
          collDiffs.push(`overlap_pair_ticks:${repRow.fleet_metrics.overlap_pair_ticks}!=${o.fleet_metrics.overlap_pair_ticks}`);
        }
        if (repRow.fleet_metrics.safety_boundary_violations !== o.fleet_metrics.safety_boundary_violations) {
          collDiffs.push(`safety_violations:${repRow.fleet_metrics.safety_boundary_violations}!=${o.fleet_metrics.safety_boundary_violations}`);
        }
      }
      if (collDiffs.length > 0) {
        collisionEventMismatches += 1;
        if (mismatchSamples.collision.length < 5) {
          mismatchSamples.collision.push({ rel_tick: repRow.rel_tick, diffs: collDiffs });
        }
      }

      // Fleet-wide pose, battery & state validation across all robots
      if (Array.isArray(o.fleet)) {
        const repById = new Map(repRow.fleet.map((fr) => [fr.id, fr]));
        for (const origR of o.fleet) {
          const repR = repById.get(origR.id);
          if (!repR) {
            fleetStateMismatches += 1;
            continue;
          }
          const fpErr = Math.hypot(repR.x - origR.x, repR.z - origR.z);
          const fyErr = wrappedAngularDistance(repR.yaw, origR.yaw);
          const fbErr = Math.abs(repR.battery - origR.battery);
          if (fpErr > fleetMaxPositionErrorM) fleetMaxPositionErrorM = fpErr;
          if (fyErr > fleetMaxYawErrorRad) fleetMaxYawErrorRad = fyErr;
          if (fbErr > fleetMaxBatteryError) fleetMaxBatteryError = fbErr;

          if (
            repR.active !== Boolean(origR.active) ||
            repR.stage !== origR.stage ||
            repR.control_mode !== origR.control_mode ||
            repR.state_label !== origR.state_label ||
            repR.faulted !== Boolean(origR.faulted) ||
            repR.carrying !== Boolean(origR.carrying) ||
            (repR.active_order_id || null) !== (origR.active_order_id || null)
          ) {
            fleetStateMismatches += 1;
            if (mismatchSamples.fleetState.length < 5) {
              mismatchSamples.fleetState.push({
                rel_tick: repRow.rel_tick,
                robot_id: origR.id,
                expected: origR.state_label,
                actual: repR.state_label,
              });
            }
          }
        }
      }

      // Fleet-wide behavioral metrics validation
      if (o.fleet_metrics) {
        const fm = o.fleet_metrics;
        const rfm = repRow.fleet_metrics;
        const metricKeys = [
          'tasks_completed',
          'orders_released',
          'orders_assigned',
          'reroute_events',
          'yield_events',
          'overlap_events',
          'overlap_pair_ticks',
          'deadlocks_resolved',
          'active_blockages_count',
        ];
        for (const k of metricKeys) {
          if (fm[k] !== undefined && rfm[k] !== fm[k]) {
            fleetMetricMismatches += 1;
            if (mismatchSamples.fleetMetrics.length < 5) {
              mismatchSamples.fleetMetrics.push({ rel_tick: repRow.rel_tick, metric: k, expected: fm[k], actual: rfm[k] });
            }
          }
        }
      }
    }

    const robot = engine.getRobotById(this.robotId);
    const tol = 1e-5;
    const deterministicMatch =
      totalTicks > 0 &&
      this.hasFullInitialState &&
      validationErrors.length === 0 &&
      incompleteTickCount === 0 &&
      replayedTicks.length === totalTicks &&
      maxPositionErrorM <= tol &&
      maxRosPositionErrorM <= tol &&
      maxYawErrorRad <= tol &&
      maxRosYawErrorRad <= tol &&
      maxLinearVelErrorMps <= tol &&
      maxAngularVelErrorRadS <= tol &&
      robotStateMismatches === 0 &&
      collisionEventMismatches === 0 &&
      fleetMaxPositionErrorM <= tol &&
      fleetMaxYawErrorRad <= tol &&
      fleetMaxBatteryError <= tol &&
      fleetStateMismatches === 0 &&
      fleetMetricMismatches === 0;

    return {
      experimentType: 'external_ros2_replayed',
      schemaVersion: this.artifact.schema || 'unknown',
      hasFullInitialState: this.hasFullInitialState,
      legacySchemaWarning: this.legacySchemaWarning,
      validationErrors,
      incompleteTickCount,
      totalTicks: replayedTicks.length,
      replayedEventsCount,
      replayedCommandsCount,
      skippedRejectedCommandsCount: this.skippedRejectedCommandsCount,
      ticks: replayedTicks,
      finalPoseThree: { x: robot.x, z: robot.z, yaw: robot.yaw },
      maxPositionErrorM,
      maxRosPositionErrorM,
      maxYawErrorRad,
      maxRosYawErrorRad,
      maxLinearVelErrorMps,
      maxAngularVelErrorRadS,
      robotStateMismatches,
      collisionEventMismatches,
      fleetMaxPositionErrorM,
      fleetMaxYawErrorRad,
      fleetMaxBatteryError,
      fleetStateMismatches,
      fleetMetricMismatches,
      mismatchSamples,
      deterministicMatch,
    };
  }
}
