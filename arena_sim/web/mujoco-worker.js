/**
 * Dedicated ES-Module Web Worker for Arena Sim soft-contact benches.
 *
 * Executes the self-hosted, SHA-256-pinned Apache-2.0 @mujoco/mujoco@4.1.0 WASM
 * runtime completely client-side with zero external network requests. Spawned strictly
 * lazily when the user activates or steps a Soft-Contact Focus Bench.
 */

import loadMujoco from './vendor/mujoco/mujoco.js';

const MIN_SUBSTEPS = 1;
const MAX_SUBSTEPS = 2000;
const RAD_TO_DEG = 180.0 / Math.PI;

const NUMERIC_CMD_KEYS = new Set([
  'lift_force_n',
  'gate_force_n',
  'gate_stroke_mm',
  'lateral_offset_mm',
  'approach_speed_m_s',
  'surface_mu',
  'curb_height_mm',
]);

let mujoco = null;
let mujocoInitPromise = null;
let mujocoVersion = '4.1.0';
let contactForceBuf = null;

let activeBenchId = '';
let activeSpec = null;
let model = null;
let data = null;
let baseBodyMass = null;
let baseBodyInertia = null;
let baseGeomFriction = null;
let ids = null;

let robotParams = {};
let lastCmd = {};

let stepCount = 0;
let peakForceN = 0.0;
let peakGatePinchN = 0.0;
let peakScoopFloorN = 0.0;
let peakCurbForceN = 0.0;
let maxInsertDepthMm = 0.0;
let contactForceN = 0.0;
let compressionMm = 0.0;
let displacementMm = 0.0;
let yawKickDeg = 0.0;
let slipRatio = 0.0;
let tipDeg = 0.0;
let chassisSpeedMS = 0.0;
let activeContacts = 0;
let activeHazards = [];
let allFinite = true;

let tireZ0 = 0.0;
let tireX0 = 0.0;
let plushPos0 = [0.0, 0.0];

let messageQueue = Promise.resolve();

function clamp(val, minVal, maxVal) {
  return Math.max(minVal, Math.min(maxVal, val));
}

function roundTo(val, digits) {
  if (!Number.isFinite(val)) {
    return 0.0;
  }
  const factor = Math.pow(10, digits);
  return Math.round(val * factor) / factor;
}

function finiteOr(val, fallback) {
  if (val === null || val === undefined || typeof val === 'boolean') {
    return fallback;
  }
  const num = Number(val);
  return Number.isFinite(num) ? num : fallback;
}

function isArrayAllFinite(arr) {
  if (!arr) return true;
  for (let i = 0; i < arr.length; i += 1) {
    if (!Number.isFinite(arr[i])) {
      return false;
    }
  }
  return true;
}

function quatTiltDeg(q, offset) {
  const x = Number(q[offset + 1] || 0.0);
  const y = Number(q[offset + 2] || 0.0);
  const zz = clamp(1.0 - 2.0 * (x * x + y * y), -1.0, 1.0);
  return Math.acos(zz) * RAD_TO_DEG;
}

function quatYawDeg(q, offset) {
  const w = Number(q[offset] || 1.0);
  const x = Number(q[offset + 1] || 0.0);
  const y = Number(q[offset + 2] || 0.0);
  const z = Number(q[offset + 3] || 0.0);
  const sinyCosp = 2.0 * (w * z + x * y);
  const cosyCosp = 1.0 - 2.0 * (y * y + z * z);
  return Math.atan2(sinyCosp, cosyCosp) * RAD_TO_DEG;
}

function getObjTypeValue(enumEntry, fallbackNum) {
  if (typeof enumEntry === 'number') {
    return enumEntry;
  }
  if (enumEntry && typeof enumEntry.value === 'number') {
    return enumEntry.value;
  }
  return fallbackNum;
}

async function ensureMujoco() {
  if (!mujoco) {
    if (!mujocoInitPromise) {
      mujocoInitPromise = loadMujoco({
        locateFile: (file) => new URL('./vendor/mujoco/' + file, import.meta.url).href,
      }).then((mod) => {
        mujoco = mod;
        try {
          if (typeof mujoco.mj_versionString === 'function') {
            const ver = String(mujoco.mj_versionString() || '').trim();
            if (ver) {
              mujocoVersion = ver;
            }
          }
        } catch (_) {
          mujocoVersion = '4.1.0';
        }
        return mujoco;
      });
    }
    await mujocoInitPromise;
  }
  if (!contactForceBuf && typeof mujoco.DoubleBuffer === 'function') {
    contactForceBuf = new mujoco.DoubleBuffer(6);
  }
  return mujoco;
}

function disposeBench() {
  if (data) {
    try {
      data.delete();
    } catch (_) {
      // Ignore cleanup errors on already-freed handles.
    }
    data = null;
  }
  if (model) {
    try {
      model.delete();
    } catch (_) {
      // Ignore cleanup errors on already-freed handles.
    }
    model = null;
  }
  activeBenchId = '';
  activeSpec = null;
  baseBodyMass = null;
  baseBodyInertia = null;
  baseGeomFriction = null;
  ids = null;
  robotParams = {};
  lastCmd = {};
}

function parseSpec(specInput, benchId) {
  let parsed = {};
  if (specInput && typeof specInput === 'object') {
    parsed = specInput;
  } else if (typeof specInput === 'string' && specInput.trim().length > 0) {
    try {
      const obj = JSON.parse(specInput);
      if (obj && typeof obj === 'object') {
        parsed = obj;
      }
    } catch (_) {
      parsed = {};
    }
  }
  const defaultThresholds = {
    tire_acquisition_bench: {
      min_lift_height_mm: 12.0,
      lift_stall_force_n: 2.8,
      pinch_force_limit_n: 15.0,
      max_lateral_offset_mm: 22.0,
      max_tire_tilt_deg: 18.0,
    },
    plush_obstacle_contact_bench: {
      plush_force_limit_n: 18.0,
      plush_yaw_kick_limit_deg: 10.0,
      plush_wedge_speed_m_s: 0.70,
    },
    drivetrain_traction_curb_bench: {
      slip_ratio_limit: 0.35,
      tip_angle_limit_deg: 9.0,
      curb_impact_force_limit_n: 45.0,
    },
    flat_floor_tire_acquisition_bench: {
      min_lift_height_mm: 12.0,
      lift_stall_force_n: 2.8,
      pinch_force_limit_n: 15.0,
      max_lateral_offset_mm: 20.0,
      max_tire_push_mm: 38.0,
      scoop_bind_force_n: 12.0,
      min_approach_mm: 45.0,
      max_tire_tilt_deg: 18.0,
    },
    bore_mandrel_fork_bench: {
      min_lift_height_mm: 12.0,
      lift_stall_force_n: 4.2,
      shoe_overclamp_force_n: 18.0,
      max_lateral_offset_mm: 16.0,
      min_insert_depth_mm: 20.0,
      max_tire_tilt_deg: 18.0,
    },
  };
  const fallbackDefaultCmd = {
    lift_force_n: benchId === 'bore_mandrel_fork_bench' ? 10.0 : 8.0,
    gate_force_n: benchId === 'bore_mandrel_fork_bench' ? 6.0 : 4.0,
    gate_stroke_mm: 54.0,
    lateral_offset_mm: benchId === 'plush_obstacle_contact_bench' ? 15.0 : 0.0,
    approach_speed_m_s:
      benchId === 'plush_obstacle_contact_bench'
        ? 0.25
        : (benchId === 'flat_floor_tire_acquisition_bench' || benchId === 'bore_mandrel_fork_bench' ? 0.22 : 0.30),
    surface_mu:
      benchId === 'flat_floor_tire_acquisition_bench' || benchId === 'bore_mandrel_fork_bench' ? 0.65 : 0.35,
    curb_height_mm: 0.0,
    max_torque_mode: false,
  };
  const thr =
    parsed.hazard_thresholds && typeof parsed.hazard_thresholds === 'object'
      ? parsed.hazard_thresholds
      : (defaultThresholds[benchId] || {});
  const dc =
    parsed.default_command && typeof parsed.default_command === 'object'
      ? { ...fallbackDefaultCmd, ...parsed.default_command }
      : fallbackDefaultCmd;
  const rp =
    parsed.robot_params && typeof parsed.robot_params === 'object'
      ? structuredClone(parsed.robot_params)
      : {};

  return {
    id: String(parsed.id || benchId || ''),
    workpiece_body_name: String(parsed.workpiece_body_name || ''),
    hazard_thresholds: thr,
    default_command: dc,
    robot_params: rp,
    timestep_s: clamp(finiteOr(parsed.timestep_s, 0.002), 0.0005, 0.01),
    substeps_per_tick: clamp(
      Math.round(finiteOr(parsed.substeps_per_tick, 25)),
      MIN_SUBSTEPS,
      MAX_SUBSTEPS
    ),
  };
}

function compileXmlModel(mod, benchId, xmlText) {
  if (mod.MjModel && typeof mod.MjModel.from_xml_string === 'function') {
    return mod.MjModel.from_xml_string(xmlText);
  }
  const workingDir = '/working';
  const safeName = String(benchId || 'bench').replace(/[^a-zA-Z0-9_-]/g, '_');
  const vfsPath = `${workingDir}/${safeName}.xml`;
  if (mod.FS) {
    try {
      mod.FS.mkdir(workingDir);
    } catch (_) {
      // Directory already exists.
    }
    mod.FS.writeFile(vfsPath, xmlText);
    if (mod.MjModel && typeof mod.MjModel.mj_loadXML === 'function') {
      return mod.MjModel.mj_loadXML(vfsPath);
    }
    if (mod.MjModel && typeof mod.MjModel.loadFromXML === 'function') {
      return mod.MjModel.loadFromXML(vfsPath);
    }
  }
  throw new Error('No supported MuJoCo XML loader found in WASM module');
}

function cacheBenchIds(mod, compiledModel, benchId) {
  const objBody = getObjTypeValue(mod.mjtObj && mod.mjtObj.mjOBJ_BODY, 1);
  const objJoint = getObjTypeValue(mod.mjtObj && mod.mjtObj.mjOBJ_JOINT, 3);
  const objGeom = getObjTypeValue(mod.mjtObj && mod.mjtObj.mjOBJ_GEOM, 5);
  const objActuator = getObjTypeValue(mod.mjtObj && mod.mjtObj.mjOBJ_ACTUATOR, 19);
  const objSensor = getObjTypeValue(mod.mjtObj && mod.mjtObj.mjOBJ_SENSOR, 20);

  const bodyId = (name) => Number(mod.mj_name2id(compiledModel, objBody, name));
  const geomId = (name) => Number(mod.mj_name2id(compiledModel, objGeom, name));
  const actId = (name) => Number(mod.mj_name2id(compiledModel, objActuator, name));
  const jntQposAdr = (name) => {
    const jid = Number(mod.mj_name2id(compiledModel, objJoint, name));
    return jid >= 0 ? Number(compiledModel.jnt_qposadr[jid]) : -1;
  };
  const jntDofAdr = (name) => {
    const jid = Number(mod.mj_name2id(compiledModel, objJoint, name));
    return jid >= 0 ? Number(compiledModel.jnt_dofadr[jid]) : -1;
  };
  const sensorAdr = (name) => {
    const sid = Number(mod.mj_name2id(compiledModel, objSensor, name));
    return sid >= 0 ? Number(compiledModel.sensor_adr[sid]) : -1;
  };

  if (benchId === 'tire_acquisition_bench') {
    const tireFrictionGids = [
      'pit_bench_plinth_col',
      'spare_tire_col',
      'source_rail_left_col',
      'source_rail_right_col',
      'dest_rail_left_col',
      'dest_rail_right_col',
    ]
      .map((name) => geomId(name))
      .filter((gid) => gid >= 0);
    return {
      spareTireBid: bodyId('spare_tire'),
      gateBid: bodyId('front_retention_gate'),
      tireFrictionGids,
      forkLateralQadr: jntQposAdr('fork_lateral_y'),
      forkLiftQadr: jntQposAdr('fork_lift_z'),
      gateStrokeQadr: jntQposAdr('gate_stroke_slide'),
      actForkLateral: actId('fork_lateral_servo'),
      actForkApproach: actId('fork_approach_servo'),
      actForkLift: actId('fork_lift_motor'),
      actGatePinch: actId('gate_pinch_motor'),
    };
  }
  if (benchId === 'plush_obstacle_contact_bench') {
    const plushCoreBid = bodyId('plush_core');
    const plushFrontBid = bodyId('plush_front_cushion');
    const plushSideBid = bodyId('plush_side_cushion');
    return {
      robotBumperBid: bodyId('robot_bumper_chassis'),
      plushCoreBid,
      plushBids: new Set([plushCoreBid, plushFrontBid, plushSideBid]),
      plushFrontCompressQadr: jntQposAdr('plush_front_compress'),
      plushSideCompressQadr: jntQposAdr('plush_side_compress'),
      chassisYawQadr: jntQposAdr('chassis_yaw_hinge'),
      plushYawQadr: jntQposAdr('plush_yaw_hinge'),
      actChassisDrive: actId('chassis_drive_vel'),
      actChassisLateral: actId('chassis_lateral_servo'),
    };
  }
  if (benchId === 'drivetrain_traction_curb_bench') {
    const chassisBid = bodyId('robot_chassis');
    const leftWheelBid = bodyId('left_drive_wheel');
    const rightWheelBid = bodyId('right_drive_wheel');
    const leftWheelColGid = geomId('left_wheel_col');
    return {
      chassisBid,
      curbBid: bodyId('divider_curb'),
      robotBids: new Set([chassisBid, leftWheelBid, rightWheelBid]),
      floorSlabGid: geomId('arena_floor_slab_col'),
      leftWheelColGid,
      rightWheelColGid: geomId('right_wheel_col'),
      mjcfWheelR: leftWheelColGid >= 0 ? Number(compiledModel.geom_size[leftWheelColGid * 3]) : 0.04,
      leftWheelDadr: jntDofAdr('left_wheel_hinge'),
      rightWheelDadr: jntDofAdr('right_wheel_hinge'),
      actLeftWheel: actId('left_wheel_motor'),
      actRightWheel: actId('right_wheel_motor'),
      actCurbHeight: actId('curb_height_servo'),
      chassisVelSadr: sensorAdr('chassis_vel'),
    };
  }
  if (benchId === 'flat_floor_tire_acquisition_bench') {
    const tireFrictionGids = [];
    const plinthGid = geomId('bare_floor_plinth_col');
    if (plinthGid >= 0) {
      tireFrictionGids.push(plinthGid);
    }
    for (let i = 0; i < 12; i += 1) {
      const segName = `spare_tire_seg_${String(i).padStart(2, '0')}_col`;
      const sgid = geomId(segName);
      if (sgid >= 0) {
        tireFrictionGids.push(sgid);
      }
    }
    return {
      spareTireBid: bodyId('spare_tire'),
      gateBid: bodyId('front_retention_gate'),
      scoopBid: bodyId('scoop_spring_wedge'),
      rootBid: bodyId('flat_floor_tire_acquisition_bench_root'),
      seamBid: bodyId('floor_seam_lip'),
      tireFrictionGids,
      forkLateralQadr: jntQposAdr('fork_lateral_y'),
      forkApproachQadr: jntQposAdr('fork_approach_x'),
      forkLiftQadr: jntQposAdr('fork_lift_z'),
      gateStrokeQadr: jntQposAdr('gate_stroke_slide'),
      actForkLateral: actId('fork_lateral_servo'),
      actForkApproach: actId('fork_approach_servo'),
      actForkLift: actId('fork_lift_motor'),
      actGatePinch: actId('gate_pinch_motor'),
      actSeamHeight: actId('seam_height_servo'),
    };
  }
  if (benchId === 'bore_mandrel_fork_bench') {
    const tireFrictionGids = [];
    const plinthGid = geomId('bare_floor_plinth_col');
    if (plinthGid >= 0) {
      tireFrictionGids.push(plinthGid);
    }
    for (let i = 0; i < 12; i += 1) {
      const segName = `spare_tire_seg_${String(i).padStart(2, '0')}_col`;
      const sgid = geomId(segName);
      if (sgid >= 0) {
        tireFrictionGids.push(sgid);
      }
    }
    const shoeBids = new Set([
      bodyId('mandrel_shoe_0'),
      bodyId('mandrel_shoe_1'),
      bodyId('mandrel_shoe_2'),
    ]);
    return {
      spareTireBid: bodyId('spare_tire'),
      shoeBids,
      tireFrictionGids,
      mandrelLateralQadr: jntQposAdr('mandrel_lateral_y'),
      mandrelLiftQadr: jntQposAdr('mandrel_lift_z'),
      mandrelLiftDadr: jntDofAdr('mandrel_lift_z'),
      actMandrelLateral: actId('mandrel_lateral_servo'),
      actMandrelLift: actId('mandrel_lift_motor'),
      actShoe0: actId('shoe_0_clamp_motor'),
      actShoe1: actId('shoe_1_clamp_motor'),
      actShoe2: actId('shoe_2_clamp_motor'),
    };
  }
  return {};
}

function refreshModelConstants() {
  if (!mujoco || !model || !data || typeof mujoco.mj_setConst !== 'function') {
    return;
  }
  const savedTime = Number(data.time || 0.0);
  const savedQpos = data.qpos ? Float64Array.from(data.qpos) : null;
  const savedQvel = data.qvel ? Float64Array.from(data.qvel) : null;
  const savedAct = data.act && data.act.length > 0 ? Float64Array.from(data.act) : null;
  const savedCtrl = data.ctrl && data.ctrl.length > 0 ? Float64Array.from(data.ctrl) : null;
  mujoco.mj_setConst(model, data);
  data.time = savedTime;
  if (savedQpos && data.qpos) data.qpos.set(savedQpos);
  if (savedQvel && data.qvel) data.qvel.set(savedQvel);
  if (savedAct && data.act) data.act.set(savedAct);
  if (savedCtrl && data.ctrl) data.ctrl.set(savedCtrl);
  mujoco.mj_forward(model, data);
}

function applyRobotParams(nextParams) {
  if (!model || !ids) return;
  if (nextParams && typeof nextParams === 'object') {
    robotParams = structuredClone(nextParams);
  }
  if (baseBodyMass) {
    model.body_mass.set(baseBodyMass);
  }
  if (baseBodyInertia && model.body_inertia) {
    model.body_inertia.set(baseBodyInertia);
  }
  if (baseGeomFriction) {
    model.geom_friction.set(baseGeomFriction);
  }
  let massChanged = false;

  if (activeBenchId === 'plush_obstacle_contact_bench') {
    const rawM = robotParams.total_mass_kg;
    if (typeof rawM === 'number' && Number.isFinite(rawM) && rawM > 0.1 && ids.robotBumperBid >= 1) {
      model.body_mass[ids.robotBumperBid] = rawM;
      massChanged = true;
    }
  } else if (activeBenchId === 'drivetrain_traction_curb_bench') {
    const rawM = robotParams.total_mass_kg;
    if (typeof rawM === 'number' && Number.isFinite(rawM) && rawM > 0.2 && ids.chassisBid >= 1) {
      model.body_mass[ids.chassisBid] = Math.max(0.2, rawM - 0.072);
      massChanged = true;
    }
    const rawMu = robotParams.surface_mu;
    if (typeof rawMu === 'number' && Number.isFinite(rawMu) && rawMu > 0.01) {
      for (const gid of [ids.floorSlabGid, ids.leftWheelColGid, ids.rightWheelColGid]) {
        if (gid >= 0) {
          model.geom_friction[gid * 3] = rawMu;
        }
      }
    }
  } else if (
    activeBenchId === 'tire_acquisition_bench' ||
    activeBenchId === 'flat_floor_tire_acquisition_bench' ||
    activeBenchId === 'bore_mandrel_fork_bench'
  ) {
    const rawTm = robotParams.tire_mass_g;
    if (
      typeof rawTm === 'number' &&
      Number.isFinite(rawTm) &&
      ids.spareTireBid >= 1 &&
      baseBodyMass &&
      baseBodyMass[ids.spareTireBid] > 1e-6
    ) {
      const tireKg = clamp(rawTm * 0.001, 0.04, 0.25);
      const scale = tireKg / baseBodyMass[ids.spareTireBid];
      model.body_mass[ids.spareTireBid] = tireKg;
      if (baseBodyInertia && model.body_inertia) {
        const off = ids.spareTireBid * 3;
        model.body_inertia[off] = baseBodyInertia[off] * scale;
        model.body_inertia[off + 1] = baseBodyInertia[off + 1] * scale;
        model.body_inertia[off + 2] = baseBodyInertia[off + 2] * scale;
      }
      massChanged = true;
    }
    const rawMu =
      robotParams.tire_ground_mu !== undefined
        ? robotParams.tire_ground_mu
        : (activeBenchId === 'flat_floor_tire_acquisition_bench' || activeBenchId === 'bore_mandrel_fork_bench'
            ? robotParams.surface_mu
            : undefined);
    if (typeof rawMu === 'number' && Number.isFinite(rawMu) && rawMu > 0.01 && Array.isArray(ids.tireFrictionGids)) {
      const muClamped = clamp(rawMu, 0.10, 1.50);
      for (const gid of ids.tireFrictionGids) {
        if (gid >= 0) {
          model.geom_friction[gid * 3] = muClamped;
        }
      }
    }
  }
  if (massChanged) {
    refreshModelConstants();
  }
}

function resetBenchState(nextParams) {
  if (!model || !data || !activeSpec) return;
  if (nextParams && typeof nextParams === 'object') {
    applyRobotParams(nextParams);
  } else {
    applyRobotParams(null);
  }
  mujoco.mj_resetData(model, data);
  mujoco.mj_forward(model, data);

  stepCount = 0;
  peakForceN = 0.0;
  peakGatePinchN = 0.0;
  peakScoopFloorN = 0.0;
  peakCurbForceN = 0.0;
  maxInsertDepthMm = 0.0;
  contactForceN = 0.0;
  compressionMm = 0.0;
  displacementMm = 0.0;
  yawKickDeg = 0.0;
  slipRatio = 0.0;
  tipDeg = 0.0;
  chassisSpeedMS = 0.0;
  activeContacts = 0;
  activeHazards = [];
  allFinite = true;

  if (
    (activeBenchId === 'tire_acquisition_bench' ||
      activeBenchId === 'flat_floor_tire_acquisition_bench' ||
      activeBenchId === 'bore_mandrel_fork_bench') &&
    ids.spareTireBid >= 0
  ) {
    tireZ0 = Number(data.xpos[ids.spareTireBid * 3 + 2] || 0.0);
    tireX0 = Number(data.xpos[ids.spareTireBid * 3] || 0.0);
  } else {
    tireZ0 = 0.0;
    tireX0 = 0.0;
  }

  if (activeBenchId === 'plush_obstacle_contact_bench' && ids.plushCoreBid >= 0) {
    plushPos0 = [
      Number(data.xpos[ids.plushCoreBid * 3] || 0.0),
      Number(data.xpos[ids.plushCoreBid * 3 + 1] || 0.0),
    ];
  } else {
    plushPos0 = [0.0, 0.0];
  }

  lastCmd = structuredClone(activeSpec.default_command || {});
}

function readContactForceNormal() {
  if (contactForceBuf && typeof mujoco.mj_contactForce === 'function') {
    return (idx) => {
      mujoco.mj_contactForce(model, data, idx, contactForceBuf);
      const fView = contactForceBuf.GetView();
      return Math.abs(Number(fView[0] || 0.0));
    };
  }
  return () => 0.0;
}

function checkStepFiniteness() {
  if (
    !isArrayAllFinite(data.qpos) ||
    !isArrayAllFinite(data.qvel) ||
    !isArrayAllFinite(data.sensordata)
  ) {
    allFinite = false;
    return false;
  }
  return true;
}

function stepTire(cmd, steps) {
  const liftN = Number(cmd.lift_force_n ?? 8.0);
  const gateN = Number(cmd.gate_force_n ?? 4.0);
  const gateStroke = Number(cmd.gate_stroke_mm ?? 54.0);
  const latMm = Number(cmd.lateral_offset_mm ?? 0.0);
  const latM = clamp(latMm * 0.001, -0.055, 0.055);
  const gateFrac = clamp(gateStroke / 54.0, 0.0, 1.0);

  const tireBid = ids.spareTireBid;
  const gateBid = ids.gateBid;
  const geomBodyId = model.geom_bodyid;
  const ctrl = data.ctrl;
  const getFn = readContactForceNormal();

  for (let s = 0; s < steps; s += 1) {
    const sIdx = stepCount;
    ctrl[ids.actForkLateral] = latM;
    ctrl[ids.actForkApproach] = sIdx >= 30 ? 0.068 : 0.0;
    if (sIdx >= 120) {
      ctrl[ids.actForkLift] = liftN;
      ctrl[ids.actGatePinch] = gateN * gateFrac;
    } else if (sIdx >= 95) {
      ctrl[ids.actForkLift] = 0.0;
      ctrl[ids.actGatePinch] = gateN * gateFrac;
    } else {
      ctrl[ids.actForkLift] = 0.0;
      ctrl[ids.actGatePinch] = -4.0;
    }

    mujoco.mj_step(model, data);
    stepCount += 1;
    if (!checkStepFiniteness()) {
      break;
    }

    let totalFn = 0.0;
    let gateFn = 0.0;
    let penM = 0.0;
    let nconT = 0;
    const ncon = Number(data.ncon || 0);
    if (ncon > 0) {
      const contacts = data.contact;
      try {
        for (let i = 0; i < ncon; i += 1) {
          const c = contacts.get(i);
          if (!c) continue;
          let b1 = -1;
          let b2 = -1;
          let dist = 0.0;
          try {
            b1 = Number(geomBodyId[c.geom1]);
            b2 = Number(geomBodyId[c.geom2]);
            dist = Number(c.dist || 0.0);
          } finally {
            c.delete();
          }
          if (b1 !== tireBid && b2 !== tireBid) {
            continue;
          }
          const otherB = b1 === tireBid ? b2 : b1;
          const fn = getFn(i);
          totalFn += fn;
          if (otherB === gateBid) {
            gateFn += fn;
          }
          penM = Math.max(penM, Math.max(0.0, -dist));
          nconT += 1;
        }
      } finally {
        contacts.delete();
      }
    }

    contactForceN = totalFn;
    peakForceN = Math.max(peakForceN, totalFn);
    peakGatePinchN = Math.max(peakGatePinchN, gateFn);
    compressionMm = Math.max(compressionMm, penM * 1000.0);
    activeContacts = nconT;
  }

  const tireZ = Number(data.xpos[tireBid * 3 + 2] || 0.0);
  displacementMm = (tireZ - tireZ0) * 1000.0;
  tipDeg = quatTiltDeg(data.xquat, tireBid * 4);
  const forkLiftMm = Number(data.qpos[ids.forkLiftQadr] || 0.0) * 1000.0;

  const thr = activeSpec.hazard_thresholds || {};
  const maxLat = Number(thr.max_lateral_offset_mm ?? 22.0);
  const maxTilt = Number(thr.max_tire_tilt_deg ?? 18.0);
  const pinchLim = Number(thr.pinch_force_limit_n ?? 15.0);
  const liftStallF = Number(thr.lift_stall_force_n ?? 2.8);
  const minLiftMm = Number(thr.min_lift_height_mm ?? 12.0);

  const hazards = [];
  if (
    Math.abs(latMm) > maxLat ||
    tipDeg > maxTilt ||
    (forkLiftMm > 15.0 && displacementMm < 5.0)
  ) {
    hazards.push('mujoco_tire_drop');
  }
  if (
    peakGatePinchN > pinchLim ||
    (Math.abs(latMm) <= maxLat && peakForceN > pinchLim * 2.0)
  ) {
    hazards.push('mujoco_gate_pinch_jam');
  }
  if (
    liftN < liftStallF ||
    (stepCount >= 250 && Math.abs(latMm) <= maxLat && forkLiftMm < minLiftMm)
  ) {
    hazards.push('mujoco_lift_stall');
  }
  activeHazards = hazards;
}

function stepPlush(cmd, steps) {
  const spd = Number(cmd.approach_speed_m_s ?? 0.25);
  const latMm = Number(cmd.lateral_offset_mm ?? 15.0);
  const latM = clamp(latMm * 0.001, -0.14, 0.14);

  const plushBids = ids.plushBids;
  const geomBodyId = model.geom_bodyid;
  const ctrl = data.ctrl;
  const getFn = readContactForceNormal();

  for (let s = 0; s < steps; s += 1) {
    ctrl[ids.actChassisDrive] = spd;
    ctrl[ids.actChassisLateral] = latM;

    mujoco.mj_step(model, data);
    stepCount += 1;
    if (!checkStepFiniteness()) {
      break;
    }

    let totalFn = 0.0;
    let penM = 0.0;
    let nconP = 0;
    const ncon = Number(data.ncon || 0);
    if (ncon > 0) {
      const contacts = data.contact;
      try {
        for (let i = 0; i < ncon; i += 1) {
          const c = contacts.get(i);
          if (!c) continue;
          let b1 = -1;
          let b2 = -1;
          let dist = 0.0;
          try {
            b1 = Number(geomBodyId[c.geom1]);
            b2 = Number(geomBodyId[c.geom2]);
            dist = Number(c.dist || 0.0);
          } finally {
            c.delete();
          }
          if (plushBids.has(b1) === plushBids.has(b2)) {
            continue;
          }
          totalFn += getFn(i);
          penM = Math.max(penM, Math.max(0.0, -dist));
          nconP += 1;
        }
      } finally {
        contacts.delete();
      }
    }

    const cFront = Math.max(0.0, Number(data.qpos[ids.plushFrontCompressQadr] || 0.0));
    const cSide = Math.max(0.0, Number(data.qpos[ids.plushSideCompressQadr] || 0.0));
    compressionMm = Math.max(compressionMm, (penM + cFront + cSide) * 1000.0);

    const chYaw = Math.abs(Number(data.qpos[ids.chassisYawQadr] || 0.0) * RAD_TO_DEG);
    const plYaw = Math.abs(Number(data.qpos[ids.plushYawQadr] || 0.0) * RAD_TO_DEG);
    yawKickDeg = Math.max(yawKickDeg, chYaw, plYaw);

    contactForceN = totalFn;
    peakForceN = Math.max(peakForceN, totalFn);
    activeContacts = nconP;
  }

  const plushX = Number(data.xpos[ids.plushCoreBid * 3] || 0.0);
  const plushY = Number(data.xpos[ids.plushCoreBid * 3 + 1] || 0.0);
  displacementMm = Math.hypot(plushX - plushPos0[0], plushY - plushPos0[1]) * 1000.0;

  const thr = activeSpec.hazard_thresholds || {};
  const forceLim = Number(thr.plush_force_limit_n ?? 18.0);
  const wedgeSpd = Number(thr.plush_wedge_speed_m_s ?? 0.70);
  const yawLim = Number(thr.plush_yaw_kick_limit_deg ?? 10.0);

  const hazards = [];
  if (peakForceN > forceLim || (spd >= wedgeSpd && yawKickDeg >= yawLim)) {
    hazards.push('mujoco_plush_wedge_stall');
  }
  activeHazards = hazards;
}

function stepDrivetrain(cmd, steps) {
  const spd = Number(cmd.approach_speed_m_s ?? 0.30);
  const defaultMu = finiteOr(robotParams.surface_mu, 0.35);
  const mu = Math.max(0.05, Number(cmd.surface_mu ?? defaultMu));
  const curbMm = Number(cmd.curb_height_mm ?? 0.0);
  const maxTorque =
    typeof cmd.max_torque_mode === 'boolean'
      ? cmd.max_torque_mode
      : (spd >= 1.0 && curbMm < 5.0);

  for (const gid of [ids.floorSlabGid, ids.leftWheelColGid, ids.rightWheelColGid]) {
    if (gid >= 0) {
      model.geom_friction[gid * 3] = mu;
    }
  }

  const mjcfWheelR = ids.mjcfWheelR > 0 ? ids.mjcfWheelR : 0.04;
  const cfgWheelR = Math.max(0.01, finiteOr(robotParams.wheel_radius_m, mjcfWheelR));
  const rScale = mjcfWheelR / cfgWheelR;
  const stallT = Math.max(0.2, finiteOr(robotParams.motor_stall_torque_nm, 2.6478)) * rScale;
  const noLoadW = Math.max(1.0, finiteOr(robotParams.motor_no_load_omega_rad_s, 15.707963)) / rScale;
  const curbM = clamp(curbMm * 0.001, 0.0, 0.050);

  const robotBids = ids.robotBids;
  const curbBid = ids.curbBid;
  const geomBodyId = model.geom_bodyid;
  const ctrl = data.ctrl;
  const getFn = readContactForceNormal();

  for (let s = 0; s < steps; s += 1) {
    const sIdx = stepCount;
    ctrl[ids.actCurbHeight] = curbM;
    const vx = Number(data.sensordata[ids.chassisVelSadr] || 0.0);
    const wl = Number(data.qvel[ids.leftWheelDadr] || 0.0);
    const wr = Number(data.qvel[ids.rightWheelDadr] || 0.0);

    let tl = 0.0;
    let tr = 0.0;
    if (sIdx < 20 || spd <= 1e-4) {
      tl = 0.0;
      tr = 0.0;
    } else if (maxTorque) {
      tl = stallT * (1.0 - wl / noLoadW);
      tr = stallT * (1.0 - wr / noLoadW);
    } else if (curbM >= 0.015 && sIdx >= 280 && vx > 0.25) {
      tl = -stallT * 0.95;
      tr = -stallT * 0.95;
    } else {
      const ramp = Math.min(1.0, (sIdx - 20) / 100.0);
      const wRef = (spd * ramp) / mjcfWheelR;
      tl = clamp(0.25 * (wRef - wl), -stallT, stallT);
      tr = clamp(0.25 * (wRef - wr), -stallT, stallT);
    }

    ctrl[ids.actLeftWheel] = tl;
    ctrl[ids.actRightWheel] = tr;

    mujoco.mj_step(model, data);
    stepCount += 1;
    if (!checkStepFiniteness()) {
      break;
    }

    let totalFn = 0.0;
    let curbFn = 0.0;
    let nconR = 0;
    const ncon = Number(data.ncon || 0);
    if (ncon > 0) {
      const contacts = data.contact;
      try {
        for (let i = 0; i < ncon; i += 1) {
          const c = contacts.get(i);
          if (!c) continue;
          let b1 = -1;
          let b2 = -1;
          try {
            b1 = Number(geomBodyId[c.geom1]);
            b2 = Number(geomBodyId[c.geom2]);
          } finally {
            c.delete();
          }
          if (robotBids.has(b1) === robotBids.has(b2)) {
            continue;
          }
          const otherB = robotBids.has(b1) ? b2 : b1;
          const fn = getFn(i);
          totalFn += fn;
          if (otherB === curbBid) {
            curbFn += fn;
          }
          nconR += 1;
        }
      } finally {
        contacts.delete();
      }
    }

    contactForceN = totalFn;
    activeContacts = nconR;
    if (sIdx >= 20) {
      peakForceN = Math.max(peakForceN, totalFn);
      peakCurbForceN = Math.max(peakCurbForceN, curbFn);
      tipDeg = Math.max(tipDeg, quatTiltDeg(data.xquat, ids.chassisBid * 4));
    }
    if (sIdx >= 25 && spd > 1e-4) {
      const vxNow = Number(data.sensordata[ids.chassisVelSadr] || 0.0);
      const vW =
        0.5 *
        (Number(data.qvel[ids.leftWheelDadr] || 0.0) +
          Number(data.qvel[ids.rightWheelDadr] || 0.0)) *
        mjcfWheelR;
      const denom = Math.max(Math.abs(vW), Math.abs(vxNow), 0.20);
      slipRatio = Math.max(slipRatio, Math.abs(vW - vxNow) / denom);
    }
  }

  displacementMm = Number(data.xpos[ids.chassisBid * 3] || 0.0) * 1000.0;
  chassisSpeedMS = Number(data.sensordata[ids.chassisVelSadr] || 0.0);
  yawKickDeg = quatYawDeg(data.xquat, ids.chassisBid * 4);

  const thr = activeSpec.hazard_thresholds || {};
  const slipLim = Number(thr.slip_ratio_limit ?? 0.35);
  const tipLim = Number(thr.tip_angle_limit_deg ?? 9.0);
  const curbLim = Number(thr.curb_impact_force_limit_n ?? 45.0);

  const hazards = [];
  if (slipRatio >= slipLim) {
    hazards.push('mujoco_wheel_slip_limit');
  }
  if (tipDeg >= tipLim || (curbM >= 0.015 && peakCurbForceN > curbLim)) {
    hazards.push('mujoco_chassis_tip_risk');
  }
  activeHazards = hazards;
}

function stepFlatFloorTire(cmd, steps) {
  const liftN = Number(cmd.lift_force_n ?? 8.0);
  const gateN = Number(cmd.gate_force_n ?? 4.0);
  const gateStroke = Number(cmd.gate_stroke_mm ?? 54.0);
  const latMm = Number(cmd.lateral_offset_mm ?? 0.0);
  const spd = Math.max(0.05, Number(cmd.approach_speed_m_s ?? 0.22));
  const defaultMu = finiteOr(
    robotParams.tire_ground_mu !== undefined ? robotParams.tire_ground_mu : robotParams.surface_mu,
    0.65
  );
  const mu = Math.max(0.05, Number(cmd.surface_mu ?? defaultMu));
  const curbMm = Math.max(0.0, Number(cmd.curb_height_mm ?? 0.0));

  if (Array.isArray(ids.tireFrictionGids)) {
    for (const gid of ids.tireFrictionGids) {
      if (gid >= 0) {
        model.geom_friction[gid * 3] = mu;
      }
    }
  }

  const latM = clamp(latMm * 0.001, -0.055, 0.055);
  const gateFrac = clamp(gateStroke / 54.0, 0.0, 1.0);
  const seamCtrl = curbMm <= 0.0 ? 0.0 : Math.min(0.020, 0.002 + curbMm * 0.001);

  const tireBid = ids.spareTireBid;
  const gateBid = ids.gateBid;
  const scoopBid = ids.scoopBid;
  const rootBid = ids.rootBid;
  const seamBid = ids.seamBid;
  const geomBodyId = model.geom_bodyid;
  const ctrl = data.ctrl;
  const getFn = readContactForceNormal();

  for (let s = 0; s < steps; s += 1) {
    const sIdx = stepCount;
    ctrl[ids.actSeamHeight] = seamCtrl;
    ctrl[ids.actForkLateral] = latM;
    ctrl[ids.actForkApproach] = sIdx >= 30 ? Math.min(0.062, spd * (sIdx - 30) * 0.002) : 0.0;
    if (sIdx >= 240) {
      ctrl[ids.actForkLift] = liftN;
      ctrl[ids.actGatePinch] = gateN * gateFrac;
    } else if (sIdx >= 210) {
      ctrl[ids.actForkLift] = 0.0;
      ctrl[ids.actGatePinch] = gateN * gateFrac;
    } else {
      ctrl[ids.actForkLift] = 0.0;
      ctrl[ids.actGatePinch] = -4.0;
    }

    mujoco.mj_step(model, data);
    stepCount += 1;
    if (!checkStepFiniteness()) {
      break;
    }

    let totalFn = 0.0;
    let gateFn = 0.0;
    let scoopFloorFn = 0.0;
    let penM = 0.0;
    let nconT = 0;
    const ncon = Number(data.ncon || 0);
    if (ncon > 0) {
      const contacts = data.contact;
      try {
        for (let i = 0; i < ncon; i += 1) {
          const c = contacts.get(i);
          if (!c) continue;
          let b1 = -1;
          let b2 = -1;
          let dist = 0.0;
          try {
            b1 = Number(geomBodyId[c.geom1]);
            b2 = Number(geomBodyId[c.geom2]);
            dist = Number(c.dist || 0.0);
          } finally {
            c.delete();
          }
          const fn = getFn(i);
          if (b1 === tireBid || b2 === tireBid) {
            const otherB = b1 === tireBid ? b2 : b1;
            totalFn += fn;
            if (otherB === gateBid) {
              gateFn += fn;
            }
            penM = Math.max(penM, Math.max(0.0, -dist));
            nconT += 1;
          }
          if (
            (b1 === scoopBid && (b2 === rootBid || b2 === seamBid)) ||
            (b2 === scoopBid && (b1 === rootBid || b1 === seamBid))
          ) {
            scoopFloorFn += fn;
          }
        }
      } finally {
        contacts.delete();
      }
    }

    contactForceN = totalFn;
    peakForceN = Math.max(peakForceN, totalFn);
    peakGatePinchN = Math.max(peakGatePinchN, gateFn);
    if (sIdx < 210) {
      peakScoopFloorN = Math.max(peakScoopFloorN, scoopFloorFn);
    }
    compressionMm = Math.max(compressionMm, penM * 1000.0);
    activeContacts = nconT;
  }

  const tireX = Number(data.xpos[tireBid * 3] || 0.0);
  const tireZ = Number(data.xpos[tireBid * 3 + 2] || 0.0);
  displacementMm = (tireZ - tireZ0) * 1000.0;
  const tirePushMm = (tireX - tireX0) * 1000.0;
  tipDeg = quatTiltDeg(data.xquat, tireBid * 4);
  const approachMm = Number(data.qpos[ids.forkApproachQadr] || 0.0) * 1000.0;
  const forkLiftMm = Number(data.qpos[ids.forkLiftQadr] || 0.0) * 1000.0;

  const thr = activeSpec.hazard_thresholds || {};
  const maxLat = Number(thr.max_lateral_offset_mm ?? 20.0);
  const maxPush = Number(thr.max_tire_push_mm ?? 38.0);
  const bindLim = Number(thr.scoop_bind_force_n ?? 12.0);
  const minApproach = Number(thr.min_approach_mm ?? 45.0);
  const maxTilt = Number(thr.max_tire_tilt_deg ?? 18.0);
  const pinchLim = Number(thr.pinch_force_limit_n ?? 15.0);
  const liftStallF = Number(thr.lift_stall_force_n ?? 2.8);
  const minLiftMm = Number(thr.min_lift_height_mm ?? 12.0);

  const floorBound =
    peakScoopFloorN > bindLim || (stepCount >= 210 && approachMm < minApproach);
  const hazards = [];
  if (floorBound) {
    hazards.push('mujoco_scoop_floor_bind');
  }
  if (
    Math.abs(latMm) > maxLat ||
    (!floorBound &&
      ((forkLiftMm > 15.0 && displacementMm < 5.0) ||
        tirePushMm > maxPush ||
        tipDeg > maxTilt))
  ) {
    hazards.push('mujoco_tire_push_away');
  }
  if (
    peakGatePinchN > pinchLim ||
    (Math.abs(latMm) <= maxLat && peakForceN > pinchLim * 2.0)
  ) {
    hazards.push('mujoco_gate_pinch_jam');
  }
  if (
    !floorBound &&
    (liftN < liftStallF ||
      (stepCount >= 310 && Math.abs(latMm) <= maxLat && forkLiftMm < minLiftMm))
  ) {
    hazards.push('mujoco_lift_stall');
  }
  activeHazards = hazards;
}

function stepBoreMandrelFork(cmd, steps) {
  const liftN = Number(cmd.lift_force_n ?? 10.0);
  const gateN = Number(cmd.gate_force_n ?? 6.0);
  const gateStroke = Number(cmd.gate_stroke_mm ?? 54.0);
  const latMm = Number(cmd.lateral_offset_mm ?? 0.0);
  const defaultMu = finiteOr(
    robotParams.tire_ground_mu !== undefined ? robotParams.tire_ground_mu : robotParams.surface_mu,
    0.65
  );
  const mu = Math.max(0.05, Number(cmd.surface_mu ?? defaultMu));

  if (Array.isArray(ids.tireFrictionGids)) {
    for (const gid of ids.tireFrictionGids) {
      if (gid >= 0) {
        model.geom_friction[gid * 3] = mu;
      }
    }
  }

  const latM = clamp(latMm * 0.001, -0.055, 0.055);
  const gateFrac = clamp(gateStroke / 54.0, 0.0, 1.0);
  const shoeCtrlEach = (gateN * gateFrac) / 3.0;

  const tireBid = ids.spareTireBid;
  const shoeBids = ids.shoeBids || new Set();
  const geomBodyId = model.geom_bodyid;
  const ctrl = data.ctrl;
  const getFn = readContactForceNormal();

  for (let s = 0; s < steps; s += 1) {
    const sIdx = stepCount;
    ctrl[ids.actMandrelLateral] = latM;
    const qZ = Number(data.qpos[ids.mandrelLiftQadr] || 0.0);
    const qvZ = Number(data.qvel[ids.mandrelLiftDadr] || 0.0);
    if (sIdx < 25) {
      ctrl[ids.actMandrelLift] = 0.0;
      ctrl[ids.actShoe0] = -2.0;
      ctrl[ids.actShoe1] = -2.0;
      ctrl[ids.actShoe2] = -2.0;
    } else if (sIdx < 125) {
      const pdF = 650.0 * (-0.028 - qZ) - 35.0 * qvZ;
      ctrl[ids.actMandrelLift] = clamp(pdF, -8.0, 8.0);
      ctrl[ids.actShoe0] = -2.0;
      ctrl[ids.actShoe1] = -2.0;
      ctrl[ids.actShoe2] = -2.0;
    } else if (sIdx < 180) {
      ctrl[ids.actMandrelLift] = 0.0;
      ctrl[ids.actShoe0] = shoeCtrlEach;
      ctrl[ids.actShoe1] = shoeCtrlEach;
      ctrl[ids.actShoe2] = shoeCtrlEach;
    } else {
      ctrl[ids.actMandrelLift] = liftN;
      ctrl[ids.actShoe0] = shoeCtrlEach;
      ctrl[ids.actShoe1] = shoeCtrlEach;
      ctrl[ids.actShoe2] = shoeCtrlEach;
    }

    mujoco.mj_step(model, data);
    stepCount += 1;
    if (!checkStepFiniteness()) {
      break;
    }

    const curZMm = Number(data.qpos[ids.mandrelLiftQadr] || 0.0) * 1000.0;
    if (sIdx < 180) {
      maxInsertDepthMm = Math.max(maxInsertDepthMm, -curZMm);
    }

    let totalFn = 0.0;
    let shoeFn = 0.0;
    let penM = 0.0;
    let nconT = 0;
    const ncon = Number(data.ncon || 0);
    if (ncon > 0) {
      const contacts = data.contact;
      try {
        for (let i = 0; i < ncon; i += 1) {
          const c = contacts.get(i);
          if (!c) continue;
          let b1 = -1;
          let b2 = -1;
          let dist = 0.0;
          try {
            b1 = Number(geomBodyId[c.geom1]);
            b2 = Number(geomBodyId[c.geom2]);
            dist = Number(c.dist || 0.0);
          } finally {
            c.delete();
          }
          if (b1 !== tireBid && b2 !== tireBid) {
            continue;
          }
          const otherB = b1 === tireBid ? b2 : b1;
          const fn = getFn(i);
          totalFn += fn;
          if (shoeBids.has(otherB)) {
            shoeFn += fn;
          }
          penM = Math.max(penM, Math.max(0.0, -dist));
          nconT += 1;
        }
      } finally {
        contacts.delete();
      }
    }

    contactForceN = totalFn;
    peakForceN = Math.max(peakForceN, totalFn);
    peakGatePinchN = Math.max(peakGatePinchN, shoeFn);
    compressionMm = Math.max(compressionMm, penM * 1000.0);
    activeContacts = nconT;
  }

  const tireZ = Number(data.xpos[tireBid * 3 + 2] || 0.0);
  displacementMm = (tireZ - tireZ0) * 1000.0;
  tipDeg = quatTiltDeg(data.xquat, tireBid * 4);
  const carriageLiftMm = (Number(data.qpos[ids.mandrelLiftQadr] || 0.0) + 0.028) * 1000.0;

  const thr = activeSpec.hazard_thresholds || {};
  const maxLat = Number(thr.max_lateral_offset_mm ?? 16.0);
  const minInsertMm = Number(thr.min_insert_depth_mm ?? 20.0);
  const overclampLim = Number(thr.shoe_overclamp_force_n ?? 18.0);
  const liftStallF = Number(thr.lift_stall_force_n ?? 4.2);
  const minLiftMm = Number(thr.min_lift_height_mm ?? 12.0);
  const maxTilt = Number(thr.max_tire_tilt_deg ?? 18.0);

  const boreMissed =
    Math.abs(latMm) > maxLat || (stepCount >= 125 && maxInsertDepthMm < minInsertMm);
  const hazards = [];
  if (boreMissed) {
    hazards.push('mujoco_mandrel_bore_miss');
  }
  if (
    peakGatePinchN > overclampLim ||
    (!boreMissed && peakForceN > overclampLim * 1.5)
  ) {
    hazards.push('mujoco_shoe_overclamp_jam');
  }
  if (
    !boreMissed &&
    (liftN < liftStallF || (stepCount >= 250 && carriageLiftMm < minLiftMm))
  ) {
    hazards.push('mujoco_lift_stall');
  }
  if (
    !boreMissed &&
    carriageLiftMm >= minLiftMm &&
    (displacementMm < 5.0 || tipDeg > maxTilt)
  ) {
    hazards.push('mujoco_tire_drop');
  }
  activeHazards = hazards;
}

function buildSnapshot(isReset) {
  const qposArr = [];
  if (data && data.qpos) {
    for (let i = 0; i < data.qpos.length; i += 1) {
      qposArr.push(roundTo(Number(data.qpos[i]), 6));
    }
  }
  return {
    ok: true,
    reset: Boolean(isReset),
    backend: 'wasm_worker',
    backend_mode: 'wasm_worker',
    worker_started: true,
    mujoco_version: mujocoVersion,
    bench_id: activeBenchId,
    sim_time_s: roundTo(data ? Number(data.time || 0.0) : 0.0, 6),
    step_count: stepCount,
    contact_force_n: roundTo(contactForceN, 4),
    peak_force_n: roundTo(peakForceN, 4),
    compression_mm: roundTo(compressionMm, 4),
    displacement_mm: roundTo(displacementMm, 4),
    yaw_kick_deg: roundTo(yawKickDeg, 4),
    slip_ratio: roundTo(slipRatio, 4),
    tip_deg: roundTo(tipDeg, 4),
    chassis_speed_m_s: roundTo(chassisSpeedMS, 4),
    active_contacts: activeContacts,
    active_hazards: [...activeHazards],
    hazard_triggered: activeHazards.length > 0,
    qpos: qposArr,
    all_finite: Boolean(allFinite),
  };
}

function parseAndValidateCmd(rawCmd, useDefaultBase = false) {
  let cmdObj = {};
  if (rawCmd && typeof rawCmd === 'object') {
    cmdObj = rawCmd;
  } else if (typeof rawCmd === 'string' && rawCmd.trim().length > 0) {
    cmdObj = JSON.parse(rawCmd);
    if (!cmdObj || typeof cmdObj !== 'object' || Array.isArray(cmdObj)) {
      throw new Error('Command JSON must be an object');
    }
  }

  let inlineRobotParams = null;
  if (cmdObj.robot_params && typeof cmdObj.robot_params === 'object' && !Array.isArray(cmdObj.robot_params)) {
    inlineRobotParams = cmdObj.robot_params;
  }

  const base =
    !useDefaultBase && lastCmd && Object.keys(lastCmd).length > 0
      ? structuredClone(lastCmd)
      : structuredClone(activeSpec.default_command || {});

  for (const [k, v] of Object.entries(cmdObj)) {
    if (k === 'robot_params' || k === 'reset_first' || k === 'bench_id') {
      continue;
    }
    if (k === 'max_torque_mode') {
      if (typeof v !== 'boolean') {
        throw new Error("Command field 'max_torque_mode' must be a boolean");
      }
      base[k] = v;
    } else if (NUMERIC_CMD_KEYS.has(k) || typeof v === 'number') {
      if (typeof v === 'boolean' || typeof v !== 'number' || !Number.isFinite(v)) {
        throw new Error(`Command field '${k}' must be a finite number`);
      }
      base[k] = v;
    }
  }

  return {
    mergedCmd: base,
    inlineRobotParams,
    explicitSurfaceMu: Object.prototype.hasOwnProperty.call(cmdObj, 'surface_mu'),
  };
}

async function handleLoadBench(msg) {
  const mod = await ensureMujoco();
  const benchId = String(msg.benchId || '').trim();
  const xmlText = String(msg.xmlText || '');
  if (!benchId || !xmlText) {
    throw new Error('loadBench requires non-empty benchId and xmlText');
  }

  disposeBench();

  const spec = parseSpec(msg.specJson, benchId);
  const compiledModel = compileXmlModel(mod, benchId, xmlText);
  let compiledData = null;
  try {
    compiledData = new mod.MjData(compiledModel);
    mod.mj_forward(compiledModel, compiledData);
  } catch (err) {
    if (compiledData) {
      try {
        compiledData.delete();
      } catch (_) {
        // Ignore cleanup errors.
      }
    }
    if (compiledModel) {
      try {
        compiledModel.delete();
      } catch (_) {
        // Ignore cleanup errors.
      }
    }
    throw err;
  }

  model = compiledModel;
  data = compiledData;
  activeBenchId = benchId;
  activeSpec = spec;
  baseBodyMass = Float64Array.from(model.body_mass);
  baseBodyInertia = model.body_inertia ? Float64Array.from(model.body_inertia) : null;
  baseGeomFriction = Float64Array.from(model.geom_friction);
  ids = cacheBenchIds(mod, model, benchId);

  resetBenchState(spec.robot_params);

  self.postMessage({
    type: 'backendState',
    backendMode: 'wasm_worker',
    mujocoVersion,
    statusText: `MuJoCo ${mujocoVersion} WASM Worker Active`,
  });
  self.postMessage({
    type: 'snapshot',
    snapshot: buildSnapshot(true),
  });
}

async function handleStepBench(msg) {
  await ensureMujoco();
  if (!model || !data || !activeSpec) {
    throw new Error('stepBench called before a bench was loaded');
  }
  const reqBenchId = String(msg.benchId || activeBenchId).trim();
  if (reqBenchId && reqBenchId !== activeBenchId) {
    throw new Error(`stepBench benchId mismatch: requested '${reqBenchId}', loaded '${activeBenchId}'`);
  }

  const resetFirst = Boolean(msg.resetFirst);
  const { mergedCmd, inlineRobotParams, explicitSurfaceMu } = parseAndValidateCmd(
    msg.cmd !== undefined ? msg.cmd : msg.cmdJson,
    resetFirst
  );
  const effRobotParams = msg.robotParams || inlineRobotParams;
  if (resetFirst) {
    resetBenchState(effRobotParams || null);
  } else if (effRobotParams) {
    applyRobotParams(effRobotParams);
  }
  if (
    (activeBenchId === 'flat_floor_tire_acquisition_bench' || activeBenchId === 'bore_mandrel_fork_bench') &&
    !explicitSurfaceMu &&
    typeof robotParams.tire_ground_mu === 'number' &&
    Number.isFinite(robotParams.tire_ground_mu)
  ) {
    mergedCmd.surface_mu = robotParams.tire_ground_mu;
  }

  lastCmd = mergedCmd;

  const substeps = clamp(
    Math.round(finiteOr(msg.substeps, activeSpec.substeps_per_tick || 25)),
    MIN_SUBSTEPS,
    MAX_SUBSTEPS
  );

  if (activeBenchId === 'tire_acquisition_bench') {
    stepTire(mergedCmd, substeps);
  } else if (activeBenchId === 'plush_obstacle_contact_bench') {
    stepPlush(mergedCmd, substeps);
  } else if (activeBenchId === 'drivetrain_traction_curb_bench') {
    stepDrivetrain(mergedCmd, substeps);
  } else if (activeBenchId === 'flat_floor_tire_acquisition_bench') {
    stepFlatFloorTire(mergedCmd, substeps);
  } else if (activeBenchId === 'bore_mandrel_fork_bench') {
    stepBoreMandrelFork(mergedCmd, substeps);
  } else {
    throw new Error(`Unsupported benchId: ${activeBenchId}`);
  }

  self.postMessage({
    type: 'snapshot',
    snapshot: buildSnapshot(false),
  });
}

async function handleResetBench(msg) {
  await ensureMujoco();
  if (!model || !data || !activeSpec) {
    return;
  }
  const reqBenchId = String(msg.benchId || activeBenchId).trim();
  if (reqBenchId && reqBenchId !== activeBenchId) {
    return;
  }
  let nextParams = msg.robotParams || null;
  if (!nextParams && typeof msg.robotParamsJson === 'string' && msg.robotParamsJson.trim().length > 0) {
    try {
      const parsed = JSON.parse(msg.robotParamsJson);
      if (parsed && typeof parsed === 'object' && !Array.isArray(parsed)) {
        nextParams = parsed;
      }
    } catch (_) {
      nextParams = null;
    }
  }
  resetBenchState(nextParams);
  self.postMessage({
    type: 'snapshot',
    snapshot: buildSnapshot(true),
  });
}

async function dispatchMessage(msg) {
  if (!msg || typeof msg !== 'object') {
    return;
  }
  switch (msg.type) {
    case 'loadBench':
      await handleLoadBench(msg);
      break;
    case 'stepBench':
      await handleStepBench(msg);
      break;
    case 'resetBench':
      await handleResetBench(msg);
      break;
    case 'dispose':
      disposeBench();
      if (contactForceBuf) {
        try {
          contactForceBuf.delete();
        } catch (_) {
          // Ignore cleanup errors.
        }
        contactForceBuf = null;
      }
      break;
    default:
      break;
  }
}

self.onmessage = (event) => {
  const payload = event ? event.data : null;
  messageQueue = messageQueue
    .then(() => dispatchMessage(payload))
    .catch((err) => {
      const message = err && err.message ? String(err.message) : String(err || 'mujoco_worker_error');
      self.postMessage({
        type: 'error',
        message,
      });
    });
};
