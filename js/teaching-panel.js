/**
 * teaching-panel.js —— 成员 2：示教器里的"坐标系校正 + 四坐标点动"面板
 *
 * 依赖：
 *   · js/calibration.js  四点法 / 三点法（纯数学）
 *   · RobotController    关节驱动、位姿读取（js/robotController.js）
 *   · 场景树本身          世界枢轴、世界转轴、末端位姿 —— 雅可比直接从 matrixWorld 算，
 *                        不再另写一套 FK，避免"两套实现互相不一致"
 *
 * 单位：位置用模型单位（与 robot-model.json 一致），角度内部弧度、界面显示角度。
 * 失败一律返回 { ok:false, message }，并把 message 打到面板日志里。
 */

import * as THREE from 'three';
import {
  solveToolFrame,
  solveUserFrame,
  pointToUser,
  frameToMatrix,
} from './calibration.js';

const DEG = Math.PI / 180;
const RAD = 180 / Math.PI;

/* ────────────────────────── 3×3 求逆（DLS 用） ────────────────────────── */

function invert3(m) {
  const [a, b, c] = m[0];
  const [d, e, f] = m[1];
  const [g, h, i] = m[2];
  const A = e * i - f * h;
  const B = -(d * i - f * g);
  const C = d * h - e * g;
  const det = a * A + b * B + c * C;
  if (Math.abs(det) < 1e-14) return null;
  const inv = 1 / det;
  return [
    [A * inv, -(b * i - c * h) * inv, (b * f - c * e) * inv],
    [B * inv, (a * i - c * g) * inv, -(a * f - c * d) * inv],
    [C * inv, -(a * h - b * g) * inv, (a * e - b * d) * inv],
  ];
}

/* ────────────────────────── 场景树读取 ────────────────────────── */

function jointWorldState(controller) {
  controller.robot.updateMatrixWorld(true);
  const pivots = [];
  const axes = [];
  for (const joint of controller.joints) {
    const pos = new THREE.Vector3().setFromMatrixPosition(joint.node.matrixWorld);
    const quat = new THREE.Quaternion().setFromRotationMatrix(joint.node.matrixWorld);
    const axis = new THREE.Vector3(0, 1, 0).applyQuaternion(quat).normalize();
    pivots.push(pos);
    axes.push(axis);
  }
  const tcpPos = new THREE.Vector3().setFromMatrixPosition(controller.tcp.matrixWorld);
  const tcpQuat = new THREE.Quaternion().setFromRotationMatrix(controller.tcp.matrixWorld);
  return { pivots, axes, tcpPos, tcpQuat };
}

function tipWorld(state, offset) {
  return state.tcpPos.clone().add(new THREE.Vector3(...offset).applyQuaternion(state.tcpQuat));
}

/** 刀尖位置的解析雅可比：J_i = a_i × (p_tip − p_i)，3×n。 */
function tipJacobian(state, offset) {
  const tip = tipWorld(state, offset);
  const J = [];
  for (let i = 0; i < state.axes.length; i++) {
    const r = tip.clone().sub(state.pivots[i]);
    J.push(state.axes[i].clone().cross(r).toArray());
  }
  // 转成 3×n（行=xyz，列=关节）
  const rows = [[], [], []];
  for (const col of J) {
    rows[0].push(col[0]);
    rows[1].push(col[1]);
    rows[2].push(col[2]);
  }
  return { J: rows, tip };
}

/**
 * 位置逆解：把刀尖送到 target，阻尼最小二乘 + 零空间次级目标
 * （把关节往 qKeep 上拉，所以表现为"只平移、姿态基本不变"）。
 */
function solveTipIK(controller, target, offset, opts = {}) {
  const {
    maxIter = 120,
    tol = 1e-6,
    damping = 0.02,
    maxStep = 0.25,
    zeroGain = 0.05,
  } = opts;

  const qKeep = controller.joints.map((j) => j.angle);
  let best = { error: Infinity, q: [...qKeep] };

  for (let iter = 0; iter < maxIter; iter++) {
    const state = jointWorldState(controller);
    const { J, tip } = tipJacobian(state, offset);
    const e = target.clone().sub(tip);
    const err = e.length();
    if (err < best.error) {
      best = { error: err, q: controller.joints.map((j) => j.angle) };
    }
    if (err < tol) return { ok: true, error: err, iterations: iter };

    const n = controller.joints.length;
    const JJt = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        let s = 0;
        for (let k = 0; k < n; k++) s += J[r][k] * J[c][k];
        JJt[r][c] = s;
      }
      JJt[r][r] += damping * damping;
    }
    const inv = invert3(JJt);
    if (!inv) return { ok: false, error: err, message: '雅可比退化，逆解失败（接近奇异位形）' };

    const y = [
      inv[0][0] * e.x + inv[0][1] * e.y + inv[0][2] * e.z,
      inv[1][0] * e.x + inv[1][1] * e.y + inv[1][2] * e.z,
      inv[2][0] * e.x + inv[2][1] * e.y + inv[2][2] * e.z,
    ];

    const dq = [];
    for (let k = 0; k < n; k++) {
      dq.push(J[0][k] * y[0] + J[1][k] * y[1] + J[2][k] * y[2]);
    }

    // 零空间项：把关节拉回 qKeep，只在不影响刀尖的前提下生效
    const g = qKeep.map((v, i) => v - controller.joints[i].angle);
    const Jg = [0, 1, 2].map((r) => {
      let s = 0;
      for (let k = 0; k < n; k++) s += J[r][k] * g[k];
      return s;
    });
    const yg = [
      inv[0][0] * Jg[0] + inv[0][1] * Jg[1] + inv[0][2] * Jg[2],
      inv[1][0] * Jg[0] + inv[1][1] * Jg[1] + inv[1][2] * Jg[2],
      inv[2][0] * Jg[0] + inv[2][1] * Jg[1] + inv[2][2] * Jg[2],
    ];

    const next = controller.joints.map((joint, k) => {
      // 零空间投影：g − Jᵀ·yg，不改变刀尖位置，只把关节往 qKeep 拉
      const zero = g[k] - (J[0][k] * yg[0] + J[1][k] * yg[1] + J[2][k] * yg[2]);
      let step = dq[k] + zeroGain * zero;
      if (step > maxStep) step = maxStep;
      if (step < -maxStep) step = -maxStep;
      return joint.angle + step;
    });

    controller.setAllJoints(next);
  }

  // 没收敛：退回误差最小的那组
  controller.setAllJoints(best.q);
  return { ok: false, error: best.error, message: `逆解未收敛，最小残差 ${best.error.toExponential(2)}` };
}

/** 从 GLB 的 tooltip 网格几何里找刀尖（离节点原点最远的顶点），返回它在 tcp 系下的坐标。 */
function findToolTip(controller) {
  const toolNode = controller.robot.getObjectByName('tooltip', true);
  if (!toolNode) return null;

  const meshes = [];
  toolNode.traverse((o) => { if (o.isMesh && o.geometry) meshes.push(o); });
  if (!meshes.length) return null;

  const originWorld = new THREE.Vector3().setFromMatrixPosition(toolNode.matrixWorld);
  let farthest = null;
  let farthestDist = -1;

  for (const mesh of meshes) {
    mesh.geometry.computeBoundingBox();
    const bb = mesh.geometry.boundingBox;
    if (!bb) continue;
    for (let i = 0; i < 8; i++) {
      const corner = new THREE.Vector3(
        i & 1 ? bb.max.x : bb.min.x,
        i & 2 ? bb.max.y : bb.min.y,
        i & 4 ? bb.max.z : bb.min.z,
      );
      mesh.localToWorld(corner);
      const dist = corner.distanceTo(originWorld);
      if (dist > farthestDist) { farthestDist = dist; farthest = corner; }
    }
  }
  if (!farthest) return null;

  controller.robot.updateMatrixWorld(true);
  const local = controller.tcp.worldToLocal(farthest.clone());
  return [local.x, local.y, local.z];
}

/* ────────────────────────── 面板 ────────────────────────── */

function injectStyle(doc) {
  if (doc.getElementById('teaching-panel-style')) return;
  const style = doc.createElement('style');
  style.id = 'teaching-panel-style';
  style.textContent = `
    .coord-modes { display:grid; grid-template-columns:repeat(4,1fr); gap:6px; margin:6px 0 10px; }
    .coord-modes button { padding:7px 4px; font-size:12px; border-radius:7px; border:1px solid #33506e;
      background:#16222f; color:#cfe0f0; cursor:pointer; }
    .coord-modes button.active { background:#2f6fa8; border-color:#5aa2dd; color:#fff; font-weight:700; }
    .jog-grid { display:grid; grid-template-columns:repeat(3,1fr); gap:6px; margin:6px 0; }
    .jog-grid button { padding:8px 4px; font-size:12px; border-radius:7px; border:1px solid #2c4358;
      background:#1b2836; color:#d6e6f5; cursor:pointer; }
    .jog-grid button:disabled { opacity:.45; cursor:not-allowed; }
    .tp-table { width:100%; border-collapse:collapse; font-size:11px; margin-top:6px; }
    .tp-table th, .tp-table td { border-bottom:1px solid #23364a; padding:3px 4px; text-align:right; }
    .tp-table th:first-child, .tp-table td:first-child { text-align:left; }
    .tp-kv { font-size:12px; line-height:1.7; color:#b9cde0; }
    .tp-kv b { color:#eaf3fb; font-weight:700; }
    .tp-row { display:flex; gap:6px; }
    .tp-row > * { flex:1; }
    .tp-note { font-size:11px; color:#7f96ac; margin:4px 0 0; }
  `;
  doc.head.appendChild(style);
}

export function createTeachingPanel({ controller, scene, camera, mount, log = () => {} }) {
  if (!controller || !mount) throw new Error('[teaching-panel] 需要 controller 与挂载容器');

  const doc = mount.ownerDocument;
  injectStyle(doc);

  const state = {
    mode: 'joint',
    jointStepDeg: 1,
    linearStep: 0.2,
    toolOffset: [0, 0, 0],
    toolResult: null,
    userFrame: null,
    userPoints: [],
    toolPoints: [],
    trueOffset: null,
    rows: [],
  };

  mount.innerHTML = `
    <p class="hint" id="tp-hint">先选坐标形式，再用下面的按钮点动。</p>
    <div class="coord-modes" id="tp-modes">
      <button data-mode="joint" class="active">关节</button>
      <button data-mode="base">基座</button>
      <button data-mode="tool">工具</button>
      <button data-mode="user">用户</button>
    </div>
    <div class="tp-row" style="margin-bottom:6px">
      <label style="font-size:11px;color:#8fa6bb">关节步长(°)
        <input id="tp-joint-step" type="number" value="1" step="0.5" min="0.1" style="width:60px">
      </label>
      <label style="font-size:11px;color:#8fa6bb">直线步长(u)
        <input id="tp-linear-step" type="number" value="0.2" step="0.05" min="0.01" style="width:60px">
      </label>
    </div>
    <div class="jog-grid" id="tp-jog"></div>
    <p class="tp-note" id="tp-tip-readout">刀尖：—</p>

    <h3 style="font-size:13px;margin:12px 0 4px">工具坐标系 · 四点法</h3>
    <div class="tp-row">
      <button id="tp-record-tool">记录法兰位姿</button>
      <button id="tp-auto-tool">仿真：自动对针 4 点</button>
    </div>
    <div class="tp-row" style="margin-top:6px">
      <button id="tp-solve-tool" disabled>四点法求解</button>
      <button id="tp-clear-tool">清除</button>
    </div>
    <div class="tp-kv" id="tp-tool-readout">已记录 0/4 个位姿。</div>

    <h3 style="font-size:13px;margin:12px 0 4px">用户坐标系 · 三点法</h3>
    <div class="tp-row">
      <button id="tp-record-user">记录刀尖点</button>
      <button id="tp-solve-user" disabled>三点法求解</button>
      <button id="tp-clear-user">清除</button>
    </div>
    <div class="tp-kv" id="tp-user-readout">已记录 0/3 个点（依次为 O、X 正方向、Y 侧）。</div>

    <h3 style="font-size:13px;margin:12px 0 4px">点动验证记录</h3>
    <table class="tp-table">
      <thead><tr><th>坐标</th><th>轴</th><th>位移</th><th>方向偏差</th></tr></thead>
      <tbody id="tp-log-rows"><tr><td colspan="4" style="text-align:left;color:#6f8499">还没有点动记录</td></tr></tbody>
    </table>
  `;

  const $ = (id) => mount.querySelector(id);
  const hint = $('#tp-hint');
  const jogBox = $('#tp-jog');
  const tipReadout = $('#tp-tip-readout');
  const toolReadout = $('#tp-tool-readout');
  const userReadout = $('#tp-user-readout');
  const logRows = $('#tp-log-rows');

  /* ── gizmo ── */
  const gadgets = new THREE.Group();
  gadgets.name = 'teaching-panel-gizmo';
  scene?.add(gadgets);

  function makeTriad(name, length, opacity) {
    const group = new THREE.Group();
    group.name = name;
    const axes = [
      [new THREE.Vector3(1, 0, 0), 0xff5f56],
      [new THREE.Vector3(0, 1, 0), 0x65e397],
      [new THREE.Vector3(0, 0, 1), 0x64a8ff],
    ];
    for (const [dir, color] of axes) {
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), dir.clone().multiplyScalar(length)]);
      const mat = new THREE.LineBasicMaterial({ color, transparent: true, opacity });
      group.add(new THREE.Line(geo, mat));
    }
    return group;
  }

  const baseTriad = makeTriad('frame-base', 3, 0.55);
  const toolTriad = makeTriad('frame-tool', 2, 0.95);
  const userTriad = makeTriad('frame-user', 2, 0.95);
  const tipMarker = new THREE.Mesh(
    new THREE.SphereGeometry(0.06, 12, 12),
    new THREE.MeshBasicMaterial({ color: 0xffd166 }),
  );
  tipMarker.name = 'tool-tip-marker';
  gadgets.add(baseTriad, toolTriad, userTriad, tipMarker);

  function setTriad(triad, originLike, matrix3) {
    if (!matrix3) { triad.visible = false; return; }
    triad.visible = true;
    triad.position.copy(originLike);
    triad.quaternion.setFromRotationMatrix(
      new THREE.Matrix4().set(
        matrix3[0][0], matrix3[0][1], matrix3[0][2], 0,
        matrix3[1][0], matrix3[1][1], matrix3[1][2], 0,
        matrix3[2][0], matrix3[2][1], matrix3[2][2], 0,
        0, 0, 0, 1,
      ),
    );
  }

  function refreshGizmo() {
    const st = jointWorldState(controller);
    const tip = tipWorld(st, state.toolOffset);
    tipMarker.position.copy(tip);
    setTriad(baseTriad, new THREE.Vector3(0, 0, 0), [[1, 0, 0], [0, 1, 0], [0, 0, 1]]);

    const tcpMat = frameToMatrix({
      x: new THREE.Vector3(1, 0, 0).applyQuaternion(st.tcpQuat).toArray(),
      y: new THREE.Vector3(0, 1, 0).applyQuaternion(st.tcpQuat).toArray(),
      z: new THREE.Vector3(0, 0, 1).applyQuaternion(st.tcpQuat).toArray(),
    });
    setTriad(toolTriad, tip, state.mode === 'tool' || state.toolResult ? tcpMat : null);

    if (state.userFrame) {
      setTriad(userTriad, new THREE.Vector3(...state.userFrame.origin), frameToMatrix(state.userFrame));
    } else {
      userTriad.visible = false;
    }
  }

  (function loop() {
    requestAnimationFrame(loop);
    try { refreshGizmo(); } catch { /* 模型还没加载好 */ }
  })();

  /* ── 读数 ── */
  function refreshReadout() {
    const st = jointWorldState(controller);
    const tip = tipWorld(st, state.toolOffset);
    const parts = [`刀尖 (基座) = (${tip.x.toFixed(3)}, ${tip.y.toFixed(3)}, ${tip.z.toFixed(3)}) u`];
    if (state.userFrame) {
      const u = pointToUser(state.userFrame, tip.toArray());
      parts.push(`用户系 = (${u[0].toFixed(3)}, ${u[1].toFixed(3)}, ${u[2].toFixed(3)})`);
    }
    parts.push(`工具偏距 |t| = ${Math.hypot(...state.toolOffset).toFixed(4)} u`);
    tipReadout.textContent = parts.join('　·　');
  }

  function renderLog() {
    if (!state.rows.length) {
      logRows.innerHTML = '<tr><td colspan="4" style="text-align:left;color:#6f8499">还没有点动记录</td></tr>';
      return;
    }
    logRows.innerHTML = state.rows
      .slice(-10)
      .reverse()
      .map((r) => `<tr><td>${r.mode}</td><td>${r.axis}</td><td>${r.moved}</td><td>${r.deviation}</td></tr>`)
      .join('');
  }

  /* ── 坐标形式切换与点动按钮 ── */
  const MODE_LABEL = { joint: '关节', base: '基座', tool: '工具', user: '用户' };
  const AXES = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };

  function renderJog() {
    if (state.mode === 'joint') {
      jogBox.style.gridTemplateColumns = 'repeat(3,1fr)';
      jogBox.innerHTML = controller.joints
        .map((j, i) => `
          <button data-joint="${i}" data-sign="-1">${j.name} −</button>
          <button data-joint="${i}" data-sign="1">${j.name} +</button>
          <span style="font-size:11px;color:#7f96ac;align-self:center;text-align:center">
            ${(j.angle * RAD).toFixed(1)}°
          </span>`)
        .join('');
    } else {
      jogBox.style.gridTemplateColumns = 'repeat(2,1fr)';
      const axes = state.mode === 'user' && !state.userFrame ? [] : Object.keys(AXES);
      jogBox.innerHTML = axes
        .map((a) => `
          <button data-axis="${a}" data-sign="-1">${a.toUpperCase()} −</button>
          <button data-axis="${a}" data-sign="1">${a.toUpperCase()} +</button>`)
        .join('') || '<p class="tp-note">先完成用户坐标系校正，才有用户系点动。</p>';
    }
    hint.textContent = state.mode === 'joint'
      ? '关节模式：按关节自身转轴加减角度。'
      : `${MODE_LABEL[state.mode]}模式：刀尖沿该坐标系的轴平移，姿态由零空间项尽量保持。`;
  }

  function directionOf(axis) {
    const st = jointWorldState(controller);
    const base = new THREE.Vector3(...AXES[axis]);
    if (state.mode === 'base') return base;
    if (state.mode === 'tool') return base.clone().applyQuaternion(st.tcpQuat);
    if (state.mode === 'user' && state.userFrame) {
      const f = state.userFrame;
      const v = axis === 'x' ? f.x : axis === 'y' ? f.y : f.z;
      return new THREE.Vector3(...v);
    }
    return base;
  }

  function doJog(axis, sign) {
    const st0 = jointWorldState(controller);
    const tip0 = tipWorld(st0, state.toolOffset);
    const dir = directionOf(axis).multiplyScalar(sign).normalize();
    const target = tip0.clone().add(dir.clone().multiplyScalar(state.linearStep));
    const res = solveTipIK(controller, target, state.toolOffset);
    const st1 = jointWorldState(controller);
    const tip1 = tipWorld(st1, state.toolOffset);
    const moved = tip1.clone().sub(tip0);
    const movedLen = moved.length();
    const dev = movedLen < 1e-9 ? 180 : (Math.acos(Math.min(1, Math.max(-1, moved.clone().normalize().dot(dir)))) * RAD);
    state.rows.push({
      mode: MODE_LABEL[state.mode],
      axis: axis.toUpperCase() + (sign > 0 ? '+' : '−'),
      moved: `${movedLen.toFixed(3)} u`,
      deviation: `${dev.toFixed(4)}°`,
    });
    if (!res.ok) {
      state.rows[state.rows.length - 1].deviation += '（未收敛）';
    }
    renderLog();
    renderJog();
    refreshReadout();
  }

  jogBox.addEventListener('click', (event) => {
    const btn = event.target.closest('button');
    if (!btn) return;
    if (btn.dataset.joint !== undefined) {
      const i = Number(btn.dataset.joint);
      const sign = Number(btn.dataset.sign);
      const joint = controller.joints[i];
      const before = controller.getJointAnglesRad();
      const moved = controller.setJoint(joint, joint.angle + sign * state.jointStepDeg * DEG);
      const after = controller.getJointAnglesRad();
      const delta = (after[i] - before[i]) * RAD;
      const st0 = jointWorldState(controller);
      const tip = tipWorld(st0, state.toolOffset);
      state.rows.push({
        mode: '关节',
        axis: `${joint.name}${sign > 0 ? '+' : '−'}`,
        moved: `Δθ=${delta.toFixed(2)}°`,
        deviation: `刀尖 (${tip.x.toFixed(2)}, ${tip.y.toFixed(2)}, ${tip.z.toFixed(2)})`,
      });
      if (Math.abs(delta) < Math.abs(sign * state.jointStepDeg) - 1e-6) {
        state.rows[state.rows.length - 1].deviation += ' 到限位';
      }
      renderLog();
      renderJog();
      refreshReadout();
      return;
    }
    if (btn.dataset.axis !== undefined) {
      doJog(btn.dataset.axis, Number(btn.dataset.sign));
    }
  });

  $('#tp-modes').addEventListener('click', (event) => {
    const btn = event.target.closest('button');
    if (!btn) return;
    state.mode = btn.dataset.mode;
    for (const b of $('#tp-modes').querySelectorAll('button')) {
      b.classList.toggle('active', b === btn);
    }
    renderJog();
  });

  $('#tp-joint-step').addEventListener('change', (e) => {
    const v = Number(e.target.value);
    if (Number.isFinite(v) && v > 0) state.jointStepDeg = v;
  });
  $('#tp-linear-step').addEventListener('change', (e) => {
    const v = Number(e.target.value);
    if (Number.isFinite(v) && v > 0) state.linearStep = v;
  });

  /* ── 工具系 ── */
  function refreshToolReadout() {
    const n = state.toolPoints.length;
    const lines = [`已记录 ${n}/4 个法兰位姿。`];
    if (state.toolResult?.ok) {
      lines.push(
        `<b>|t| = ${state.toolResult.toolFrame.length.toFixed(4)} u</b>　` +
        `残差 RMS = ${state.toolResult.residual.rms.toExponential(2)} u　` +
        `最大 = ${state.toolResult.residual.max.toExponential(2)} u`,
      );
      if (state.trueOffset) {
        const err = Math.hypot(
          state.toolResult.toolFrame.offset[0] - state.trueOffset[0],
          state.toolResult.toolFrame.offset[1] - state.trueOffset[1],
          state.toolResult.toolFrame.offset[2] - state.trueOffset[2],
        );
        lines.push(`与模型真值的偏差 = <b>${err.toExponential(2)} u</b>`);
      }
    }
    toolReadout.innerHTML = lines.join('<br>');
    $('#tp-solve-tool').disabled = n < 4;
  }

  function pushToolPose(silent = false) {
    state.toolPoints.push(controller.getTCPMatrix4());
    if (!silent) log(`记录工具点 ${state.toolPoints.length}/4`);
    refreshToolReadout();
  }

  $('#tp-record-tool').addEventListener('click', () => {
    if (state.toolPoints.length >= 4) {
      log('已经记录了 4 个位姿，先「清除」再重新示教。');
      return;
    }
    pushToolPose();
  });

  $('#tp-clear-tool').addEventListener('click', () => {
    state.toolPoints = [];
    state.toolResult = null;
    state.toolOffset = [0, 0, 0];
    refreshToolReadout();
    refreshReadout();
    log('工具系标定已清除，工具偏距归零。');
  });

  $('#tp-auto-tool').addEventListener('click', () => {
    const trueOffset = state.trueOffset ?? findToolTip(controller);
    if (!trueOffset) {
      log('模型里找不到 tooltip 网格，无法仿真对针，请手动记录 4 个位姿。');
      return;
    }
    state.trueOffset = trueOffset;

    const st = jointWorldState(controller);
    const needle = tipWorld(st, trueOffset);       // 针尖：用真值算出来的固定点
    const keep = controller.joints.map((j) => j.angle);

    // 用固定种子造候选姿态，保证每次演示结果一致
    let seed = 20261127;
    const rand = () => {
      seed = (seed * 1664525 + 1013904223) % 4294967296;
      return seed / 4294967296;
    };

    const poses = [];
    for (let attempt = 0; attempt < 260 && poses.length < 4; attempt++) {
      const candidate = controller.joints.map((j) => j.lower + rand() * (j.upper - j.lower));
      controller.setAllJoints(candidate);
      const res = solveTipIK(controller, needle, trueOffset, { maxIter: 90, tol: 1e-7, maxStep: 0.3 });
      if (!res.ok) continue;
      const frame = controller.getTCPMatrix4();
      const q = controller.joints.map((j) => j.angle);

      // 贪心：与已选姿态的夹角都要足够大
      const spread = poses.map((p) => {
        const dot = p.q.reduce((s, v, i) => s + v * q[i], 0);
        return (Math.acos(Math.min(1, Math.abs(dot) / Math.max(1e-9, Math.hypot(...p.q) * Math.hypot(...q)))) * RAD);
      });
      if (spread.length && Math.min(...spread) < 12) continue;
      poses.push({ q, frame });
    }

    controller.setAllJoints(keep);
    if (poses.length < 4) {
      log(`仿真对针只找到 ${poses.length} 个可用姿态，请手动示教。`);
      return;
    }

    state.toolPoints = poses.map((p) => p.frame);
    controller.setAllJoints(poses[0].q);
    const minSpread = Math.min(
      ...poses.flatMap((a, i) => poses.slice(i + 1).map((b) => {
        const dot = a.q.reduce((s, v, k) => s + v * b.q[k], 0);
        return (Math.acos(Math.min(1, Math.abs(dot) / Math.max(1e-9, Math.hypot(...a.q) * Math.hypot(...b.q)))) * RAD);
      })),
    );
    refreshToolReadout();
    log(`已仿真记录 4 个位姿，最小姿态夹角 ${minSpread.toFixed(1)}°，点「四点法求解」。`);
  });

  $('#tp-solve-tool').addEventListener('click', () => {
    const result = solveToolFrame(state.toolPoints);
    state.toolResult = result;
    if (!result.ok) {
      log(`四点法失败：${result.message}`);
      refreshToolReadout();
      return;
    }
    state.toolOffset = result.toolFrame.offset;
    refreshToolReadout();
    refreshReadout();
    log(result.message);
  });

  /* ── 用户系 ── */
  function refreshUserReadout() {
    const n = state.userPoints.length;
    const lines = [`已记录 ${n}/3 个点（依次为 O、X 正方向、Y 侧）。`];
    if (state.userFrame && state.userVerification) {
      const f = state.userFrame;
      lines.push(
        `x_u = (${f.x.map((v) => v.toFixed(4)).join(', ')})`,
        `y_u = (${f.y.map((v) => v.toFixed(4)).join(', ')})`,
        `z_u = (${f.z.map((v) => v.toFixed(4)).join(', ')})`,
        `正交性 ${state.userVerification.orthogonality.toExponential(2)}　` +
        `往返误差 ${state.userVerification.roundTrip.toExponential(2)} u　` +
        `倾斜 ${f.tiltDeg.toFixed(2)}°`,
      );
    }
    userReadout.innerHTML = lines.join('<br>');
    $('#tp-solve-user').disabled = n < 3;
  }

  $('#tp-record-user').addEventListener('click', () => {
    if (state.userPoints.length >= 3) {
      log('已经记录了 3 个点，先「清除」再重新示教。');
      return;
    }
    const pose = controller.getTCPPose();
    const st = jointWorldState(controller);
    const tip = tipWorld(st, state.toolOffset);
    state.userPoints.push(tip.toArray());
    log(`记录用户点 ${state.userPoints.length}/3（刀尖 ${tip.x.toFixed(3)}, ${tip.y.toFixed(3)}, ${tip.z.toFixed(3)}）`);
    refreshUserReadout();
  });

  $('#tp-clear-user').addEventListener('click', () => {
    state.userPoints = [];
    state.userFrame = null;
    state.userVerification = null;
    refreshUserReadout();
    refreshReadout();
    if (state.mode === 'user') { state.mode = 'joint'; renderJog(); }
    log('用户坐标系已清除。');
  });

  $('#tp-solve-user').addEventListener('click', () => {
    const result = solveUserFrame(state.userPoints);
    if (!result.ok) {
      log(`三点法失败：${result.message}`);
      return;
    }
    state.userFrame = result.userFrame;
    state.userVerification = result.verification;
    refreshUserReadout();
    refreshReadout();
    log(result.message);
  });

  /* ── 启动 ── */
  state.trueOffset = findToolTip(controller);
  renderJog();
  refreshToolReadout();
  refreshUserReadout();
  refreshReadout();
  renderLog();
  if (state.trueOffset) {
    log(`模型刀尖（tooltip 几何）相对法兰的偏距 = ${Math.hypot(...state.trueOffset).toFixed(4)} u —— 这是四点法要还原的真值。`);
  }

  return {
    getState: () => state,
    setToolOffset: (offset) => { state.toolOffset = [...offset]; refreshReadout(); },
    setLinearStep: (v) => { state.linearStep = v; },
    dispose() {
      scene?.remove(gadgets);
      mount.innerHTML = '';
    },
  };
}

export default createTeachingPanel;
