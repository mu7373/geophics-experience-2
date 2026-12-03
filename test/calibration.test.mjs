import test from 'node:test';
import assert from 'node:assert/strict';
import {
  solveToolFrame,
  solveUserFrame,
  pointToUser,
  pointToBase,
} from '../js/calibration.js';

// ── 构造用的小工具（不依赖 three） ──────────────────────────────
const axisAngle = (ax, deg) => {
  const h = (deg * Math.PI) / 180 / 2;
  const s = Math.sin(h);
  return [ax[0] * s, ax[1] * s, ax[2] * s, Math.cos(h)];
};
const quatToMat = ([x, y, z, w]) => [
  [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
];
const matMul = (A, B) => {
  const C = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i += 1)
    for (let j = 0; j < 3; j += 1)
      for (let k = 0; k < 3; k += 1) C[i][j] += A[i][k] * B[k][j];
  return C;
};
const matVec = (A, v) => [
  A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
  A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
  A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2],
];
const col = (M, i) => [M[0][i], M[1][i], M[2][i]];
const rotZ = (deg) => {
  const a = (deg * Math.PI) / 180;
  return [[Math.cos(a), -Math.sin(a), 0], [Math.sin(a), Math.cos(a), 0], [0, 0, 1]];
};
const rotX = (deg) => {
  const a = (deg * Math.PI) / 180;
  return [[1, 0, 0], [0, Math.cos(a), -Math.sin(a)], [0, Math.sin(a), Math.cos(a)]];
};
/** 把旋转矩阵 + 平移包成 THREE.Matrix4 那种 { elements } 列主序对象。 */
const asMatrix4 = (R, p) => {
  const e = new Array(16).fill(0);
  for (let r = 0; r < 3; r += 1) for (let c = 0; c < 3; c += 1) e[c * 4 + r] = R[r][c];
  e[12] = p[0];
  e[13] = p[1];
  e[14] = p[2];
  e[15] = 1;
  return { elements: e };
};

// ── 工具坐标系四点法 ────────────────────────────────────────────
const TRUTH = [0.05, -0.12, 0.31];
const FIXED = [1.2, 3.4, -0.8];

const ROTATIONS = [
  matMul(matMul(quatToMat(axisAngle([0, 0, 1], 20)), quatToMat(axisAngle([1, 0, 0], 35))), quatToMat(axisAngle([0, 1, 0], -15))),
  matMul(matMul(quatToMat(axisAngle([0, 0, 1], -60)), quatToMat(axisAngle([1, 0, 0], 10))), quatToMat(axisAngle([0, 1, 0], 40))),
  matMul(matMul(quatToMat(axisAngle([0, 0, 1], 110)), quatToMat(axisAngle([1, 0, 0], -25))), quatToMat(axisAngle([0, 1, 0], 5))),
  matMul(matMul(quatToMat(axisAngle([0, 0, 1], -140)), quatToMat(axisAngle([1, 0, 0], 50))), quatToMat(axisAngle([0, 1, 0], -30))),
];

/** 用已知偏距与固定刀尖反推 4 个法兰位姿：p_i = P − R_i·t。 */
const toolPoses = ROTATIONS.map((R) => {
  const rt = matVec(R, TRUTH);
  return asMatrix4(R, [FIXED[0] - rt[0], FIXED[1] - rt[1], FIXED[2] - rt[2]]);
});

test('四点法能还原已知的工具偏距', () => {
  const result = solveToolFrame(toolPoses);
  assert.equal(result.ok, true, result.message);
  const [x, y, z] = result.toolFrame.offset;
  assert.ok(Math.abs(x - TRUTH[0]) < 1e-9, `x=${x}`);
  assert.ok(Math.abs(y - TRUTH[1]) < 1e-9, `y=${y}`);
  assert.ok(Math.abs(z - TRUTH[2]) < 1e-9, `z=${z}`);
  assert.ok(Math.abs(result.toolFrame.length - Math.hypot(...TRUTH)) < 1e-9);
  assert.ok(result.residual.rms < 1e-9, `rms=${result.residual.rms}`);
});

test('四点法不足 4 点要明确失败', () => {
  const result = solveToolFrame(toolPoses.slice(0, 3));
  assert.equal(result.ok, false);
  assert.match(result.message, /4/);
});

test('四点法对退化姿态不给出静默的错误结果', () => {
  // 4 个姿态完全相同：解不唯一，至少残差要能反映出来（解出的偏距不能当作可信值）
  const same = [toolPoses[0], toolPoses[0], toolPoses[0], toolPoses[0]];
  const result = solveToolFrame(same);
  if (result.ok) {
    assert.ok(result.residual.max > 1e-6 || result.toolFrame.length < 1e-6,
      '退化姿态下应给出明显残差或退化解');
  }
});

// ── 用户坐标系三点法 ────────────────────────────────────────────
const JW = matMul(rotZ(25), rotX(18));
const ORIGIN = [-1.0, 6.5, -8.0];
const UX = col(JW, 0);
const UY = col(JW, 1);
const along = (u, s) => [ORIGIN[0] + u[0] * s, ORIGIN[1] + u[1] * s, ORIGIN[2] + u[2] * s];
const PX = along(UX, 2.0);
const PY = along(UY, 1.5);

test('三点法解出的坐标系与构造时一致', () => {
  const result = solveUserFrame([ORIGIN, PX, PY]);
  assert.equal(result.ok, true, result.message);
  const { userFrame } = result;
  for (let i = 0; i < 3; i += 1) {
    assert.ok(Math.abs(userFrame.x[i] - UX[i]) < 1e-9, `x[${i}]`);
    assert.ok(Math.abs(userFrame.y[i] - UY[i]) < 1e-9, `y[${i}]`);
  }
  assert.ok(result.verification.orthogonality < 1e-12);
  assert.ok(result.verification.maxResidual < 1e-9);
});

test('三点在用户系下应落在 (0,0,0)/(L,0,0)/(0,D,0)', () => {
  const { userFrame } = solveUserFrame([ORIGIN, PX, PY]);
  const local = [ORIGIN, PX, PY].map((p) => pointToUser(userFrame, p));
  const expect = [[0, 0, 0], [2.0, 0, 0], [0, 1.5, 0]];
  for (let i = 0; i < 3; i += 1) {
    for (let k = 0; k < 3; k += 1) {
      assert.ok(Math.abs(local[i][k] - expect[i][k]) < 1e-9, `点${i} 轴${k} = ${local[i][k]}`);
    }
  }
});

test('用户系与基座之间往返变换无误差', () => {
  const { userFrame } = solveUserFrame([ORIGIN, PX, PY]);
  for (const p of [ORIGIN, PX, PY, [0.3, 1.1, 2.2]]) {
    const back = pointToBase(userFrame, pointToUser(userFrame, p));
    for (let k = 0; k < 3; k += 1) {
      assert.ok(Math.abs(back[k] - p[k]) < 1e-9, `往返 ${k}`);
    }
  }
});

test('三点共线要明确失败', () => {
  const result = solveUserFrame([ORIGIN, along(UX, 2.0), along(UX, 4.0)]);
  assert.equal(result.ok, false);
  assert.match(result.message, /共线/);
});

test('三点间距退化到数值零时要明确失败', () => {
  const result = solveUserFrame([ORIGIN, along(UX, 1e-9), along(UY, 1e-9)]);
  assert.equal(result.ok, false);
  assert.ok(/间距|共线/.test(result.message), result.message);
});
