/**
 * calibration.js —— 成员 2：坐标系校正（工具系四点法 / 用户系三点法）
 *
 * 纯数学模块：不 import three，也不碰 DOM，可以直接在 node 里跑。
 * 位姿入参兼容三种写法：
 *   · THREE.Matrix4（robotController.getTCPMatrix4() 的返回值，有 .elements）
 *   · { p:[x,y,z], R:[[r00,r01,r02],[r10,...],[r20,...]] }
 *   · { position:[x,y,z] | {x,y,z}, quaternion:[x,y,z,w] | {x,y,z,w} }
 *
 * 约定：位置单位沿用模型单位（与 robot-model.json 一致），角度内部弧度。
 * 所有失败都返回 { ok:false, message }，不静默吞错。
 */

const EPS = 1e-12;

/* ────────────────────────── 向量与矩阵小工具 ────────────────────────── */

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const norm = (a) => Math.sqrt(dot(a, a));
const unit = (a) => {
  const n = norm(a);
  return n < EPS ? null : [a[0] / n, a[1] / n, a[2] / n];
};
const matVec = (R, v) => [
  R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
  R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
  R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
];
const identity3 = () => [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

function quatToMat3(q) {
  const [x, y, z, w] = q;
  const n = Math.hypot(x, y, z, w) || 1;
  const X = x / n, Y = y / n, Z = z / n, W = w / n;
  return [
    [1 - 2 * (Y * Y + Z * Z), 2 * (X * Y - Z * W), 2 * (X * Z + Y * W)],
    [2 * (X * Y + Z * W), 1 - 2 * (X * X + Z * Z), 2 * (Y * Z - X * W)],
    [2 * (X * Z - Y * W), 2 * (Y * Z + X * W), 1 - 2 * (X * X + Y * Y)],
  ];
}

const toArray3 = (v) => {
  if (!v) return null;
  if (Array.isArray(v)) return [Number(v[0]), Number(v[1]), Number(v[2])];
  if (typeof v === 'object') return [Number(v.x), Number(v.y), Number(v.z)];
  return null;
};

const toArray4 = (q) => {
  if (!q) return null;
  if (Array.isArray(q)) return [Number(q[0]), Number(q[1]), Number(q[2]), Number(q[3])];
  if (typeof q === 'object') return [Number(q.x), Number(q.y), Number(q.z), Number(q.w)];
  return null;
};

/**
 * 把各种位姿写法统一成 { p:[3], R:[[3],[3]] }。
 * THREE.Matrix4 是列主序：e[c*4+r] 就是 R[r][c]，平移在 e[12..14]。
 */
export function poseToFrame(pose) {
  if (!pose) throw new Error('[calibration] 位姿为空');

  if (Array.isArray(pose.elements) && pose.elements.length === 16) {
    const e = pose.elements;
    return {
      p: [e[12], e[13], e[14]],
      R: [
        [e[0], e[4], e[8]],
        [e[1], e[5], e[9]],
        [e[2], e[6], e[10]],
      ],
    };
  }
  const R = pose.R;
  if (Array.isArray(R) && R.length === 3 && Array.isArray(R[0]) && R[0].length === 3) {
    return { p: toArray3(pose.p), R: R.map((row) => row.map(Number)) };
  }
  const pos = toArray3(pose.position ?? pose.p);
  const quat = toArray4(pose.quaternion ?? pose.quat);
  if (pos && quat) return { p: pos, R: quatToMat3(quat) };

  throw new Error('[calibration] 无法识别的位姿格式，需要 Matrix4 / {p,R} / {position,quaternion}');
}

/* ────────────────────────── 线性方程 ────────────────────────── */

/** 高斯消元（列主元）。奇异时返回 null。 */
export function solveLinear(A, b) {
  const n = b.length;
  const M = A.map((row, i) => [...row.map(Number), Number(b[i])]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let r = col + 1; r < n; r++) {
      if (Math.abs(M[r][col]) > Math.abs(M[pivot][col])) pivot = r;
    }
    if (Math.abs(M[pivot][col]) < 1e-10) return null;
    if (pivot !== col) [M[pivot], M[col]] = [M[col], M[pivot]];
    const pv = M[col][col];
    for (let c = col; c <= n; c++) M[col][c] /= pv;
    for (let r = 0; r < n; r++) {
      if (r === col) continue;
      const f = M[r][col];
      if (f === 0) continue;
      for (let c = col; c <= n; c++) M[r][c] -= f * M[col][c];
    }
  }
  return M.map((row) => row[n]);
}

/* ────────────────────────── 工具坐标系：四点法 ────────────────────────── */

/** 某位姿下的刀尖位置（基坐标）。 */
export function toolTipFromPose(pose, offset) {
  const f = poseToFrame(pose);
  return add(f.p, matVec(f.R, offset));
}

/**
 * 四点法：让刀尖顶住同一点 P，示教 4 个不同姿态。
 *   p_i + R_i · t = P
 * 每个姿态 3 个方程，4 姿态 12 方程、6 未知量（t 与 P），堆成超定方程用最小二乘。
 * 几何意义是 4 个球面的交点；姿态越分散，方程组条件数越小。
 *
 * @param {Array} toolPoints 至少 4 个法兰位姿（Matrix4 / {p,R} / {position,quaternion}）
 * @returns {{ok:boolean, toolFrame:?{offset:number[], fixedPoint:number[]}, residual:?{rms,max,list}, message?:string}}
 */
export function solveToolFrame(toolPoints) {
  if (!Array.isArray(toolPoints) || toolPoints.length < 4) {
    return {
      ok: false,
      toolFrame: null,
      residual: null,
      message: `工具坐标系至少要 4 个示教位姿，当前 ${Array.isArray(toolPoints) ? toolPoints.length : 0} 个`,
    };
  }

  let frames;
  try {
    frames = toolPoints.map(poseToFrame);
  } catch (error) {
    return { ok: false, toolFrame: null, residual: null, message: error.message };
  }

  // 法方程 (AᵀA)x = Aᵀb，x = [t(3), P(3)]
  const M = Array.from({ length: 6 }, () => new Array(6).fill(0));
  const rhs = new Array(6).fill(0);
  for (const { p, R } of frames) {
    for (let r = 0; r < 3; r++) {
      const row = [R[r][0], R[r][1], R[r][2], 0, 0, 0];
      row[3 + r] = -1;
      const val = -p[r];
      for (let i = 0; i < 6; i++) {
        rhs[i] += row[i] * val;
        for (let j = 0; j < 6; j++) M[i][j] += row[i] * row[j];
      }
    }
  }

  const x = solveLinear(M, rhs);
  if (!x) {
    return {
      ok: false,
      toolFrame: null,
      residual: null,
      message: '示教姿态太接近（或近似共面），方程奇异。请让 4 个姿态的方向差别更大一些。',
    };
  }

  const offset = [x[0], x[1], x[2]];
  const fixedPoint = [x[3], x[4], x[5]];
  const list = frames.map(({ p, R }) => norm(sub(add(p, matVec(R, offset)), fixedPoint)));
  const rms = Math.sqrt(list.reduce((s, r) => s + r * r, 0) / list.length);
  const max = Math.max(...list);

  return {
    ok: true,
    toolFrame: { offset, fixedPoint, length: norm(offset) },
    residual: { rms, max, list },
    message: `四点法完成：|offset| = ${norm(offset).toFixed(4)}，残差 RMS = ${rms.toExponential(2)}`,
  };
}

/* ────────────────────────── 坐标系变换 ────────────────────────── */

/** 三点法：O、X 正方向一点、XY 平面内 Y 正侧一点 → 正交右手系 {origin,x,y,z}。 */
export function makeUserFrame(p0, p1, p2) {
  const x = unit(sub(p1, p0));
  if (!x) throw new Error('[calibration] 原点与 X 方向点重合了');
  const z = unit(cross(x, sub(p2, p0)));
  if (!z) throw new Error('[calibration] 三点共线，确定不了 XY 平面');
  // 右手系：y = z × x，这样第三点必然落在 +Y 侧，不必再判"点选在轴的哪一边"
  const y = cross(z, x);
  return { origin: [p0[0], p0[1], p0[2]], x, y, z };
}

export function pointToUser(frame, p) {
  const d = sub(p, frame.origin);
  return [dot(frame.x, d), dot(frame.y, d), dot(frame.z, d)];
}

export function pointToBase(frame, p) {
  return add(frame.origin, add(scale(frame.x, p[0]), add(scale(frame.y, p[1]), scale(frame.z, p[2]))));
}

export function rotationToUser(frame, R) {
  const A = [
    [frame.x[0], frame.y[0], frame.z[0]],
    [frame.x[1], frame.y[1], frame.z[1]],
    [frame.x[2], frame.y[2], frame.z[2]],
  ];
  const AT = [0, 1, 2].map((i) => [A[0][i], A[1][i], A[2][i]]);
  const out = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      out[i][j] = AT[i][0] * R[0][j] + AT[i][1] * R[1][j] + AT[i][2] * R[2][j];
    }
  }
  return out;
}

/** 坐标系的三根轴（列向量）转成 3×3 旋转矩阵，行主序，给 gizmo / 报表用。 */
export function frameToMatrix(frame) {
  return [
    [frame.x[0], frame.y[0], frame.z[0]],
    [frame.x[1], frame.y[1], frame.z[1]],
    [frame.x[2], frame.y[2], frame.z[2]],
  ];
}

/** 三点在用户系下应当恰好是 (0,0,0)、(d,0,0)、(u,v,0)，据此评估解算质量。 */
export function verifyUserFrame(frame, points) {
  const [p0, p1, p2] = points;
  const d = norm(sub(p1, p0));
  const u = dot(sub(p2, p0), frame.x);
  const v = dot(sub(p2, p0), frame.y);
  const got = [pointToUser(frame, p0), pointToUser(frame, p1), pointToUser(frame, p2)];
  const expected = [[0, 0, 0], [d, 0, 0], [u, v, 0]];
  const residuals = got.map((g, i) => norm(sub(g, expected[i])));
  const orthogonality = Math.max(
    Math.abs(dot(frame.x, frame.y)),
    Math.abs(dot(frame.y, frame.z)),
    Math.abs(dot(frame.z, frame.x)),
  );
  return {
    orthogonality,
    residuals,
    maxResidual: Math.max(...residuals),
    userCoordinates: got,
    spacing: d,
    yOffset: v,
  };
}

export function roundTripError(frame, points) {
  let max = 0;
  for (const p of points) {
    max = Math.max(max, norm(sub(pointToBase(frame, pointToUser(frame, p)), p)));
  }
  return max;
}

/**
 * 三点法：userPoints 依次为 O、X 正方向点、Y 侧点。
 * @returns {{ok:boolean, userFrame:?object, verification:?object, message?:string}}
 */
export function solveUserFrame(userPoints) {
  if (!Array.isArray(userPoints) || userPoints.length < 3) {
    return {
      ok: false,
      userFrame: null,
      message: `用户坐标系至少要 3 个示教点（O / X+ / Y 侧），当前 ${Array.isArray(userPoints) ? userPoints.length : 0} 个`,
    };
  }
  const pts = userPoints.slice(0, 3).map(toArray3);
  if (pts.some((p) => !p || p.some((v) => !Number.isFinite(v)))) {
    return { ok: false, userFrame: null, message: '用户坐标点的格式不对，需要 [x,y,z]' };
  }

  let frame;
  try {
    frame = makeUserFrame(pts[0], pts[1], pts[2]);
  } catch (error) {
    return { ok: false, userFrame: null, message: error.message };
  }

  const verification = verifyUserFrame(frame, pts);
  if (verification.spacing <= 1e-6) {
    return {
      ok: false,
      userFrame: null,
      message: `原点与 X 方向点太近（${verification.spacing.toExponential(2)}），Z 方向会数值不稳定；请让三点间距大于 10 mm`,
    };
  }

  const tiltDeg = (Math.acos(Math.min(1, Math.abs(frame.z[1]))) * 180) / Math.PI;
  return {
    ok: true,
    userFrame: { ...frame, tiltDeg },
    verification: { ...verification, roundTrip: roundTripError(frame, pts) },
    message: `三点法完成：正交性 ${verification.orthogonality.toExponential(2)}，往返误差 ${roundTripError(frame, pts).toExponential(2)}`,
  };
}

export const __internals = { quatToMat3, identity3 };
export default { solveToolFrame, solveUserFrame };
