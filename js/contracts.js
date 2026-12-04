import { parseProgram } from './dsl.js';
import { solveToolFrame, solveUserFrame } from './calibration.js';
import { createExecutor } from './executor.js';

/**
 * 实验二共享接口。
 * 三人先按本文件对接，具体实现可分别放在 ik.js、calibration.js、dsl.js。
 */

/** @typedef {{position:number[], quaternion:number[]}} Pose */

/**
 * 运动服务：成员 1 实现。
 * solveIK(targetPose, options) 返回 { ok, joints, iterations, error, singularity, message? }。
 * planMOVJ(startJoints, endJoints, options) 与
 * planMOVL(startJoints, targetPose, options) 返回
 * { ok, trajectory, duration }；trajectory 是 { t, joints, pose? } 数组。
 * 失败时返回 { ok:false, message, failedIndex?, failedTime?, link?, obstacle? }。
 * options.obstacles 为世界坐标 AABB：[{ id, min:[x,y,z], max:[x,y,z] }]。
 */
export const motionApi = {
  solveIK: async () => ({ ok: false, message: 'IK 模块尚未接入' }),
  planMOVJ: async () => [],
  planMOVL: async () => [],
  emergencyStop: () => {},
};

/**
 * 标定服务：成员 2 实现。
 * toolPoints 是四组法兰位姿，userPoints 依次为 O、X+、Y 侧点。
 */
export const calibrationApi = {
  solveToolFrame,
  solveUserFrame,
};

/**
 * 指令服务：成员 3 实现。
 * parseProgram(text) 返回 { ok, instructions, errors }；执行器通过 motionApi 调度运动。
 */
export const programApi = {
  parseProgram,
  createExecutor,
};


