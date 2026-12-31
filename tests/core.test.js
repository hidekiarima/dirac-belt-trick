'use strict';
const assert = require('assert');
const C = require('../core.js');

function near(a, b, eps, msg) {
  assert.ok(Math.abs(a - b) <= (eps || 1e-9), `${msg}: ${a} vs ${b}`);
}
function vecNear(a, b, eps, msg) {
  for (let i = 0; i < 3; i++) near(a[i], b[i], eps, `${msg}[${i}]`);
}

// Anchors stay fixed and cube ends stay attached, in both modes,
// for a sweep of angles including negative and multi-turn values.
for (const mode of ['auto', 'naive']) {
  for (let theta = -1440; theta <= 1440; theta += 15) {
    const cubeQ = C.cubeQuaternion(theta);
    for (const belt of C.BELTS) {
      const anchor = C.beltSample(belt, 0, theta, mode, 0).point;
      vecNear(anchor, C.vScale(belt.dir, C.ANCHOR_DIST), 1e-9,
        `${mode} anchor ${belt.id} theta=${theta}`);
      const end = C.beltSample(belt, 1, theta, mode, 0).point;
      vecNear(end, C.qRotate(cubeQ, C.vScale(belt.dir, C.CUBE_HALF)), 1e-9,
        `${mode} cube end ${belt.id} theta=${theta}`);
    }
  }
}

// Auto mode: straight at even turns, tangled at odd turns.
// "Straight" = every belt point back on its original radial line.
function maxDeviationFromStraight(theta, mode, u) {
  let worst = 0;
  for (const belt of C.BELTS) {
    for (let i = 0; i <= 40; i++) {
      const t = i / 40;
      const r = C.ANCHOR_DIST - t * (C.ANCHOR_DIST - C.CUBE_HALF);
      const p = C.beltSample(belt, t, theta, mode, u || 0).point;
      const straight = C.vScale(belt.dir, r);
      worst = Math.max(worst, C.vLen(C.vSub(p, straight)));
    }
  }
  return worst;
}
for (const theta of [0, 720, -720, 1440]) {
  near(maxDeviationFromStraight(theta, 'auto'), 0, 1e-9, `auto straight at ${theta}`);
}
for (const theta of [360, -360, 1080]) {
  assert.ok(maxDeviationFromStraight(theta, 'auto') > 0.5,
    `auto tangled at ${theta}`);
}
// Naive mode winds up: at 720 it is far from straight...
assert.ok(maxDeviationFromStraight(720, 'naive', 0) > 0.5, 'naive wound at 720');
// ...but the untangle deformation brings it back to straight with the
// cube held fixed, and both ends stay put throughout.
near(maxDeviationFromStraight(720, 'naive', 1), 0, 1e-9, 'untangled at u=1');
for (let u = 0; u <= 1.0001; u += 0.1) {
  for (const belt of C.BELTS) {
    vecNear(C.beltSample(belt, 0, 720, 'naive', u).point,
      C.vScale(belt.dir, C.ANCHOR_DIST), 1e-9, `untangle anchor u=${u}`);
    vecNear(C.beltSample(belt, 1, 720, 'naive', u).point,
      C.vScale(belt.dir, C.CUBE_HALF), 1e-9, `untangle cube end u=${u}`);
  }
}

// Continuity: no jumps as theta advances in 1-degree steps (auto mode),
// and no jumps along the belt.
for (let theta = -1440; theta < 1440; theta += 1) {
  for (let i = 0; i <= 10; i++) {
    const t = i / 10;
    const a = C.frameQuaternion(t, theta, 'auto', 0);
    const b = C.frameQuaternion(t, theta + 1, 'auto', 0);
    assert.ok(C.qAngleBetween(a, b) < 0.35,
      `frame jump at theta=${theta} t=${t}: ${C.qAngleBetween(a, b)}`);
  }
}

// Belt points never enter the cube (in cube body coordinates).
for (const mode of ['auto', 'naive']) {
  for (let theta = 0; theta <= 1440; theta += 10) {
    const cubeQ = C.cubeQuaternion(theta);
    for (const belt of C.BELTS) {
      for (let i = 1; i < 40; i++) {
        const t = i / 40;
        const p = C.beltSample(belt, t, theta, mode, 0).point;
        const body = C.qRotate(C.qConj(cubeQ), p);
        const m = Math.max(Math.abs(body[0]), Math.abs(body[1]), Math.abs(body[2]));
        assert.ok(m >= C.CUBE_HALF - 1e-9,
          `${mode} belt inside cube theta=${theta} t=${t} m=${m}`);
      }
    }
  }
}

// Turn state / parity.
assert.strictEqual(C.turnState(360).oddTurn, true);
assert.strictEqual(C.turnState(720).oddTurn, false);
assert.strictEqual(C.turnState(-360).oddTurn, true);
near(C.turnState(360).quatW, -1, 1e-12, 'quatW at 360');
near(C.turnState(720).quatW, 1, 1e-12, 'quatW at 720');
near(C.turnState(450).orientationDeg, 90, 1e-12, 'orientation at 450');

console.log('all core tests passed');

// --- necktie scene ---
// Fixed end stays put, tip stays on the axis, in both modes.
for (const mode of ['auto', 'naive']) {
  for (let theta = -1440; theta <= 1440; theta += 15) {
    vecNear(C.tieSample(0, theta, mode, 0).point,
      [-C.TIE_HALF_LENGTH, 0, 0], 1e-9, `tie fixed end ${mode} ${theta}`);
    vecNear(C.tieSample(1, theta, mode, 0).point,
      [C.TIE_HALF_LENGTH, 0, 0], 1e-9, `tie tip ${mode} ${theta}`);
  }
}
// Auto mode: straight at even turns, looped/twisted at odd turns.
function tieDeviation(theta, mode, u) {
  let worst = 0;
  for (let i = 0; i <= 40; i++) {
    const t = i / 40;
    const x = -C.TIE_HALF_LENGTH + t * 2 * C.TIE_HALF_LENGTH;
    const p = C.tieSample(t, theta, mode, u || 0).point;
    worst = Math.max(worst, C.vLen(C.vSub(p, [x, 0, 0])));
  }
  return worst;
}
for (const theta of [0, 720, -720, 1440]) {
  near(tieDeviation(theta, 'auto'), 0, 1e-9, `tie auto straight at ${theta}`);
}
for (const theta of [360, -360, 1080]) {
  assert.ok(tieDeviation(theta, 'auto') > 0.5, `tie auto tangled at ${theta}`);
}
// Naive 720 is twisted (width direction winds twice) but untangles at u=1
// with both ends fixed.
near(tieDeviation(720, 'naive', 1), 0, 1e-9, 'tie untangled at u=1');
for (let u = 0; u <= 1.0001; u += 0.1) {
  vecNear(C.tieSample(0, 720, 'naive', u).point,
    [-C.TIE_HALF_LENGTH, 0, 0], 1e-9, `tie untangle fixed u=${u}`);
  vecNear(C.tieSample(1, 720, 'naive', u).point,
    [C.TIE_HALF_LENGTH, 0, 0], 1e-9, `tie untangle tip u=${u}`);
}
// Tip frame at whole turns: orientation back to start, but the frame
// quaternion is -1 at odd turns (the hidden label).
near(C.frameQuaternionX(1, 360, 'auto', 0)[0], -1, 1e-12, 'tie tip q at 360');
near(C.frameQuaternionX(1, 720, 'auto', 0)[0], 1, 1e-12, 'tie tip q at 720');
console.log('necktie tests passed');
