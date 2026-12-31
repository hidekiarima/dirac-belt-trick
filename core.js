'use strict';
/*
 * Dirac belt trick core math.
 *
 * A cube sits at the origin. One flat belt is attached to the centre of
 * each of its six faces; the other end of every belt is fixed to an
 * external anchor on the corresponding coordinate axis. The cube rotates
 * about the vertical (z) axis by theta degrees.
 *
 * A point of a belt is described by t in [0, 1]:
 *   t = 0  the fixed anchor end
 *   t = 1  the end attached to the cube
 * Its "frame" (the orientation of the ribbon cross-section there) is a
 * rotation given by a unit quaternion q(t, theta). The centreline point
 * starts at d * r(t) (d = face direction, r = distance from the centre)
 * and is carried to q(t, theta) applied to that starting point.
 *
 * Two ways of choosing q are provided:
 *
 *  mode "naive"  q rotates by t * theta about z. The belt simply winds
 *                up: one wrap at 360 degrees, two wraps at 720 degrees.
 *
 *  mode "auto"   q is a normalised blend between the identity quaternion
 *                and the cube quaternion cos(theta/2) + sin(theta/2) k,
 *                with a sideways detour term eps * sin(pi t) *
 *                sin(theta/4) i. The detour is what lets the belt slip
 *                around the cube instead of winding tighter: at 360
 *                degrees the belt is still tangled (the frame twists
 *                once along its length), at 720 degrees it is straight
 *                again, and this repeats with period 1440 degrees, so
 *                odd numbers of turns are tangled and even numbers are
 *                not. This models moving the belts around while turning.
 *
 * In naive mode an extra parameter u in [0, 1] untangles the belts while
 * the cube is held fixed. It is only meaningful when theta is a multiple
 * of 720 degrees (so that both belt ends have the identity frame); at
 * odd multiples of 360 degrees no such deformation exists, which is the
 * whole point of the trick.
 */

var CUBE_HALF = 0.55;   // half side length of the cube
var ANCHOR_DIST = 2.35; // distance of the fixed anchors from the centre
var BELT_WIDTH = 0.2;
var AUTO_EPS = 0.6;
var UNTANGLE_EPS = 0.7;

function clamp(x, lo, hi) { return x < lo ? lo : (x > hi ? hi : x); }
function deg2rad(d) { return d * Math.PI / 180; }

/* --- vectors (plain [x, y, z] arrays) --- */
function vAdd(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
function vSub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function vScale(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
function vDot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function vCross(a, b) {
  return [a[1] * b[2] - a[2] * b[1],
          a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]];
}
function vLen(a) { return Math.sqrt(vDot(a, a)); }
function vNorm(a) { var l = vLen(a) || 1; return vScale(a, 1 / l); }

/* --- quaternions ([w, x, y, z]) --- */
function qMul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]
  ];
}
function qConj(q) { return [q[0], -q[1], -q[2], -q[3]]; }
function qNorm(q) {
  var l = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]) || 1;
  return [q[0] / l, q[1] / l, q[2] / l, q[3] / l];
}
function qRotate(q, v) {
  return qMul(qMul(q, [0, v[0], v[1], v[2]]), qConj(q)).slice(1);
}
/* Rotation angle (0..pi) of the relative rotation between two frames. */
function qAngleBetween(a, b) {
  var d = Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
  return 2 * Math.acos(clamp(d, 0, 1));
}

/* Quaternion of the cube itself: rotation by theta about z. */
function cubeQuaternion(thetaDeg) {
  var half = deg2rad(thetaDeg) / 2;
  return [Math.cos(half), 0, 0, Math.sin(half)];
}

/*
 * Frame quaternion at belt parameter t.
 * mode: 'auto' | 'naive'; untangleU only used in naive mode.
 */
function frameQuaternion(t, thetaDeg, mode, untangleU) {
  var theta = deg2rad(thetaDeg);
  if (mode === 'auto') {
    var raw = [
      (1 - t) + t * Math.cos(theta / 2),
      AUTO_EPS * Math.sin(Math.PI * t) * Math.sin(theta / 4),
      0,
      t * Math.sin(theta / 2)
    ];
    return qNorm(raw);
  }
  // naive winding
  var q = [Math.cos(t * theta / 2), 0, 0, Math.sin(t * theta / 2)];
  var u = untangleU || 0;
  if (u > 0) {
    var blended = [
      (1 - u) * q[0] + u,
      UNTANGLE_EPS * Math.sin(Math.PI * u) * Math.sin(Math.PI * t),
      0,
      (1 - u) * q[3]
    ];
    q = qNorm(blended);
  }
  return q;
}

/*
 * Same frame construction with the twist axis along x instead of z,
 * for the single-necktie scene: the tie lies along the x axis, one end
 * fixed, the tip twisted by theta about the tie's own length. Component
 * permutation [w, x, y, z] -> [w, z, y, x] maps the z-axis version onto
 * the x-axis version (the sideways detour moves from i to k).
 */
function frameQuaternionX(t, thetaDeg, mode, untangleU) {
  var q = frameQuaternion(t, thetaDeg, mode, untangleU);
  return [q[0], q[3], q[2], q[1]];
}

var TIE_HALF_LENGTH = 2.15; // tie runs from x=-2.15 (fixed) to x=+2.15 (tip)

function smoothstep(a, b, x) {
  var s = clamp((x - a) / (b - a), 0, 1);
  return s * s * (3 - 2 * s);
}
/* Half width of the tie at parameter t: narrow at the fixed end, wide
 * blade near the tip, tapering to the point. */
function tieHalfWidth(t) {
  var base = 0.11 + 0.23 * smoothstep(0.1, 0.85, t);
  return base * (1 - 0.94 * smoothstep(0.9, 1, t));
}

/*
 * Centreline point and ribbon directions of the necktie at parameter t
 * (0 = fixed end, 1 = tip). In the straight state the tie lies flat:
 * length along x, width along y, face normal along z.
 */
function tieSample(t, thetaDeg, mode, untangleU) {
  var x = -TIE_HALF_LENGTH + t * 2 * TIE_HALF_LENGTH;
  var q = frameQuaternionX(t, thetaDeg, mode, untangleU);
  return {
    point: qRotate(q, [x, 0, 0]),
    widthVec: qRotate(q, [0, 1, 0]),
    normalVec: qRotate(q, [0, 0, 1]),
    halfWidth: tieHalfWidth(t),
    q: q
  };
}

/* The six belts. dir = face direction, widthDir = ribbon width direction
 * in the straight (theta = 0) state, color per axis like the video. */
var BELTS = [
  { id: 'top',    dir: [0, 0, 1],  widthDir: [-1, 0, 0], color: '#7d9bf0', name: '上（青）' },
  { id: 'bottom', dir: [0, 0, -1], widthDir: [1, 0, 0], color: '#2b50c8', name: '下（濃い青）' },
  { id: 'right',  dir: [1, 0, 0],  widthDir: [0, 0, 1], color: '#e4572e', name: '右（赤橙）' },
  { id: 'left',   dir: [-1, 0, 0], widthDir: [0, 0, -1], color: '#f0a08e', name: '左（サーモン）' },
  { id: 'back',   dir: [0, 1, 0],  widthDir: [0, 0, 1], color: '#6fc7a5', name: '奥（ミント）' },
  { id: 'front',  dir: [0, -1, 0], widthDir: [0, 0, -1], color: '#12808c', name: '手前（ティール）' }
];

/*
 * Centreline point and ribbon directions of a belt at parameter t.
 * The point is pushed radially outward just enough to stay outside the
 * (rotated) cube, so belts hug the cube instead of cutting its corners.
 * The push vanishes at both ends, so the anchor and the cube attachment
 * stay exactly where they belong.
 */
function beltSample(belt, t, thetaDeg, mode, untangleU) {
  var r = ANCHOR_DIST - t * (ANCHOR_DIST - CUBE_HALF);
  var q = frameQuaternion(t, thetaDeg, mode, untangleU);
  var point = qRotate(q, vScale(belt.dir, r));

  var cubeQ = cubeQuaternion(thetaDeg);
  var body = qRotate(qConj(cubeQ), point);
  var m = Math.max(Math.abs(body[0]), Math.abs(body[1]), Math.abs(body[2]));
  var clearance = 0.055 * Math.sin(Math.PI * t);
  if (m > 1e-9 && m < CUBE_HALF + clearance) {
    point = vScale(point, (CUBE_HALF + clearance) / m);
  }

  var widthVec = qRotate(q, belt.widthDir);
  var normalVec = qRotate(q, vCross(belt.dir, belt.widthDir));
  return { point: point, widthVec: widthVec, normalVec: normalVec, q: q };
}

/* State summary for a given theta: how many turns, parity, and the
 * quaternion sign label (+1 at even turns, -1 at odd turns). */
function turnState(thetaDeg) {
  var turns = thetaDeg / 360;
  var nearest = Math.round(turns);
  var atWholeTurn = Math.abs(thetaDeg - nearest * 360) < 0.5;
  return {
    turns: turns,
    nearestTurn: nearest,
    atWholeTurn: atWholeTurn,
    oddTurn: atWholeTurn && (Math.abs(nearest) % 2 === 1),
    orientationDeg: ((thetaDeg % 360) + 360) % 360,
    quatW: Math.cos(deg2rad(thetaDeg) / 2),
    quatZ: Math.sin(deg2rad(thetaDeg) / 2)
  };
}

var BeltCore = {
  CUBE_HALF: CUBE_HALF,
  ANCHOR_DIST: ANCHOR_DIST,
  BELT_WIDTH: BELT_WIDTH,
  BELTS: BELTS,
  clamp: clamp,
  deg2rad: deg2rad,
  vAdd: vAdd, vSub: vSub, vScale: vScale, vDot: vDot,
  vCross: vCross, vLen: vLen, vNorm: vNorm,
  qMul: qMul, qConj: qConj, qNorm: qNorm, qRotate: qRotate,
  qAngleBetween: qAngleBetween,
  cubeQuaternion: cubeQuaternion,
  frameQuaternion: frameQuaternion,
  frameQuaternionX: frameQuaternionX,
  beltSample: beltSample,
  TIE_HALF_LENGTH: TIE_HALF_LENGTH,
  tieHalfWidth: tieHalfWidth,
  tieSample: tieSample,
  turnState: turnState
};

if (typeof module !== 'undefined' && module.exports) {
  module.exports = BeltCore;
}
