'use strict';
(function () {
  var C = BeltCore;
  var $ = function (id) { return document.getElementById(id); };

  var state = {
    scene: 'cube',     // 'cube' (six belts) | 'tie' (single necktie)
    theta: 0,          // rotation / twist angle, degrees, -1440..1440
    mode: 'auto',      // 'auto' | 'naive'
    untangleU: 0,      // naive-mode untangling progress 0..1
    playing: null,     // {kind:'theta', dir, target} | {kind:'untangle'}
    speed: 1,
    az: 0.49,          // camera azimuth, radians
    el: 0.42,          // camera elevation, radians
    zoom: 1
  };
  var THETA_MIN = -1440, THETA_MAX = 1440;
  var DEG_PER_SEC = 75;

  var canvas = $('scene');
  var ctx = canvas.getContext('2d');
  var dial = $('dial');
  var dialCtx = dial.getContext('2d');

  /* ---------- colour helpers ---------- */
  function hexRgb(hex) {
    return [parseInt(hex.slice(1, 3), 16), parseInt(hex.slice(3, 5), 16),
            parseInt(hex.slice(5, 7), 16)];
  }
  function rgbCss(rgb) {
    return 'rgb(' + rgb.map(function (v) {
      return Math.round(C.clamp(v, 0, 255));
    }).join(',') + ')';
  }
  function shade(hex, factor) {
    return rgbCss(hexRgb(hex).map(function (v) { return v * factor; }));
  }
  function mixWhite(hex, amount) {
    return rgbCss(hexRgb(hex).map(function (v) { return v + (255 - v) * amount; }));
  }
  function desaturate(hex, amount, factor) {
    var rgb = hexRgb(hex);
    var gray = 0.35 * rgb[0] + 0.45 * rgb[1] + 0.2 * rgb[2];
    return rgbCss(rgb.map(function (v) {
      return (v + (gray - v) * amount) * factor;
    }));
  }

  /* ---------- camera ---------- */
  function cameraBasis() {
    var ce = Math.cos(state.el), se = Math.sin(state.el);
    var camDir = [ce * Math.sin(state.az), -ce * Math.cos(state.az), se];
    var right = C.vNorm(C.vCross([0, 0, 1], camDir));
    var up = C.vCross(camDir, right);
    return { camDir: camDir, right: right, up: up };
  }
  var view = { w: 0, h: 0, scale: 1, cx: 0, cy: 0 };
  function resize() {
    var rect = canvas.getBoundingClientRect();
    var dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
    view.w = rect.width; view.h = rect.height;
    view.cx = rect.width / 2; view.cy = rect.height / 2 - 8;
    view.scale = Math.min(rect.width, rect.height) / 6.4 * state.zoom;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }
  function project(p, basis) {
    var depth = C.vDot(p, basis.camDir);
    var factor = 10 / (10 - depth);
    return {
      x: view.cx + C.vDot(p, basis.right) * view.scale * factor,
      y: view.cy - C.vDot(p, basis.up) * view.scale * factor,
      depth: depth
    };
  }

  /* ---------- scene construction ---------- */
  var LIGHT = C.vNorm([-0.45, -0.55, 0.75]);

  function buildPolygons(basis) {
    var polys = [];
    function addPoly(points3d, fill, stroke, lineWidth) {
      var pts = points3d.map(function (p) { return project(p, basis); });
      var depth = 0;
      pts.forEach(function (p) { depth += p.depth; });
      polys.push({
        pts: pts, depth: depth / pts.length,
        fill: fill, stroke: stroke || null, lineWidth: lineWidth || 1
      });
    }
    function lightFactor(normal) {
      return 0.8 + 0.32 * Math.max(0, C.vDot(normal, LIGHT));
    }

    var theta = state.theta, mode = state.mode, u = state.untangleU;
    var cubeQ = C.cubeQuaternion(theta);
    var SEG = 80;
    var halfW = C.BELT_WIDTH / 2;

    /* belts */
    C.BELTS.forEach(function (belt) {
      var samples = [];
      for (var i = 0; i <= SEG; i++) {
        samples.push(C.beltSample(belt, i / SEG, theta, mode, u));
      }
      for (var j = 0; j < SEG; j++) {
        var a = samples[j], b = samples[j + 1];
        var aL = C.vSub(a.point, C.vScale(a.widthVec, halfW));
        var aR = C.vAdd(a.point, C.vScale(a.widthVec, halfW));
        var bL = C.vSub(b.point, C.vScale(b.widthVec, halfW));
        var bR = C.vAdd(b.point, C.vScale(b.widthVec, halfW));
        var facing = C.vDot(a.normalVec, basis.camDir) >= 0;
        var effNormal = facing ? a.normalVec : C.vScale(a.normalVec, -1);
        var fill = facing
          ? shade(belt.color, lightFactor(effNormal))
          : desaturate(belt.color, 0.45, 0.52 * lightFactor(effNormal));
        addPoly([aL, aR, bR, bL], fill, 'rgba(30,40,55,0.18)', 0.6);
        /* white edge stripe on the front surface, to make twist visible */
        var off = C.vScale(a.normalVec, 0.006);
        var offB = C.vScale(b.normalVec, 0.006);
        var s1 = C.vAdd(C.vAdd(a.point, C.vScale(a.widthVec, halfW * 0.55)), off);
        var s2 = C.vAdd(aR, off);
        var s3 = C.vAdd(bR, offB);
        var s4 = C.vAdd(C.vAdd(b.point, C.vScale(b.widthVec, halfW * 0.55)), offB);
        addPoly([s1, s2, s3, s4], 'rgba(255,255,255,0.85)', null);
      }
    });

    /* anchor plates with a lock mark */
    C.BELTS.forEach(function (belt) {
      var d = belt.dir;
      var uAxis = belt.widthDir;
      var vAxis = C.vCross(d, uAxis);
      var centre = C.vScale(d, C.ANCHOR_DIST + 0.045);
      var hs = 0.25;
      var corners = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(function (s) {
        return C.vAdd(centre,
          C.vAdd(C.vScale(uAxis, s[0] * hs), C.vScale(vAxis, s[1] * hs)));
      });
      var plateNormal = C.vScale(d, -1);
      var facing = C.vDot(plateNormal, basis.camDir) >= 0;
      var effN = facing ? plateNormal : d;
      addPoly(corners, shade('#9aa7b5', lightFactor(effN)),
        'rgba(30,40,55,0.35)', 1);
      /* lock mark on whichever side of the plate faces the camera */
      var side = C.vDot(d, basis.camDir) >= 0 ? 1 : -1;
      var lockCentre = C.vScale(d, C.ANCHOR_DIST + 0.045 + side * 0.02);
      var ring = [];
      for (var k = 0; k < 12; k++) {
        var ang = k / 12 * Math.PI * 2;
        ring.push(C.vAdd(lockCentre, C.vAdd(
          C.vScale(uAxis, Math.cos(ang) * 0.1),
          C.vScale(vAxis, Math.sin(ang) * 0.1))));
      }
      addPoly(ring, '#f4f7fb', 'rgba(30,40,55,0.4)', 1);
      var dot = [];
      for (var m = 0; m < 10; m++) {
        var ang2 = m / 10 * Math.PI * 2;
        dot.push(C.vAdd(C.vScale(d, C.ANCHOR_DIST + 0.045 + side * 0.028),
          C.vAdd(C.vScale(uAxis, Math.cos(ang2) * 0.038),
                 C.vScale(vAxis, Math.sin(ang2) * 0.038))));
      }
      addPoly(dot, '#33404f', null);
    });

    /* cube faces and belt slots */
    C.BELTS.forEach(function (belt) {
      var d = belt.dir;
      var uAxis = belt.widthDir;
      var vAxis = C.vCross(d, uAxis);
      var a = C.CUBE_HALF;
      var faceCentre = C.vScale(d, a);
      var corners = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(function (s) {
        var p = C.vAdd(faceCentre,
          C.vAdd(C.vScale(uAxis, s[0] * a), C.vScale(vAxis, s[1] * a)));
        return C.qRotate(cubeQ, p);
      });
      var normal = C.qRotate(cubeQ, d);
      var base = mixWhite(belt.color, 0.8);
      var rgb = base.match(/\d+/g).map(Number);
      var f = lightFactor(normal);
      addPoly(corners, rgbCss(rgb.map(function (v) { return v * f; })),
        'rgba(70,80,95,0.55)', 1.2);
      var slotCentre = C.vScale(d, a + 0.006);
      var slot = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(function (s) {
        var p = C.vAdd(slotCentre, C.vAdd(
          C.vScale(uAxis, s[0] * 0.17), C.vScale(vAxis, s[1] * 0.05)));
        return C.qRotate(cubeQ, p);
      });
      addPoly(slot, shade(belt.color, 0.85 * f), 'rgba(30,40,55,0.3)', 0.8);
    });

    polys.sort(function (p, q) { return p.depth - q.depth; });
    return polys;
  }

  /* Single-necktie scene: tie flat on a table, left end under a book,
   * tip twisted by theta about the tie's own length. */
  function buildTiePolygons(basis) {
    var polys = [];
    function addPoly(points3d, fill, stroke, lineWidth) {
      var pts = points3d.map(function (p) { return project(p, basis); });
      var depth = 0;
      pts.forEach(function (p) { depth += p.depth; });
      polys.push({
        pts: pts, depth: depth / pts.length,
        fill: fill, stroke: stroke || null, lineWidth: lineWidth || 1
      });
    }
    function lightFactor(normal) {
      return 0.8 + 0.32 * Math.max(0, C.vDot(normal, LIGHT));
    }

    var theta = state.theta, mode = state.mode, u = state.untangleU;
    var SEG = 120;
    var samples = [];
    for (var i = 0; i <= SEG; i++) {
      samples.push(C.tieSample(i / SEG, theta, mode, u));
    }
    var strips = [[-1, -0.34], [-0.34, 0.34], [0.34, 1]];
    for (var j = 0; j < SEG; j++) {
      var a = samples[j], b = samples[j + 1];
      var t = j / SEG;
      var facing = C.vDot(a.normalVec, basis.camDir) >= 0;
      var effNormal = facing ? a.normalVec : C.vScale(a.normalVec, -1);
      var lf = lightFactor(effNormal);
      for (var sIdx = 0; sIdx < strips.length; sIdx++) {
        var f0 = strips[sIdx][0], f1 = strips[sIdx][1];
        var quad = [
          C.vAdd(a.point, C.vScale(a.widthVec, a.halfWidth * f0)),
          C.vAdd(a.point, C.vScale(a.widthVec, a.halfWidth * f1)),
          C.vAdd(b.point, C.vScale(b.widthVec, b.halfWidth * f1)),
          C.vAdd(b.point, C.vScale(b.widthVec, b.halfWidth * f0))
        ];
        var phase = t * 7 + sIdx * 0.45;
        var isStripe = (phase - Math.floor(phase)) < 0.32;
        var base = isStripe ? '#d9a441' : '#274690';
        var fill = facing
          ? shade(base, lf)
          : desaturate(base, 0.5, 0.5 * lf);
        addPoly(quad, fill, 'rgba(20,28,45,0.15)', 0.5);
      }
    }

    /* book holding the fixed end down */
    var bx = [-2.68, -1.94], by = [-0.46, 0.46], bz = [-0.06, 0.24];
    var bookFaces = [
      { pts: [[bx[0], by[0], bz[1]], [bx[1], by[0], bz[1]],
              [bx[1], by[1], bz[1]], [bx[0], by[1], bz[1]]],
        n: [0, 0, 1], c: '#8a5a3b' },
      { pts: [[bx[0], by[0], bz[0]], [bx[1], by[0], bz[0]],
              [bx[1], by[0], bz[1]], [bx[0], by[0], bz[1]]],
        n: [0, -1, 0], c: '#f0e6d2' },
      { pts: [[bx[1], by[0], bz[0]], [bx[1], by[1], bz[0]],
              [bx[1], by[1], bz[1]], [bx[1], by[0], bz[1]]],
        n: [1, 0, 0], c: '#e4d7bd' },
      { pts: [[bx[0], by[1], bz[0]], [bx[0], by[0], bz[0]],
              [bx[0], by[0], bz[1]], [bx[0], by[1], bz[1]]],
        n: [-1, 0, 0], c: '#75502f' },
      { pts: [[bx[1], by[1], bz[0]], [bx[0], by[1], bz[0]],
              [bx[0], by[1], bz[1]], [bx[1], by[1], bz[1]]],
        n: [0, 1, 0], c: '#e4d7bd' }
    ];
    bookFaces.forEach(function (face) {
      addPoly(face.pts, shade(face.c, lightFactor(face.n)),
        'rgba(60,45,30,0.4)', 1);
    });

    /* ring around the tip, showing the held orientation */
    var tip = samples[SEG];
    var ring = [];
    for (var k = 0; k < 20; k++) {
      var ang = k / 20 * Math.PI * 2;
      ring.push(C.vAdd(tip.point, C.vAdd(
        C.vScale(tip.widthVec, Math.cos(ang) * 0.44),
        C.vScale(tip.normalVec, Math.sin(ang) * 0.44))));
    }
    addPoly(ring, 'rgba(255,255,255,0.12)', 'rgba(29,39,51,0.7)', 2);

    polys.sort(function (p, q) { return p.depth - q.depth; });
    return polys;
  }

  function drawScene() {
    var basis = cameraBasis();
    ctx.clearRect(0, 0, view.w, view.h);
    var polys = state.scene === 'tie'
      ? buildTiePolygons(basis) : buildPolygons(basis);
    polys.forEach(function (poly) {
      ctx.beginPath();
      poly.pts.forEach(function (p, i) {
        if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
      });
      ctx.closePath();
      ctx.fillStyle = poly.fill;
      ctx.fill();
      if (poly.stroke) {
        ctx.strokeStyle = poly.stroke;
        ctx.lineWidth = poly.lineWidth;
        ctx.stroke();
      }
    });
    if (state.scene === 'tie') {
      ctx.font = 'bold 14px sans-serif';
      ctx.textAlign = 'center';
      [['固定（本で押さえる）', [-2.36, 0, 0.55]],
       ['剣先（向きを保ってひねる）', [C.TIE_HALF_LENGTH, 0, 0.62]]]
        .forEach(function (label) {
          var lp = project(label[1], basis);
          ctx.lineWidth = 4;
          ctx.strokeStyle = 'rgba(255,255,255,0.85)';
          ctx.strokeText(label[0], lp.x, lp.y);
          ctx.fillStyle = '#33404f';
          ctx.fillText(label[0], lp.x, lp.y);
        });
      return;
    }
    /* marker on one cube corner, to follow the rotation */
    var cubeQ = C.cubeQuaternion(state.theta);
    var cornerBody = [C.CUBE_HALF, -C.CUBE_HALF, C.CUBE_HALF];
    var corner = C.qRotate(cubeQ, cornerBody);
    if (C.vDot(C.vNorm(corner), basis.camDir) > 0.05) {
      var p = project(corner, basis);
      ctx.beginPath();
      ctx.arc(p.x, p.y, 5, 0, Math.PI * 2);
      ctx.fillStyle = '#1d2733';
      ctx.fill();
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }
  }

  /* ---------- parity dial ---------- */
  function drawDial() {
    var s = C.turnState(state.theta);
    var cx = 75, cy = 75, r = 58;
    dialCtx.clearRect(0, 0, 150, 150);
    dialCtx.beginPath();
    dialCtx.arc(cx, cy, r, 0, Math.PI * 2);
    dialCtx.fillStyle = '#f4f7fb';
    dialCtx.fill();
    dialCtx.strokeStyle = '#c3cfdd';
    dialCtx.lineWidth = 2;
    dialCtx.stroke();
    dialCtx.fillStyle = '#5a6a7a';
    dialCtx.font = 'bold 15px sans-serif';
    dialCtx.textAlign = 'center';
    dialCtx.textBaseline = 'middle';
    dialCtx.fillText('+1', cx + r - 14, cy);
    dialCtx.fillText('−1', cx - r + 14, cy);
    var x = cx + s.quatW * (r - 8);
    var y = cy - s.quatZ * (r - 8);
    dialCtx.beginPath();
    dialCtx.moveTo(cx, cy);
    dialCtx.lineTo(x, y);
    dialCtx.strokeStyle = '#2b50c8';
    dialCtx.lineWidth = 3;
    dialCtx.stroke();
    dialCtx.beginPath();
    dialCtx.arc(x, y, 6, 0, Math.PI * 2);
    dialCtx.fillStyle = '#2b50c8';
    dialCtx.fill();
    dialCtx.beginPath();
    dialCtx.arc(cx, cy, 3.5, 0, Math.PI * 2);
    dialCtx.fillStyle = '#33404f';
    dialCtx.fill();
    var sign = s.quatW >= 0 ? '+' : '−';
    $('qValue').textContent =
      (s.quatW >= 0 ? '' : '−') + Math.abs(s.quatW).toFixed(2) +
      (Math.abs(s.quatZ) > 0.005
        ? ' ' + (s.quatZ >= 0 ? '+' : '−') + ' ' +
          Math.abs(s.quatZ).toFixed(2) + 'k'
        : '') + '　（符号 ' + sign + ' 側）';
  }

  /* ---------- readouts / status ---------- */
  function fmtDeg(v) {
    var r = Math.round(v);
    return (r < 0 ? '−' + Math.abs(r) : '' + r) + '°';
  }
  function updateReadouts() {
    var s = C.turnState(state.theta);
    $('thetaValue').textContent = fmtDeg(state.theta);
    var turns = state.theta / 360;
    $('turnValue').textContent =
      (Math.round(turns * 100) / 100).toString().replace('-', '−') + '回転';
    $('orientationValue').textContent = fmtDeg(s.orientationDeg);

    var isTie = state.scene === 'tie';
    var obj = isTie ? '剣先' : '立方体';
    var noun = isTie ? 'ネクタイ' : 'ベルト';
    var verb = isTie ? 'ひねって' : '回して';
    $('orientationLabel').textContent = obj + 'の向き：';
    $('beltLabel').textContent = noun + '：';

    var beltState, status;
    if (state.mode === 'naive' && state.untangleU > 0) {
      beltState = state.untangleU >= 1 ? '解けた' : '解いている途中';
      status = obj + 'の向きは固定したまま、' + noun + 'の輪を回して逃がしています（' +
        Math.round(state.untangleU * 100) + '%）。';
    } else if (s.atWholeTurn && s.nearestTurn === 0) {
      beltState = 'まっすぐ';
      status = 'まっすぐな初期状態です。再生して360°まで' + verb + 'みてください。';
    } else if (s.atWholeTurn && s.oddTurn) {
      beltState = isTie ? 'ねじれたまま（解けない）' : '絡んだまま（解けない）';
      status = obj + 'は元の向きに戻りました。でも' + noun +
        (isTie ? 'には1回分のねじれが残っています' : 'は絡んだままです') +
        '（奇数回転）。ここではどう動かしても解けません。そのまま720°まで' +
        verb + 'みてください。';
    } else if (s.atWholeTurn) {
      if (state.mode === 'auto') {
        beltState = 'まっすぐ（解けた）';
        status = '偶数回転で' + noun + 'も完全に元通りです。' +
          (isTie ? 'ひねり続けても' : '回し続けても') +
          '、ねじれは奇数回転ぶんより増えません。';
      } else {
        beltState = isTie ? '二重のねじれ（でも解ける）' : '二重巻き（でも解ける）';
        status = obj + 'は元通り、' + noun + 'は' +
          (isTie ? '二重にねじれています' : '二重巻きです') +
          '。でもこの状態は、' + obj + 'の向きを固定したまま解けます。「解く」を押してみてください。';
      }
    } else {
      beltState = '途中の形';
      status = (isTie ? 'ひねっている途中… ' : '回転中… ') + obj + 'の向きは ' +
        fmtDeg(s.orientationDeg) + '、' + noun +
        'は途中の形です。360°と720°で止めて見比べてください。';
    }
    $('beltState').textContent = beltState;
    $('status').textContent = status;

    /* untangle controls */
    var box = $('untangleBox');
    box.hidden = state.mode !== 'naive';
    if (state.mode === 'naive') {
      var canUntangle = s.atWholeTurn && !s.oddTurn && s.nearestTurn !== 0;
      $('untangleButton').disabled = !canUntangle || state.untangleU >= 1;
      $('untangleSlider').disabled = !canUntangle;
      $('untangleSlider').value = Math.round(state.untangleU * 100);
      $('untangleNote').textContent = canUntangle
        ? '偶数回転の二重のねじれは、' + obj + 'を回し戻さなくても解けます。'
        : (s.atWholeTurn && s.oddTurn
          ? '奇数回転の絡みは解けません。解く操作は、偶数回転（720°など）でだけ使えます。'
          : '720°などの偶数回転まで回すと、ここで解く操作を試せます。');
    }

    $('playForward').classList.toggle('active',
      !!(state.playing && state.playing.kind === 'theta' && state.playing.dir > 0));
    $('playReverse').classList.toggle('active',
      !!(state.playing && state.playing.kind === 'theta' && state.playing.dir < 0));
    var slider = $('thetaSlider');
    if (document.activeElement !== slider) slider.value = Math.round(state.theta);
  }

  function render() {
    drawScene();
    drawDial();
    updateReadouts();
  }

  /* ---------- playback ---------- */
  var lastTime = null;
  function tick(now) {
    if (!state.playing) { lastTime = null; return; }
    if (lastTime === null) lastTime = now;
    var dt = Math.min(0.1, (now - lastTime) / 1000);
    lastTime = now;
    var p = state.playing;
    if (p.kind === 'theta') {
      var next = state.theta + p.dir * DEG_PER_SEC * state.speed * dt;
      if (p.target !== null &&
          ((p.dir > 0 && next >= p.target) || (p.dir < 0 && next <= p.target))) {
        next = p.target;
        state.playing = null;
      }
      if (next <= THETA_MIN || next >= THETA_MAX) {
        next = C.clamp(next, THETA_MIN, THETA_MAX);
        state.playing = null;
      }
      setTheta(next, true);
    } else if (p.kind === 'untangle') {
      state.untangleU = C.clamp(
        state.untangleU + dt * 0.22 * state.speed, 0, 1);
      if (state.untangleU >= 1) state.playing = null;
      render();
    }
    if (state.playing) requestAnimationFrame(tick);
    else { lastTime = null; render(); }
  }
  function startPlaying(p) {
    state.playing = p;
    lastTime = null;
    requestAnimationFrame(tick);
    updateReadouts();
  }
  function pause() {
    state.playing = null;
    updateReadouts();
  }
  function setTheta(v, keepPlaying) {
    state.theta = C.clamp(v, THETA_MIN, THETA_MAX);
    if (state.untangleU !== 0) state.untangleU = 0;
    if (!keepPlaying) pause();
    render();
  }
  function playTo(target) {
    if (Math.abs(state.theta - target) < 0.5) { pause(); render(); return; }
    startPlaying({
      kind: 'theta',
      dir: target > state.theta ? 1 : -1,
      target: target
    });
  }

  /* ---------- controls ---------- */
  $('playForward').addEventListener('click', function () {
    if (state.theta >= THETA_MAX) setTheta(0, true);
    startPlaying({ kind: 'theta', dir: 1, target: null });
  });
  $('playReverse').addEventListener('click', function () {
    if (state.theta <= THETA_MIN) setTheta(0, true);
    startPlaying({ kind: 'theta', dir: -1, target: null });
  });
  $('pause').addEventListener('click', pause);
  document.querySelectorAll('[data-step]').forEach(function (btn) {
    btn.addEventListener('click', function () {
      setTheta(state.theta + Number(btn.dataset.step));
    });
  });
  document.querySelectorAll('[data-jump]').forEach(function (btn) {
    btn.addEventListener('click', function () {
      setTheta(Number(btn.dataset.jump));
    });
  });
  $('thetaSlider').addEventListener('input', function (e) {
    setTheta(Number(e.target.value));
  });
  $('speed').addEventListener('change', function (e) {
    state.speed = Number(e.target.value);
  });
  document.querySelectorAll('input[name="mode"]').forEach(function (radio) {
    radio.addEventListener('change', function () {
      state.mode = radio.value;
      state.untangleU = 0;
      pause();
      render();
    });
  });
  $('untangleButton').addEventListener('click', function () {
    if (state.untangleU >= 1) state.untangleU = 0;
    startPlaying({ kind: 'untangle' });
  });
  $('untangleSlider').addEventListener('input', function (e) {
    pause();
    state.untangleU = Number(e.target.value) / 100;
    render();
  });
  $('guide1').addEventListener('click', function () {
    if (state.scene !== 'cube') setScene('cube');
    setModeAuto();
    setTheta(0, true);
    playTo(360);
  });
  $('guide2').addEventListener('click', function () {
    if (state.scene !== 'cube') setScene('cube');
    setModeAuto();
    setTheta(360);
  });
  $('guide3').addEventListener('click', function () {
    if (state.scene !== 'cube') setScene('cube');
    setModeAuto();
    if (state.theta >= 720 || state.theta < 0) setTheta(360, true);
    playTo(720);
  });
  function setModeAuto() {
    if (state.mode !== 'auto') {
      state.mode = 'auto';
      state.untangleU = 0;
      document.querySelector('input[name="mode"][value="auto"]').checked = true;
    }
  }
  var CAMERA_PRESETS = {
    cube: { az: 0.49, el: 0.42, zoom: 1 },
    tie: { az: 0.3, el: 0.48, zoom: 1.3 }
  };
  function applyCameraPreset() {
    var preset = CAMERA_PRESETS[state.scene];
    state.az = preset.az; state.el = preset.el; state.zoom = preset.zoom;
  }
  function setScene(scene) {
    state.scene = scene;
    state.untangleU = 0;
    pause();
    applyCameraPreset();
    $('sceneCube').classList.toggle('active', scene === 'cube');
    $('sceneTie').classList.toggle('active', scene === 'tie');
    $('sceneCube').setAttribute('aria-pressed', scene === 'cube');
    $('sceneTie').setAttribute('aria-pressed', scene === 'tie');
    resize(); render();
  }
  $('sceneCube').addEventListener('click', function () { setScene('cube'); });
  $('sceneTie').addEventListener('click', function () { setScene('tie'); });
  var tieGuide = $('tieGuide');
  if (tieGuide) {
    tieGuide.addEventListener('click', function () {
      setScene('tie');
      setModeAuto();
      setTheta(0, true);
      playTo(720);
      canvas.scrollIntoView({ behavior: 'smooth', block: 'center' });
    });
  }
  $('resetView').addEventListener('click', function () {
    applyCameraPreset();
    resize(); render();
  });

  document.addEventListener('keydown', function (e) {
    var tag = (e.target.tagName || '').toLowerCase();
    if (tag === 'input' || tag === 'select' || tag === 'textarea') return;
    if (e.code === 'Space') {
      e.preventDefault();
      if (state.playing) pause();
      else startPlaying({ kind: 'theta', dir: 1, target: null });
    } else if (e.key === 'ArrowRight') {
      setTheta(state.theta + (e.shiftKey ? 10 : 1));
    } else if (e.key === 'ArrowLeft') {
      setTheta(state.theta - (e.shiftKey ? 10 : 1));
    }
  });

  /* ---------- camera dragging ---------- */
  var drag = null;
  canvas.addEventListener('pointerdown', function (e) {
    drag = { x: e.clientX, y: e.clientY };
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener('pointermove', function (e) {
    if (!drag) return;
    state.az -= (e.clientX - drag.x) * 0.008;
    state.el = C.clamp(state.el + (e.clientY - drag.y) * 0.006, -1.2, 1.35);
    drag = { x: e.clientX, y: e.clientY };
    drawScene();
  });
  canvas.addEventListener('pointerup', function () { drag = null; });
  canvas.addEventListener('pointercancel', function () { drag = null; });
  canvas.addEventListener('wheel', function (e) {
    e.preventDefault();
    state.zoom = C.clamp(state.zoom * (e.deltaY < 0 ? 1.1 : 0.91), 0.55, 2.2);
    resize(); drawScene();
  }, { passive: false });

  window.addEventListener('resize', function () { resize(); render(); });

  /* Allow deep links like ?scene=tie&theta=360&mode=naive. */
  var params = new URLSearchParams(window.location.search);
  if (params.get('scene') === 'tie') {
    state.scene = 'tie';
    applyCameraPreset();
    $('sceneCube').classList.remove('active');
    $('sceneTie').classList.add('active');
    $('sceneCube').setAttribute('aria-pressed', 'false');
    $('sceneTie').setAttribute('aria-pressed', 'true');
  }
  if (params.get('mode') === 'naive') {
    state.mode = 'naive';
    document.querySelector('input[name="mode"][value="naive"]').checked = true;
  }
  if (params.has('theta')) {
    state.theta = C.clamp(Number(params.get('theta')) || 0, THETA_MIN, THETA_MAX);
  }
  if (params.has('u')) {
    state.untangleU = C.clamp(Number(params.get('u')) || 0, 0, 1);
  }

  resize();
  render();
})();
