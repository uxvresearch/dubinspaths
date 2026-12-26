// Interactive 3D visualizer for Dubins airplane inspection tours
// (Hague, Willis, Maity, and Wolek, JAIS 2026, doi:10.2514/1.I011541).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');

  const PRESETS = {
    elevated: {
      targets: [
        { x: -160, y: -110, z: 0 },
        { x: 140, y: -130, z: 25 },
        { x: 170, y: 120, z: 0 },
        { x: -20, y: 160, z: 35 },
        { x: -150, y: 90, z: 15 },
      ],
      buildings: [],
      zMin: 105, zMax: 220,
    },
    open: {
      targets: [
        { x: -170, y: -90, z: 0 },
        { x: 10, y: -150, z: 0 },
        { x: 175, y: -30, z: 0 },
        { x: 120, y: 150, z: 0 },
        { x: -120, y: 130, z: 0 },
      ],
      buildings: [],
      zMin: 100, zMax: 210,
    },
    urban: {
      targets: [
        { x: -155, y: -115, z: 0 },
        { x: 135, y: -110, z: 32 },
        { x: 165, y: 115, z: 0 },
        { x: -10, y: 145, z: 28 },
        { x: -145, y: 95, z: 0 },
      ],
      buildings: [
        { x0: -50, x1: 30, y0: -60, y1: 15, h: 35 },
        { x0: 105, x1: 165, y0: -140, y1: -80, h: 32 },
        { x0: -45, x1: 25, y0: 115, y1: 175, h: 28 },
      ],
      zMin: 120, zMax: 230,
    },
  };

  let scene = PRESETS.urban;
  let result = null;
  let yaw = 0.65;
  let elev = 0.48;
  let dragRot = null;

  const width = () => canvas.getBoundingClientRect().width;

  function project(p) {
    const w = width();
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    const ce = Math.cos(elev), se = Math.sin(elev);
    const xr = p.x * cy - p.y * sy;
    const yr = p.x * sy + p.y * cy;
    const zr = p.z - 80;
    const yp = yr * ce - zr * se;
    const zp = yr * se + zr * ce;
    const s = w / 560;
    return { x: w * 0.5 + xr * s, y: w * 0.52 - zp * s, depth: yp };
  }

  function drawLine3D(pts, color, lw, dash) {
    if (pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((pt, i) => {
      const s = project(pt);
      if (i) ctx.lineTo(s.x, s.y);
      else ctx.moveTo(s.x, s.y);
    });
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawBuilding(b) {
    const base = [
      { x: b.x0, y: b.y0, z: 0 }, { x: b.x1, y: b.y0, z: 0 },
      { x: b.x1, y: b.y1, z: 0 }, { x: b.x0, y: b.y1, z: 0 },
    ];
    const top = base.map((p) => ({ x: p.x, y: p.y, z: b.h }));
    const faces = [
      [base[0], base[1], top[1], top[0]],
      [base[1], base[2], top[2], top[1]],
      [base[2], base[3], top[3], top[2]],
      [base[3], base[0], top[0], top[3]],
      top,
    ];
    faces.forEach((f, idx) => {
      ctx.beginPath();
      f.forEach((p, i) => {
        const s = project(p);
        if (i) ctx.lineTo(s.x, s.y);
        else ctx.moveTo(s.x, s.y);
      });
      ctx.closePath();
      ctx.fillStyle = idx === 4 ? 'rgba(140, 134, 122, 0.72)' : 'rgba(165, 160, 148, 0.52)';
      ctx.strokeStyle = '#6f6a60';
      ctx.lineWidth = 1;
      ctx.fill();
      ctx.stroke();
    });
  }

  function drawVisibilityVolume(target, params) {
    const zLo = Math.max(scene.zMin, target.z + params.hView);
    const zHi = Math.min(scene.zMax, target.z + params.dMax - 2);
    const zMid = 0.5 * (zLo + zHi);
    const levels = [zLo, zMid, zHi];
    const strokeCol = params.camera === 'downward' ? 'rgba(11, 83, 148, 0.45)' : 'rgba(116, 27, 71, 0.45)';
    const fillCol = params.camera === 'downward' ? 'rgba(11, 83, 148, 0.08)' : 'rgba(116, 27, 71, 0.08)';
    levels.forEach((zl, li) => {
      const r = DubinsAirplaneTSP.visibilityRadius(target, zl, params.dMax, params.hView, params.camera, 0.55);
      if (r < 2) return;
      ctx.beginPath();
      for (let i = 0; i <= 36; i++) {
        const a = TAU * i / 36;
        const s = project({ x: target.x + r * Math.cos(a), y: target.y + r * Math.sin(a), z: zl });
        if (i) ctx.lineTo(s.x, s.y);
        else ctx.moveTo(s.x, s.y);
      }
      ctx.closePath();
      if (li === 0) { ctx.fillStyle = fillCol; ctx.fill(); }
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = li === 0 ? 1.5 : 1.0;
      ctx.stroke();
    });
    // Vertical sightline stem from target to lower rim center
    drawLine3D([target, { x: target.x, y: target.y, z: zLo }], strokeCol, 1, [3, 3]);
  }

  function getParams() {
    const method = $('method').value;
    const dDwell = method === 'bisect' ? 0 : parseFloat($('dwell').value);
    return {
      method,
      camera: $('camera').value,
      rhoMin: parseFloat($('rho').value),
      gMax: parseFloat($('gmax').value) * Math.PI / 180,
      gMin: -parseFloat($('gmax').value) * 0.75 * Math.PI / 180,
      dMax: parseFloat($('dmax').value),
      hView: 50,
      dDwell,
    };
  }

  function render() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    const params = getParams();

    // Ground plane grid at z = 0
    for (let g = -200; g <= 200; g += 50) {
      drawLine3D([{ x: g, y: -200, z: 0 }, { x: g, y: 200, z: 0 }], g === 0 ? '#bdb6a8' : '#e5e0d5', 1);
      drawLine3D([{ x: -200, y: g, z: 0 }, { x: 200, y: g, z: 0 }], g === 0 ? '#bdb6a8' : '#e5e0d5', 1);
    }

    // Buildings
    scene.buildings.forEach(drawBuilding);

    // Visibility volumes
    if ($('show-vol').checked) {
      scene.targets.forEach((t) => drawVisibilityVolume(t, params));
    }

    // Targets on ground / rooftops
    scene.targets.forEach((t, idx) => {
      const s = project(t);
      ctx.fillStyle = '#0b5394';
      ctx.beginPath();
      ctx.arc(s.x, s.y, 5, 0, TAU);
      ctx.fill();
      ctx.font = '600 13px serif';
      ctx.fillText('T' + (idx + 1), s.x + 7, s.y - 5);
    });

    if (!result) return;

    // Optional METSPN lower-bound chords
    if ($('show-lb').checked) {
      for (let i = 0; i < result.chosen.length; i++) {
        const a = result.chosen[i].outPose;
        const b = result.chosen[(i + 1) % result.chosen.length].inPose;
        drawLine3D([a, b], '#666666', 1.4, [6, 5]);
      }
    }

    // 3D Dubins tour and ground shadow
    result.legs.forEach((leg, idx) => {
      if (!leg) return;
      const pts = DubinsAirplaneTSP.sampleDubins3D(result.chosen[idx].outPose, leg, 10);
      drawLine3D(pts.map((p) => ({ x: p.x, y: p.y, z: 0 })), 'rgba(164, 69, 15, 0.18)', 1.5);
      drawLine3D(pts, '#a4450f', 2.8);
    });

    // Straight-and-level dwell segments and sampled entry/exit markers
    result.chosen.forEach((c) => {
      const pIn = c.inPose, pOut = c.outPose;
      if (Math.hypot(pOut.x - pIn.x, pOut.y - pIn.y) > 1e-3) {
        drawLine3D([pIn, pOut], '#2e6b30', 4.2);
      }
      const s = project(pIn);
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = '#a4450f';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(s.x, s.y, 4, 0, TAU);
      ctx.fill();
      ctx.stroke();
    });
  }

  function solveAndRender() {
    const params = getParams();
    $('rho-val').textContent = params.rhoMin.toFixed(0) + ' m';
    $('gmax-val').textContent = (params.gMax * 180 / Math.PI).toFixed(0) + ' deg';
    $('dmax-val').textContent = params.dMax.toFixed(0) + ' m';
    $('dwell-val').textContent = params.dDwell.toFixed(0) + ' m';
    $('dwell').disabled = params.method === 'bisect';

    result = DubinsAirplaneTSP.solveTour({
      targets: scene.targets,
      buildings: scene.buildings,
      rhoMin: params.rhoMin,
      gMin: params.gMin,
      gMax: params.gMax,
      zMin: scene.zMin,
      zMax: scene.zMax,
      dMax: params.dMax,
      hView: params.hView,
      camera: params.camera,
      dDwell: params.dDwell,
      method: params.method,
      nPts: 8,
      nPsi: 4,
    });

    if (result) {
      $('len-out').textContent = result.totalLength.toFixed(1) + ' m';
      $('lb-out').textContent = result.lowerBound.toFixed(1) + ' m';
      $('dwell-out').textContent = result.dwellLength.toFixed(1) + ' m';
      $('order-out').textContent = '\\(' + result.order.map((i) => '\\mathrm{T}_{' + (i + 1) + '}').join(' \\to ') + '\\)';
    }
    render();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function onDown(e) {
    const pt = e.touches ? e.touches[0] : e;
    dragRot = { x: pt.clientX, y: pt.clientY, yaw, elev };
    e.preventDefault();
  }
  function onMove(e) {
    if (!dragRot) return;
    const pt = e.touches ? e.touches[0] : e;
    yaw = dragRot.yaw + (pt.clientX - dragRot.x) * 0.008;
    elev = Math.max(0.1, Math.min(1.45, dragRot.elev + (pt.clientY - dragRot.y) * 0.008));
    render();
  }
  function onUp() { dragRot = null; }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  $('preset').addEventListener('change', () => { scene = PRESETS[$('preset').value]; solveAndRender(); });
  $('method').addEventListener('change', solveAndRender);
  $('camera').addEventListener('change', solveAndRender);
  $('rho').addEventListener('change', solveAndRender);
  $('rho').addEventListener('input', () => { $('rho-val').textContent = $('rho').value + ' m'; });
  $('gmax').addEventListener('change', solveAndRender);
  $('gmax').addEventListener('input', () => { $('gmax-val').textContent = $('gmax').value + ' deg'; });
  $('dmax').addEventListener('change', solveAndRender);
  $('dmax').addEventListener('input', () => { $('dmax-val').textContent = $('dmax').value + ' m'; });
  $('dwell').addEventListener('change', solveAndRender);
  $('dwell').addEventListener('input', () => { $('dwell-val').textContent = $('dwell').value + ' m'; });
  $('show-vol').addEventListener('change', render);
  $('show-lb').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    $('preset').value = 'urban';
    $('method').value = 'edge';
    $('camera').value = 'gimballed';
    $('rho').value = '40';
    $('gmax').value = '20';
    $('dmax').value = '150';
    $('dwell').value = '35';
    yaw = 0.65; elev = 0.48;
    scene = PRESETS.urban;
    solveAndRender();
  });

  resize();
  solveAndRender();
})();
