# Copyright (C) 2026 Clinton Enwerem
# SPDX-License-Identifier: GPL-3.0-or-later
# See COPYRIGHT and LICENSE for the copyright and license notices.

"""HTML, CSS and WebGL2 code of the standalone grasp viewer.

:func:`graspit_python_wrapper.viewer.render_html` substitutes the page title
and the escaped scene JSON. The page loads no external resources.
"""

TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="generator" content="graspit-py grasp viewer">
<title>@@TITLE@@</title>
<link rel="icon" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' width='16' height='16'%3E%3Ccircle cx='8' cy='8' r='6' fill='%232a78d6'/%3E%3C/svg%3E">
<style>
:root {
  color-scheme: light dark;
  --surface: #fcfcfb; --panel: #f4f3f0; --border: #dcdad3; --row: #e8eef8;
  --text: #0b0b0b; --text-2: #52514e; --text-3: #6f6e69;
  --hand: #8f8d86; --object: #1baf7a; --contact: #eb6834;
  --axis-x: #e34948; --axis-y: #008300; --axis-z: #2a78d6;
  --focus: #2a78d6; --warn-bg: #fff4dc; --warn-border: #c98500; --cell: 42, 120, 214;
}
@media (prefers-color-scheme: dark) {
  :root {
    --surface: #1a1a19; --panel: #222220; --border: #3a3a37; --row: #23324a;
    --text: #f0efec; --text-2: #c3c2b7; --text-3: #9d9c94;
    --hand: #a3a19a; --object: #199e70; --contact: #d95926;
    --axis-x: #e66767; --axis-y: #0ca30c; --axis-z: #3987e5;
    --focus: #3987e5; --warn-bg: #3a2f12; --warn-border: #c98500; --cell: 57, 135, 229;
  }
}
* { box-sizing: border-box; }
html, body { height: 100%; }
body { margin: 0; display: flex; flex-direction: column; background: var(--surface); color: var(--text);
  font: 13px/1.45 system-ui, -apple-system, "Segoe UI", Roboto, sans-serif; }
header { padding: 10px 16px; border-bottom: 1px solid var(--border); }
h1 { font-size: 17px; margin: 0; }
header p { margin: 2px 0 0; color: var(--text-2); overflow-wrap: anywhere; }
h2 { font-size: 14px; margin: 14px 0 6px; }
h3 { font-size: 13px; margin: 10px 0 4px; }
.layout { flex: 1; min-height: 0; display: grid;
  grid-template-columns: minmax(270px, 330px) minmax(0, 1fr) minmax(300px, 400px); }
.panel { overflow: auto; padding: 4px 14px 16px; background: var(--panel); }
.panel.left { border-right: 1px solid var(--border); }
.panel.right { border-left: 1px solid var(--border); }
.view { display: flex; flex-direction: column; min-width: 0; min-height: 0; }
#canvas-wrap { position: relative; flex: 1; min-height: 320px; overflow: hidden; }
canvas { position: absolute; inset: 0; width: 100%; height: 100%; display: block; touch-action: none; cursor: grab; }
canvas.dragging { cursor: grabbing; }
canvas:focus-visible, button:focus-visible, select:focus-visible, input:focus-visible { outline: 2px solid var(--focus); outline-offset: 1px; }
#labels { position: absolute; inset: 0; pointer-events: none; }
.label { position: absolute; left: 0; top: 0; white-space: nowrap; font-size: 12px; color: var(--text);
  text-shadow: 0 0 3px var(--surface), 0 0 3px var(--surface), 0 0 2px var(--surface); }
.label.frame-name { font-size: 11px; color: var(--text-2); }
#tooltip { position: absolute; pointer-events: none; max-width: 320px; padding: 6px 8px; border: 1px solid var(--border);
  border-radius: 4px; background: var(--surface); color: var(--text); font-size: 12px; box-shadow: 0 2px 6px rgba(0,0,0,.18); }
#tooltip div:first-child { font-weight: 600; }
.statusbar { display: flex; flex-wrap: wrap; gap: 4px 16px; padding: 6px 12px; border-top: 1px solid var(--border);
  color: var(--text-2); font-size: 12px; }
#viewer-error { margin: 8px 12px; padding: 8px 10px; border: 1px solid var(--warn-border); background: var(--warn-bg); }
table { border-collapse: collapse; width: 100%; }
th, td { padding: 2px 5px; text-align: left; vertical-align: top; border-bottom: 1px solid var(--border); }
th { font-weight: 600; color: var(--text-2); }
td.num, th.num { text-align: right; font-variant-numeric: tabular-nums; white-space: nowrap; }
caption { text-align: left; color: var(--text-2); padding: 2px 0 4px; caption-side: top; }
.candidates { font-size: 12px; }
.candidates thead th { position: sticky; top: 0; background: var(--panel); white-space: nowrap; }
.candidates tbody tr { cursor: pointer; }
.candidates tr.selected td { background: var(--row); }
button.pick { all: unset; cursor: pointer; overflow-wrap: anywhere; }
button.pick:focus-visible { outline: 2px solid var(--focus); }
.controls { display: grid; gap: 4px; margin: 6px 0; }
.controls label { display: flex; gap: 6px; align-items: center; }
.controls label.disabled { color: var(--text-3); }
.row-controls { display: flex; flex-wrap: wrap; gap: 6px; align-items: center; margin: 4px 0; }
button.action, select { font: inherit; color: var(--text); background: var(--surface); border: 1px solid var(--border);
  border-radius: 4px; padding: 2px 8px; }
.legend { list-style: none; padding: 0; margin: 0; display: grid; gap: 4px; }
.legend li { display: flex; gap: 8px; align-items: flex-start; }
.swatch { flex: none; width: 14px; height: 14px; margin-top: 2px; border-radius: 3px; border: 1px solid var(--border); }
.swatch.dot { border-radius: 50%; }
dl.scores { display: grid; grid-template-columns: 1fr; margin: 0; }
dl.scores dt { font-weight: 600; margin-top: 6px; }
dl.scores dd { margin: 0; }
dl.scores .value { font-variant-numeric: tabular-nums; font-size: 14px; margin-right: 6px; }
dl.scores .meaning { display: block; color: var(--text-2); font-size: 12px; }
.score-group { border: 1px solid var(--border); border-radius: 4px; padding: 2px 8px 8px; margin: 6px 0; background: var(--surface); }
.score-group.native { border-left: 4px solid var(--text-2); }
.note { color: var(--text-2); font-size: 12px; margin: 4px 0; }
ul.plain { margin: 4px 0; padding-left: 18px; }
ul.plain li { margin: 2px 0; overflow-wrap: anywhere; }
.warning { border: 1px solid var(--warn-border); background: var(--warn-bg); border-radius: 4px; padding: 4px 8px; margin: 4px 0; overflow-wrap: anywhere; }
.mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; font-size: 11px; overflow-wrap: anywhere; }
table.samples td { font-size: 12px; }
@media (max-width: 1100px) {
  html, body { height: auto; }
  .layout { display: flex; flex-direction: column; }
  .view { height: 72vh; order: -1; }
  .panel.left, .panel.right { border: 0; border-top: 1px solid var(--border); }
}
</style>
</head>
<body>
<header>
  <h1 id="title"></h1>
  <p id="subtitle"></p>
</header>
<div id="viewer-error" role="alert" hidden></div>
<noscript><p>The grasp viewer requires JavaScript.</p></noscript>
<div class="layout">
  <aside class="panel left" aria-label="Candidates and display">
    <h2>Candidates</h2>
    <div class="row-controls">
      <label for="sort">Order</label>
      <select id="sort">
        <option value="given">Source order</option>
        <option value="score">Planner score, descending</option>
        <option value="native_epsilon">Native GraspIt! epsilon, descending</option>
        <option value="nominal_epsilon">Recomputed nominal epsilon, descending</option>
        <option value="contacts">Contact count, descending</option>
      </select>
    </div>
    <p class="note" id="id-prefix" hidden></p>
    <table class="candidates">
      <thead><tr><th class="num" scope="col">Row</th><th scope="col">Grasp ID</th>
        <th class="num" scope="col" title="Planner ranking score">Score</th>
        <th class="num" scope="col" title="Native GraspIt! epsilon">Native ε</th>
        <th class="num" scope="col">Contacts</th></tr></thead>
      <tbody id="candidate-rows"></tbody>
    </table>
    <p class="note">Keys J and K select the next and previous candidate in this order.</p>
    <h2>Display</h2>
    <div class="controls" id="toggles"></div>
    <div class="row-controls">
      <label for="up-axis">Up axis</label>
      <select id="up-axis"><option value="z">object +z</option><option value="y">object +y</option></select>
      <button type="button" class="action" id="fit">Fit view</button>
    </div>
    <h2>Legend</h2>
    <ul class="legend" id="legend"></ul>
  </aside>
  <main class="view">
    <div id="canvas-wrap">
      <canvas id="view" tabindex="0" aria-label="Interactive 3-D view of the selected grasp. Drag to rotate, shift-drag or right-drag to pan, scroll to zoom."></canvas>
      <div id="labels" aria-hidden="true"></div>
      <div id="tooltip" hidden></div>
    </div>
    <div class="statusbar"><span id="status"></span>
      <span>Drag: rotate. Shift-drag or right-drag: pan. Wheel or pinch: zoom. Double-click: fit.</span></div>
  </main>
  <aside class="panel right" aria-label="Selected candidate">
    <h2>Quality Labels</h2>
    <div id="quality"></div>
    <h2>Uncertainty Samples</h2>
    <div id="samples"></div>
    <h2>Pose and Hand Coordinates</h2>
    <div id="pose"></div>
    <h2>Contacts</h2>
    <div id="contacts"></div>
    <h2>Inputs and Checks</h2>
    <div id="inputs"></div>
  </aside>
</div>
<script type="application/json" id="grasp-viewer-data">@@DATA@@</script>
<script>
(() => {
  'use strict';
  const errorBox = document.getElementById('viewer-error');
  function showError(message) { errorBox.hidden = false; errorBox.textContent = message; }
  window.addEventListener('error', (event) => showError('Viewer script error: ' + event.message));

  const DATA = JSON.parse(document.getElementById('grasp-viewer-data').textContent);
  const CANDIDATES = DATA.candidates;
  const FIELDS = DATA.score_fields;
  const SOURCE = DATA.source;
  let current = 0;

  // ------------------------------------------------------------ DOM helpers
  // Record text is always inserted as text nodes, never parsed as markup.
  function el(tag, props, ...children) {
    const node = document.createElement(tag);
    if (props) {
      for (const [key, value] of Object.entries(props)) {
        if (value === undefined || value === null) continue;
        if (key === 'class') node.className = value;
        else if (key === 'style') node.style.cssText = value;
        else if (key.startsWith('on')) node.addEventListener(key.slice(2), value);
        else node.setAttribute(key, value);
      }
    }
    for (const child of children) {
      if (child !== undefined && child !== null) node.append(child);
    }
    return node;
  }
  function fmt(x, digits) {
    if (x === null || x === undefined) return 'not recorded';
    if (typeof x !== 'number') return String(x);
    if (x === 0) return '0';
    const precision = digits || 4;
    const a = Math.abs(x);
    if (a < 1e-4 || a >= 1e6) return x.toExponential(precision - 1);
    return x.toPrecision(precision);
  }
  const fixed = (x, d) => (x === null || x === undefined ? 'not recorded' : x.toFixed(d));
  const vecText = (v, d) => (v ? '[' + v.map((x) => fixed(x, d)).join(', ') + ']' : 'not recorded');
  const exact = (x) => (x === null || x === undefined ? 'absent from the source record' : 'stored value ' + String(x));
  function decode(b64, Type) {
    const binary = atob(b64);
    const bytes = new Uint8Array(binary.length);
    for (let i = 0; i < binary.length; i += 1) bytes[i] = binary.charCodeAt(i);
    return new Type(bytes.buffer);
  }

  // ---------------------------------------------------------------- vectors
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const length = (a) => Math.hypot(a[0], a[1], a[2]);
  const unit = (a) => { const n = length(a) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
  const Mat = {
    identity() { const m = new Float32Array(16); m[0] = 1; m[5] = 1; m[10] = 1; m[15] = 1; return m; },
    fromRows(rows) {
      const m = new Float32Array(16);
      for (let r = 0; r < 4; r += 1) for (let c = 0; c < 4; c += 1) m[c * 4 + r] = rows[r][c];
      return m;
    },
    multiply(a, b) {
      const o = new Float32Array(16);
      for (let c = 0; c < 4; c += 1) {
        for (let r = 0; r < 4; r += 1) {
          let s = 0;
          for (let k = 0; k < 4; k += 1) s += a[k * 4 + r] * b[c * 4 + k];
          o[c * 4 + r] = s;
        }
      }
      return o;
    },
    perspective(fovy, aspect, near, far) {
      const f = 1 / Math.tan(fovy / 2);
      const m = new Float32Array(16);
      m[0] = f / aspect; m[5] = f; m[10] = (far + near) / (near - far); m[11] = -1;
      m[14] = (2 * far * near) / (near - far);
      return m;
    },
    lookAt(eye, target, up) {
      const z = unit(sub(eye, target));
      const x = unit(cross(up, z));
      const y = cross(z, x);
      const m = new Float32Array(16);
      m[0] = x[0]; m[4] = x[1]; m[8] = x[2];
      m[1] = y[0]; m[5] = y[1]; m[9] = y[2];
      m[2] = z[0]; m[6] = z[1]; m[10] = z[2];
      m[12] = -dot(x, eye); m[13] = -dot(y, eye); m[14] = -dot(z, eye); m[15] = 1;
      return m;
    },
    apply(m, p) {
      return [m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12], m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
              m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14], m[3] * p[0] + m[7] * p[1] + m[11] * p[2] + m[15]];
    },
  };
  const IDENTITY = Mat.identity();
  const point = (rows, p) => [0, 1, 2].map((r) => rows[r][0] * p[0] + rows[r][1] * p[1] + rows[r][2] * p[2] + rows[r][3]);
  const column = (rows, k) => [rows[0][k], rows[1][k], rows[2][k]];

  // ------------------------------------------------------------------ state
  const show = {
    hand: !!DATA.hand, object: !!DATA.object, points: !DATA.object && !!DATA.object_points,
    contacts: true, normals: true, frames: true, translucent: true,
  };
  const camera = { target: [0, 0, 0], distance: 300, azimuth: -0.95, elevation: 0.42, up: 'z', fov: Math.PI * 40 / 180 };
  let linkMatrices = [];
  let dynamic = {};
  let palette = null;
  let frameRequested = false;

  function cssColor(name) {
    const value = getComputedStyle(document.documentElement).getPropertyValue(name).trim().replace('#', '');
    return [0, 2, 4].map((k) => parseInt(value.slice(k, k + 2), 16) / 255);
  }
  function colors() {
    if (!palette) {
      palette = {
        surface: cssColor('--surface'), hand: cssColor('--hand'), object: cssColor('--object'),
        contact: cssColor('--contact'), axes: [cssColor('--axis-x'), cssColor('--axis-y'), cssColor('--axis-z')],
      };
    }
    return palette;
  }

  // ------------------------------------------------------------ scene size
  function mergeBox(box, p) {
    for (let k = 0; k < 3; k += 1) { box[0][k] = Math.min(box[0][k], p[k]); box[1][k] = Math.max(box[1][k], p[k]); }
  }
  function corners(b) {
    const out = [];
    for (const x of [b[0][0], b[1][0]]) for (const y of [b[0][1], b[1][1]]) for (const z of [b[0][2], b[1][2]]) out.push([x, y, z]);
    return out;
  }
  function candidateBox(c, withObject) {
    const box = [[Infinity, Infinity, Infinity], [-Infinity, -Infinity, -Infinity]];
    if (withObject && DATA.object) corners(DATA.object.bounds_mm).forEach((p) => mergeBox(box, p));
    if (withObject && DATA.object_points && DATA.object_points.bounds_mm) corners(DATA.object_points.bounds_mm).forEach((p) => mergeBox(box, p));
    if (DATA.hand && c.link_transforms_mm) {
      DATA.hand.meshes.forEach((m, i) => corners(m.bounds_mm).forEach((p) => mergeBox(box, point(c.link_transforms_mm[i], p))));
    }
    c.contacts_mm.forEach((p) => mergeBox(box, p));
    mergeBox(box, [0, 0, 0]);
    mergeBox(box, column(c.T_object_hand_mm, 3));
    return box;
  }
  const referenceBox = (() => {
    if (DATA.object) return DATA.object.bounds_mm;
    if (DATA.object_points && DATA.object_points.bounds_mm) return DATA.object_points.bounds_mm;
    return CANDIDATES.length ? candidateBox(CANDIDATES[0], false) : [[-50, -50, -50], [50, 50, 50]];
  })();
  const sceneRadius = Math.max(0.5 * length(sub(referenceBox[1], referenceBox[0])), 1);
  const axisLength = Math.max(0.3 * sceneRadius, 1);
  const normalLength = DATA.display.normal_length_mm || Math.max(0.22 * sceneRadius, 1);

  // ------------------------------------------------------------------ WebGL
  const canvas = document.getElementById('view');
  const gl = canvas.getContext('webgl2', { antialias: true, preserveDrawingBuffer: true });
  if (!gl) showError('WebGL2 is unavailable in this browser, so the 3-D view is disabled. The tables remain available.');

  const MESH_VS = `#version 300 es
in vec3 aPosition;
uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uProjection;
out vec3 vView;
void main() {
  vec4 view = uView * uModel * vec4(aPosition, 1.0);
  vView = view.xyz;
  gl_Position = uProjection * view;
}`;
  const MESH_FS = `#version 300 es
precision highp float;
in vec3 vView;
uniform vec4 uColor;
out vec4 outColor;
void main() {
  vec3 n = normalize(cross(dFdx(vView), dFdy(vView)));
  float facing = abs(dot(n, normalize(-vView)));
  outColor = vec4(uColor.rgb * (0.36 + 0.64 * facing), uColor.a);
}`;
  const POINT_VS = `#version 300 es
in vec3 aPosition;
uniform mat4 uViewProjection;
uniform float uSize;
void main() {
  gl_Position = uViewProjection * vec4(aPosition, 1.0);
  gl_PointSize = uSize;
}`;
  const POINT_FS = `#version 300 es
precision mediump float;
uniform vec4 uColor;
uniform vec4 uRing;
uniform float uRingStart;
out vec4 outColor;
void main() {
  vec2 d = gl_PointCoord * 2.0 - 1.0;
  float r2 = dot(d, d);
  if (r2 > 1.0) discard;
  outColor = r2 > uRingStart ? uRing : uColor;
}`;

  function makeProgram(vertexSource, fragmentSource) {
    const compile = (type, source) => {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(shader));
      return shader;
    };
    const program = gl.createProgram();
    gl.attachShader(program, compile(gl.VERTEX_SHADER, vertexSource));
    gl.attachShader(program, compile(gl.FRAGMENT_SHADER, fragmentSource));
    gl.bindAttribLocation(program, 0, 'aPosition');
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
    const uniforms = {};
    const count = gl.getProgramParameter(program, gl.ACTIVE_UNIFORMS);
    for (let i = 0; i < count; i += 1) {
      const info = gl.getActiveUniform(program, i);
      uniforms[info.name] = gl.getUniformLocation(program, info.name);
    }
    return { program, u: uniforms };
  }
  function makeGeometry(positions, indices) {
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    const vbo = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, positions, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
    let ibo = null;
    if (indices) {
      ibo = gl.createBuffer();
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo);
      gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);
    }
    gl.bindVertexArray(null);
    return { vao, vbo, ibo, count: indices ? indices.length : positions.length / 3 };
  }
  function freeGeometry(g) {
    if (!g) return;
    gl.deleteVertexArray(g.vao);
    gl.deleteBuffer(g.vbo);
    if (g.ibo) gl.deleteBuffer(g.ibo);
  }

  let meshProgram = null;
  let pointProgram = null;
  let handGeometry = [];
  let objectGeometry = null;
  let pointGeometry = null;
  if (gl) {
    meshProgram = makeProgram(MESH_VS, MESH_FS);
    pointProgram = makeProgram(POINT_VS, POINT_FS);
    if (DATA.hand) {
      handGeometry = DATA.hand.meshes.map((m) => makeGeometry(decode(m.positions_f32, Float32Array), decode(m.indices_u32, Uint32Array)));
    }
    if (DATA.object) objectGeometry = makeGeometry(decode(DATA.object.positions_f32, Float32Array), decode(DATA.object.indices_u32, Uint32Array));
    if (DATA.object_points) pointGeometry = makeGeometry(decode(DATA.object_points.positions_f32, Float32Array), null);
  }

  // Arrows are triangle lists in object-frame millimeters.
  function ring(center, u, v, r, n) {
    const out = [];
    for (let i = 0; i < n; i += 1) {
      const t = (2 * Math.PI * i) / n;
      out.push(add(center, add(scale(u, r * Math.cos(t)), scale(v, r * Math.sin(t)))));
    }
    return out;
  }
  function pushTriangle(out, a, b, c) { out.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]); }
  function pushArrow(out, start, end, radius, headLength, headRadius) {
    const axis = sub(end, start);
    const size = length(axis);
    if (!(size > 0)) return;
    const d = scale(axis, 1 / size);
    const helper = Math.abs(d[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    const u = unit(cross(d, helper));
    const v = cross(d, u);
    const neck = add(start, scale(d, Math.max(size - headLength, 0)));
    const n = 12;
    const tail = ring(start, u, v, radius, n);
    const shaft = ring(neck, u, v, radius, n);
    const head = ring(neck, u, v, headRadius, n);
    for (let i = 0; i < n; i += 1) {
      const j = (i + 1) % n;
      pushTriangle(out, tail[i], tail[j], shaft[j]);
      pushTriangle(out, tail[i], shaft[j], shaft[i]);
      pushTriangle(out, start, tail[j], tail[i]);
      pushTriangle(out, head[i], head[j], end);
      pushTriangle(out, neck, head[j], head[i]);
    }
  }
  function rebuildDynamic() {
    if (!gl) return;
    Object.values(dynamic).forEach((g) => (Array.isArray(g) ? g.forEach(freeGeometry) : freeGeometry(g)));
    dynamic = {};
    const c = CANDIDATES[current];
    if (c.contacts_mm.length) {
      dynamic.contacts = makeGeometry(new Float32Array(c.contacts_mm.flat()), null);
      const arrows = [];
      c.contacts_mm.forEach((p, i) => {
        const n = c.contact_normals[i];
        pushArrow(arrows, sub(p, scale(n, normalLength)), p, normalLength * 0.035, normalLength * 0.3, normalLength * 0.1);
      });
      dynamic.normals = makeGeometry(new Float32Array(arrows), null);
    }
    const frames = [{ origin: [0, 0, 0], axes: [[1, 0, 0], [0, 1, 0], [0, 0, 1]] },
      { origin: column(c.T_object_hand_mm, 3), axes: [0, 1, 2].map((k) => column(c.T_object_hand_mm, k)) }];
    dynamic.axes = [0, 1, 2].map((k) => {
      const tris = [];
      frames.forEach((f) => pushArrow(tris, f.origin, add(f.origin, scale(f.axes[k], axisLength)),
        axisLength * 0.025, axisLength * 0.16, axisLength * 0.07));
      return makeGeometry(new Float32Array(tris), null);
    });
  }

  // ----------------------------------------------------------------- camera
  function upVector() { return camera.up === 'z' ? [0, 0, 1] : [0, 1, 0]; }
  function eyePosition() {
    const ce = Math.cos(camera.elevation);
    const se = Math.sin(camera.elevation);
    const ca = Math.cos(camera.azimuth);
    const sa = Math.sin(camera.azimuth);
    const offset = camera.up === 'z' ? [ce * ca, ce * sa, se] : [ce * sa, se, ce * ca];
    return add(camera.target, scale(offset, camera.distance));
  }
  function cameraBounds() {
    const box = CANDIDATES.length ? candidateBox(CANDIDATES[current], true) : [[-50,-50,-50], [50,50,50]];
    return { center: scale(add(box[0], box[1]), 0.5), radius: Math.max(0.5 * length(sub(box[1], box[0])), 1) };
  }
  function matrices() {
    const width = Math.max(canvas.clientWidth, 1);
    const height = Math.max(canvas.clientHeight, 1);
    const eye = eyePosition();
    const view = Mat.lookAt(eye, camera.target, upVector());
    const bounds = cameraBounds();
    const reach = 1.1 * bounds.radius + length(sub(bounds.center, camera.target));
    const near = Math.max(camera.distance - reach, camera.distance * 0.005, 0.01);
    const projection = Mat.perspective(camera.fov, width / height, near, camera.distance + reach);
    return { view, projection, viewProjection: Mat.multiply(projection, view), width, height };
  }
  function clampDistance() {
    const { radius } = cameraBounds();
    const aspect = Math.max(canvas.clientWidth, 1) / Math.max(canvas.clientHeight, 1);
    camera.distance = Math.min(Math.max(camera.distance, radius * 0.02), radius * 80 * Math.max(1, 1 / aspect));
  }
  function fit() {
    const box = candidateBox(CANDIDATES[current], show.object || show.points);
    camera.target = scale(add(box[0], box[1]), 0.5);
    const radius = Math.max(0.5 * length(sub(box[1], box[0])), 1);
    const aspect = Math.max(canvas.clientWidth, 1) / Math.max(canvas.clientHeight, 1);
    const halfAngle = Math.atan(Math.tan(camera.fov / 2) * Math.min(aspect, 1));
    camera.distance = radius / Math.sin(halfAngle) * 1.05;
    clampDistance();
    requestRender();
  }
  function pan(dx, dy) {
    const forward = unit(sub(camera.target, eyePosition()));
    const right = unit(cross(forward, upVector()));
    const up = cross(right, forward);
    const perPixel = (2 * camera.distance * Math.tan(camera.fov / 2)) / Math.max(canvas.clientHeight, 1);
    camera.target = add(camera.target, add(scale(right, -dx * perPixel), scale(up, dy * perPixel)));
  }
  function orbit(dx, dy) {
    const limit = Math.PI / 2 - 0.01;
    camera.azimuth -= dx * 0.008;
    camera.elevation = Math.min(Math.max(camera.elevation + dy * 0.008, -limit), limit);
  }

  // ----------------------------------------------------------------- render
  function requestRender() {
    if (!frameRequested) { frameRequested = true; requestAnimationFrame(render); }
  }
  function render() {
    frameRequested = false;
    const m = matrices();
    if (gl) {
      const ratio = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.max(1, Math.round(m.width * ratio));
      const h = Math.max(1, Math.round(m.height * ratio));
      if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
      const c = colors();
      gl.viewport(0, 0, w, h);
      gl.clearColor(c.surface[0], c.surface[1], c.surface[2], 1);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.enable(gl.DEPTH_TEST);
      gl.depthFunc(gl.LEQUAL);
      gl.useProgram(meshProgram.program);
      gl.uniformMatrix4fv(meshProgram.u.uView, false, m.view);
      gl.uniformMatrix4fv(meshProgram.u.uProjection, false, m.projection);
      const drawMesh = (g, model, color, alpha) => {
        gl.uniformMatrix4fv(meshProgram.u.uModel, false, model);
        gl.uniform4f(meshProgram.u.uColor, color[0], color[1], color[2], alpha);
        gl.bindVertexArray(g.vao);
        if (g.ibo) gl.drawElements(gl.TRIANGLES, g.count, gl.UNSIGNED_INT, 0);
        else gl.drawArrays(gl.TRIANGLES, 0, g.count);
      };
      if (show.hand && handGeometry.length) handGeometry.forEach((g, i) => drawMesh(g, linkMatrices[i], c.hand, 1));
      if (show.object && objectGeometry) {
        gl.enable(gl.POLYGON_OFFSET_FILL);
        gl.polygonOffset(1, 1);
        if (show.translucent) {
          gl.enable(gl.BLEND);
          gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
          gl.depthMask(false);
        }
        drawMesh(objectGeometry, IDENTITY, c.object, show.translucent ? 0.42 : 1);
        gl.depthMask(true);
        gl.disable(gl.BLEND);
        gl.disable(gl.POLYGON_OFFSET_FILL);
      }
      if (show.normals && dynamic.normals) drawMesh(dynamic.normals, IDENTITY, c.contact, 1);
      gl.useProgram(pointProgram.program);
      gl.uniformMatrix4fv(pointProgram.u.uViewProjection, false, m.viewProjection);
      const drawPoints = (g, size, color, ring, ringStart) => {
        gl.uniform1f(pointProgram.u.uSize, size * ratio);
        gl.uniform4f(pointProgram.u.uColor, color[0], color[1], color[2], 1);
        gl.uniform4f(pointProgram.u.uRing, ring[0], ring[1], ring[2], 1);
        gl.uniform1f(pointProgram.u.uRingStart, ringStart);
        gl.bindVertexArray(g.vao);
        gl.drawArrays(gl.POINTS, 0, g.count);
      };
      if (show.points && pointGeometry) drawPoints(pointGeometry, 3, c.object, c.object, 2);
      if (show.contacts && dynamic.contacts) drawPoints(dynamic.contacts, 10, c.contact, c.surface, 0.55);
      if (show.frames && dynamic.axes) {
        gl.clear(gl.DEPTH_BUFFER_BIT);   // frames stay visible in front of the geometry
        gl.useProgram(meshProgram.program);
        dynamic.axes.forEach((g, k) => drawMesh(g, IDENTITY, c.axes[k], 1));
      }
      gl.bindVertexArray(null);
    }
    updateLabels(m);
  }

  const labelLayer = document.getElementById('labels');
  function updateLabels(m) {
    const specs = [];
    if (show.frames && CANDIDATES.length) {
      const c = CANDIDATES[current];
      const frames = [['object frame', [0, 0, 0], [[1, 0, 0], [0, 1, 0], [0, 0, 1]]],
        ['palm (hand-base) frame', column(c.T_object_hand_mm, 3), [0, 1, 2].map((k) => column(c.T_object_hand_mm, k))]];
      for (const [name, origin, axes] of frames) {
        specs.push({ text: name, p: add(origin, scale(unit(add(add(axes[0], axes[1]), axes[2])), -axisLength * 0.25)), cls: 'frame-name' });
        ['x', 'y', 'z'].forEach((a, k) => specs.push({ text: a, p: add(origin, scale(axes[k], axisLength * 1.15)), cls: 'axis' }));
      }
    }
    while (labelLayer.children.length < specs.length) labelLayer.append(el('span', { class: 'label' }));
    Array.from(labelLayer.children).forEach((node, i) => {
      const spec = specs[i];
      const clip = spec ? Mat.apply(m.viewProjection, spec.p) : null;
      if (!spec || clip[3] <= 0) { node.hidden = true; return; }
      const x = (clip[0] / clip[3] * 0.5 + 0.5) * m.width;
      const y = (0.5 - clip[1] / clip[3] * 0.5) * m.height;
      node.hidden = false;
      node.textContent = spec.text;
      node.className = 'label ' + spec.cls;
      node.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px) translate(-50%, -50%)`;
    });
  }

  // ------------------------------------------------------------ interaction
  const tooltip = document.getElementById('tooltip');
  function hideTooltip() { tooltip.hidden = true; }
  function hover(event) {
    const c = CANDIDATES[current];
    if (!show.contacts || !c.contacts_mm.length) { hideTooltip(); return; }
    const rect = canvas.getBoundingClientRect();
    const x = event.clientX - rect.left;
    const y = event.clientY - rect.top;
    const m = matrices();
    let best = -1;
    let bestDistance = 12;
    c.contacts_mm.forEach((p, i) => {
      const clip = Mat.apply(m.viewProjection, p);
      if (clip[3] <= 0) return;
      const sx = (clip[0] / clip[3] * 0.5 + 0.5) * m.width;
      const sy = (0.5 - clip[1] / clip[3] * 0.5) * m.height;
      const d = Math.hypot(sx - x, sy - y);
      if (d < bestDistance) { bestDistance = d; best = i; }
    });
    if (best < 0) { hideTooltip(); return; }
    const lines = [`Contact ${best}`, `position (mm): ${vecText(c.contacts_mm[best], 3)}`,
      `inward normal: ${vecText(c.contact_normals[best], 4)}`];
    if (c.contact_hand_distance_mm) lines.push(`distance to reconstructed hand surface: ${fmt(c.contact_hand_distance_mm[best], 3)} mm`);
    tooltip.replaceChildren(...lines.map((line) => el('div', null, line)));
    tooltip.hidden = false;
    const left = Math.min(x + 14, rect.width - tooltip.offsetWidth - 4);
    const top = Math.min(y + 14, rect.height - tooltip.offsetHeight - 4);
    tooltip.style.left = `${Math.max(left, 4)}px`;
    tooltip.style.top = `${Math.max(top, 4)}px`;
  }
  const pointers = new Map();
  let drag = null;
  let pinch = null;
  const pinchDistance = () => { const [a, b] = Array.from(pointers.values()); return Math.hypot(a[0] - b[0], a[1] - b[1]); };
  canvas.addEventListener('pointerdown', (event) => {
    try { canvas.setPointerCapture(event.pointerId); } catch (error) { /* capture is optional */ }
    pointers.set(event.pointerId, [event.clientX, event.clientY]);
    drag = { x: event.clientX, y: event.clientY, mode: event.button === 2 || event.button === 1 || event.shiftKey ? 'pan' : 'rotate' };
    pinch = pointers.size === 2 ? pinchDistance() : null;
    canvas.classList.add('dragging');
    hideTooltip();
  });
  canvas.addEventListener('pointermove', (event) => {
    if (!pointers.has(event.pointerId)) { hover(event); return; }
    pointers.set(event.pointerId, [event.clientX, event.clientY]);
    if (pointers.size === 2) {
      const d = pinchDistance();
      if (pinch && d > 0) { camera.distance *= pinch / d; clampDistance(); }
      pinch = d;
      requestRender();
      return;
    }
    if (!drag) return;
    const dx = event.clientX - drag.x;
    const dy = event.clientY - drag.y;
    drag.x = event.clientX;
    drag.y = event.clientY;
    if (drag.mode === 'pan') pan(dx, dy); else orbit(dx, dy);
    requestRender();
  });
  const release = (event) => {
    pointers.delete(event.pointerId);
    if (pointers.size < 2) pinch = null;
    if (!pointers.size) { drag = null; canvas.classList.remove('dragging'); }
  };
  canvas.addEventListener('pointerup', release);
  canvas.addEventListener('pointercancel', release);
  canvas.addEventListener('pointerleave', hideTooltip);
  canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    camera.distance *= Math.exp(Math.max(Math.min(event.deltaY, 200), -200) * 0.0012);
    clampDistance();
    requestRender();
  }, { passive: false });
  canvas.addEventListener('dblclick', fit);
  canvas.addEventListener('contextmenu', (event) => event.preventDefault());
  canvas.addEventListener('keydown', (event) => {
    const steps = { ArrowLeft: [-12, 0], ArrowRight: [12, 0], ArrowUp: [0, -12], ArrowDown: [0, 12] };
    if (steps[event.key]) { orbit(...steps[event.key]); }
    else if (event.key === '+' || event.key === '=') { camera.distance *= 0.9; clampDistance(); }
    else if (event.key === '-') { camera.distance *= 1.1; clampDistance(); }
    else if (event.key === 'f') { fit(); }
    else return;
    event.preventDefault();
    requestRender();
  });
  document.addEventListener('keydown', (event) => {
    if (event.target.closest && event.target.closest('input, select, textarea')) return;
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    if (event.key !== 'j' && event.key !== 'k') return;
    const position = order.indexOf(current);
    const next = order[(position + (event.key === 'j' ? 1 : order.length - 1)) % order.length];
    select(next);
  });
  new ResizeObserver(() => requestRender()).observe(canvas);
  window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => { palette = null; requestRender(); });

  // ----------------------------------------------------------------- panels
  let order = CANDIDATES.map((_, i) => i);
  const SORTS = {
    given: (a, b) => a - b,
    score: (a, b) => descending(CANDIDATES[a].scores.score, CANDIDATES[b].scores.score) || a - b,
    native_epsilon: (a, b) => descending(CANDIDATES[a].scores.native_epsilon, CANDIDATES[b].scores.native_epsilon) || a - b,
    nominal_epsilon: (a, b) => descending(CANDIDATES[a].scores.nominal_epsilon, CANDIDATES[b].scores.nominal_epsilon) || a - b,
    contacts: (a, b) => CANDIDATES[b].contacts_mm.length - CANDIDATES[a].contacts_mm.length || a - b,
  };
  function descending(x, y) {
    if (x === null && y === null) return 0;
    if (x === null) return 1;
    if (y === null) return -1;
    return y - x;
  }
  const tbody = document.getElementById('candidate-rows');
  // A prefix shared by every grasp ID, up to its last slash, is shown once above the table.
  const idPrefix = (() => {
    if (CANDIDATES.length < 2) return '';
    let prefix = CANDIDATES[0].grasp_id;
    for (const c of CANDIDATES) while (!c.grasp_id.startsWith(prefix)) prefix = prefix.slice(0, -1);
    prefix = prefix.slice(0, prefix.lastIndexOf('/') + 1);
    return CANDIDATES.every((c) => c.grasp_id.length > prefix.length) ? prefix : '';
  })();
  if (idPrefix) {
    const note = document.getElementById('id-prefix');
    note.textContent = `Grasp IDs below omit their shared prefix ${idPrefix}`;
    note.hidden = false;
  }
  function buildCandidateTable() {
    tbody.replaceChildren();
    for (const i of order) {
      const c = CANDIDATES[i];
      const button = el('button', { type: 'button', class: 'pick', title: c.grasp_id, 'aria-label': `Show ${c.grasp_id}`,
        'aria-pressed': String(i === current), onclick: () => select(i) }, c.grasp_id.slice(idPrefix.length));
      const tr = el('tr', { 'data-index': String(i), class: i === current ? 'selected' : '' },
        el('td', { class: 'num' }, String(c.row)), el('td', null, button),
        el('td', { class: 'num', title: exact(c.scores.score) }, fmt(c.scores.score)),
        el('td', { class: 'num', title: exact(c.scores.native_epsilon) }, fmt(c.scores.native_epsilon)),
        el('td', { class: 'num' }, String(c.contacts_mm.length)));
      tr.addEventListener('click', (event) => { if (event.target !== button) select(i); });
      tbody.append(tr);
    }
  }
  document.getElementById('sort').addEventListener('change', (event) => {
    order = CANDIDATES.map((_, i) => i).sort(SORTS[event.target.value]);
    buildCandidateTable();
  });

  function definitionList(items) {
    const dl = el('dl', { class: 'scores' });
    for (const [term, value, meaning, title] of items) {
      dl.append(el('dt', null, term), el('dd', { title }, el('span', { class: 'value' }, value), meaning ? el('span', { class: 'meaning' }, meaning) : null));
    }
    return dl;
  }
  function renderQuality(c) {
    const box = document.getElementById('quality');
    box.replaceChildren();
    const groups = [['native', 'Native GraspIt! Quality'], ['recomputed', 'Recomputed by graspit-py (Python GWS Analysis)'], ['ranking', 'Planner Ranking']];
    for (const [group, title] of groups) {
      const items = FIELDS.filter((f) => f.group === group).map((f) => {
        let label = f.label;
        if (f.key === 'epsilon_cvar' && SOURCE.tail_mass !== null) label += `, tail mass ${SOURCE.tail_mass}`;
        return [label, fmt(c.scores[f.key]), f.meaning, exact(c.scores[f.key])];
      });
      if (group === 'ranking') items.push(['score_kind', c.score_kind, 'epsilon: ranked by the lower-tail mean of recomputed epsilon; task_wrench_capacity: ranked by the lower-tail mean of task wrench capacity.', null]);
      box.append(el('section', { class: 'score-group ' + group }, el('h3', null, title), definitionList(items)));
    }
    box.append(el('p', { class: 'note' }, 'Displayed values are rounded; hover over a value for the stored number. These are geometric quality labels under the source contact and friction model, not measured success rates.'));
  }
  function sampleTable(matrix, caption) {
    const friction = SOURCE.friction_samples || [];
    const values = matrix.flat();
    const max = Math.max(...values.map((v) => Math.abs(v)), 1e-300);
    const head = el('tr', null, el('th', { scope: 'col' }, 'Closure'));
    matrix[0].forEach((_, j) => head.append(el('th', { class: 'num', scope: 'col' },
      friction.length === matrix[0].length ? `μ = ${fmt(friction[j], 3)}` : `column ${j}, μ unknown`)));
    const body = el('tbody');
    matrix.forEach((row, r) => {
      const tr = el('tr', null, el('th', { scope: 'row' }, r === 0 ? 'Row 0, nominal' : `Row ${r}, execution error`));
      row.forEach((v) => tr.append(el('td', { class: 'num', title: 'stored value ' + String(v),
        style: `background: rgba(var(--cell), ${(0.05 + 0.4 * Math.max(v, 0) / max).toFixed(3)})` }, fmt(v))));
      body.append(tr);
    });
    const zeros = values.filter((v) => v === 0).length;
    return [el('table', { class: 'samples' }, el('caption', null, caption), el('thead', null, head), body),
      zeros ? el('p', { class: 'note' }, `${zeros} of ${values.length} values are zero. The planner records zero for a failed closure, and recomputed epsilon is also zero for a closure without force closure.`) : null];
  }
  function renderSamples(c) {
    const box = document.getElementById('samples');
    box.replaceChildren();
    if (c.epsilon_samples) {
      box.append(...sampleTable(c.epsilon_samples, 'Recomputed epsilon samples. Rows are closures: row 0 is nominal and later rows follow perturbed approaches. Columns are friction coefficients.'));
    } else {
      box.append(el('p', { class: 'note' }, 'The source record contains no epsilon samples.'));
    }
    if (c.task_samples) box.append(...sampleTable(c.task_samples, 'Recomputed task wrench capacity samples. Rows are closures: row 0 is nominal and later rows follow perturbed approaches. Columns are friction coefficients.'));
    if (c.epsilon_samples || c.task_samples) box.append(el('p', { class: 'note' }, 'The sampled perturbation poses and their contact sets are not stored in the source records.'));
  }
  function renderPose(c) {
    const box = document.getElementById('pose');
    box.replaceChildren();
    const T = el('table', { class: 'mono' }, el('caption', null, 'T_object_hand maps palm (hand-base) coordinates into the object frame; translation in mm.'));
    c.T_object_hand_mm.forEach((row) => T.append(el('tr', null, ...row.map((x, k) => el('td', { class: 'num', title: String(x) }, k === 3 ? x.toFixed(3) : x.toFixed(6))))));
    box.append(T);
    box.append(definitionList([
      ['Approach direction (object frame)', vecText(c.approach_dir, 4), null, null],
      ['Approach roll (deg)', fmt(c.roll_deg), null, exact(c.roll_deg)],
    ]));
    const names = SOURCE.dof_names;
    const table = el('table', null, el('caption', null, 'Independent DOF values after closure (radians, with degrees for reading).'),
      el('thead', null, el('tr', null, el('th', { scope: 'col' }, 'DOF'), el('th', { class: 'num', scope: 'col' }, 'Closed (rad)'),
        el('th', { class: 'num', scope: 'col' }, '(deg)'), el('th', { class: 'num', scope: 'col' }, 'Preshape (rad)'), el('th', { scope: 'col' }, 'Closes'))));
    const body = el('tbody');
    c.dofs_rad.forEach((q, k) => body.append(el('tr', null,
      el('td', null, names ? `${k}: ${names[k]}` : `DOF ${k}`), el('td', { class: 'num', title: String(q) }, q.toFixed(5)),
      el('td', { class: 'num' }, (q * 180 / Math.PI).toFixed(2)),
      el('td', { class: 'num' }, c.preshape_rad ? c.preshape_rad[k].toFixed(5) : 'not recorded'),
      el('td', null, c.closing_mask ? (c.closing_mask[k] ? 'yes' : 'no') : 'all'))));
    table.append(body);
    box.append(table);
  }
  function renderContacts(c) {
    const box = document.getElementById('contacts');
    box.replaceChildren();
    if (!c.contacts_mm.length) { box.append(el('p', { class: 'note' }, 'This record has no saved contacts.')); return; }
    const hasDistance = !!c.contact_hand_distance_mm;
    const head = el('tr', null, el('th', { class: 'num', scope: 'col' }, '#'), el('th', { scope: 'col' }, 'Position (mm)'), el('th', { scope: 'col' }, 'Inward normal'));
    if (hasDistance) head.append(el('th', { class: 'num', scope: 'col', title: 'Distance from the saved contact to the reconstructed hand triangles' }, 'To hand (mm)'));
    const body = el('tbody');
    c.contacts_mm.forEach((p, i) => {
      const tr = el('tr', null, el('td', { class: 'num' }, String(i)), el('td', { class: 'mono' }, vecText(p, 2)), el('td', { class: 'mono' }, vecText(c.contact_normals[i], 3)));
      if (hasDistance) tr.append(el('td', { class: 'num', title: String(c.contact_hand_distance_mm[i]) }, fmt(c.contact_hand_distance_mm[i], 3)));
      body.append(tr);
    });
    box.append(el('table', null, el('caption', null, `${c.contacts_mm.length} saved nominal contacts, object frame.`), el('thead', null, head), body));
  }
  function renderInputs() {
    const box = document.getElementById('inputs');
    const items = [];
    items.push(['Source', `${SOURCE.kind}${SOURCE.path ? ': ' + SOURCE.path : ''}`]);
    if (SOURCE.sha256) items.push(['Source SHA-256', SOURCE.sha256]);
    if (SOURCE.hand_id || SOURCE.object_id) items.push(['Hand and object IDs', `${SOURCE.hand_id || 'not recorded'} / ${SOURCE.object_id || 'not recorded'}`]);
    items.push(['Records shown', `${CANDIDATES.length} of ${SOURCE.record_count}`]);
    if (SOURCE.recorded_robot) items.push(['Recorded robot path', SOURCE.recorded_robot]);
    if (SOURCE.recorded_object) items.push(['Recorded object path', SOURCE.recorded_object]);
    items.push(['Friction coefficients (sample columns)', SOURCE.friction_samples.length ? SOURCE.friction_samples.join(', ') : 'not recorded']);
    if (SOURCE.mesh_scale) items.push(['Recorded mesh_scale', `${SOURCE.mesh_scale.join(', ')} (already applied; not reapplied)`]);
    if (DATA.hand) {
      const triangles = DATA.hand.meshes.reduce((s, m) => s + m.triangle_count, 0);
      items.push(['Hand geometry', DATA.hand.label]);
      items.push(['Robot XML', `${DATA.hand.robot_xml} (SHA-256 ${DATA.hand.sha256}); ${DATA.hand.meshes.length} bodies, ${triangles} triangles`]);
    } else {
      items.push(['Hand geometry', 'not supplied']);
    }
    if (DATA.object) {
      items.push(['Object geometry', DATA.object.label]);
      items.push(['Object XML', `${DATA.object.object_xml} (SHA-256 ${DATA.object.sha256}); ${DATA.object.triangle_count} triangles`]);
    }
    if (DATA.object_points) items.push(['Object surface samples', `${DATA.object_points.label} ${DATA.object_points.count} points.`]);
    items.push(['Units', 'Lengths in mm, DOF values in rad, approach roll in deg. Scene coordinates are object-frame.']);
    const dl = el('dl', { class: 'scores' });
    items.forEach(([term, value]) => dl.append(el('dt', null, term), el('dd', { class: term.includes('SHA') ? 'mono' : null }, value)));
    box.replaceChildren(dl);
    if (DATA.warnings.length) {
      box.append(el('h3', null, 'Warnings'));
      DATA.warnings.forEach((w) => box.append(el('div', { class: 'warning', role: 'note' }, el('strong', null, 'Warning: '), w)));
    }
    if (DATA.checks.length) {
      box.append(el('h3', null, 'Checks'));
      box.append(el('ul', { class: 'plain' }, ...DATA.checks.map((t) => el('li', null, t))));
    }
    box.append(el('h3', null, 'Notes'));
    box.append(el('ul', { class: 'plain' }, ...DATA.notes.map((t) => el('li', null, t))));
  }
  function buildToggles() {
    const specs = [
      ['hand', 'Hand geometry', !!DATA.hand], ['object', 'Object mesh', !!DATA.object],
      ['points', 'Object surface samples', !!DATA.object_points], ['translucent', 'Translucent object mesh', !!DATA.object],
      ['contacts', 'Contact points', true], ['normals', 'Inward contact normals', true], ['frames', 'Object and palm frames', true],
    ];
    const box = document.getElementById('toggles');
    for (const [key, text, available] of specs) {
      const input = el('input', { type: 'checkbox', id: 'show-' + key });
      input.checked = available && show[key];
      input.disabled = !available;
      input.addEventListener('change', () => { show[key] = input.checked; requestRender(); });
      box.append(el('label', { for: 'show-' + key, class: available ? null : 'disabled' }, input, available ? text : `${text} (not supplied)`));
    }
    document.getElementById('up-axis').addEventListener('change', (event) => { camera.up = event.target.value; fit(); });
    document.getElementById('fit').addEventListener('click', fit);
  }
  function buildLegend() {
    const items = [];
    if (DATA.hand) items.push(['--hand', '', 'Hand: GraspIt! link meshes placed by DH forward kinematics from the saved DOF values']);
    if (DATA.object) items.push(['--object', '', 'Object: GraspIt! object mesh (translucent by default)']);
    if (DATA.object_points) items.push(['--object', 'dot', 'Object: archive surface samples']);
    items.push(['--contact', 'dot', 'Saved nominal contacts']);
    items.push(['--contact', '', 'Inward contact normals; each arrow ends at its contact']);
    items.push(['--axis-x', '', 'Frame x axis (labeled x)'], ['--axis-y', '', 'Frame y axis (labeled y)'], ['--axis-z', '', 'Frame z axis (labeled z)']);
    const list = document.getElementById('legend');
    items.forEach(([color, shape, text]) => list.append(el('li', null, el('span', { class: 'swatch ' + shape, style: `background: var(${color})` }), text)));
  }
  function updateSelection() {
    for (const tr of tbody.children) {
      const selected = Number(tr.dataset.index) === current;
      tr.classList.toggle('selected', selected);
      const button = tr.querySelector('button');
      if (button) button.setAttribute('aria-pressed', String(selected));
    }
  }
  function select(i) {
    current = i;
    const c = CANDIDATES[i];
    linkMatrices = c.link_transforms_mm ? c.link_transforms_mm.map(Mat.fromRows) : [];
    rebuildDynamic();
    updateSelection();
    renderQuality(c);
    renderSamples(c);
    renderPose(c);
    renderContacts(c);
    document.getElementById('status').textContent = `Source row ${c.row}: ${c.grasp_id}; ${c.contacts_mm.length} contacts; score kind ${c.score_kind}`;
    hideTooltip();
    try { history.replaceState(null, '', `#row=${c.row}`); } catch (error) { /* some file URLs reject history updates */ }
    requestRender();
  }

  // ------------------------------------------------------------------ start
  document.getElementById('title').textContent = DATA.title;
  document.getElementById('subtitle').textContent = `${CANDIDATES.length} candidates; object-frame millimeters. ` +
    (DATA.hand ? 'Hand links are reconstructed by pure-Python DH forward kinematics, not by a native GraspIt! replay.' : 'No hand geometry was supplied.');
  buildToggles();
  buildLegend();
  renderInputs();
  if (!CANDIDATES.length) {
    showError('The input contains no grasp candidates.');
    return;
  }
  const requested = /^#row=(\d+)$/.exec(window.location.hash);
  if (requested) {
    const index = CANDIDATES.findIndex((c) => c.row === Number(requested[1]));
    if (index >= 0) current = index;
  }
  buildCandidateTable();
  select(current);
  fit();
  document.body.dataset.ready = 'true';
})();
</script>
</body>
</html>
"""
