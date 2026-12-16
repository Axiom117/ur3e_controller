from __future__ import annotations

import json
from pathlib import Path

from .display import load_display_config

_PAGE_TEMPLATE = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>UR3e Mock Viewer</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  html, body { margin: 0; width: 100%; height: 100%; overflow: hidden; color: #e6edf3;
    background: linear-gradient(180deg, #0d1117 0%, #111821 100%);
    font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }
  #model-stage { position: fixed; inset: 0; width: 100%; height: 100%; z-index: 0; pointer-events: none; }
  #stage { position: fixed; inset: 0; width: 100%; height: 100%; z-index: 1; cursor: grab; touch-action: none; }
  #stage.dragging { cursor: grabbing; }
  .panel { z-index: 2; position: fixed; background: rgba(22, 27, 34, .88); border: 1px solid #30363d;
    border-radius: 10px; padding: 12px 14px; backdrop-filter: blur(8px); box-shadow: 0 8px 30px rgba(0,0,0,.35); }
  #hud { top: 16px; left: 16px; min-width: 290px; }
  #hud h1 { margin: 0 0 8px; font-size: 14px; letter-spacing: .08em; color: #58a6ff; }
  .row { display: flex; justify-content: space-between; gap: 16px; font-size: 12px; line-height: 1.7; }
  .label { color: #8b949e; }
  .value { color: #e6edf3; text-align: right; }
  .badges { display: flex; gap: 6px; margin-top: 8px; flex-wrap: wrap; }
  .badge { font-size: 10px; padding: 2px 7px; border-radius: 999px; border: 1px solid #30363d; color: #8b949e; }
  .badge.on { color: #0d1117; background: #3fb950; border-color: #3fb950; font-weight: 700; }
  .badge.move.on { background: #58a6ff; border-color: #58a6ff; }
  .badge.stop.on { background: #f85149; border-color: #f85149; color: #fff; }
  #joints { margin-top: 10px; padding-top: 8px; border-top: 1px solid #30363d; }
  #status { top: 16px; right: 16px; font-size: 11px; display: flex; align-items: center; gap: 8px; }
  #dot { width: 8px; height: 8px; border-radius: 50%; background: #f85149; box-shadow: 0 0 8px currentColor; }
  #dot.live { background: #3fb950; }
  #legend { bottom: 16px; right: 16px; font-size: 11px; color: #8b949e; }
  #legend span { color: #e6edf3; }
  #legend span.error { color: #f85149; }
</style>
</head>
<body>
<canvas id="model-stage"></canvas>
<canvas id="stage"></canvas>
<div id="hud" class="panel">
  <h1>UR3e VIEWER</h1>
  <div class="row"><span class="label">state seq</span><span class="value" id="seq">-</span></div>
  <div class="row"><span class="label">device id</span><span class="value" id="device">-</span></div>
  <div class="row"><span class="label">TCP</span><span class="value" id="tcp-name">-</span></div>
  <div class="row"><span class="label">TCP mm</span><span class="value" id="tcp">-</span></div>
  <div class="row"><span class="label">frames</span><span class="value" id="fps">0.0 Hz</span></div>
  <div class="badges">
    <span class="badge" id="badge-servo">SERVO</span>
    <span class="badge move" id="badge-moving">MOVING</span>
    <span class="badge stop" id="badge-stop">LIMIT / ESTOP</span>
  </div>
  <div id="joints"></div>
</div>
<div id="status" class="panel"><span id="dot"></span><span id="status-text">waiting for state stream</span></div>
<div id="legend" class="panel">FK DH · <span id="model-label">UR3e</span> · 状态帧 <span>manipulator/ur3e</span> · 预览 <span>半透明=当前姿态 / 实色=DRY RUN</span></div>
<script>
(() => {
  "use strict";

  const DISPLAY = __VIEWER_DISPLAY_CONFIG__;
  const canvas = document.getElementById("stage");
  const ctx = canvas.getContext("2d");
  const glCanvas = document.getElementById("model-stage");
  const ui = {
    seq: document.getElementById("seq"),
    device: document.getElementById("device"),
    tcp: document.getElementById("tcp"),
    tcpName: document.getElementById("tcp-name"),
    fps: document.getElementById("fps"),
    joints: document.getElementById("joints"),
    badgeServo: document.getElementById("badge-servo"),
    badgeMoving: document.getElementById("badge-moving"),
    badgeStop: document.getElementById("badge-stop"),
    dot: document.getElementById("dot"),
    statusText: document.getElementById("status-text"),
    modelLabel: document.getElementById("model-label"),
  };
  let glState = null;
  let cadModel = null;

  const camera = {
    yaw: DISPLAY.camera.yaw,
    pitch: DISPLAY.camera.pitch,
    distance: DISPLAY.camera.distance,
    target: DISPLAY.camera.target.slice(),
  };
  const TRAIL_RGB = hexToRgb(DISPLAY.trail.color);
  let latestLive = null;
  let latestPreview = null;
  let frozenLive = null;
  let previewActive = false;
  let trail = [];
  let lastMessageAt = 0;
  let frameCount = 0;
  let fpsWindowStart = performance.now();
  let displayedFps = 0;

  function identity() {
    return [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  }

  function matmul(a, b) {
    const out = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
    for (let r = 0; r < 4; r += 1) {
      for (let c = 0; c < 4; c += 1) {
        let sum = 0;
        for (let k = 0; k < 4; k += 1) sum += a[r][k] * b[k][c];
        out[r][c] = sum;
      }
    }
    return out;
  }

  function framesToPoints(frames) {
    if (!Array.isArray(frames) || frames.length < 7) return null;
    return frames.map((matrix) => ({
      p: [matrix[0][3], matrix[1][3], matrix[2][3]],
      rotation: matrix,
    }));
  }

  function add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
  function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function mul(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
  function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function cross(a, b) {
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  }
  function normalize(a) {
    const length = Math.hypot(a[0], a[1], a[2]) || 1;
    return [a[0] / length, a[1] / length, a[2] / length];
  }

  function resize() {
    const ratio = window.devicePixelRatio || 1;
    const width = Math.floor(window.innerWidth * ratio);
    const height = Math.floor(window.innerHeight * ratio);
    for (const target of [canvas, glCanvas]) {
      target.width = width;
      target.height = height;
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  }
  window.addEventListener("resize", resize);
  resize();

  function makeCamera() {
    const cp = Math.cos(camera.pitch), sp = Math.sin(camera.pitch);
    const eye = add(camera.target, [
      camera.distance * cp * Math.cos(camera.yaw),
      camera.distance * cp * Math.sin(camera.yaw),
      camera.distance * sp,
    ]);
    const forward = normalize(sub(camera.target, eye));
    const right = normalize(cross(forward, [0, 0, 1]));
    const up = cross(right, forward);
    const focal = Math.min(window.innerWidth, window.innerHeight) * 1.15;
    return {
      eye,
      forward,
      right,
      up,
      focal,
      project(p) {
        const d = sub(p, eye);
        const z = dot(d, forward);
        if (z <= 0.02) return null;
        const x = dot(d, right);
        const y = dot(d, up);
        return {
          x: window.innerWidth / 2 + (focal * x) / z,
          y: window.innerHeight / 2 - (focal * y) / z,
          z,
          scale: focal / z,
        };
      },
    };
  }

  function line3(cam, a, b, color, width, alpha = 1) {
    const pa = cam.project(a), pb = cam.project(b);
    if (!pa || !pb) return;
    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(pa.x, pa.y);
    ctx.lineTo(pb.x, pb.y);
    ctx.stroke();
    ctx.restore();
  }

  function drawGrid(cam) {
    const cfg = DISPLAY.grid;
    const extent = cfg.extent;
    for (let value = -extent; value <= extent + 1e-9; value += cfg.step) {
      const major = Math.abs(value) < 1e-6;
      const color = major ? cfg.major_color : cfg.minor_color;
      line3(cam, [-extent, value, 0], [extent, value, 0], color, major ? cfg.major_width : cfg.minor_width, cfg.alpha);
      line3(cam, [value, -extent, 0], [value, extent, 0], color, major ? cfg.major_width : cfg.minor_width, cfg.alpha);
    }
  }

  function drawTcpAxes(cam, tcp) {
    if (!tcp) return;
    const cfg = DISPLAY.tcp_axes;
    const p = tcp.p, r = tcp.rotation;
    const axes = [
      [r[0][0], r[1][0], r[2][0], cfg.x_color],
      [r[0][1], r[1][1], r[2][1], cfg.y_color],
      [r[0][2], r[1][2], r[2][2], cfg.z_color],
    ];
    for (const [x, y, z, color] of axes) {
      line3(cam, p, add(p, [x * cfg.length_m, y * cfg.length_m, z * cfg.length_m]), color, cfg.width);
    }
  }

  function drawWorldAxes(cam) {
    const cfg = DISPLAY.world_axes;
    const radius = cfg.radius;
    const length = cfg.length;
    const originX = window.innerWidth - cfg.offset_x;
    const originY = cfg.offset_y;
    const axes = [
      { vector: [1, 0, 0], label: "X", color: cfg.x_color },
      { vector: [0, 1, 0], label: "Y", color: cfg.y_color },
      { vector: [0, 0, 1], label: "Z", color: cfg.z_color },
    ];
    ctx.save();
    ctx.fillStyle = "rgba(22, 27, 34, 0.72)";
    ctx.strokeStyle = "#30363d";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(originX, originY, radius, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.lineCap = "round";
    ctx.font = "bold 11px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    const projected = axes.map((axis) => ({
      ...axis,
      dx: dot(axis.vector, cam.right),
      dy: -dot(axis.vector, cam.up),
      depth: dot(axis.vector, cam.forward),
    }));
    projected.sort((a, b) => b.depth - a.depth);
    for (const axis of projected) {
      ctx.strokeStyle = axis.color;
      ctx.fillStyle = axis.color;
      ctx.lineWidth = cfg.line_width;
      ctx.beginPath();
      ctx.moveTo(originX, originY);
      ctx.lineTo(originX + axis.dx * length, originY + axis.dy * length);
      ctx.stroke();
      ctx.fillText(
        axis.label,
        originX + axis.dx * (length + cfg.label_offset),
        originY + axis.dy * (length + cfg.label_offset),
      );
    }
    ctx.fillStyle = "#e6edf3";
    ctx.beginPath();
    ctx.arc(originX, originY, 2.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }

  function drawTrail(cam) {
    if (trail.length < 2) return;
    const cfg = DISPLAY.trail;
    ctx.save();
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    for (let i = 1; i < trail.length; i += 1) {
      const a = cam.project(trail[i - 1]);
      const b = cam.project(trail[i]);
      if (!a || !b) continue;
      const alpha = cfg.min_alpha + (cfg.max_alpha - cfg.min_alpha) * (i / trail.length);
      ctx.strokeStyle = `rgba(${TRAIL_RGB[0]}, ${TRAIL_RGB[1]}, ${TRAIL_RGB[2]}, ${alpha})`;
      ctx.lineWidth = cfg.width;
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
    ctx.restore();
  }

  function rotationX(angle) {
    const c = Math.cos(angle), s = Math.sin(angle);
    return [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]];
  }
  function rotationY(angle) {
    const c = Math.cos(angle), s = Math.sin(angle);
    return [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]];
  }
  function rotationZ(angle) {
    const c = Math.cos(angle), s = Math.sin(angle);
    return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  }
  function translationMatrix(x, y, z) {
    const result = identity();
    result[0][3] = x; result[1][3] = y; result[2][3] = z;
    return result;
  }
  function scaleMatrix(scale) {
    const result = identity();
    result[0][0] = scale; result[1][1] = scale; result[2][2] = scale;
    return result;
  }
  function linkLocalTransform(link, scale) {
    const rpy = link.rotation_rpy_deg || [0, 0, 0];
    const translation = link.translation_m || [0, 0, 0];
    const rotation = matmul(
      rotationZ((rpy[2] * Math.PI) / 180),
      matmul(rotationY((rpy[1] * Math.PI) / 180), rotationX((rpy[0] * Math.PI) / 180)),
    );
    return matmul(
      translationMatrix(translation[0], translation[1], translation[2]),
      matmul(rotation, scaleMatrix(scale)),
    );
  }
  function mat4ToColumns(matrix) {
    const out = new Float32Array(16);
    for (let row = 0; row < 4; row += 1) {
      for (let col = 0; col < 4; col += 1) out[col * 4 + row] = matrix[row][col];
    }
    return out;
  }
  function makeViewMatrix(cam) {
    const r = cam.right, u = cam.up, f = cam.forward, eye = cam.eye;
    return [
      [r[0], r[1], r[2], -dot(r, eye)],
      [u[0], u[1], u[2], -dot(u, eye)],
      [-f[0], -f[1], -f[2], dot(f, eye)],
      [0, 0, 0, 1],
    ];
  }
  function makeProjectionMatrix(cam) {
    const near = 0.02, far = 20;
    const f = cam.focal;
    const width = window.innerWidth, height = window.innerHeight;
    return [
      [(2 * f) / width, 0, 0, 0],
      [0, (2 * f) / height, 0, 0],
      [0, 0, -(far + near) / (far - near), -(2 * far * near) / (far - near)],
      [0, 0, -1, 0],
    ];
  }

  function parseStl(buffer) {
    function triangleNormal(a, b, c) {
      const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
      const vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
      const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const length = Math.hypot(nx, ny, nz) || 1;
      return [nx / length, ny / length, nz / length];
    }
    function writeTriangle(index, a, b, c, positions, normals) {
      const normal = triangleNormal(a, b, c);
      const base = index * 9;
      const points = [a, b, c];
      for (let i = 0; i < 3; i += 1) {
        positions[base + i * 3] = points[i][0];
        positions[base + i * 3 + 1] = points[i][1];
        positions[base + i * 3 + 2] = points[i][2];
        normals[base + i * 3] = normal[0];
        normals[base + i * 3 + 1] = normal[1];
        normals[base + i * 3 + 2] = normal[2];
      }
    }
    if (buffer.byteLength >= 84) {
      const view = new DataView(buffer);
      const count = view.getUint32(80, true);
      if (count > 0 && 84 + count * 50 === buffer.byteLength) {
        const positions = new Float32Array(count * 9);
        const normals = new Float32Array(count * 9);
        let offset = 84;
        for (let index = 0; index < count; index += 1) {
          offset += 12;
          const a = [view.getFloat32(offset, true), view.getFloat32(offset + 4, true), view.getFloat32(offset + 8, true)];
          offset += 12;
          const b = [view.getFloat32(offset, true), view.getFloat32(offset + 4, true), view.getFloat32(offset + 8, true)];
          offset += 12;
          const c = [view.getFloat32(offset, true), view.getFloat32(offset + 4, true), view.getFloat32(offset + 8, true)];
          offset += 12;
          offset += 2;
          writeTriangle(index, a, b, c, positions, normals);
        }
        return { positions, normals, count: count * 3 };
      }
    }
    const text = new TextDecoder().decode(new Uint8Array(buffer));
    const vertices = [];
    const pattern = /vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)/g;
    let match;
    while ((match = pattern.exec(text)) !== null) {
      vertices.push([Number(match[1]), Number(match[2]), Number(match[3])]);
    }
    if (vertices.length < 3 || vertices.length % 3 !== 0) {
      throw new Error("invalid STL mesh");
    }
    const count = vertices.length / 3;
    const positions = new Float32Array(count * 9);
    const normals = new Float32Array(count * 9);
    for (let index = 0; index < count; index += 1) {
      writeTriangle(index, vertices[index * 3], vertices[index * 3 + 1], vertices[index * 3 + 2], positions, normals);
    }
    return { positions, normals, count: vertices.length };
  }

  function compileShader(gl, type, source) {
    const shader = gl.createShader(type);
    if (!shader) throw new Error("cannot create WebGL shader");
    gl.shaderSource(shader, source);
    gl.compileShader(shader);
    if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
      throw new Error(gl.getShaderInfoLog(shader) || "shader compile failed");
    }
    return shader;
  }

  function initWebGL() {
    const gl = glCanvas.getContext("webgl", { alpha: true, antialias: true });
    if (!gl) return null;
    const vertexSource = `
      attribute vec3 aPosition;
      attribute vec3 aNormal;
      uniform mat4 uModel;
      uniform mat4 uViewProj;
      varying vec3 vNormal;
      void main() {
        vec4 world = uModel * vec4(aPosition, 1.0);
        vNormal = mat3(uModel) * aNormal;
        gl_Position = uViewProj * world;
      }`;
    const fragmentSource = `
      precision mediump float;
      varying vec3 vNormal;
      uniform vec3 uColor;
      uniform vec3 uLight;
      uniform float uAlpha;
      void main() {
        vec3 n = normalize(vNormal);
        float light = 0.35 + 0.65 * abs(dot(n, uLight));
        gl_FragColor = vec4(uColor * light, uAlpha);
      }`;
    try {
      const program = gl.createProgram();
      if (!program) throw new Error("cannot create WebGL program");
      gl.attachShader(program, compileShader(gl, gl.VERTEX_SHADER, vertexSource));
      gl.attachShader(program, compileShader(gl, gl.FRAGMENT_SHADER, fragmentSource));
      gl.linkProgram(program);
      if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
        throw new Error(gl.getProgramInfoLog(program) || "program link failed");
      }
      return {
        gl,
        program,
        aPosition: gl.getAttribLocation(program, "aPosition"),
        aNormal: gl.getAttribLocation(program, "aNormal"),
        uModel: gl.getUniformLocation(program, "uModel"),
        uViewProj: gl.getUniformLocation(program, "uViewProj"),
        uColor: gl.getUniformLocation(program, "uColor"),
        uLight: gl.getUniformLocation(program, "uLight"),
        uAlpha: gl.getUniformLocation(program, "uAlpha"),
      };
    } catch (error) {
      console.warn("WebGL initialization failed", error);
      return null;
    }
  }

  function uploadMesh(gl, parsed) {
    const positionBuffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, positionBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, parsed.positions, gl.STATIC_DRAW);
    const normalBuffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, normalBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, parsed.normals, gl.STATIC_DRAW);
    return { positionBuffer, normalBuffer, count: parsed.count };
  }

  function hexToRgb(hex) {
    return [
      parseInt(hex.slice(1, 3), 16),
      parseInt(hex.slice(3, 5), 16),
      parseInt(hex.slice(5, 7), 16),
    ];
  }

  function parseHexColor(hex) {
    const rgb = hexToRgb(hex);
    return [rgb[0] / 255, rgb[1] / 255, rgb[2] / 255];
  }

  function configuredLinkColor(index) {
    const color = DISPLAY.arm.link_colors[index];
    if (!color) {
      throw new Error(`display config is missing arm.link_colors[${index}]`);
    }
    return parseHexColor(color);
  }

  function setModelLoadFailed() {
    glState = null;
    cadModel = null;
    if (ui.modelLabel) {
      ui.modelLabel.textContent = "Failed to load model";
      ui.modelLabel.classList.add("error");
    }
  }

  async function loadCadModel() {
    try {
      const response = await fetch("/model/manifest.json");
      if (!response.ok) throw new Error(`cannot load model manifest (${response.status})`);
      const manifest = await response.json();
      const state = initWebGL();
      if (!state) throw new Error("WebGL is unavailable");
      const links = [];
      for (const [index, link] of manifest.links.entries()) {
        const response = await fetch(link.url);
        if (!response.ok) throw new Error(`cannot load ${link.file}`);
        const parsed = parseStl(await response.arrayBuffer());
        links.push({
          frame: link.frame,
          local: linkLocalTransform(link, manifest.scale ?? 1),
          color: configuredLinkColor(index),
          mesh: uploadMesh(state.gl, parsed),
        });
      }
      glState = state;
      cadModel = { name: manifest.name || "UR3e CAD", links };
      if (ui.modelLabel) ui.modelLabel.textContent = cadModel.name;
    } catch (error) {
      console.error("model load failed", error);
      setModelLoadFailed();
    }
  }

  function beginScene(cam) {
    if (!glState || !cadModel) return;
    const state = glState;
    const gl = state.gl;
    gl.viewport(0, 0, glCanvas.width, glCanvas.height);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
    gl.disable(gl.CULL_FACE);
    gl.useProgram(state.program);
    const viewProjection = matmul(makeProjectionMatrix(cam), makeViewMatrix(cam));
    gl.uniformMatrix4fv(state.uViewProj, false, mat4ToColumns(viewProjection));
    const light = normalize([0.4, -0.6, 0.7]);
    gl.uniform3f(state.uLight, light[0], light[1], light[2]);
  }

  function drawModel(cam, points, options = {}) {
    if (!glState || !cadModel || !points) return;
    const state = glState;
    const gl = state.gl;
    const alpha = options.alpha ?? 1.0;
    const colorOverride = options.color || null;
    gl.uniform1f(state.uAlpha, alpha);
    for (const link of cadModel.links) {
      const frame = points[link.frame] || points[0];
      const modelMatrix = matmul(frame.rotation, link.local);
      gl.uniformMatrix4fv(state.uModel, false, mat4ToColumns(modelMatrix));
      const color = colorOverride || link.color;
      gl.uniform3f(state.uColor, color[0], color[1], color[2]);
      gl.bindBuffer(gl.ARRAY_BUFFER, link.mesh.positionBuffer);
      gl.enableVertexAttribArray(state.aPosition);
      gl.vertexAttribPointer(state.aPosition, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, link.mesh.normalBuffer);
      gl.enableVertexAttribArray(state.aNormal);
      gl.vertexAttribPointer(state.aNormal, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.TRIANGLES, 0, link.mesh.count);
    }
  }

  const GHOST_COLOR = parseHexColor(DISPLAY.ghost.color);
  const GHOST_ALPHA = DISPLAY.ghost.alpha;

  function render(now) {
    const cam = makeCamera();
    ctx.clearRect(0, 0, window.innerWidth, window.innerHeight);
    drawGrid(cam);
    beginScene(cam);
    if (previewActive && latestPreview) {
      drawModel(cam, latestPreview.points);
      if (frozenLive) {
        const gl = glState && glState.gl;
        if (gl) {
          gl.enable(gl.BLEND);
          gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
          gl.depthMask(false);
        }
        drawModel(cam, frozenLive.points, { alpha: GHOST_ALPHA, color: GHOST_COLOR });
        if (gl) {
          gl.depthMask(true);
          gl.disable(gl.BLEND);
        }
      }
      drawTrail(cam);
      drawTcpAxes(cam, latestPreview.tcp);
    } else if (latestLive) {
      drawTrail(cam);
      drawTcpAxes(cam, latestLive.tcp);
      drawModel(cam, latestLive.points);
    }
    drawWorldAxes(cam);
    requestAnimationFrame(render);
  }

  function updateHud(frame) {
    if (!frame) return;
    const tcp = frame.tcp.p;
    ui.seq.textContent = String(frame.seq);
    ui.device.textContent = String(frame.device_id);
    ui.tcpName.textContent = frame.tcp_name || "Tool_flange";
    ui.tcp.textContent = [tcp[0] * 1000, tcp[1] * 1000, tcp[2] * 1000]
      .map((value) => value.toFixed(1)).join(", ");
    ui.badgeServo.classList.toggle("on", Boolean(frame.servo_enabled));
    ui.badgeMoving.classList.toggle("on", Boolean(frame.moving));
    ui.badgeStop.classList.toggle("on", Boolean(frame.limit_or_estop));

    const rows = frame.joints_rad.map((angle, index) => {
      const degrees = (angle * 180) / Math.PI;
      return `<div class="row"><span class="label">J${index + 1}</span><span class="value">${angle.toFixed(3)} rad · ${degrees.toFixed(1)}°</span></div>`;
    });
    ui.joints.innerHTML = rows.join("");
  }

  function parseStateFrame(data) {
    if (!data) return null;
    const points = framesToPoints(data.frames);
    if (!points) throw new Error("state frame is missing kinematics points");
    const tcpMatrix = Array.isArray(data.tcp) && data.tcp.length === 4
      ? data.tcp
      : points[6].rotation;
    const tcp = { p: [tcpMatrix[0][3], tcpMatrix[1][3], tcpMatrix[2][3]], rotation: tcpMatrix };
    return { ...data, points, tcp };
  }

  function appendTrail(tcp) {
    const p = tcp.p;
    if (!trail.length || Math.hypot(
      trail[trail.length - 1][0] - p[0],
      trail[trail.length - 1][1] - p[1],
      trail[trail.length - 1][2] - p[2],
    ) > DISPLAY.trail.min_step_m) {
      trail.push(p.slice());
      if (trail.length > DISPLAY.trail.max_points) trail.shift();
    }
  }

  function handleState(data, now) {
    const live = parseStateFrame(data.live);
    const preview = parseStateFrame(data.preview);
    if (!live && !preview) {
      if (previewActive) {
        previewActive = false;
        latestPreview = null;
        frozenLive = null;
        trail = [];
      }
      return;
    }
    lastMessageAt = now;
    frameCount += 1;

    if (preview) {
      if (!previewActive) {
        previewActive = true;
        frozenLive = live || latestLive;
        trail = [];
      }
      latestPreview = preview;
      appendTrail(preview.tcp);
      updateHud(preview);
    } else {
      if (previewActive) {
        previewActive = false;
        latestPreview = null;
        frozenLive = null;
        trail = [];
      }
      if (live) appendTrail(live.tcp);
    }
    if (live) {
      latestLive = live;
      if (!preview) updateHud(live);
    } else if (!preview) {
      updateHud(latestLive);
    }
  }

  function tickConnectionStatus(now) {
    const active = latestPreview || latestLive;
    const live = active && now - lastMessageAt < 2000;
    ui.dot.classList.toggle("live", Boolean(live));
    if (!active) {
      ui.statusText.textContent = "waiting for state stream";
    } else if (live) {
      ui.statusText.textContent = previewActive ? "dry-run preview" : "live";
    } else {
      ui.statusText.textContent = "stream idle";
    }
    if (now - fpsWindowStart >= 1000) {
      displayedFps = (frameCount * 1000) / (now - fpsWindowStart);
      frameCount = 0;
      fpsWindowStart = now;
      ui.fps.textContent = `${displayedFps.toFixed(1)} Hz`;
    }
  }

  const source = new EventSource("/events");
  source.onopen = () => {
    ui.dot.classList.add("live");
    ui.statusText.textContent = "connected";
  };
  source.onerror = () => {
    ui.dot.classList.remove("live");
    ui.statusText.textContent = "reconnecting";
  };
  source.onmessage = (event) => {
    try {
      handleState(JSON.parse(event.data), performance.now());
    } catch (error) {
      console.error("invalid state frame", error);
    }
  };

  let dragging = false;
  let pointer = { x: 0, y: 0 };
  canvas.addEventListener("pointerdown", (event) => {
    dragging = true;
    pointer = { x: event.clientX, y: event.clientY };
    canvas.setPointerCapture(event.pointerId);
    canvas.classList.add("dragging");
  });
  canvas.addEventListener("pointermove", (event) => {
    if (!dragging) return;
    const dx = event.clientX - pointer.x;
    const dy = event.clientY - pointer.y;
    pointer = { x: event.clientX, y: event.clientY };
    camera.yaw -= dx * DISPLAY.camera.yaw_sensitivity;
    camera.pitch = Math.max(
      -DISPLAY.camera.pitch_limit,
      Math.min(DISPLAY.camera.pitch_limit, camera.pitch + dy * DISPLAY.camera.pitch_sensitivity),
    );
  });
  const endDrag = (event) => {
    dragging = false;
    canvas.classList.remove("dragging");
    if (event.pointerId !== undefined && canvas.hasPointerCapture?.(event.pointerId)) {
      canvas.releasePointerCapture(event.pointerId);
    }
  };
  canvas.addEventListener("pointerup", endDrag);
  canvas.addEventListener("pointercancel", endDrag);
  canvas.addEventListener("wheel", (event) => {
    event.preventDefault();
    camera.distance = Math.max(
      DISPLAY.camera.min_distance,
      Math.min(
        DISPLAY.camera.max_distance,
        camera.distance * Math.exp(event.deltaY * DISPLAY.camera.wheel_sensitivity),
      ),
    );
  }, { passive: false });
  canvas.addEventListener("dblclick", () => {
    camera.yaw = DISPLAY.camera.yaw;
    camera.pitch = DISPLAY.camera.pitch;
    camera.distance = DISPLAY.camera.distance;
  });

  setInterval(() => tickConnectionStatus(performance.now()), 500);
  loadCadModel();
  requestAnimationFrame(render);
})();
</script>
</body>
</html>
"""


def render_viewer_html(path: str | Path | None = None) -> str:
    """Render the viewer page with the current display settings from configs/."""
    config = load_display_config(path)
    payload = json.dumps(config, ensure_ascii=False, separators=(",", ":")).replace("<", "\\u003c")
    return _PAGE_TEMPLATE.replace("__VIEWER_DISPLAY_CONFIG__", payload)
