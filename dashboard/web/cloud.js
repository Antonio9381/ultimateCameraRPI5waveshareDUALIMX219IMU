import { track } from './map.js';
import { byId, sleep, sortTopics } from './util.js';

// Draws the points with WebGL directly: a 3D library would be larger than the whole page.
const VERTEX = `
attribute vec3 place;
attribute vec3 tint;
uniform mat4 view;
uniform float size;
varying vec3 color;
void main() {
  gl_Position = view * vec4(place, 1.0);
  gl_PointSize = clamp(size / gl_Position.w, 1.5, 14.0);
  color = tint;
}`;
const FRAGMENT = `
precision mediump float;
varying vec3 color;
void main() { gl_FragColor = vec4(color, 1.0); }`;

const FIELD_OF_VIEW = 0.9;   // radians, top to bottom
const POINT_SIZE = 0.035;    // metres
const TITLES = {
  '/stereo/disparity': 'Live depth',
  '/rtabmap/cloud_map': 'SLAM map in 3D',
  '/mapping_3d/cloud': '3D map of the whole flight',
  '/rtabmap/cloud_obstacles': 'SLAM obstacles',
  '/rtabmap/cloud_ground': 'SLAM ground',
  '/stereo/points2': 'Live depth, every point (heavy)',
};
const title = (topic) => TITLES[topic] ?? topic;

const canvas = byId('cloud');
const message = byId('cloud-message');
const select = byId('cloud-source');

// Live points turn with the drone, so the view stays behind it and looks where it looks.
// The SLAM map stands still, and the drone moves over it.
// The camera looks at "target" from "distance" away. x is forward, y is left, z is up.
const start = { turn: Math.PI, tilt: 0.45, distance: 5, target: [1.5, 0, 0] };
let eye = structuredClone(start);
let gl = null;
let program = null;
let cloud = { count: 0, onMap: false };
let topic = '';
let after = 0;
let visible = false;
let drawPending = false;

function setUp() {
  gl = canvas.getContext('webgl', { antialias: false });
  if (!gl) return false;
  program = gl.createProgram();
  for (const [type, text] of [[gl.VERTEX_SHADER, VERTEX], [gl.FRAGMENT_SHADER, FRAGMENT]]) {
    const shader = gl.createShader(type);
    gl.shaderSource(shader, text);
    gl.compileShader(shader);
    gl.attachShader(program, shader);
  }
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) return false;
  gl.useProgram(program);
  program.place = gl.getAttribLocation(program, 'place');
  program.tint = gl.getAttribLocation(program, 'tint');
  program.view = gl.getUniformLocation(program, 'view');
  program.size = gl.getUniformLocation(program, 'size');
  gl.enableVertexAttribArray(program.place);
  gl.enableVertexAttribArray(program.tint);
  gl.enable(gl.DEPTH_TEST);
  gl.clearColor(0.043, 0.043, 0.043, 1);
  cloud.buffer = gl.createBuffer();
  program.lines = gl.createBuffer();
  return true;
}

// The point everything turns around: the drone when it is on the map, plus any panning.
function heading() {
  const { drone } = track();
  return cloud.onMap && drone && !cloud.isMap ? drone.yaw : 0;
}

function center() {
  const { drone } = track();
  const from = cloud.onMap && drone ? [drone.x, drone.y, drone.z] : [0, 0, 0];
  const [x, y, z] = eye.target;
  const [c, s] = [Math.cos(heading()), Math.sin(heading())];
  return [from[0] + x * c - y * s, from[1] + x * s + y * c, from[2] + z];
}

function axes(turn = eye.turn + heading()) {
  const [ct, st, cp, sp] = [Math.cos(turn), Math.sin(turn), Math.cos(eye.tilt), Math.sin(eye.tilt)];
  return {
    back: [ct * cp, st * cp, sp],       // from the target towards the viewer
    right: [-st, ct, 0],
    up: [-ct * sp, -st * sp, cp],
  };
}

function viewMatrix(aspect) {
  const { back, right, up } = axes();
  const target = center();
  const position = target.map((value, i) => value + back[i] * eye.distance);
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const f = 1 / Math.tan(FIELD_OF_VIEW / 2);
  const [near, far] = [0.05, 300];
  const a = (far + near) / (near - far);
  const b = (2 * far * near) / (near - far);
  const [tx, ty, tz] = [-dot(right, position), -dot(up, position), -dot(back, position)];
  const columns = [];
  for (let i = 0; i < 3; i += 1) {
    columns.push((f / aspect) * right[i], f * up[i], a * back[i], -back[i]);
  }
  return new Float32Array([...columns, (f / aspect) * tx, f * ty, a * tz + b, -tz]);
}

function lineVertices() {
  const { drone, points } = track();
  const lines = [];
  const add = (from, to, color) => lines.push(...from, ...color, ...to, ...color);
  const grey = [0.22, 0.22, 0.22];
  const [cx, cy] = center().map(Math.round);
  const floor = cloud.onMap || !drone ? 0 : -1;
  for (let i = -10; i <= 10; i += 1) {
    add([cx + i, cy - 10, floor], [cx + i, cy + 10, floor], grey);
    add([cx - 10, cy + i, floor], [cx + 10, cy + i, floor], grey);
  }
  const onMap = cloud.onMap && drone;
  if (onMap) {
    for (let i = 1; i < points.length; i += 1) add(points[i - 1], points[i], [0.2, 0.55, 0.93]);
  }
  // The drone is a pink arrow that points where it is heading.
  const base = onMap ? [drone.x, drone.y, drone.z] : [0, 0, 0];
  const yaw = onMap ? drone.yaw : 0;
  const corner = (forward, left) => [
    base[0] + forward * Math.cos(yaw) - left * Math.sin(yaw),
    base[1] + forward * Math.sin(yaw) + left * Math.cos(yaw), base[2]];
  const outline = [corner(0.25, 0), corner(-0.15, 0.15), corner(-0.07, 0), corner(-0.15, -0.15)];
  outline.forEach((from, i) => add(from, outline[(i + 1) % 4], [0.95, 0.35, 0.6]));
  return new Float32Array(lines);
}

function draw() {
  drawPending = false;
  if (!gl) return;
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  const width = Math.round(canvas.clientWidth * ratio);
  const height = Math.round(canvas.clientHeight * ratio);
  if (!width || !height) return;
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  gl.viewport(0, 0, width, height);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.uniformMatrix4fv(program.view, false, viewMatrix(width / height));
  gl.uniform1f(program.size, (POINT_SIZE * height) / (2 * Math.tan(FIELD_OF_VIEW / 2)));

  const lines = lineVertices();
  gl.bindBuffer(gl.ARRAY_BUFFER, program.lines);
  gl.bufferData(gl.ARRAY_BUFFER, lines, gl.STREAM_DRAW);
  gl.vertexAttribPointer(program.place, 3, gl.FLOAT, false, 24, 0);
  gl.vertexAttribPointer(program.tint, 3, gl.FLOAT, false, 24, 12);
  gl.drawArrays(gl.LINES, 0, lines.length / 6);

  if (cloud.count) {
    gl.bindBuffer(gl.ARRAY_BUFFER, cloud.buffer);
    gl.vertexAttribPointer(program.place, 3, gl.FLOAT, false, 16, 0);
    gl.vertexAttribPointer(program.tint, 3, gl.UNSIGNED_BYTE, true, 16, 12);
    gl.drawArrays(gl.POINTS, 0, cloud.count);
  }
}

function requestDraw() {
  if (drawPending || !visible) return;
  drawPending = true;
  requestAnimationFrame(draw);
}

// The drone sends 8 bytes per point (see clouds.hpp). The graphics card wants 16.
function load(bytes, scale) {
  const count = bytes.byteLength / 8;
  const from = new DataView(bytes);
  const out = new DataView(new ArrayBuffer(count * 16));
  for (let i = 0; i < count; i += 1) {
    for (let axis = 0; axis < 3; axis += 1) {
      out.setFloat32(i * 16 + axis * 4, from.getInt16(i * 8 + axis * 2, true) * scale, true);
    }
    const color = from.getUint16(i * 8 + 6, true);
    out.setUint8(i * 16 + 12, ((color >> 11) * 255) / 31);
    out.setUint8(i * 16 + 13, (((color >> 5) & 63) * 255) / 63);
    out.setUint8(i * 16 + 14, ((color & 31) * 255) / 31);
  }
  gl.bindBuffer(gl.ARRAY_BUFFER, cloud.buffer);
  gl.bufferData(gl.ARRAY_BUFFER, out, gl.DYNAMIC_DRAW);
  cloud.count = count;
}

function say(text) {
  message.textContent = text;
  message.hidden = !text;
}

async function run() {
  for (;;) {
    // Nothing is asked of the drone while the 3D view is scrolled out of sight.
    if (document.hidden || !visible || !topic) {
      await sleep(300);
      continue;
    }
    const wanted = topic;
    try {
      const query = new URLSearchParams({ topic: wanted, after });
      const reply = await fetch(`/api/cloud?${query}`, { signal: AbortSignal.timeout(8000) });
      if (wanted !== topic) continue;
      if (reply.status === 204) {
        if (!cloud.count) say('Waiting for points');
        continue;
      }
      if (!reply.ok) {
        say((await reply.json()).error);
        await sleep(1000);
        continue;
      }
      const bytes = await reply.arrayBuffer();
      if (wanted !== topic) continue;
      after = Number(reply.headers.get('X-Seq'));
      cloud.onMap = reply.headers.get('X-On-Map') === '1';
      load(bytes, Number(reply.headers.get('X-Scale')));
      say(cloud.count ? '' : 'No distances measured in this picture');
      requestDraw();
    } catch (error) {
      console.warn(`${wanted}:`, error.message);
      say('No connection to the drone');
      await sleep(1000);
    }
  }
}

function move(dx, dy, pan) {
  if (pan) {
    const { right, up } = axes(eye.turn);
    const scale = eye.distance / canvas.clientHeight;
    eye.target = eye.target.map((value, i) => value - (right[i] * dx - up[i] * dy) * scale);
  } else {
    eye.turn -= dx * 0.008;
    eye.tilt = Math.min(1.55, Math.max(-1.55, eye.tilt + dy * 0.008));
  }
  requestDraw();
}

function zoom(factor) {
  eye.distance = Math.min(100, Math.max(0.3, eye.distance * factor));
  requestDraw();
}

function listen() {
  const fingers = new Map();
  canvas.addEventListener('pointerdown', (event) => {
    canvas.setPointerCapture(event.pointerId);
    fingers.set(event.pointerId, [event.clientX, event.clientY]);
  });
  canvas.addEventListener('pointermove', (event) => {
    const last = fingers.get(event.pointerId);
    if (!last) return;
    const now = [event.clientX, event.clientY];
    if (fingers.size === 1) {
      move(now[0] - last[0], now[1] - last[1], event.shiftKey || (event.buttons & 6) !== 0);
    } else {
      const [, other] = [...fingers].find(([id]) => id !== event.pointerId);
      const gap = (point) => Math.hypot(point[0] - other[0], point[1] - other[1]) || 1;
      zoom(gap(last) / gap(now));
    }
    fingers.set(event.pointerId, now);
  });
  for (const name of ['pointerup', 'pointercancel']) {
    canvas.addEventListener(name, (event) => fingers.delete(event.pointerId));
  }
  canvas.addEventListener('contextmenu', (event) => event.preventDefault());
  canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    zoom(Math.exp(event.deltaY * 0.001));
  }, { passive: false });
  canvas.addEventListener('keydown', (event) => {
    const step = { ArrowLeft: [-20, 0], ArrowRight: [20, 0], ArrowUp: [0, -20], ArrowDown: [0, 20] }[event.key];
    if (step) move(...step, event.shiftKey);
    else if (event.key === '+' || event.key === '=') zoom(0.85);
    else if (event.key === '-') zoom(1.18);
    else return;
    event.preventDefault();
  });
  byId('cloud-reset').addEventListener('click', () => {
    eye = structuredClone(start);
    requestDraw();
  });
  window.addEventListener('resize', requestDraw);
  new IntersectionObserver(([entry]) => {
    visible = entry.isIntersecting;
    requestDraw();
  }).observe(canvas);
}

function choose(next) {
  topic = next;
  after = 0;
  cloud.count = 0;
  cloud.isMap = /^\/(rtabmap|mapping_3d)\//.test(next);
  say(next ? 'Waiting for points' : 'Turn on depth or SLAM to see 3D points.');
  requestDraw();
}

export function startCloud() {
  if (!setUp()) {
    say('This browser cannot draw in 3D.');
    return { update() {} };
  }
  listen();
  choose('');
  select.addEventListener('change', () => choose(select.value));
  run();
  let options = '';
  return {
    update(state) {
      const next = state.clouds.join('\n');
      if (next !== options) {
        options = next;
        select.replaceChildren(...sortTopics(state.clouds, TITLES).map((name) => new Option(title(name), name)));
        const wanted = state.clouds.includes(topic) ? topic
          : ['/stereo/disparity', '/rtabmap/cloud_map'].find((name) => state.clouds.includes(name))
            ?? state.clouds[0] ?? '';
        select.value = wanted;
        if (wanted !== topic) choose(wanted);
      }
      select.disabled = !state.clouds.length;
      requestDraw();   // the drone has moved
    },
  };
}
