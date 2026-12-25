import { byId, getJson } from './util.js';

const canvas = byId('map');
const context = canvas.getContext('2d');
let path = { epoch: 0, points: [] };   // points are [x, y, z] in metres
let grid = null;       // { picture, seq, resolution, left, top }
let drone = null;
let busy = false;

const color = (name) => {
  // Reading a resolved colour follows the light or dark theme.
  canvas.style.color = `var(${name})`;
  return getComputedStyle(canvas).color;
};

function bounds() {
  const xs = path.points.map((point) => point[0]);
  const ys = path.points.map((point) => point[1]);
  xs.push(drone.x);
  ys.push(drone.y);
  if (grid) {
    xs.push(grid.left, grid.left + grid.picture.width * grid.resolution);
    ys.push(grid.top, grid.top - grid.picture.height * grid.resolution);
  }
  return {
    left: Math.min(...xs) - 0.5, right: Math.max(...xs) + 0.5,
    bottom: Math.min(...ys) - 0.5, top: Math.max(...ys) + 0.5,
  };
}

function draw() {
  const ratio = window.devicePixelRatio || 1;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  canvas.width = width * ratio;
  canvas.height = height * ratio;
  context.setTransform(ratio, 0, 0, ratio, 0, 0);

  const box = bounds();
  const scale = Math.min(width / (box.right - box.left), height / (box.top - box.bottom), 200);
  const x = (metres) => width / 2 + (metres - (box.left + box.right) / 2) * scale;
  const y = (metres) => height / 2 - (metres - (box.bottom + box.top) / 2) * scale;

  if (grid) {
    context.imageSmoothingEnabled = false;
    context.drawImage(grid.picture, x(grid.left), y(grid.top),
      grid.picture.width * grid.resolution * scale, grid.picture.height * grid.resolution * scale);
  }

  context.strokeStyle = color('--path');
  context.lineWidth = 2;
  context.lineJoin = 'round';
  context.beginPath();
  for (const [px, py] of path.points) context.lineTo(x(px), y(py));
  context.stroke();

  // The drone is an arrow that points where it is heading.
  context.save();
  context.translate(x(drone.x), y(drone.y));
  context.rotate(-drone.yaw);
  context.beginPath();
  context.moveTo(11, 0);
  context.lineTo(-7, 7);
  context.lineTo(-3, 0);
  context.lineTo(-7, -7);
  context.closePath();
  context.fillStyle = color('--accent');
  context.strokeStyle = color('--surface');
  context.stroke();
  context.fill();
  context.restore();

  // Scale bar
  const metres = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100].find((length) => length * scale >= 50) ?? 200;
  const left = 12;
  const bottom = height - 14;
  context.strokeStyle = color('--ink-2');
  context.fillStyle = color('--ink-2');
  context.beginPath();
  context.moveTo(left, bottom - 5);
  context.lineTo(left, bottom);
  context.lineTo(left + metres * scale, bottom);
  context.lineTo(left + metres * scale, bottom - 5);
  context.stroke();
  context.font = '12px system-ui, sans-serif';
  context.fillText(`${metres} m`, left + 6, bottom - 6);
}

async function fetchPath() {
  const query = new URLSearchParams({ epoch: path.epoch, after: path.points.length });
  const reply = await getJson(`/api/path?${query}`);
  path = { epoch: reply.epoch, points: [...path.points.slice(0, reply.first), ...reply.points] };
}

async function fetchGrid() {
  const reply = await fetch(`/api/map?after=${grid?.seq ?? 0}`, { signal: AbortSignal.timeout(6000) });
  if (reply.status !== 200) return;
  const number = (name) => Number(reply.headers.get(name));
  grid = {
    seq: number('X-Seq'), resolution: number('X-Resolution'),
    left: number('X-Left'), top: number('X-Top'),
    picture: await createImageBitmap(await reply.blob()),
  };
}

function showNumbers(slam) {
  const fixed = (value, digits) => value.toFixed(digits).replace(/^-(?=[0.]+$)/, '');
  const rows = [
    ['Forward (x)', `${fixed(slam.x, 2)} m`], ['Left (y)', `${fixed(slam.y, 2)} m`],
    ['Up (z)', `${fixed(slam.z, 2)} m`],
    ['Heading', `${fixed((slam.yaw * 180) / Math.PI, 0)}°`],
    ['Path length', `${slam.distance.toFixed(1)} m`],
  ];
  byId('position-numbers').replaceChildren(...rows.map(([label, value]) => {
    const row = document.createElement('div');
    const name = document.createElement('dt');
    name.textContent = label;
    const figure = document.createElement('dd');
    figure.textContent = value;
    row.append(name, figure);
    return row;
  }));
}

// Where the drone is and has been, for the 3D view.
export const track = () => ({ drone, points: path.points });

export function startMap() {
  window.addEventListener('resize', () => { if (drone) draw(); });
  return {
    async update({ slam }) {
      byId('no-position').hidden = Boolean(slam);
      byId('position').hidden = !slam;
      const status = byId('position-status');
      if (!slam) {
        status.textContent = '';
        drone = null;
        return;
      }
      if (!slam.fps) status.textContent = `Stopped ${Math.round(slam.age)} s ago`;
      else if (!slam.tracking) status.textContent = 'Lost: the last known position is shown';
      else status.textContent = `Tracking at ${slam.fps.toFixed(1)} per second`;
      drone = slam;
      showNumbers(slam);
      if (busy) return;
      busy = true;
      try {
        await Promise.all([fetchPath(), fetchGrid()]);
        if (drone) draw();
      } catch (error) {
        console.warn('Map update failed:', error.message);
      } finally {
        busy = false;
      }
    },
  };
}
