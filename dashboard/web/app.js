import { startCloud } from './cloud.js';
import { startMap } from './map.js';
import { startLauncher } from './launcher.js';
import { startParams } from './params.js';
import { startViews } from './views.js';
import { byId, getJson } from './util.js';

const parts = [startViews(), startMap(), startCloud(), startLauncher(), startParams()];


function stat(label, value, detail = '', level = '') {
  return { label, value, detail, level };
}

function cameraStat(label, camera) {
  if (camera.age === null) return stat(label, 'Off', 'No pictures yet', 'critical');
  if (!camera.fps) return stat(label, 'Stopped', `Last picture ${Math.round(camera.age)} s ago`, 'critical');
  return stat(label, `${camera.fps.toFixed(1)} fps`);
}

function statList(state) {
  const { cameras, system } = state;
  const list = [cameraStat('Left camera', cameras.left), cameraStat('Right camera', cameras.right)];
  if (cameras.gap_ms === null) {
    list.push(stat('Left to right gap', '–', 'Needs both cameras'));
  } else {
    // Depth goes wrong when the two pictures are not taken together and the drone moves.
    const poor = cameras.gap_ms > 5;
    list.push(stat('Left to right gap', `${cameras.gap_ms.toFixed(1)} ms`,
      poor ? 'Too far apart for moving depth' : `At worst ${cameras.gap_worst_ms.toFixed(1)} ms`,
      poor ? 'warning' : ''));
  }
  list.push(stat('CPU', `${Math.round(system.cpu)}%`, system.cpu > 90 ? 'Nearly full' : 'Of all cores',
    system.cpu > 90 ? 'warning' : ''));
  if (system.temperature !== null) {
    // The Pi 5 slows itself down from 80 °C, and harder from 85 °C.
    const t = system.temperature;
    list.push(stat('Temperature', `${Math.round(t)} °C`,
      t >= 85 ? 'Slowed down to cool' : t >= 80 ? 'Starting to slow down' : 'Slows down from 80 °C',
      t >= 85 ? 'critical' : t >= 80 ? 'warning' : ''));
  }
  const used = system.memory_used_mb / system.memory_total_mb;
  list.push(stat('Memory', `${(system.memory_used_mb / 1024).toFixed(1)} GB`,
    `Of ${(system.memory_total_mb / 1024).toFixed(1)} GB`, used > 0.9 ? 'warning' : ''));
  return list;
}

function showStats(list) {
  byId('stats').replaceChildren(...list.map(({ label, value, detail, level }) => {
    const box = document.createElement('div');
    box.dataset.level = level;
    const name = document.createElement('dt');
    name.textContent = label;
    const figure = document.createElement('dd');
    figure.textContent = value;
    const note = document.createElement('span');
    note.className = 'detail';
    note.textContent = detail;
    figure.append(note);
    box.append(name, figure);
    return box;
  }));
}

function showConnection(state, text) {
  const element = byId('connection');
  if (element.textContent !== text) element.textContent = text;
  element.dataset.state = state;
}

let failures = 0;
async function update() {
  if (!document.hidden) {
    try {
      const state = await getJson('/api/state');
      failures = 0;
      showConnection('live', 'Live');
      byId('camera-name').textContent = state.launcher?.camera?.name?.replaceAll('_', ' ') ?? '';
      showStats(statList(state));
      for (const part of parts) part.update(state);
    } catch (error) {
      console.warn('State update failed:', error.message);
      failures += 1;
      if (failures >= 2) showConnection('lost', 'No connection to the drone. Figures are old.');
    }
  }
  setTimeout(update, 1000);
}
update();
