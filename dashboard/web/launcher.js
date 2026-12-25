import { byId, makeField, postJson, readable, showMessage } from './util.js';

const OWN_NAME = 'dashboard';

// Text that is safe to paste into a YAML file.
function yamlValue(value) {
  if (typeof value !== 'string') return String(value);
  return /^[A-Za-z~/][\w~/.-]*$/.test(value) && !/^(true|false|yes|no|on|off|null|y|n)$/i.test(value)
    ? value : JSON.stringify(value);
}

function configText({ camera, features }) {
  const lines = [`camera: ${yamlValue(camera.name)}`, '', 'camera_params:'];
  for (const [name, value] of Object.entries(camera.params)) lines.push(`  ${name}: ${yamlValue(value)}`);
  lines.push('', 'features:');
  for (const feature of features) {
    if (feature.planned) {
      lines.push(`  ${feature.name}: {enabled: false}`);
      continue;
    }
    lines.push(`  ${feature.name}:`, `    enabled: ${feature.enabled}`);
    const params = Object.entries(feature.params ?? {});
    if (params.length) lines.push('    params:');
    for (const [name, value] of params) lines.push(`      ${name}: ${yamlValue(value)}`);
  }
  return `${lines.join('\n')}\n`;
}

export function startLauncher() {
  const list = byId('features');
  const message = byId('launcher-message');
  let rows = new Map();
  let layout = '';
  let launcher = null;
  let waiting = null;   // { id, text, since }

  async function send(set, text) {
    waiting = { text, since: Date.now() };
    showMessage(message, text);
    refresh();
    try {
      waiting.id = (await postJson('/api/launcher', { set })).id;
    } catch (error) {
      waiting = null;
      showMessage(message, error.message, 'error');
      refresh();
    }
  }

  function makeRow(name, heading, description, params, hasSwitch, allowed) {
    const element = document.createElement('div');
    element.className = 'feature';
    const top = document.createElement('div');
    top.className = 'feature-row';
    const words = document.createElement('div');
    const titleText = document.createElement('h3');
    titleText.textContent = heading;
    const about = document.createElement('p');
    about.textContent = description;
    const state = document.createElement('p');
    state.className = 'state';
    words.append(titleText, about, state);
    top.append(words);
    element.append(top);

    const row = { element, state, fields: new Map(), allowed };
    if (hasSwitch) {
      row.toggle = document.createElement('input');
      row.toggle.type = 'checkbox';
      row.toggle.className = 'switch';
      row.toggle.setAttribute('role', 'switch');
      row.toggle.setAttribute('aria-label', heading);
      row.toggle.addEventListener('change', () => {
        const enabled = row.toggle.checked;
        send({ [name]: { enabled } }, `Turning ${heading} ${enabled ? 'on' : 'off'}`);
      });
      top.append(row.toggle);
    }

    if (Object.keys(params).length) {
      const details = document.createElement('details');
      const summary = document.createElement('summary');
      summary.textContent = 'Settings';
      const fields = document.createElement('form');
      fields.className = 'fields';
      for (const [param, value] of Object.entries(params)) {
        const type = Number.isInteger(value) ? 'number' : typeof value;
        const field = makeField(readable(param), value, { type, disabled: !allowed });
        field.input.addEventListener('input', refresh);
        row.fields.set(param, field);
        fields.append(field.element);
      }
      row.apply = document.createElement('button');
      row.apply.className = 'primary';
      row.apply.textContent = 'Apply and restart';
      fields.append(row.apply);
      fields.addEventListener('submit', (event) => {
        event.preventDefault();
        const changed = {};
        for (const [param, field] of row.fields) if (field.changed()) changed[param] = field.read();
        send({ [name]: { params: changed } }, `Applying ${heading} settings`);
      });
      details.append(summary, fields);
      element.append(details);
    }
    return row;
  }

  function cpuOf(owner) {
    const used = Object.values(launcher.commands ?? {})
      .filter((command) => (command.feature ?? 'camera') === owner && command.cpu !== undefined);
    if (!used.length) return '';
    const total = used.reduce((sum, command) => sum + command.cpu, 0);
    return `, ${total < 1 ? 'under 1' : Math.round(total)}% of the CPU`;
  }

  function stateText(feature) {
    if (feature.error) return `Stopped: ${feature.error}`;
    if (!feature.running) return feature.enabled ? 'Starting' : 'Off';
    const helper = !feature.enabled && feature.needed_by?.length
      ? ` for ${feature.needed_by.map((name) => readable(name)).join(' and ')}` : '';
    return `Running${helper}${cpuOf(feature.name)}`;
  }

  function refresh() {
    if (!launcher) return;
    const busy = waiting !== null;
    for (const [name, row] of rows) {
      const feature = launcher.features.find((other) => other.name === name);
      const text = feature ? stateText(feature) : `Running${cpuOf('camera')}`;
      if (row.state.textContent !== text) row.state.textContent = text;
      row.state.dataset.kind = feature?.error ? 'error' : '';
      if (row.toggle) {
        if (!busy) row.toggle.checked = feature.enabled;
        row.toggle.disabled = busy || !row.allowed;
      }
      const params = (feature ?? launcher.camera).params ?? {};
      for (const [param, field] of row.fields) {
        // Leave a field alone while someone is typing in it.
        if (!busy && field.saved !== params[param] && !field.changed()) field.set(params[param]);
      }
      if (row.apply) {
        const fields = [...row.fields.values()];
        row.apply.disabled = busy || !row.allowed
          || !fields.some((field) => field.changed()) || fields.some((field) => field.read() === undefined);
        row.apply.hidden = !row.allowed;
      }
    }
  }

  function build(allowed) {
    rows = new Map();
    rows.set('camera', makeRow('camera', 'Camera',
      'Changing these restarts the camera and everything that uses it.', launcher.camera.params ?? {}, false, allowed));
    const planned = launcher.features.filter((feature) => feature.planned);
    for (const feature of launcher.features) {
      if (feature.planned) continue;
      const own = feature.name === OWN_NAME;
      rows.set(feature.name, makeRow(feature.name, readable(feature.name), feature.description ?? '',
        // Changing the dashboard from inside itself would cut the page off.
        own ? {} : feature.params ?? {}, !own, allowed));
    }
    list.replaceChildren(...[...rows.values()].map((row) => row.element));
    if (planned.length) {
      const note = document.createElement('p');
      note.className = 'feature planned';
      note.textContent = `Not built yet: ${planned.map((feature) => readable(feature.name)).join(', ')}.`;
      list.append(note);
    }
  }

  function checkAnswer() {
    if (!waiting) return;
    const answer = launcher.last_request;
    if (waiting.id && answer?.id === waiting.id) {
      if (answer.ok) {
        for (const row of rows.values()) for (const field of row.fields.values()) {
          if (field.changed() && field.read() !== undefined) field.set(field.read());
        }
        showMessage(message, '');
      } else {
        showMessage(message, answer.error || 'The launcher refused the change', 'error');
      }
      waiting = null;
    } else if (Date.now() - waiting.since > 40000) {
      waiting = null;
      showMessage(message, 'The launcher did not answer. Check the terminal where run.py is running.', 'error');
    }
  }

  byId('show-config').addEventListener('click', () => {
    byId('config-text').value = configText(launcher);
    byId('config-dialog').showModal();
    byId('config-text').select();
  });

  return {
    update(state) {
      launcher = state.launcher;
      byId('no-launcher').hidden = Boolean(launcher);
      byId('view-only').hidden = state.allow_control;
      byId('show-config').hidden = !launcher;
      list.hidden = !launcher;
      if (!launcher) return;
      const next = JSON.stringify([state.allow_control, launcher.camera?.name,
        launcher.features.map((feature) => [feature.name, feature.planned, Object.keys(feature.params ?? {})])]);
      if (next !== layout) {
        layout = next;
        build(state.allow_control);
      }
      checkAnswer();
      refresh();
    },
  };
}
