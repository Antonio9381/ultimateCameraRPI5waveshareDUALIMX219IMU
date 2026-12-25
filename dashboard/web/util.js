export const byId = (id) => document.getElementById(id);

export const sleep = (ms) => new Promise((done) => setTimeout(done, ms));

async function readReply(reply) {
  const body = await reply.json();
  if (!reply.ok) throw new Error(body.error ?? 'The drone refused the request');
  return body;
}

export async function getJson(path) {
  return readReply(await fetch(path, { signal: AbortSignal.timeout(6000) }));
}

export async function postJson(path, body) {
  return readReply(await fetch(path, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json', 'X-Drone-Dashboard': '1' },
    body: JSON.stringify(body),
    signal: AbortSignal.timeout(8000),
  }));
}

export function showMessage(element, text, kind = '') {
  element.hidden = !text;
  element.textContent = text;
  element.dataset.kind = kind;
}

// "disparity_range" reads better as "Disparity range", and "qr_codes" as "QR codes".
export function readable(name) {
  const text = name.replaceAll('_', ' ').replace(/\b(slam|qr|3d|imu|fps)\b/g, (word) => word.toUpperCase());
  return text.charAt(0).toUpperCase() + text.slice(1);
}

// Puts the topics that have a plain name first, in that order, then the rest by name.
export function sortTopics(topics, titles) {
  const known = Object.keys(titles);
  const rank = (topic) => (known.includes(topic) ? known.indexOf(topic) : known.length);
  return [...topics].sort((a, b) => rank(a) - rank(b) || a.localeCompare(b));
}

// One labelled input that fits the value's type. Its read() returns the typed value,
// or undefined when the text is not a valid value.
export function makeField(label, value, { type = typeof value, min, max, step, help, disabled } = {}) {
  const element = document.createElement('label');
  element.className = 'field';
  const name = document.createElement('span');
  name.textContent = label;
  const input = document.createElement('input');
  if (type === 'boolean') {
    input.type = 'checkbox';
  } else if (type === 'string') {
    input.type = 'text';
  } else {
    input.type = 'number';
    input.step = step || (type === 'integer' ? 1 : 'any');
    if (min !== undefined) input.min = min;
    if (max !== undefined) input.max = max;
  }
  input.disabled = Boolean(disabled);
  element.append(name, input);
  if (help) {
    const note = document.createElement('small');
    note.textContent = help;
    element.append(note);
  }

  const field = {
    element,
    input,
    saved: value,
    set(next) {
      field.saved = next;
      if (type === 'boolean') input.checked = next;
      else input.value = next;
      delete element.dataset.changed;
    },
    read() {
      if (type === 'boolean') return input.checked;
      if (type === 'string') return input.value;
      return input.value === '' || !input.checkValidity() ? undefined : Number(input.value);
    },
    changed: () => field.read() !== field.saved,
  };
  field.set(value);
  input.addEventListener('input', () => element.toggleAttribute('data-changed', field.changed()));
  return field;
}
