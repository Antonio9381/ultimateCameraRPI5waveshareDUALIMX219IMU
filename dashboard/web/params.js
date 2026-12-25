import { byId, getJson, makeField, postJson, showMessage } from './util.js';

export function startParams() {
  const select = byId('node');
  const filter = byId('param-filter');
  const list = byId('params');
  const message = byId('params-message');
  let nodes = '';
  let allowed = false;
  let rows = [];

  function showFiltered() {
    const text = filter.value.trim().toLowerCase();
    for (const { name, element } of rows) element.hidden = !name.toLowerCase().includes(text);
  }

  function makeRow(node, param) {
    const editable = allowed && !param.read_only && !param.type.endsWith('_array')
      && param.type !== 'byte_array' && param.type !== 'not set';
    const range = param.min !== undefined ? `${param.min} to ${param.max}` : '';
    const field = makeField(param.name, param.value, {
      type: { bool: 'boolean', integer: 'integer', double: 'number' }[param.type] ?? 'string',
      min: param.min, max: param.max, step: param.step,
      help: [param.description, range].filter(Boolean).join('. '),
      disabled: !editable,
    });
    field.input.addEventListener('change', async () => {
      const value = field.read();
      if (value === undefined) {
        showMessage(message, `${param.name}: ${field.input.validationMessage || 'enter a value'}`, 'error');
        return;
      }
      if (value === field.saved) return;
      field.input.disabled = true;
      try {
        await postJson('/api/params', { node, name: param.name, value });
        field.set(value);
        showMessage(message, `${param.name} is now ${value}.`);
      } catch (error) {
        field.set(field.saved);
        showMessage(message, error.message, 'error');
      }
      field.input.disabled = false;
    });
    return { name: param.name, element: field.element };
  }

  async function load() {
    const node = select.value;
    rows = [];
    list.replaceChildren();
    showMessage(message, node ? 'Reading settings' : 'No other nodes are running.');
    if (!node) return;
    try {
      const params = await getJson(`/api/params?${new URLSearchParams({ node })}`);
      if (node !== select.value) return;
      rows = params.map((param) => makeRow(node, param));
      list.replaceChildren(...rows.map((row) => row.element));
      showMessage(message, rows.length ? '' : 'This node has no settings.');
      showFiltered();
    } catch (error) {
      if (node === select.value) showMessage(message, error.message, 'error');
    }
  }

  select.addEventListener('change', load);
  filter.addEventListener('input', showFiltered);

  return {
    update(state) {
      const names = [...new Set(state.nodes)].sort();
      if (names.join('\n') === nodes && allowed === state.allow_control) return;
      const before = select.value;
      const reload = allowed !== state.allow_control;
      nodes = names.join('\n');
      allowed = state.allow_control;
      select.replaceChildren(...names.map((name) => new Option(name, name)));
      if (names.includes(before)) select.value = before;
      else if (names.includes('/stereo/disparity_node')) select.value = '/stereo/disparity_node';
      if (reload || select.value !== before) load();
    },
  };
}
