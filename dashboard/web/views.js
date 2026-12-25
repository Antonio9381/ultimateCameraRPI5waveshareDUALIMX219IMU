import { byId, sleep, sortTopics } from './util.js';

const MAX_VIEWS = 4;
const STORE = 'drone-camera-views';

let depthRange = { near: 0.4, far: 5 };

function loadChoices() {
  try {
    const saved = JSON.parse(localStorage.getItem(STORE));
    if (Array.isArray(saved)) return saved.filter((topic) => typeof topic === 'string').slice(0, MAX_VIEWS);
  } catch { /* fall through to the usual pair */ }
  return ['/stereo/left/image_raw', '/stereo/disparity'];
}

// "/stereo/left/image_raw" is shown as "Left camera".
const TITLES = {
  '/stereo/left/image_raw': 'Left camera',
  '/stereo/right/image_raw': 'Right camera',
  '/stereo/disparity': 'Depth',
  '/stereo/left/image_rect': 'Left, straightened',
  '/stereo/right/image_rect': 'Right, straightened',
  '/stereo/left/image_rect_color': 'Left, straightened, colour',
  '/stereo/right/image_rect_color': 'Right, straightened, colour',
};
const title = (topic) => TITLES[topic] ?? topic;

class View {
  constructor(topic) {
    this.topic = topic;
    this.open = true;
    this.after = 0;
    this.probe = { x: 0.5, y: 0.5 };
    this.element = byId('view-template').content.firstElementChild.cloneNode(true);
    this.select = this.element.querySelector('select');
    this.picture = this.element.querySelector('.picture');
    this.image = this.element.querySelector('img');
    this.mark = this.element.querySelector('.mark');
    this.message = this.element.querySelector('.picture-message');
    this.fps = this.element.querySelector('.fps');
    this.key = this.element.querySelector('.depth-key');
    this.distance = this.element.querySelector('.distance');
    this.picture.addEventListener('click', (event) => this.movePointer(event));
    this.showOptions([]);
    this.run();
  }

  // Lists every picture on the drone, and keeps the chosen one even while it is missing.
  showOptions(topics) {
    const all = sortTopics(new Set([...topics, this.topic]), TITLES);
    const wanted = all.join('\n');
    if (wanted === this.options) return;
    this.options = wanted;
    this.select.replaceChildren(...all.map((topic) => new Option(title(topic), topic)));
    this.select.value = this.topic;
  }

  setTopic(topic) {
    this.topic = topic;
    this.after = 0;
    this.image.hidden = true;
    this.mark.hidden = true;
    this.key.hidden = true;
    this.fps.textContent = '';
    delete this.picture.dataset.depth;
    this.showMessage('Waiting for a picture');
  }

  showMessage(text) {
    this.message.textContent = text;
    this.message.hidden = !text;
    this.picture.toggleAttribute('data-old', Boolean(text) && !this.image.hidden);
  }

  // The picture is centred in its box, so work out the part it really covers.
  pictureArea() {
    const { clientWidth: width, clientHeight: height } = this.picture;
    const scale = Math.min(width / this.image.naturalWidth, height / this.image.naturalHeight);
    const w = this.image.naturalWidth * scale;
    const h = this.image.naturalHeight * scale;
    return { x: (width - w) / 2, y: (height - h) / 2, w, h };
  }

  movePointer(event) {
    if (this.picture.dataset.depth === undefined) return;
    const box = this.picture.getBoundingClientRect();
    const area = this.pictureArea();
    const x = (event.clientX - box.left - area.x) / area.w;
    const y = (event.clientY - box.top - area.y) / area.h;
    if (x < 0 || x > 1 || y < 0 || y > 1) return;
    this.probe = { x, y };
    this.placeMark();
  }

  placeMark() {
    const area = this.pictureArea();
    this.mark.style.left = `${area.x + this.probe.x * area.w}px`;
    this.mark.style.top = `${area.y + this.probe.y * area.h}px`;
  }

  showDepth(distance) {
    if (this.key.hidden) {
      this.key.hidden = false;
      this.mark.hidden = false;
      this.picture.dataset.depth = '';
      const { near, far } = depthRange;
      const place = (metres) => Math.log(metres / near) / Math.log(far / near);
      const between = [0.5, 1, 2, 5, 10].filter((m) => place(m) > 0.15 && place(m) < 0.85);
      this.element.querySelector('.ticks').replaceChildren(...[near, ...between, far].map((metres) => {
        const tick = document.createElement('span');
        tick.textContent = `${metres} m`;
        tick.style.left = `${place(metres) * 100}%`;
        return tick;
      }));
    }
    this.placeMark();
    this.distance.textContent = distance === null ? 'Unknown at circle' : `${Number(distance).toFixed(2)} m at circle`;
  }

  // Asks for the next picture only after showing the last one. On a slow link pictures are
  // skipped instead of queueing up, so what is on screen stays recent.
  async run() {
    while (this.open) {
      if (document.hidden) {
        await sleep(300);
        continue;
      }
      const topic = this.topic;
      const query = new URLSearchParams({ topic, after: this.after, px: this.probe.x, py: this.probe.y });
      try {
        const reply = await fetch(`/api/frame?${query}`, { signal: AbortSignal.timeout(5000) });
        if (topic !== this.topic) continue;
        if (reply.status === 204) {
          this.fps.textContent = '';
          this.showMessage(this.image.hidden ? 'Waiting for a picture' : 'Pictures have stopped');
          continue;
        }
        if (!reply.ok) {
          const { error } = await reply.json();
          this.after = Number(reply.headers.get('X-Seq')) || this.after;
          this.fps.textContent = '';
          this.showMessage(error);
          await sleep(1000);
          continue;
        }
        const address = URL.createObjectURL(await reply.blob());
        const old = this.image.src;
        this.image.src = address;
        await this.image.decode();
        if (old) URL.revokeObjectURL(old);
        if (topic !== this.topic) continue;
        this.after = Number(reply.headers.get('X-Seq'));
        this.image.hidden = false;
        this.image.alt = title(topic);
        const fps = Number(reply.headers.get('X-Fps'));
        this.fps.textContent = fps ? `${fps.toFixed(1)} fps` : '';
        this.showMessage('');
        if (reply.headers.get('X-Depth') === '1') this.showDepth(reply.headers.get('X-Distance'));
      } catch (error) {
        console.warn(`${topic}:`, error.message);
        this.fps.textContent = '';
        this.showMessage('No connection to the drone');
        await sleep(1000);
      }
    }
  }
}

export function startViews() {
  const list = byId('views');
  const add = byId('add-view');
  let topics = [];
  let views = [];

  function changed() {
    add.disabled = views.length >= MAX_VIEWS;
    byId('no-views').hidden = views.length > 0;
    try {
      localStorage.setItem(STORE, JSON.stringify(views.map((view) => view.topic)));
    } catch { /* private browsing: the choice just isn't remembered */ }
  }

  function open(topic) {
    const view = new View(topic);
    view.showOptions(topics);
    view.select.addEventListener('change', () => {
      view.setTopic(view.select.value);
      changed();
    });
    view.element.querySelector('.remove').addEventListener('click', () => {
      view.open = false;
      view.element.remove();
      views = views.filter((other) => other !== view);
      changed();
    });
    views.push(view);
    list.append(view.element);
  }

  loadChoices().forEach(open);
  changed();
  add.addEventListener('click', () => {
    const shown = views.map((view) => view.topic);
    open(topics.find((topic) => !shown.includes(topic)) ?? '/stereo/right/image_raw');
    changed();
  });
  window.addEventListener('resize', () => {
    for (const view of views) if (!view.mark.hidden) view.placeMark();
  });

  return {
    update(state) {
      depthRange = { near: state.depth_near, far: state.depth_far };
      topics = state.topics.map((topic) => topic.name);
      for (const view of views) view.showOptions(topics);
    },
  };
}
