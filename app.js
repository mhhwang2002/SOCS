const $ = id => document.getElementById(id);
const replayURL = document.body.dataset.replay;
const viewport = $('viewport');
const viewer = $('viewer');
const status = $('status');
const palette = [0x207bbc, 0xbc4b28, 0x2c8570, 0x7545aa, 0xba7917, 0xc33d6a];
const svgNS = 'http://www.w3.org/2000/svg';
const frames = [];
const sweepHistory = new Map();
const sweepModes = { sweep: false, approved: false };
const sweepMeshes = new Map();
let request, scene, camera, renderer, robotMeshes = [], diagram;
let rackMeshes = new Map(), carriedRacks = new Set(), pickTargets = [];
let layout, THREE, view = 'top', zoom = 1, panX = 0, panY = 0, wire = true;
let time = 0, playing = false, previous = 0, finished = true;
let viewerScroll = 0;

const layoutReady = fetch(replayURL ? '/layout.json' : '/api/layout').then(response => {
  if (!response.ok) throw Error('Could not load the warehouse layout.');
  return response.json();
});
const viewerReady = Promise.all([
  layoutReady, import('https://cdn.jsdelivr.net/npm/three@0.179.1/build/three.module.js'),
]).then(([warehouse, graphics]) => {
  layout = warehouse;
  THREE = graphics;
  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.75));
  viewport.append(renderer.domElement);
  new ResizeObserver(draw).observe(viewport);
  resetScene([]);
  return true;
}).catch(() => {
  viewport.textContent = 'The 3D viewer could not load. You can still run the simulation and view statistics.';
  return false;
});

function resetScene(names) {
  const geometries = new Set(), materials = new Set();
  scene?.traverse(node => {
    if (node.geometry) geometries.add(node.geometry);
    if (node.material) materials.add(node.material);
  });
  geometries.forEach(item => item.dispose());
  materials.forEach(item => item.dispose());
  scene = new THREE.Scene();
  sweepMeshes.clear();
  scene.background = new THREE.Color(0xffffff);
  camera = new THREE.OrthographicCamera(-1, 1, 1, -1, .1, 250);
  const linePoints = layout.segments.flatMap(segment => segment.map(([x, y]) => new THREE.Vector3(x, 0, -y)));
  scene.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(linePoints),
    new THREE.LineBasicMaterial({ color: 0xc2cedb })));
  const rackGeometry = new THREE.BoxGeometry(1.5, 1.6, 1.5);
  const rackMaterial = new THREE.MeshBasicMaterial({ color: 0x647f9a, wireframe: wire });
  rackMeshes = new Map();
  carriedRacks = new Set();
  pickTargets = [];
  for (const [id, [x, y]] of layout.racks) {
    const rack = new THREE.Mesh(rackGeometry, rackMaterial);
    rack.position.set(x, .8, -y);
    rack.userData.home = rack.position.clone();
    rackMeshes.set(id, rack);
    scene.add(rack);
  }
  const stationGeometry = new THREE.BoxGeometry(1.7, .3, 1.7);
  const stationMaterial = new THREE.MeshBasicMaterial({ color: 0x356567 });
  for (const [x, y] of Object.values(layout.stations)) {
    const station = new THREE.Mesh(stationGeometry, stationMaterial);
    station.position.set(x, .15, -y);
    scene.add(station);
  }
  robotMeshes = names.map((name, index) => {
    const robot = new THREE.Group();
    const color = palette[index % palette.length];
    const body = new THREE.Mesh(new THREE.BoxGeometry(1.2, .38, .85),
      new THREE.MeshBasicMaterial({ color, wireframe: wire }));
    body.position.y = .22;
    body.userData.robot = name;
    const nose = new THREE.Mesh(new THREE.BoxGeometry(.2, .14, .3),
      new THREE.MeshBasicMaterial({ color }));
    nose.position.set(.55, .5, 0);
    robot.add(body, nose);
    robot.visible = false;
    scene.add(robot);
    pickTargets.push(body);
    return robot;
  });
  draw();
}

function draw() {
  if (!scene || !viewport.clientWidth) return;
  const width = viewport.clientWidth, height = viewport.clientHeight;
  const halfHeight = Math.max(18, 25 * height / width) / zoom;
  const halfWidth = halfHeight * width / height;
  camera.left = -halfWidth;
  camera.right = halfWidth;
  camera.top = halfHeight;
  camera.bottom = -halfHeight;
  const x = 21 + panX, y = 2 + panY;
  camera.up.set(0, view === 'top' ? 0 : 1, view === 'top' ? -1 : 0);
  camera.position.set(x + (view === 'iso' ? 30 : 0), 66, y + (view === 'iso' ? 45 : 0));
  camera.lookAt(x, 0, y);
  camera.updateProjectionMatrix();
  if (renderer.domElement.clientWidth !== width || renderer.domElement.clientHeight !== height ||
      renderer.domElement.width !== Math.floor(width * renderer.getPixelRatio())) {
    renderer.setSize(width, height, false);
  }
  renderer.render(scene, camera);
}

function control(action) {
  if (action === 'top' || action === 'iso') {
    view = action;
    for (const mode of ['top', 'iso']) document.querySelector(`[data-action=${mode}]`).setAttribute('aria-pressed', mode === view);
  }
  if (action === 'in') zoom = Math.min(6, zoom * 1.2);
  if (action === 'out') zoom = Math.max(.35, zoom / 1.2);
  if (action === 'up') panY -= 2 / zoom;
  if (action === 'down') panY += 2 / zoom;
  if (action === 'left') panX -= 2 / zoom;
  if (action === 'right') panX += 2 / zoom;
  if (action === 'pause' && !$('playback').hidden) setPlaying(!playing);
  if (Object.hasOwn(sweepModes, action) && !$('sweep-controls').hidden) {
    sweepModes[action] = !sweepModes[action];
    document.querySelector(`[data-action=${action}]`).setAttribute('aria-pressed', sweepModes[action]);
    updateSweeps();
  }
  if (action === 'info') {
    status.hidden = !status.hidden;
    document.querySelector('[data-action=info]').setAttribute('aria-pressed', !status.hidden);
  }
  if (action === 'wire') {
    wire = !wire;
    document.querySelector('[data-action=wire]').setAttribute('aria-pressed', wire);
    rackMeshes.forEach(rack => { rack.material.wireframe = wire; });
    robotMeshes.forEach(robot => { robot.children[0].material.wireframe = wire; });
  }
  draw();
}

function setExpanded(expanded) {
  if (expanded) viewerScroll = window.scrollY;
  viewer.classList.toggle('is-expanded', expanded);
  document.body.classList.toggle('viewer-expanded', expanded);
  for (const section of document.querySelectorAll('body > header, #workspace > h1, .workspace > :not(#viewer)')) {
    section.inert = expanded;
  }
  const button = $('full-screen');
  button.textContent = expanded ? 'Exit full screen' : 'Full screen';
  button.focus({ preventScroll: true });
  if (!expanded) window.scrollTo(0, viewerScroll);
  draw();
}

function svg(tag, attributes, label) {
  const element = document.createElementNS(svgNS, tag);
  for (const [key, value] of Object.entries(attributes)) element.setAttribute(key, value);
  if (label) element.textContent = label;
  return element;
}

function makeDiagram(event) {
  const graph = $('graph');
  graph.replaceChildren();
  const marker = svg('marker', { id: 'arrow', viewBox: '0 0 10 10', refX: 9, refY: 5,
    markerWidth: 6, markerHeight: 6, orient: 'auto-start-reverse' });
  marker.append(svg('path', { d: 'M0 0L10 5L0 10z', fill: '#839bb5' }));
  graph.append(marker);
  const points = new Map(event.phases.map((phase, i) => {
    const angle = i * 2 * Math.PI / event.phases.length - Math.PI / 2;
    return [phase, [280 + 205 * Math.cos(angle), 165 + 115 * Math.sin(angle)]];
  }));
  const edges = event.edges.map(([from, to, kind, port], index) => {
    const [x, y] = points.get(from), [u, v] = points.get(to);
    const parallel = event.edges.slice(0, index).filter(edge => edge[0] === from && edge[1] === to).length;
    const angle = Math.atan2(v - y, u - x);
    const dx = Math.cos(angle), dy = Math.sin(angle);
    const bend = 20 + parallel * 16;
    const path = from === to
      ? `M${x - 26},${y + 11} C${x - 58 - bend},${y + 39} ${x + 58 + bend},${y + 39} ${x + 26},${y + 11}`
      : `M${x + dx * 45},${y + dy * 19} Q${(x + u) / 2 - dy * bend},${(y + v) / 2 + dx * bend} ${u - dx * 45},${v - dy * 19}`;
    const line = svg('path', { d: path, class: 'edge', 'marker-end': 'url(#arrow)' });
    line.append(svg('title', {}, `${from} → ${to} (${port || kind})`));
    graph.append(line);
    return line;
  });
  const nodes = new Map();
  for (const [phase, [x, y]] of points) {
    const circle = svg('ellipse', { cx: x, cy: y, rx: 46, ry: 19 });
    graph.append(circle, svg('text', { x, y: y + 5 }, phase));
    nodes.set(phase, circle);
  }
  $('phase-robot').replaceChildren(...event.robots.map(name => new Option(name, name)));
  diagram = { nodes, edges, event, history: new Map(event.robots.map(name => [name, []])) };
  $('phase').hidden = false;
}

function indexAt(entries, at) {
  let start = 0, end = entries.length;
  while (start < end) {
    const mid = (start + end) >>> 1;
    if (entries[mid][0] <= at) start = mid + 1;
    else end = mid;
  }
  return start - 1;
}

function updateDiagram() {
  if (!diagram) return;
  const history = diagram.history.get($('phase-robot').value);
  const transition = history[indexAt(history, time)];
  const edge = transition && diagram.event.edges[transition[2]];
  const phase = edge?.[1] || diagram.event.initial;
  diagram.nodes.forEach((node, name) => node.classList.toggle('current', name === phase));
  diagram.edges.forEach((line, index) => line.classList.toggle('fired', index === transition?.[2] && time - transition[0] < 1));
  $('transition').textContent = edge ? `${transition[0].toFixed(2)} s · ${edge[0]} → ${edge[1]} · ${edge[3] || 'Internal transition'}` : phase;
}

function updateSweeps() {
  if (!scene) return;
  let robotIndex = 0;
  for (const [name, history] of sweepHistory) {
    const color = palette[robotIndex++ % palette.length];
    const state = history[indexAt(history, time)];
    for (const [mode, enabled] of Object.entries(sweepModes)) {
      const key = `${name}:${mode}`;
      const previous = sweepMeshes.get(key);
      if (previous?.state === state && enabled) continue;
      if (previous) {
        scene.remove(previous.mesh);
        previous.mesh.geometry.dispose();
        previous.mesh.material.dispose();
        sweepMeshes.delete(key);
      }
      const approved = mode === 'approved';
      const boxes = state?.[approved ? 3 : 2];
      if (!enabled || !boxes?.length) continue;
      const vertices = [];
      for (const [x0, y0, x1, y1] of boxes) {
        const h = approved ? .035 : .025;
        const a = [x0, h, -y0], b = [x1, h, -y0], c = [x1, h, -y1], d = [x0, h, -y1];
        if (approved) vertices.push(...a, ...b, ...c, ...a, ...c, ...d);
        else vertices.push(...a, ...b, ...b, ...c, ...c, ...d, ...d, ...a);
      }
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.Float32BufferAttribute(vertices, 3));
      const material = { color, transparent: true, opacity: approved ? .23 : .55, depthWrite: false };
      const mesh = approved
        ? new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({ ...material, side: THREE.DoubleSide }))
        : new THREE.LineSegments(geometry, new THREE.LineBasicMaterial(material));
      mesh.renderOrder = approved ? 1 : 2;
      scene.add(mesh);
      sweepMeshes.set(key, { state, mesh });
    }
  }
}

function display() {
  const index = indexAt(frames, time);
  if (index >= 0) {
    const [start, , energy] = frames[index];
    const [end, , nextEnergy] = frames[index + 1] || frames[index];
    const fraction = end > start ? (time - start) / (end - start) : 0;
    showEnergy(energy + (nextEnergy - energy) * fraction);
  }
  if (index >= 0 && scene) {
    const [start, poses] = frames[index];
    const [end, next] = frames[index + 1] || frames[index];
    const factor = end > start ? (time - start) / (end - start) : 0;
    const previousRacks = carriedRacks;
    carriedRacks = new Set();
    poses.forEach(([x, y, angle, rackId, lift], i) => {
      const robot = robotMeshes[i];
      if (!robot) return;
      const [nx, ny, nextAngle, nextRackId, nextLift] = next[i];
      robot.visible = true;
      robot.position.set(x + (nx - x) * factor, 0, -(y + (ny - y) * factor));
      const heading = nextAngle - angle;
      robot.rotation.y = angle + Math.atan2(Math.sin(heading), Math.cos(heading)) * factor;
      const rack = rackMeshes.get(rackId);
      if (rack) {
        const endLift = rackId === nextRackId ? nextLift : 0;
        rack.position.copy(robot.position).y = .8 + .39 * (lift + (endLift - lift) * factor);
        rack.rotation.y = robot.rotation.y;
        carriedRacks.add(rack);
      }
    });
    previousRacks.forEach(rack => {
      if (!carriedRacks.has(rack)) {
        rack.position.copy(rack.userData.home);
        rack.rotation.y = 0;
      }
    });
    updateSweeps();
    draw();
  }
  $('clock').value = `${time.toFixed(1)} s`;
  $('seek').value = time;
  updateDiagram();
}

function showEnergy(wattHours) {
  $('energy').value = `${wattHours.toFixed(2)} Wh`;
}

function setPlaying(value) {
  playing = value;
  previous = 0;
  $('play').textContent = value ? 'Pause' : 'Play';
}

function tick(now) {
  if (playing && frames.length) {
    const latest = frames.at(-1)[0];
    if (previous && time < latest) {
      time = Math.min(latest, time + (now - previous) / 1000 * Number($('speed').value));
      display();
    }
    if (finished && time >= latest) setPlaying(false);
    else previous = now;
  }
  requestAnimationFrame(tick);
}
requestAnimationFrame(tick);

function metrics(target, entries) {
  target.replaceChildren();
  for (const [label, value] of entries) {
    const entry = document.createElement('div');
    const term = document.createElement('dt'), detail = document.createElement('dd');
    term.textContent = label;
    detail.textContent = value;
    entry.append(term, detail);
    target.append(entry);
  }
}

async function run(event) {
  event.preventDefault();
  if (request) return;
  const animation = replayURL || $('animation').checked;
  request = new AbortController();
  const startButton = $(replayURL ? 'load-replay' : 'run');
  startButton.disabled = true;
  $('cancel').hidden = false;
  $('results').hidden = $('phase').hidden = true;
  $('playback').hidden = true;
  $('play').hidden = true;
  $('sweep-controls').hidden = true;
  frames.length = 0;
  sweepHistory.clear();
  diagram = undefined;
  time = 0;
  showEnergy(0);
  finished = false;
  setPlaying(false);
  display();
  status.textContent = replayURL ? 'Loading the recording…' : 'Requesting a simulation run…';
  if (scene) resetScene([]);
  try {
    const response = replayURL ? await fetch(replayURL, { signal: request.signal })
      : await fetch('/api/run', { method: 'POST', signal: request.signal,
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ robots: Number($('robots').value), orders: Number($('orders').value), animation }) });
    if (!response.ok) throw Error(replayURL ? 'The recording could not be loaded.' : (await response.json()).message);
    const body = replayURL ? response.body.pipeThrough(new DecompressionStream('gzip')) : response.body;
    const reader = body.pipeThrough(new TextDecoderStream()).getReader();
    let remainder = '', gotResult = false;
    while (true) {
      const { value, done } = await reader.read();
      if (done) break;
      const lines = (remainder + value).split('\n');
      remainder = lines.pop();
      for (const line of lines) {
        const item = JSON.parse(line);
        if (item.kind === 'error') throw Error(item.message);
        if (item.kind === 'scene') {
          if (await viewerReady) resetScene(item.robots);
          makeDiagram(item);
          for (const name of item.robots) sweepHistory.set(name, []);
          $('sweep-controls').hidden = false;
          $('playback').hidden = false;
          $('play').hidden = false;
          setPlaying(true);
        }
        if (item.kind === 'trace') {
          const empty = !frames.length;
          frames.push(...item.frames);
          for (const entry of item.transitions) diagram.history.get(entry[1]).push(entry);
          for (const entry of item.sweeps) sweepHistory.get(entry[1]).push(entry);
          if (frames.length) $('seek').max = frames.at(-1)[0];
          if (empty || !playing) display();
        }
        if (item.kind === 'progress') {
          status.textContent = `Running · Simulation time ${item.time.toFixed(1)} s · Racks returned ${item.completed}`;
          if (!animation) {
            $('clock').value = `${item.time.toFixed(1)} s`;
            showEnergy(item.energy_wh);
          }
        }
        if (item.kind === 'result') {
          gotResult = true;
          status.textContent = replayURL ? 'Recording loaded' : 'Simulation complete';
          if (!animation) {
            $('clock').value = `${item.time.toFixed(1)} s`;
            showEnergy(item.energy_wh);
          }
          const statistics = [['Total simulation time', `${item.time.toFixed(2)} s`], ['Orders shipped', `${item.shipped}`],
            ['Racks returned', `${item.returned}`], ['Estimated fleet energy', `${item.energy_wh.toFixed(2)} Wh`]];
          if (!replayURL) statistics.push(['Server processing time', `${item.wall.toFixed(2)} s`]);
          metrics($('metrics'), statistics);
          metrics($('counts'), Object.entries(item.counts));
          $('results').hidden = false;
        }
      }
    }
    if (!gotResult) throw Error(replayURL ? 'The recording ended before results arrived.' : 'The server connection closed before results arrived.');
  } catch (error) {
    status.textContent = error.name === 'AbortError' ? (replayURL ? 'Loading canceled.' : 'Run connection canceled.') : error.message;
    request.abort();
  } finally {
    finished = true;
    request = undefined;
    startButton.disabled = false;
    $('cancel').hidden = true;
  }
}

$('choose').onclick = () => {
  $('catalog').hidden = true;
  $('workspace').hidden = false;
  if (replayURL) {
    $('load-replay').focus();
    if (!frames.length) $('load-replay').click();
  } else {
    const settings = $('run-settings');
    (settings.open ? $('robots') : settings.querySelector('summary')).focus();
  }
  draw();
};
$('home').onclick = event => { event.preventDefault(); $('workspace').hidden = true; $('catalog').hidden = false; $('choose').focus(); };
$('settings').onsubmit = run;
$('load-replay').onclick = run;
if (replayURL) {
  $('catalog-title').textContent = 'RMFS research demo';
  $('open-model').textContent = 'Open recording';
  $('run-settings').hidden = true;
  $('replay-settings').hidden = false;
  $('cancel').textContent = 'Cancel loading';
  $('status').textContent = 'Load the recorded simulation to watch the run.';
  $('speed').append(new Option('32', '32'), new Option('64', '64'));
  $('speed').value = '16';
  fetch('/scenario.json').then(response => response.json()).then(({ robots, orders, seed }) => {
    $('scenario').textContent = `${robots} robots · ${orders} orders · Seed ${seed}`;
    $('model-description').textContent = `${robots} robots · ${orders} orders · Simulation recording`;
  }).catch(() => {});
}
$('cancel').onclick = () => {
  setPlaying(false);
  request?.abort();
};
$('full-screen').onclick = () => setExpanded(!viewer.classList.contains('is-expanded'));
$('play').onclick = () => {
  if (!playing && finished && time >= (frames.at(-1)?.[0] ?? 0)) { time = 0; display(); }
  setPlaying(!playing);
};
$('seek').oninput = event => { time = Number(event.target.value); setPlaying(false); display(); };
$('phase-robot').onchange = updateDiagram;
document.querySelectorAll('[data-action]').forEach(button => { button.onclick = () => control(button.dataset.action); });
const shortcuts = { t: 'top', i: 'iso', '+': 'in', '=': 'in', '-': 'out', arrowup: 'up', arrowdown: 'down',
  arrowleft: 'left', arrowright: 'right', h: 'info', v: 'wire', p: 'pause', s: 'sweep', g: 'approved' };
document.addEventListener('keydown', event => {
  if (event.key === 'Escape' && viewer.classList.contains('is-expanded')) {
    event.preventDefault();
    setExpanded(false);
    return;
  }
  if ($('workspace').hidden || event.ctrlKey || event.metaKey || event.altKey || event.target.closest('input, select, textarea, button, [contenteditable]')) return;
  const action = shortcuts[event.key.toLowerCase()];
  if (action) { event.preventDefault(); control(action); }
});

const pointers = new Map();
let moved = false;
viewport.addEventListener('pointerdown', event => {
  if (!scene) return;
  if (!pointers.size) moved = false;
  pointers.set(event.pointerId, [event.clientX, event.clientY]);
  event.target.setPointerCapture(event.pointerId);
});
viewport.addEventListener('pointermove', event => {
  const point = pointers.get(event.pointerId);
  if (!point) return;
  const next = [event.clientX, event.clientY];
  moved ||= Math.hypot(next[0] - point[0], next[1] - point[1]) > 2 || pointers.size > 1;
  if (pointers.size === 2) {
    const other = [...pointers.entries()].find(([id]) => id !== event.pointerId)[1];
    const before = Math.hypot(point[0] - other[0], point[1] - other[1]);
    const after = Math.hypot(next[0] - other[0], next[1] - other[1]);
    if (before > 0) zoom = Math.min(6, Math.max(.35, zoom * after / before));
  } else if (moved) {
    const scale = (camera.top - camera.bottom) / viewport.clientHeight;
    panX -= (next[0] - point[0]) * scale;
    panY -= (next[1] - point[1]) * scale;
  }
  pointers.set(event.pointerId, next);
  draw();
});
viewport.addEventListener('pointerup', event => {
  if (!pointers.delete(event.pointerId) || moved || !diagram) return;
  const { left, top, width, height } = viewport.getBoundingClientRect();
  const ray = new THREE.Raycaster();
  ray.setFromCamera(new THREE.Vector2((event.clientX - left) / width * 2 - 1, 1 - (event.clientY - top) / height * 2), camera);
  const hit = ray.intersectObjects(pickTargets.filter(item => item.parent.visible))[0];
  if (hit) {
    $('phase-robot').value = hit.object.userData.robot;
    $('phase').open = true;
    updateDiagram();
  }
});
viewport.addEventListener('pointercancel', event => pointers.delete(event.pointerId));
viewport.addEventListener('wheel', event => { if (scene) { event.preventDefault(); control(event.deltaY < 0 ? 'in' : 'out'); } }, { passive: false });
