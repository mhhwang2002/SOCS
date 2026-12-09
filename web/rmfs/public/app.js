const $ = id => document.getElementById(id);
const replayURL = document.body.dataset.replay;
const viewport = $('viewport');
const viewer = $('viewer');
const status = $('status');
const palette = [0x207bbc, 0xbc4b28, 0x2c8570, 0x7545aa, 0xba7917, 0xc33d6a];
const svgNS = 'http://www.w3.org/2000/svg';
const frames = [];
let bufferSeconds = $('playback-buffer').valueAsNumber;
const sweepHistory = new Map();
const sweepModes = { sweep: true, approved: true };
const sweepMeshes = new Map();
let request, scene, camera, renderer, robotMeshes = [], diagram;
let activeAnimation = null;
let playbackActive = false;
let orthographicCamera, perspectiveCamera, viewHeight;
let rackMeshes = new Map(), carriedRacks = new Set(), pickTargets = [];
let stationMaterial;
let layout, THREE, view = 'top', zoom = 1, panX = 0, panY = 0, wire = true;
const defaultAzimuth = Math.atan2(30, 45), defaultElevation = Math.atan2(66, Math.hypot(30, 45));
const orbitRadius = Math.hypot(30, 66, 45);
let azimuth = defaultAzimuth, elevation = defaultElevation;
let viewBounds;
let time = 0, playing = false, previous = 0, finished = true;
let waitingForFrames = false;
let viewerScroll = 0;

async function fetchLayout(settings, signal) {
  const query = settings ? `?${new URLSearchParams(settings)}` : '';
  const response = await fetch(replayURL ? './layout.json' : `/api/layout${query}`, { signal });
  if (!response.ok) throw Error('Could not load the warehouse layout.');
  return response.json();
}
const viewerReady = Promise.all([
  fetchLayout(), import('https://cdn.jsdelivr.net/npm/three@0.179.1/build/three.module.js'),
]).then(([warehouse, graphics]) => {
  layout = warehouse;
  if (!replayURL) $('robots').max = layout.homes.length;
  THREE = graphics;
  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.75));
  viewport.append(renderer.domElement);
  new ResizeObserver(draw).observe(viewport);
  resetScene([]);
  return true;
}).catch(() => {
  $('viewer-error').hidden = false;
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
  orthographicCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, .1, 250);
  perspectiveCamera = new THREE.PerspectiveCamera(45, 1, .1, 250);
  const linePoints = layout.segments.flatMap(segment => segment.map(([x, y]) => new THREE.Vector3(x, 0, -y)));
  const bounds = new THREE.Box3().setFromPoints(linePoints);
  viewBounds = { center: bounds.getCenter(new THREE.Vector3()), size: bounds.getSize(new THREE.Vector3()) };
  scene.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(linePoints),
    new THREE.LineBasicMaterial({ color: 0xc2cedb })));
  const rackGeometry = new THREE.BoxGeometry(1.5, 3.24, 1.5).translate(0, .82, 0);
  const rackEdges = new THREE.EdgesGeometry(rackGeometry);
  const rackMaterial = new THREE.MeshBasicMaterial({ color: 0x647f9a });
  const rackEdgeMaterial = new THREE.LineBasicMaterial({ color: 0x647f9a });
  rackMeshes = new Map();
  carriedRacks = new Set();
  pickTargets = [];
  if ($('workdesk-info')) $('workdesk-info').hidden = true;
  for (const [id, [x, y]] of layout.racks) {
    const rack = new THREE.Group();
    const solid = new THREE.Mesh(rackGeometry, rackMaterial);
    const edges = new THREE.LineSegments(rackEdges, rackEdgeMaterial);
    solid.visible = !wire;
    edges.visible = wire;
    rack.add(solid, edges);
    rack.position.set(x, .8, -y);
    rack.userData.home = rack.position.clone();
    rackMeshes.set(id, rack);
    scene.add(rack);
  }
  const stationGeometry = new THREE.BoxGeometry(1.7, .3, 1.7);
  stationMaterial = new THREE.MeshBasicMaterial({ color: 0x356567, wireframe: wire });
  for (const [id, [x, y]] of Object.entries(layout.stations)) {
    const station = new THREE.Mesh(stationGeometry, stationMaterial);
    station.position.set(x, .15, -y);
    station.userData.workdesk = id;
    pickTargets.push(station);
    scene.add(station);
  }
  if (layout.homes?.length) {
    const parking = new THREE.InstancedMesh(new THREE.PlaneGeometry(1.35, 1.35),
      new THREE.MeshBasicMaterial({ color: 0xc7d9ee, side: THREE.DoubleSide }), layout.homes.length);
    const transform = new THREE.Matrix4().makeRotationX(-Math.PI / 2);
    layout.homes.forEach(([x, y], index) => parking.setMatrixAt(index, transform.setPosition(x, .012, -y)));
    scene.add(parking);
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
  const halfHeight = Math.max(viewBounds.size.z * .56, viewBounds.size.x * .56 * height / width) / zoom;
  const halfWidth = halfHeight * width / height;
  viewHeight = 2 * halfHeight;
  camera = view === 'perspective' ? perspectiveCamera : orthographicCamera;
  if (camera === perspectiveCamera) {
    camera.aspect = width / height;
    camera.fov = 2 * Math.atan(halfHeight / orbitRadius) * 180 / Math.PI;
  } else {
    camera.left = -halfWidth;
    camera.right = halfWidth;
    camera.top = halfHeight;
    camera.bottom = -halfHeight;
  }
  const x = viewBounds.center.x + panX, y = viewBounds.center.z + panY;
  camera.up.set(0, view === 'top' ? 0 : 1, view === 'top' ? -1 : 0);
  if (view !== 'top') {
    const horizontal = orbitRadius * Math.cos(elevation);
    camera.position.set(x + horizontal * Math.sin(azimuth), orbitRadius * Math.sin(elevation),
      y + horizontal * Math.cos(azimuth));
  } else {
    camera.position.set(x, 66, y);
  }
  camera.lookAt(x, 0, y);
  camera.updateProjectionMatrix();
  if (renderer.domElement.clientWidth !== width || renderer.domElement.clientHeight !== height ||
      renderer.domElement.width !== Math.floor(width * renderer.getPixelRatio())) {
    renderer.setSize(width, height, false);
  }
  renderer.render(scene, camera);
}

function control(action) {
  if (action === 'top' || action === 'iso' || action === 'perspective') {
    view = action;
    $('view-mode').value = view;
    $('reset-angle').hidden = view === 'top';
  }
  if (action === 'reset-angle') {
    azimuth = defaultAzimuth;
    elevation = defaultElevation;
  }
  if (action === 'in') zoom = Math.min(6, zoom * 1.2);
  if (action === 'out') zoom = Math.max(.35, zoom / 1.2);
  if (action === 'up') pan(0, -2 / zoom);
  if (action === 'down') pan(0, 2 / zoom);
  if (action === 'left') pan(-2 / zoom, 0);
  if (action === 'right') pan(2 / zoom, 0);
  if (action === 'pause' && !$('play').hidden) setPlaying(!playing);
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
    rackMeshes.forEach(rack => {
      const [solid, edges] = rack.children;
      solid.visible = !wire;
      edges.visible = wire;
    });
    if (stationMaterial) stationMaterial.wireframe = wire;
    robotMeshes.forEach(robot => { robot.children[0].material.wireframe = wire; });
  }
  draw();
}

function pan(dx, dy) {
  const angle = view === 'top' ? 0 : azimuth;
  const vertical = view === 'top' ? dy : dy / Math.sin(elevation);
  panX += dx * Math.cos(angle) + vertical * Math.sin(angle);
  panY += vertical * Math.cos(angle) - dx * Math.sin(angle);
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
  const seek = $('seek');
  if (!seek.disabled && Number(seek.value) !== time) seek.value = time;
  updateDiagram();
}

function showEnergy(wattHours) {
  $('energy').value = `${wattHours.toFixed(2)} Wh`;
}

function setPlaying(value) {
  playing = value;
  if (value) playbackActive = true;
  previous = 0;
  setBuffering(value && !finished);
  $('play').textContent = value ? 'Pause' : 'Play';
  syncRunControls();
}

function endPlayback() {
  playbackActive = false;
  setPlaying(false);
}

function syncRunControls() {
  const locked = Boolean(request) || playbackActive;
  for (const field of ['run', 'robots', 'orders', 'rmfs-specs']) $(field).disabled = locked;
  for (const field of ['layout-fields', 'arrival-fields', 'dispatch-fields']) {
    if ($(field)) $(field).disabled = locked;
  }
  $('load-replay').disabled = Boolean(request);
  $('cancel').hidden = !locked;
  $('cancel').textContent = request ? (replayURL ? 'Cancel loading' : 'Cancel run') : 'Stop playback';
}

function setBuffering(value) {
  waitingForFrames = value;
  $('buffering').hidden = !value;
}

function tick(now) {
  requestAnimationFrame(tick);
  if (!playing || !frames.length) return;
  const latest = frames.at(-1)[0];
  const speed = Number($('speed').value);
  if (waitingForFrames) {
    if (!finished && (latest <= time || latest - time < bufferSeconds * speed)) return;
    setBuffering(false);
    previous = 0;
  }
  if (previous && time < latest) {
    time = Math.min(latest, time + (now - previous) / 1000 * speed);
    display();
  }
  previous = now;
  if (time >= latest) {
    if (finished) endPlayback();
    else setBuffering(true);
  }
}
requestAnimationFrame(tick);
document.addEventListener('visibilitychange', () => { previous = 0; });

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

function clearPlayback() {
  $('results').hidden = $('phase').hidden = true;
  $('play').hidden = true;
  $('seek').disabled = true;
  $('seek').max = $('seek').value = 0;
  $('seek-wait').hidden = true;
  $('sweep-controls').hidden = true;
  frames.length = 0;
  sweepHistory.clear();
  diagram = undefined;
  time = 0;
  showEnergy(0);
  finished = true;
  endPlayback();
  display();
}

let layoutPreview;
async function run(event) {
  event.preventDefault();
  if (request) return;
  layoutPreview?.abort();
  const animation = Boolean(replayURL) || animationSetting.checked;
  request = new AbortController();
  activeAnimation = animation;
  syncBufferSetting();
  clearPlayback();
  finished = false;
  status.textContent = replayURL ? 'Loading the recording…' : 'Requesting a simulation run…';
  if (scene) resetScene([]);
  try {
    const specs = Object.fromEntries([...$('rmfs-specs').querySelectorAll('input')]
      .map(field => [field.name, field.valueAsNumber]));
    const settings = { robots: Number($('robots').value), orders: Number($('orders').value), animation, specs };
    if (!replayURL && $('layout-fields')) {
      settings.layout = selectedLayout();
      if (await viewerReady) {
        layout = await fetchLayout(settings.layout, request.signal);
        resetScene([]);
      }
    }
    if (!replayURL && $('arrival-fields')) {
      settings.arrivals = { initial_orders: $('initial-orders').valueAsNumber };
      if (settings.arrivals.initial_orders < settings.orders) {
        settings.arrivals.arrival_pattern = $('arrival-pattern').value;
        settings.arrivals.arrival_interval = $('arrival-interval').valueAsNumber;
        if (settings.arrivals.arrival_pattern === 'random') {
          settings.arrivals.arrival_seed = $('arrival-seed-value').valueAsNumber;
        }
      }
      settings.dispatch = {
        candidate_racks: Number($('candidate-racks').value),
        rack_matching: $('robot-rack-matching').value,
        station_matching: $('order-workstation-matching').value,
        criterion: $('selection-criterion').value,
      };
    }
    const response = replayURL ? await fetch(replayURL, { signal: request.signal })
      : await fetch('/api/run', { method: 'POST', signal: request.signal,
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(settings) });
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
          $('seek-wait').hidden = false;
          $('play').hidden = false;
          setPlaying(true);
        }
        if (item.kind === 'trace') {
          const empty = !frames.length;
          frames.push(...item.frames);
          for (const entry of item.transitions) diagram.history.get(entry[1]).push(entry);
          for (const entry of item.sweeps) sweepHistory.get(entry[1]).push(entry);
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
          if (settings.layout) {
            statistics.push(['Workdesks per side', `${settings.layout.workdesks}`],
              ['Buffer lines per side', `${settings.layout.buffer_lines}`]);
          }
          if (settings.dispatch) {
            const label = id => $(id).selectedOptions[0].textContent;
            statistics.push(
              ['Initial / total orders', `${settings.arrivals.initial_orders} / ${settings.orders}`],
              ['Candidate racks per order', `${settings.dispatch.candidate_racks}`],
              ['Robot–rack matching', label('robot-rack-matching')],
              ['Order–workstation matching', label('order-workstation-matching')],
              ['Selection criterion', label('selection-criterion')],
            );
            if (settings.arrivals.arrival_pattern) {
              const random = settings.arrivals.arrival_pattern === 'random';
              const interval = `${settings.arrivals.arrival_interval} s`;
              statistics.push(['Arrival pattern', random
                ? `Random intervals · Mean ${interval} · Seed ${settings.arrivals.arrival_seed}`
                : `Fixed interval · ${interval}`]);
            }
          }
          metrics($('metrics'), statistics);
          metrics($('counts'), Object.entries(item.counts));
          $('results').hidden = false;
        }
      }
    }
    if (!gotResult) throw Error(replayURL ? 'The recording ended before results arrived.' : 'The server connection closed before results arrived.');
  } catch (error) {
    status.textContent = error.name === 'AbortError' ? (replayURL ? 'Loading canceled.' : 'Run connection canceled.') : error.message;
    endPlayback();
    request.abort();
  } finally {
    finished = true;
    const seek = $('seek');
    const end = frames.at(-1)?.[0] ?? 0;
    seek.max = end;
    seek.value = time;
    seek.disabled = end <= 0;
    $('seek-wait').hidden = true;
    if (!frames.length) endPlayback();
    request = undefined;
    activeAnimation = null;
    syncBufferSetting();
    syncRunControls();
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
function selectedLayout() {
  return { workdesks: $('workdesks').valueAsNumber, buffer_lines: $('buffer-lines').valueAsNumber };
}
if ($('layout-fields')) {
  $('layout-fields').addEventListener('input', async () => {
    layoutPreview?.abort();
    if (!$('workdesks').validity.valid || !$('buffer-lines').validity.valid) return;
    const settings = selectedLayout();
    const plural = (count, unit) => `${count} ${unit}${count === 1 ? '' : 's'}`;
    $('layout-summary').textContent = `${plural(settings.workdesks, 'workdesk')} · ${plural(settings.buffer_lines, 'buffer line')} per side`;
    const pending = new AbortController();
    layoutPreview = pending;
    try {
      if (!await viewerReady || request || pending.signal.aborted) return;
      const next = await fetchLayout(settings, pending.signal);
      if (request || pending.signal.aborted) return;
      clearPlayback();
      layout = next;
      resetScene([]);
      status.textContent = 'Choose your settings to start a run.';
    } catch (error) {
      if (!request && !pending.signal.aborted) status.textContent = error.message;
    }
  });
  $('layout-fields').addEventListener('invalid', () => {
    $('run-settings').open = true;
    $('layout-details').open = true;
  }, true);
}
if ($('arrival-fields')) {
  const total = $('orders');
  const initial = $('initial-orders');
  const pattern = $('arrival-pattern');
  let previousTotal = total.valueAsNumber;
  function syncArrivals() {
    const count = total.valueAsNumber;
    const validTotal = total.validity.valid;
    if (validTotal) {
      if (initial.valueAsNumber === previousTotal || initial.valueAsNumber > count) initial.value = count;
      initial.max = count;
      previousTotal = count;
    }
    const remaining = count - initial.valueAsNumber;
    $('order-summary').textContent = validTotal
      ? `${count} total · ${initial.validity.valid ? initial.value : '–'} initial`
      : 'Enter total orders';
    const showArrivals = validTotal && initial.validity.valid && remaining > 0;
    $('arrival-options').hidden = !showArrivals;
    $('remaining-orders').textContent = `${remaining} remaining ${remaining === 1 ? 'order' : 'orders'}`;
    const random = pattern.value === 'random';
    $('arrival-interval-label').textContent = random ? 'Mean arrival interval (s)' : 'Arrival interval (s)';
    $('arrival-seed').hidden = !random;
    $('arrival-interval').disabled = !showArrivals;
    $('arrival-seed-value').disabled = !showArrivals || !random;
  }
  total.addEventListener('input', syncArrivals);
  const openOrders = () => {
    $('run-settings').open = true;
    $('order-details').open = true;
  };
  total.addEventListener('invalid', openOrders);
  $('arrival-fields').addEventListener('invalid', openOrders, true);
  initial.addEventListener('input', syncArrivals);
  pattern.addEventListener('change', syncArrivals);
  syncArrivals();

  $('dispatch-fields').addEventListener('change', () => {
    const racks = $('candidate-racks').value;
    const label = id => $(id).selectedOptions[0].textContent;
    $('dispatch-summary').textContent =
      `${racks} candidate ${racks === '1' ? 'rack' : 'racks'} · Rack: ${label('robot-rack-matching')} · Workstation: ${label('order-workstation-matching')} · ${label('selection-criterion')}`;
  });
}
$('rmfs-specs').addEventListener('invalid', () => { $('rmfs-spec-details').open = true; }, true);
const animationSetting = $('animation');
const bufferSetting = $('playback-buffer');
function syncBufferSetting() {
  bufferSetting.disabled = !(activeAnimation ?? animationSetting.checked);
  if (!bufferSetting.disabled && bufferSetting.validity.valid) bufferSeconds = bufferSetting.valueAsNumber;
}
animationSetting.onchange = syncBufferSetting;
bufferSetting.oninput = syncBufferSetting;
bufferSetting.addEventListener('invalid', () => { $('simulation-controls').open = true; });
syncBufferSetting();
$('load-replay').onclick = run;
if (replayURL) {
  $('catalog-title').textContent = 'RMFS research demo';
  $('open-model').textContent = 'Open recording';
  $('run-settings').hidden = true;
  $('replay-settings').hidden = false;
  $('cancel').textContent = 'Cancel loading';
  $('status').textContent = 'Load the recorded simulation to watch the run.';
  fetch('./scenario.json').then(response => response.json()).then(({ robots, orders, seed, layout }) => {
    $('scenario').textContent = `${robots} robots · ${orders} orders · Seed ${seed}`;
    $('model-description').textContent = `${robots} robots · ${orders} orders · Simulation recording`;
    if (layout === 'south-expansion') $('catalog-title').textContent = 'RMFS symmetric expansion';
  }).catch(() => {});
}
$('cancel').onclick = () => {
  endPlayback();
  request?.abort();
};
$('full-screen').onclick = () => setExpanded(!viewer.classList.contains('is-expanded'));
const resizeHandle = $('resize-viewport');
if (resizeHandle) {
  let startY, startHeight;
  const resize = height => viewport.style.setProperty('--viewer-height', `${Math.max(240, Math.min(1200, height))}px`);
  const reset = () => viewport.style.removeProperty('--viewer-height');
  resizeHandle.addEventListener('pointerdown', event => {
    if (!event.isPrimary || event.button !== 0) return;
    startY = event.clientY;
    startHeight = viewport.getBoundingClientRect().height;
    resizeHandle.setPointerCapture(event.pointerId);
  });
  resizeHandle.addEventListener('pointermove', event => {
    if (resizeHandle.hasPointerCapture(event.pointerId)) resize(startHeight + event.clientY - startY);
  });
  resizeHandle.addEventListener('dblclick', reset);
  resizeHandle.addEventListener('keydown', event => {
    if (event.key === 'Home') reset();
    else if (event.key === 'ArrowUp' || event.key === 'ArrowDown') {
      resize(viewport.getBoundingClientRect().height + (event.key === 'ArrowDown' ? 24 : -24));
    } else return;
    event.preventDefault();
  });
}
$('play').onclick = () => {
  if (!playing && finished && time >= (frames.at(-1)?.[0] ?? 0)) { time = 0; display(); }
  setPlaying(!playing);
};
$('seek').oninput = event => {
  time = Number(event.target.value);
  if (finished && time >= Number(event.target.max)) endPlayback();
  else setPlaying(false);
  display();
};
$('phase-robot').onchange = updateDiagram;
$('view-mode').onchange = event => control(event.target.value);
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
  if (!scene || (event.button !== 0 && !(event.button === 2 && view !== 'top'))) return;
  if (!pointers.size) moved = false;
  pointers.set(event.pointerId, { x: event.clientX, y: event.clientY, orbit: event.button === 2 });
  viewport.setPointerCapture(event.pointerId);
});
viewport.addEventListener('pointermove', event => {
  const point = pointers.get(event.pointerId);
  if (!point) return;
  const dx = event.clientX - point.x, dy = event.clientY - point.y;
  moved ||= Math.hypot(dx, dy) > 2 || pointers.size > 1;
  if (pointers.size === 2) {
    const other = [...pointers.entries()].find(([id]) => id !== event.pointerId)[1];
    const x = point.x - other.x, y = point.y - other.y;
    const nextX = x + dx, nextY = y + dy;
    const before = Math.hypot(x, y), after = Math.hypot(nextX, nextY);
    if (before > 0 && after > 0) {
      zoom = Math.min(6, Math.max(.35, zoom * after / before));
      if (view !== 'top') azimuth -= Math.atan2(x * nextY - y * nextX, x * nextX + y * nextY);
    }
  } else if (moved && point.orbit && view !== 'top') {
    azimuth -= dx * .008;
    elevation = Math.min(1.4, Math.max(.3, elevation + dy * .008));
  } else if (moved) {
    const scale = viewHeight / viewport.clientHeight;
    pan(-dx * scale, -dy * scale);
  }
  if (moved) {
    point.x = event.clientX;
    point.y = event.clientY;
  }
  draw();
});
viewport.addEventListener('pointerup', event => {
  if (!pointers.delete(event.pointerId) || event.button !== 0 || moved || !camera) return;
  const { left, top, width, height } = viewport.getBoundingClientRect();
  const ray = new THREE.Raycaster();
  ray.setFromCamera(new THREE.Vector2((event.clientX - left) / width * 2 - 1, 1 - (event.clientY - top) / height * 2), camera);
  const hit = ray.intersectObjects(pickTargets.filter(item => item.parent.visible))[0];
  const desk = $('workdesk-info');
  if (desk) {
    const id = hit?.object.userData.workdesk;
    desk.hidden = !id;
    if (id) desk.value = `Workdesk ${id}`;
  }
  if (diagram && hit?.object.userData.robot) {
    $('phase-robot').value = hit.object.userData.robot;
    $('phase').open = true;
    updateDiagram();
  }
});
viewport.addEventListener('pointercancel', event => pointers.delete(event.pointerId));
viewport.addEventListener('lostpointercapture', event => pointers.delete(event.pointerId));
viewport.addEventListener('contextmenu', event => { if (scene && view !== 'top') event.preventDefault(); });
viewport.addEventListener('wheel', event => { if (scene) { event.preventDefault(); control(event.deltaY < 0 ? 'in' : 'out'); } }, { passive: false });
