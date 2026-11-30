import * as THREE from 'three';
import { Physics } from './physics.js';
import { Field } from './field.js';
import { WallCutaway } from './wallCutaway.js';
import { FuelManager } from './fuel.js';
import { OpponentAI } from './opponent.js';
import { createGame, stepGame, frameGame } from './game.js';
import { AutoEditor } from './editor.js';
import { Learner, DrivingRecorder } from './learning.js';
import { NNRecorder } from './nn/recorder.js';
import { Policy } from './nn/policy.js';
import { refreshLibrary, resolveNet, netUrl } from './nn/library.js';
import { Sound, CheerWatch } from './sound.js';
import { Venue } from './venue.js';
import { TuningScreen } from './tuning.js';
import { loadCadModels } from './cadModels.js';
import { Input } from './input.js';
import { CameraRig, CAMERA_NAMES } from './cameras.js';
import { UI, loadSettings, setGraphicsInfo } from './ui.js';
import { Graphics, PRESETS, detectGPU, storedPreset } from './graphics.js';
import { FrameStats } from './perf.js';
import { Profiler } from './profiler.js';
import { StaticMerger } from './merge.js';
import { SimThread } from './simThread.js';
import { Rumble } from './rumble.js';
import { loadWear, saveWear, clearWear, wearOf } from './wearStore.js';
import { BLUE, RED, PHYSICS_DT, other } from './constants.js';
import { updateLeds } from './leds.js';

const $ = (id) => document.getElementById(id);

// ------------------------------------------------------------------ renderer / scene
const canvas = $('view');
// (the canvas's own multisampling is decided once, here: off for the presets that don't use it)
const renderer = new THREE.WebGLRenderer({ canvas, antialias: !['potato', 'low'].includes(storedPreset()), powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.outputColorSpace = THREE.SRGBColorSpace;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b0d12);
scene.fog = new THREE.Fog(0x0b0d12, 28, 70);
const camera = new THREE.PerspectiveCamera(60, window.innerWidth / window.innerHeight, 0.05, 200);

// (the lights for Lowest; from Low up js/graphics.js balances them with the arena's environment)
const hemi = new THREE.HemisphereLight(0xdfe8ff, 0x30333a, 1.1);
scene.add(hemi);
const sun = new THREE.DirectionalLight(0xffffff, 2.1);
sun.position.set(-3, 18, 7);
sun.castShadow = true;
sun.shadow.mapSize.set(4096, 2048);
Object.assign(sun.shadow.camera, { left: -11, right: 11, top: 7, bottom: -7, near: 1, far: 40 });
sun.shadow.bias = -0.0004;
sun.shadow.normalBias = 0.02;
scene.add(sun);
const fill = new THREE.DirectionalLight(0xb9c8ff, 0.5);
fill.position.set(6, 10, -8);
scene.add(fill);

let gfx = null; // the graphics presets (below, once the FUEL exists)
window.addEventListener('resize', () => {
  if (gfx) gfx.resize(); else renderer.setSize(window.innerWidth, window.innerHeight);
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
});

// ------------------------------------------------------------------ world
const physics = await Physics.create();
// (timed for the Show FPS readout: js/perf.js)
const stats = new FrameStats(renderer);
// ?prof: the readout lists the simulation's time part by part and what each frame drew
// (js/profiler.js wraps the hot methods; it changes no result)
const PROF = new URLSearchParams(location.search).has('prof');
const drawn = { passes: 0, shadow: 0 };
if (PROF) {
  stats.prof = new Profiler().install();
  renderer.info.autoReset = false;
  const render = renderer.render.bind(renderer), shadow = renderer.shadowMap.render.bind(renderer.shadowMap);
  renderer.render = (...a) => { drawn.passes++; return render(...a); };
  renderer.shadowMap.render = (...a) => { if (renderer.shadowMap.enabled && (renderer.shadowMap.autoUpdate || renderer.shadowMap.needsUpdate)) drawn.shadow++; return shadow(...a); };
}
let tickPhys = 0;
{
  const step = physics.step.bind(physics);
  physics.step = () => { const t = performance.now(); step(); const ms = performance.now() - t; tickPhys += ms; stats.add('physics', ms); stats.step(); };
}
const field = new Field(scene, physics);
field.build();
// the parts that don't move drawn as one mesh per material (js/merge.js; ?nomerge: off)
const merger = new StaticMerger();
merger.on = !new URLSearchParams(location.search).has('nomerge');
merger.track(field.group);
// the alliance wall cut away where it hides your robot (js/wallCutaway.js)
const cutaway = new WallCutaway(renderer, field);
cutaway.register(field.group);
const fuel = new FuelManager(physics, scene, field);
fuel.enableContactDents(); // (drawn dented where the physics pushes them)
// graphics presets (js/graphics.js); the Lowest one leaves the field CAD out
// the arena round the field: stands, crowd, trusses, screens (js/venue.js; drawn only)
const venue = new Venue(scene);
gfx = new Graphics({ renderer, scene, camera, sun, fuel, field, venue, lights: { hemi, fill } });
{
  const k = storedPreset();
  if (PRESETS[k === 'auto' ? detectGPU(renderer).preset : k]?.cad !== false) {
    loadCadModels(scene, field).then((l) => { if (l.length) console.info('CAD loaded:', l.join(', ')); for (const o of scene.children) if (o.userData.cad) cutaway.register(o); gfx.refresh(); });
  }
}
fuel.stage(8);
const input = new Input();
const rumble = new Rumble();

// the neural-network driver, reloaded after every match so a running training session's
// latest network is picked up without refreshing the page
// (or the shared network picked under "Neural net" in the menu)
let nnPolicy = null, nnError = '', nnName = '';
async function loadNN() {
  try {
    await refreshLibrary();
    const net = resolveNet(settings.nnNet || 'auto');
    if (!net) throw new Error('none trained on this computer, and none shared yet');
    nnPolicy = await Policy.load(netUrl(net));
    nnName = net.name;
    nnError = '';
  } catch (e) { nnPolicy = null; nnError = String(e.message || e); }
}
const rig = new CameraRig(camera);
const settings = loadSettings();
const applyGraphics = () => {
  gfx.apply(settings.graphics, { dynamic: settings.dynRes === 'on', scale: +settings.renderScale || 0 });
  $('fps').classList.toggle('hidden', settings.fps !== 'on');
};
setGraphicsInfo((k) => gfx.describe(k));
applyGraphics();
loadNN().then(() => { if (ui.screen === 'menu') ui.renderMenu(); });
const sound = new Sound();
const cheers = new CheerWatch(); // (a volley: the sound's cheer and the crowd's)
sound.setLevel(settings.sound);
sound.setCues(settings.matchCues);
const world = { physics, scene, field, fuel };

// shot preview line
const previewGeo = new THREE.BufferGeometry();
previewGeo.setAttribute('position', new THREE.Float32BufferAttribute(new Float32Array(3 * 400), 3));
const previewMat = new THREE.LineDashedMaterial({ color: 0xffe066, dashSize: 0.12, gapSize: 0.08, transparent: true, opacity: 0.9 });
const previewLine = new THREE.Line(previewGeo, previewMat);
previewLine.frustumCulled = false;
previewLine.visible = false;
scene.add(previewLine);

let game = null;
let simAcc = 0;
// the physics thread (Settings → Physics thread: Separate, or ?worker): js/simThread.js
const thread = new SimThread();
thread.onError = (m) => ui.toast('Physics thread stopped: ' + m.message, 'foul');
// (started now, while the menu's up, so it's ready when a match starts: built while the page is busy
// drawing a match it could take longer than its start allows. Auto just runs with the drawing if it
// can't start; Separate says why when a match starts)
if ((settings.physThread === 'auto' || settings.physThread === 'worker' || new URLSearchParams(location.search).has('worker')) && !new URLSearchParams(location.search).has('main')) setTimeout(() => thread.start().catch(() => {}), 500);
let threaded = false;
let resultsShown = false;
let backHeld = 0;
let lastInactiveToast = -10;

const ui = new UI(settings, {
  onStart: () => startMatch(),
  onResume: () => ui.show('hud'),
  onRestart: () => startMatch(),
  onMenu: () => ui.show('menu'),
  onNNChange: () => loadNN(),
  onSettings: () => { sound.setLevel(settings.sound); sound.setCues(settings.matchCues); applyGraphics(); },
  loadSounds: () => {
    const inp = document.createElement('input');
    inp.type = 'file';
    inp.accept = 'audio/*,.wav,.mp3,.ogg';
    inp.multiple = true;
    inp.onchange = async () => {
      const used = await sound.loadCustom([...inp.files]);
      ui.toast(used.length ? 'Match sounds: ' + used.map(([c, f]) => `${c} ← ${f}`).join(', ')
        : 'None of those files matched a cue: name them with start, teleop, endgame (or warning) and end (or buzzer)', used.length ? 'info' : 'foul');
    };
    inp.click();
  },
  clearSounds: () => sound.clearCustom().then(() => ui.toast(settings.matchCues === 'cheesy' ? 'Match cues: the real field\'s (Cheesy Arena)' : 'Built-in match cues', 'info')),
});
ui.editor = new AutoEditor({
  settings, field,
  onClose: () => ui.show('menu'),
  // test an auto on your own robot (a 3v3 lineup would put other robots in its way)
  onTest: (key) => { settings.auto = key; if (settings.matchMode === '3v3') settings.matchMode = 'practice'; ui._changed(); startMatch(); },
});
const learner = new Learner();
ui.tuning = new TuningScreen({ learner, onClose: () => ui.show('menu') });
ui.show('menu');
$('loading').classList.add('hidden');
// a copy on this computer (served by serve.py) says which folder it runs from, so a server still
// running from an older copy can't pass for this one
fetch('nn-api/runs', { cache: 'no-store' }).then((r) => (r.ok ? r.json() : null)).then((d) => {
  if (d && d.folder) $('copyInfo').textContent = `Running from ${d.folder}`;
}).catch(() => {});

function onEvent(type, d) {
  if (!game) return;
  const me = game.me;
  switch (type) {
    case 'phase':
      if (d.phase === 'auto') ui.bigMessage('AUTO', 1.2);
      if (d.phase === 'autoGap') ui.toast('AUTO complete — scoring assessed', 'info');
      if (d.phase === 'teleop') ui.bigMessage('TELEOP', 1.2);
      if (d.phase === 'post') ui.bigMessage('MATCH OVER', 2);
      break;
    case 'gamedata': {
      const who = d.firstInactive === me ? 'Your' : 'Opponent';
      ui.toast(`FMS: ${who} HUB is inactive first${d.random ? ' (AUTO tie — random)' : ' (scored more FUEL in AUTO)'}`, 'info');
      break;
    }
    case 'shift':
      if (d.index > 0) {
        const act = game.match.hubActive(me);
        ui.bigMessage(`${d.name}`, 1.1);
        ui.toast(`${d.name}: your HUB is ${act ? 'ACTIVE' : 'INACTIVE'}`, act ? 'good' : 'foul');
      }
      break;
    case 'foul':
      if (d.committedBy === me) ui.toast(`${d.type === 'major' ? 'MAJOR' : 'MINOR'} FOUL ${d.rule}: ${d.desc} (+${d.pts} to ${other(me).toUpperCase()})`, 'foul');
      else ui.toast(`Opponent ${d.type === 'major' ? 'MAJOR' : 'MINOR'} FOUL ${d.rule}: ${d.desc} (+${d.pts} to you)`, 'good');
      break;
    case 'tower':
      ui.toast(`${d.alliance === me ? '' : 'Opponent '}TOWER LEVEL ${d.level}${d.auto ? ' in AUTO' : ''}: +${d.pts}`, d.alliance === me ? 'good' : 'info');
      break;
    case 'climbMsg':
      ui.toast(d.text, '');
      break;
    case 'inactive':
      if (d.alliance === me && game.match.t - lastInactiveToast > 2.5) {
        lastInactiveToast = game.match.t;
        ui.toast('FUEL in an inactive HUB scores 0 points', '');
      }
      break;
    default:
      break;
  }
}

// Settings the match actually uses: Training mode and the Defense role (1 v 1 only) adjust the
// opponent, and "Your trained AI" robots get their brain from the learner.
// neural-network driver (js/nn/driver.json from tools/nn/train.py)
function useNN(eff) {
  // 3v3 slots driven by the neural net
  if (eff.matchMode === '3v3' && (eff.slots || []).some((sl) => sl.driver === 'nn')) {
    if (nnPolicy) eff.slotPolicy = nnPolicy;
    else {
      eff.slots = eff.slots.map((sl) => (sl.driver === 'nn' ? { ...sl, driver: 'scorer' } : sl));
      ui.toast(`No neural net available (${nnError || 'none found'}) — using the Scorer AI`, 'foul');
    }
  }
  for (const [k, pk] of [['driver', 'driverPolicy'], ['opponent', 'oppPolicy']]) {
    if (eff[k] !== 'nn') continue;
    if (nnPolicy) eff[pk] = nnPolicy;
    else {
      eff[k] = 'scorer';
      ui.toast(`No neural net available (${nnError || 'none found'}) — using the Scorer AI`, 'foul');
    }
  }
}

function matchSettings() {
  const eff = { ...settings };
  eff.mineBrain = learner.brain;
  if (settings.matchMode !== '1v1') {
    eff.opponent = 'off';
    useNN(eff);
    return { eff, cand: null, training: false, role: 'score' };
  }
  const role = settings.role === 'defense' ? 'defense' : 'score';
  const training = settings.mode === 'training';
  if (role === 'defense') eff.opponent = 'scorer'; // you defend, it scores
  else if (training && (eff.opponent === 'off' || eff.opponent === 'nn')) eff.opponent = 'hybrid';
  useNN(eff);
  let cand = null;
  if (training) {
    cand = learner.candidate(role);
    eff.oppSkill = 'mine';
    eff.oppBrain = cand.brain;
  } else if (eff.oppSkill === 'mine') eff.oppBrain = learner.brain;
  if (eff.driverSkill === 'mine') eff.driverBrain = learner.brain;
  return { eff, cand, training, role };
}

function startMatch() {
  const { eff, cand, training, role } = matchSettings();
  // FUEL wear: carried on from the last match (or the saved one when the page has just opened),
  // or new FUEL (js/wearStore.js)
  if (settings.fuelWear === 'fresh') { fuel.carryWear = null; clearWear(); }
  else { fuel.carryWear = game ? wearOf(fuel.dmgAttr.array) : loadWear(); if (fuel.carryWear) saveWear(fuel.carryWear); }
  game = createGame(world, eff, { onEvent, prev: game });
  for (const r of game.robots) merger.track(r.visual);
  game.input = input;
  game.role = role;
  game.defenseTarget = learner.defenseAverage();
  game.training = training ? { cand, number: learner.s.matches + 1 } : null;
  // the match on the physics thread: not Training mode, a neural-net driver (its network is the
  // page's) or recording your driving, which the page does
  const usesNN = [eff.driver, eff.opponent, ...(eff.matchMode === '3v3' ? (eff.slots || []).map((sl) => sl.driver) : [])].includes('nn');
  // (auto: separate whenever it can; it quietly runs with the drawing where it can't, serve.py not serving)
  const auto = settings.physThread === 'auto', q = new URLSearchParams(location.search);
  const wantThread = (settings.physThread === 'worker' || auto || q.has('worker')) && !q.has('main') && !training && !usesNN && !thread.failed;
  const told = (msg) => { if (!auto || q.has('worker')) ui.toast(msg, 'foul'); };
  threaded = false;
  if (wantThread) {
    const g = game;
    threaded = true;
    thread.start().then(() => {
      if (game !== g) return;
      try { thread.begin(eff, { role, defenseTarget: game.defenseTarget }, fuel.carryWear); } catch (e) { threaded = false; told('Physics thread: ' + e.message + ' (running with the drawing)'); }
    }).catch((e) => { if (game === g) { threaded = false; told('Physics thread: ' + e.message + ' (running with the drawing)'); } });
  }
  game.recorder = !threaded && game.you && game.you.human ? new DrivingRecorder(game) : null;
  game.nnRecorder = !threaded && game.you && game.you.human ? new NNRecorder(game) : null;
  rig.alliance = game.me;
  rig.ds = settings.matchMode === '3v3' ? (game.you ? game.you.entry.station : 1) : settings.ds;
  rig.setMode(settings.camera);
  ui.camName(CAMERA_NAMES[rig.mode]);
  resultsShown = false;
  simAcc = 0;
  ui.show('hud');
}

// ------------------------------------------------------------------ driver input -> robot command
function driverCommand(inp, dt) {
  const r = game.robot;
  const m = game.match;
  const p = inp.pressed;
  const d = r.cfg.drive;
  // translation: stick up = away from the driver station
  let up = -inp.ly, right = inp.lx;
  const mag = Math.min(1, Math.hypot(up, right));
  if (mag > 0) {
    up *= mag; right *= mag; // squared response for fine control
  }
  game.slow = inp.held.ls;
  const scale = game.slow ? 0.4 : 1;
  // field-relative: stick up is away from the camera, toward the robot, from wherever the camera is
  // (it turns as the robot moves past a fixed camera, and round when the camera turns around);
  // stick right is to the right on screen. From the driver station it's field-centric: up is
  // always straight downfield (CameraRig.driveForward)
  let vx, vz;
  if (game.fieldRelative) {
    const f = rig.driveForward(r);
    vx = (f.x * up - f.z * right) * d.maxSpeed * scale;
    vz = (f.z * up + f.x * right) * d.maxSpeed * scale;
  } else {
    const f = r.forward(), rt = r.right();
    vx = (f.x * up + rt.x * right) * d.maxSpeed * scale;
    vz = (f.z * up + rt.z * right) * d.maxSpeed * scale;
  }
  const rx = inp.rx;
  const omega = -Math.sign(rx) * rx * rx * d.maxOmega * (game.slow ? 0.5 : 1);
  return {
    vx, vz, omega,
    intake: inp.lt > 0.3,
    shoot: inp.rt > 0.3,
    pass: inp.held.rb,
    outtake: inp.held.lb,
  };
}

function handleGameInput(inp, dt) {
  const p = inp.pressed;
  const r = game.robot;
  if (p.start) { ui.show('pause'); return; }
  if (p.left) ui.camName(rig.cycle(-1));
  if (p.right) ui.camName(rig.cycle(1));
  if (p.rs) ui.toast(rig.toggleFlip() ? 'Camera turned around' : 'Camera facing forward', 'info');
  if (p.b) { game.fieldRelative = !game.fieldRelative; ui.toast(game.fieldRelative ? 'Field-relative drive' : 'Robot-relative drive', 'info'); }
  if (r.climberCfg) {
    if (p.up) r.climbTarget = Math.min(r.climberCfg.maxLevel, r.climbTarget + 1);
    if (p.down) r.climbTarget = Math.max(1, r.climbTarget - 1);
  }
  if (p.a && game.match.isTeleop) {
    if (threaded) game.climbAsk = true; // (the physics thread's robot asks: its answer comes back as an event)
    else {
      const msg = r.requestClimb();
      if (msg) ui.toast(msg, '');
    }
  }
  game.hpControls = { toggleDoor: p.x, throwHeld: inp.held.y };
  game.driver = driverCommand(inp, dt);
  // hold View/Back for 1s to restart
  if (inp.held.back) {
    backHeld += dt;
    if (backHeld > 1) { backHeld = 0; startMatch(); }
  } else backHeld = 0;
}

function stepSim(dt) {
  stepGame(game, world, dt);
  if (game.recorder) game.recorder.step(dt);
  if (game.nnRecorder) game.nnRecorder.step(dt);
}

// final buzzer: remember how you drove, and let the AI learn from the match in Training mode
function finishMatch() {
  const obs = game.recorder ? game.recorder.finish() : null;
  loadNN();
  if (game.nnRecorder) game.nnRecorder.finish().then((n) => { if (n) ui.toast('Driving recorded for the neural net (AI TUNING → download)', 'info'); });
  if (obs) learner.addDemo(obs);
  if (game.training && game.opp) {
    const me = game.robot.alliance, m = game.match;
    game.learnSummary = learner.learn({
      role: game.role, info: game.training.cand.info,
      aiTotal: m.total(other(me)), humanTotal: m.total(me),
      obs: game.settings.driver === 'human' ? obs : null,
    });
  }
}

// ------------------------------------------------------------------ main loop
let last = performance.now();
let menuOrbit = 0;
let debugInput = null; // test hook: merged into the polled controller state
let hold = false; // cover mode steps the game itself (js/cover.js)
function frame(now) {
  requestAnimationFrame(frame);
  stats.frame(now - last);
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;
  if (!hold) tick(dt, true);
}

function tick(dt, render) {
  const tick0 = performance.now();
  tickPhys = 0;
  const inp = input.poll(dt);
  if (debugInput) {
    for (const [k, v] of Object.entries(debugInput)) {
      if (k === 'held' || k === 'pressed') Object.assign(inp[k], v);
      else inp[k] = v;
    }
    if (debugInput.pressed) debugInput.pressed = {};
  }
  if (ui.screen === 'menu') ui.setPadStatus(input.padName);
  if (inp.pressed && Object.values(inp.pressed).some(Boolean)) sound.gesture(); // a controller press unlocks sound too
  const overlay = ui.handleInput(inp, dt);

  if (game && !overlay && ui.screen === 'hud') {
    handleGameInput(inp, dt);
    if (ui.screen === 'hud' && threaded) {
      // (the physics thread steps it: send the driver's commands, draw what it last sent)
      thread.run(true);
      thread.input({ driver: game.driver, hpControls: game.hpControls, climbTarget: game.robot?.climbTarget, climb: !!game.climbAsk });
      game.climbAsk = false;
      thread.apply(game, fuel, onEvent);
      thread.between(game, fuel);
      if (game.match.over && !resultsShown) {
        resultsShown = true;
        finishMatch();
        ui.showResults(game);
      }
    } else if (ui.screen === 'hud') {
      simAcc += dt;
      let n = 0;
      while (simAcc >= PHYSICS_DT && n < 8) {
        stepSim(PHYSICS_DT);
        simAcc -= PHYSICS_DT;
        n++;
      }
      if (n >= 8) simAcc = 0;
      frameGame(game, dt);
      if (game.match.over && !resultsShown) {
        resultsShown = true;
        finishMatch();
        ui.showResults(game);
      }
    }
  }

  if (threaded && ui.screen !== 'hud') thread.run(false);
  if (game) {
    if (threaded) { for (const r of game.robots) if (r._vis) r.applyVisual(r._vis, dt); } else for (const r of game.robots) r.update(dt);
    for (const r of game.robots) updateLeds(r, game.match, performance.now() / 1000);
    for (const a of [BLUE, RED]) field.setHubLights(a, game.match.hubLightMode(a), performance.now() / 1000);
    if (ui.screen === 'hud') ui.updateHUD(game);
    // shot preview
    const r = game.robot;
    const showPrev = settings.preview === 'on' && (r.cmd.shoot || r.cmd.pass) && r.preview;
    if (showPrev) {
      const pts = r.previewPoints();
      if (pts && pts.length >= 6) {
        const arr = previewGeo.attributes.position.array;
        const n = Math.min(pts.length, arr.length);
        arr.set(pts.slice(0, n));
        previewGeo.setDrawRange(0, n / 3);
        previewGeo.attributes.position.needsUpdate = true;
        previewLine.computeLineDistances();
        previewMat.color.set(r.ready ? 0x37d67a : 0xffe066);
        previewLine.visible = true;
      } else previewLine.visible = false;
    } else previewLine.visible = false;
  } else {
    for (const a of [BLUE, RED]) field.setHubLights(a, 'active', performance.now() / 1000);
  }
  if (!threaded) fuel.sync();
  const cheer = cheers.update(game);
  sound.update(game, camera, !!game && ui.screen === 'hud', dt, cheer);
  if (cheer) venue.cheer(cheer);
  rumble.on = settings.rumble !== 'off';
  rumble.update(game?.you?.human ? game.you.robot : null, !!game && ui.screen === 'hud' && !hold);

  if (ui.screen === 'menu' || ui.screen === 'editor') {
    // slow orbit behind the menu
    menuOrbit += dt * 0.06;
    camera.position.set(Math.cos(menuOrbit) * 13, 7.5, Math.sin(menuOrbit) * 10);
    camera.up.set(0, 1, 0);
    camera.lookAt(0, 0, 0);
    if (camera.fov !== 50) { camera.fov = 50; camera.updateProjectionMatrix(); }
    rig.snap = true;
  } else {
    rig.update(dt, game ? game.robot : null);
  }
  cutaway.update(camera, ui.screen === 'menu' || ui.screen === 'editor' ? null : game?.robot, dt);
  venue.update(dt, game, camera, !!game && ui.screen === 'hud' && !game.match.over, { fade: cutaway.fade, side: cutaway.uniforms.uCutSide.value });
  if (render) {
    // (materials that appeared since: a new match's robots, CAD parts that just loaded)
    gfxRefreshT -= dt;
    if (gfxRefreshT <= 0) { gfxRefreshT = 2; gfx.refresh(); }
    const r0 = performance.now();
    stats.add('game', r0 - tick0 - tickPhys);
    const timing = settings.fps === 'on';
    if (timing) stats.gpuBegin();
    merger.update(dt);
    fuel.drawShadows();
    if (PROF) { renderer.info.reset(); drawn.passes = 0; drawn.shadow = 0; }
    gfx.render(dt);
    if (timing) stats.gpuEnd();
    stats.add('render', performance.now() - r0);
    if (PROF) stats.drew(renderer.info.render.calls, renderer.info.render.triangles, drawn.shadow, drawn.passes);
    if (timing && (fpsT -= dt) <= 0) {
      fpsT = 0.5;
      stats.worker = threaded ? thread.cost : null;
      const s = stats.last;
      $('fps').innerHTML = stats.html(`${Math.round(s ? s.fps : gfx.fps)} fps · ${PRESETS[gfx.key].name} · ${gfx.resolution}${gfx.dynamic && gfx.dynScale < 1 ? ` (${Math.round(gfx.dynScale * 100)}%)` : ''}`);
    }
  }
}
let gfxRefreshT = 0, fpsT = 0;
requestAnimationFrame(frame);

// debugging / test handle: __sim.advance(seconds) steps the game without animation frames
window.__sim = {
  get game() { return game; }, learner, venue, fuel, field, physics, settings, THREE, renderer, scene, camera, gfx, ui, rig, startMatch, sound, stats, merger, thread, get threaded() { return threaded; },
  setInput(v) { debugInput = v; },
  // test hook: let an AI drive the player's robot (same as the "Your robot" menu option)
  autopilot(strategy = 'scorer', skill = 'champs') {
    if (!game) return false;
    game.driverAI = new OpponentAI({ robot: game.robot, foe: game.opp ? game.opp.robot : null, match: game.match, fuel, rules: game.rules, strategy, skill });
    return true;
  },
  advance(seconds, fps = 60) {
    const n = Math.round(seconds * fps);
    for (let i = 0; i < n; i++) tick(1 / fps, i === n - 1);
  },
  // pause the live loop (the cover renderer steps the game with advance())
  set hold(v) { hold = v; },
  get hold() { return hold; },
};

// ?cover: the cover-art renderer (stages a shot, renders it on this computer's GPU, exports a PNG)
if (new URLSearchParams(location.search).has('cover')) import('./cover.js').then((m) => m.startCover(window.__sim));

// (the FUEL's wear saved every few seconds and when the page closes, so it's there next time)
const keepWear = () => { if (game && settings.fuelWear !== 'fresh') saveWear(wearOf(fuel.dmgAttr.array)); };
setInterval(keepWear, 5000);
addEventListener('pagehide', keepWear);
