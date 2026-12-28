// Plays what physics_engine/replay.py recorded. This page only draws: every position comes from the Python engine.
import * as THREE from './vendor/three.min.js';
import {makeSatellite, makeDebris, shard, glow} from './models.js';
import {makeSpace, EARTH} from './space.js';
import {makeLine, screen} from './lines.js';
import {direct, distance, clock} from './film.js';

const {Vector3, Quaternion, Matrix4, MathUtils: {clamp, lerp, smoothstep, degToRad}} = THREE;
const MU = 398600.4418, TURN = 2*Math.PI/86164;              // the Earth's pull, and how fast it turns
const SIG = '#8fe9ee', FIND = '#ff7d60';
const $ = id => document.getElementById(id);
const calm = matchMedia('(prefers-reduced-motion: reduce)').matches;

let renderer;
try {
  renderer = new THREE.WebGLRenderer({canvas: $('view'), antialias: true, logarithmicDepthBuffer: true, powerPreference: 'high-performance'});
} catch (error) {
  $('wait').textContent = 'This page needs WebGL. Please open it in a current Chrome, Edge, Firefox or Safari.';
  throw error;
}
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.1;


// ---------- the scene, in km around the Earth's centre ----------

const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(36, 1, 1e-5, 2e6);
scene.background = new THREE.Color('#020407');
const world = makeSpace(renderer);
scene.add(world.space);

const sunlight = new THREE.DirectionalLight('#fff2df', 4), fill = new THREE.DirectionalLight('#9fc4e8', .5);
scene.add(sunlight, sunlight.target, fill, fill.target);

// what the shiny parts mirror: a dark sky, and the Earth below
{
  const sky = new THREE.Scene();
  sky.add(new THREE.Mesh(new THREE.SphereGeometry(10, 32, 32), new THREE.ShaderMaterial({
    side: THREE.BackSide,
    vertexShader: 'varying vec3 p; void main() { p = position; gl_Position = projectionMatrix*modelViewMatrix*vec4(position, 1.); }',
    fragmentShader: `varying vec3 p; void main() {
      vec3 d = normalize(p);
      vec3 c = mix(vec3(.015, .02, .035), vec3(.30, .52, .85), smoothstep(-.32, -.5, d.z));
      c += vec3(.5, .75, 1.)*.8*exp(-pow((d.z + .38)*14., 2.));
      c += vec3(5., 4.6, 4.)*smoothstep(.93, .99, dot(d, normalize(vec3(-.6, -.5, .62))));
      gl_FragColor = vec4(c, 1.);
    }`
  })));
  scene.environment = new THREE.PMREMGenerator(renderer).fromScene(sky, .03).texture;
}

const satellite = makeSatellite(), stage = makeDebris(), ghost = makeSatellite();
const shadow = new THREE.ShaderMaterial({
  uniforms: {color: {value: new THREE.Color(SIG)}, opacity: {value: 1}},
  vertexShader: '#include <common>\n#include <logdepthbuf_pars_vertex>\nvarying float rim;\nvoid main() { vec4 p = modelViewMatrix*vec4(position, 1.); rim = 1. - abs(dot(normalize(normalMatrix*normal), normalize(-p.xyz))); gl_Position = projectionMatrix*p;\n#include <logdepthbuf_vertex>\n}',
  fragmentShader: '#include <common>\n#include <logdepthbuf_pars_fragment>\nuniform vec3 color; uniform float opacity; varying float rim;\nvoid main() {\n#include <logdepthbuf_fragment>\n gl_FragColor = vec4(color, opacity*(.10 + .55*rim*rim)); }',
  transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide
});
ghost.burn(new Vector3(1, 0, 0), 0, 0);
ghost.model.traverse(part => { if (part.isMesh) part.material = shadow; });
scene.add(satellite.model, stage.model, ghost.model);

// other debris that comes near is drawn as small jagged pieces, the rest of the crowd as dots
const pieces = new THREE.InstancedMesh(shard(), new THREE.MeshStandardMaterial({color: '#a8a29a', roughness: .5, metalness: .6}), 16);
pieces.frustumCulled = false;
const crowd = {rule: [], points: new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({color: '#ffb9a6', size: 2.6, sizeAttenuation: false, map: glow, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending}))};
crowd.points.frustumCulled = false;
scene.add(pieces, crowd.points);

const orbit = makeLine(361, SIG, 1.6), debrisOrbit = makeLine(361, FIND, 1.6);
const local = new THREE.Group();                             // flies along with the planned position: x forward, y left, z up
const loop = makeLine(1600, SIG, 2), track = makeLine(161, FIND, 2), gap = makeLine(2, '#ffffff', 1.4);
local.add(loop.mesh, track.mesh);
scene.add(orbit.mesh, debrisOrbit.mesh, local, gap.mesh);


// ---------- reading a run ----------

// a cubic through the two recorded states around t. speed is recorded too, so this is right to a few cm
function between(times, rows, t, out = {r: new Vector3(), v: new Vector3()}) {
  t = clamp(t, times[0], times[times.length - 1]);
  let i = 0, j = times.length - 1;
  while (i < j) { const mid = (i + j + 1) >> 1; if (times[mid] <= t) i = mid; else j = mid - 1; }
  i = Math.min(i, times.length - 2);
  const h = times[i + 1] - times[i], u = (t - times[i])/h, a = rows[i], b = rows[i + 1];
  const p = u*u*(3 - 2*u), q = h*u*(1 - u)**2, w = h*u*u*(u - 1), dp = 6*u*(1 - u)/h, dq = (1 - u)*(1 - 3*u), dw = u*(3*u - 2);
  const r = k => a[k] + p*(b[k] - a[k]) + q*a[k + 3] + w*b[k + 3], v = k => dp*(b[k] - a[k]) + dq*a[k + 3] + dw*b[k + 3];
  out.r.set(r(0), r(1), r(2)); out.v.set(v(0), v(1), v(2));
  return out;
}

// the directions of an object itself: x forward, y left, z up
function axes({r, v}) {
  const z = r.clone().normalize(), y = r.clone().cross(v).normalize(), x = y.clone().cross(z);
  return {r, x, y, z, turn: new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(x, y, z))};
}
const into = (frame, r) => { const d = r.clone().sub(frame.r); return new Vector3(d.dot(frame.x), d.dot(frame.y), d.dot(frame.z)); };
const outOf = (frame, p) => frame.r.clone().addScaledVector(frame.x, p.x).addScaledVector(frame.y, p.y).addScaledVector(frame.z, p.z);

let run, film, sun, spin, missAt, loopMid, threat;

function load(next) {
  run = next;
  const at = (what, t) => between(run.time, what, t);
  const events = run.events, alarm = events.find(e => e.what === 'alarm'), dodge = events.find(e => e.what === 'dodge');
  const pass = events.find(e => e.what === 'pass' && e.debris === alarm.debris);
  threat = run.debris[alarm.debris];

  // the near miss, seen from the planned position
  const frame = axes(at(run.planned, pass.time)), own = into(frame, at(run.satellite, pass.time).r), other = into(frame, at(threat, pass.time).r);
  const before = into(axes(at(run.planned, pass.time - 1)), at(threat, pass.time - 1).r), rush = other.clone().sub(before);
  missAt = own.clone().add(other).multiplyScalar(.5);

  // look at it from the side, so that both the gap and the way the debris flies can be seen
  const across = rush.clone().cross(own.clone().sub(other)).normalize();
  if (across.z < -.2 || (Math.abs(across.z) <= .2 && across.y > 0)) across.negate();
  let yaw = THREE.MathUtils.radToDeg(Math.atan2(across.y, across.x)) + 24;
  while (yaw > 90) yaw -= 360;
  while (yaw < -270) yaw += 360;

  // how far away from home does it get?
  const box = new THREE.Box3();
  for (let t = 0; t <= run.time[run.time.length - 1]; t += 20) box.expandByPoint(into(axes(at(run.planned, t)), at(run.satellite, t).r));
  loopMid = box.getCenter(new Vector3());

  film = direct(run, {passView: {yaw, pitch: clamp(THREE.MathUtils.radToDeg(Math.asin(across.z)), 15, 45)}, passSpeed: rush.length(), loop: box.getSize(new Vector3()).length()});

  // a low sun ahead of the satellite at the near miss, on the side of the camera
  sun = frame.x.clone().multiplyScalar(.58).addScaledVector(frame.y, -.62).addScaledVector(frame.z, .46).normalize();
  const here = Math.atan2(frame.r.y, frame.r.x);
  spin = here - degToRad(run.over ?? 74) - TURN*pass.time;

  // the way of the satellite around its planned position, evenly over the film so that it is finest where the film is slow
  loop.at = Array.from({length: loop.points}, (_, i) => {
    const s = lerp(film.dodgeAt, film.length, i/(loop.points - 1)), t = film.time(s);
    return {t, p: into(axes(at(run.planned, t)), at(run.satellite, t).r)};
  });
  track.at = Array.from({length: track.points}, (_, i) => {
    const u = 2*i/(track.points - 1) - 1, t = pass.time + 90*Math.sign(u)*Math.abs(u)**3;
    return into(axes(at(run.planned, t)), at(threat, t).r);
  });

  // the crowd follows the same rule as make_crowd() in replay.py
  crowd.rule = Array.from({length: run.crowd || 0}, (_, k) => {
    const part = step => (.5 + (k + 1)*step)%1;
    const radius = EARTH + 450 + 450*part(.8566748838545029), tilt = Math.acos(1 - 2*part(.733891856627126)), node = 2*Math.PI*part(.6287067210378087);
    return {radius, turn: Math.sqrt(MU/radius**3), phase: 2*Math.PI*part(.5385972572236101), u: [Math.cos(node), Math.sin(node), 0], w: [-Math.sin(node)*Math.cos(tilt), Math.cos(node)*Math.cos(tilt), Math.sin(tilt)], near: run.debris[1000 + k]};
  }).filter(piece => !piece.near);
  crowd.points.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(crowd.rule.length*3), 3));
  crowd.points.visible = crowd.rule.length > 0;
}

// the whole orbit that belongs to a state, drawn from the object itself so that it is exact there
function drawOrbit(line, {r, v}, opacity) {
  line.mesh.position.copy(r);
  if (opacity > .004) {
    const up = r.clone().normalize(), h = r.clone().cross(v), p = h.lengthSq()/MU;
    const e = v.clone().cross(h).divideScalar(MU).sub(up), ahead = h.clone().normalize().cross(up), ex = e.dot(up), ey = e.dot(ahead);
    for (let i = 0; i < line.points; i++) {
      const u = 2*i/(line.points - 1) - 1, turn = Math.PI*Math.sign(u)*Math.abs(u)**2, c = Math.cos(turn), s = Math.sin(turn), far = p/(1 + ex*c + ey*s);
      line.set(i, far*(c*up.x + s*ahead.x) - r.x, far*(c*up.y + s*ahead.y) - r.y, far*(c*up.z + s*ahead.z) - r.z, .3 + .7*Math.exp(-turn*turn*1.6));
    }
  }
  line.show(opacity);
}


// ---------- drawing one moment ----------

const user = {yaw: 0, pitch: 0, zoom: 1};                    // what the visitor changed about the camera
let width = 1, height = 1, ratio = 1, words = {right: 0, bottom: 0};
const at = {}, tags = ['satellite', 'debris', 'home', 'gap'].map(name => $(`tag-${name}`));

function onScreen(p) {
  const seen = p.clone().applyMatrix4(camera.matrixWorldInverse), z = -seen.z;
  seen.applyMatrix4(camera.projectionMatrix);
  // is the Earth in between?
  const d = p.clone().sub(camera.position), far = d.length(), b = camera.position.dot(d)/far, c = camera.position.lengthSq() - EARTH**2, root = b*b - c;
  const hidden = b < 0 && root > 0 && -b - Math.sqrt(root) < far;
  return {x: (seen.x*.5 + .5)*width, y: (.5 - seen.y*.5)*height, z, seen: z > 0 && !hidden};
}
function put(tag, spot, dx, dy, opacity, middle = false) {
  const x = spot.x + dx, show = spot.seen && spot.x > 0 && x < width - 70 && spot.y > 0 && spot.y < height && !(x < words.right && spot.y + dy < words.bottom);
  tag.style.transform = `translate(${x.toFixed(1)}px,${(spot.y + dy).toFixed(1)}px)${middle ? ' translate(-50%,-50%)' : ' translateY(-50%)'}`;
  tag.style.opacity = show ? opacity : 0;
}

function draw(s) {
  const t = film.time(s), rate = Math.abs(film.time(s + .02) - film.time(s - .02))/.04, view = film.view(s);
  const own = between(run.time, run.satellite, t), planned = between(run.time, run.planned, t), other = between(run.time, threat, t);
  const frame = axes(planned), self = axes(own), off = own.r.distanceTo(planned.r), between_ = own.r.distanceTo(other.r);
  Object.assign(at, {t, s, own, planned, other, off, gap: between_, rate});

  // where the camera looks, and from where. from far away it looks at the Earth instead
  const tall = Math.max(1, 1.15*height/width);
  const d = clamp(view.d*user.zoom*(view.d > 3000 ? tall : lerp(1, tall, .75)), .016, 90000);
  const focus = into(frame, own.r).multiplyScalar(view.on).addScaledVector(missAt, view.miss).addScaledVector(loopMid, view.loop);
  const yaw = degToRad(view.yaw + user.yaw), pitch = degToRad(clamp(view.pitch + user.pitch, -85, 85));
  const target = outOf(frame, focus).multiplyScalar(1 - .93*smoothstep(Math.log(d), Math.log(1200), Math.log(9000)));
  camera.position.copy(target).addScaledVector(frame.x, d*Math.cos(pitch)*Math.cos(yaw)).addScaledVector(frame.y, d*Math.cos(pitch)*Math.sin(yaw)).addScaledVector(frame.z, d*Math.sin(pitch));
  if (camera.position.length() < EARTH + 60) camera.position.setLength(EARTH + 60);
  // a little above the middle, out of the way of the controls. the globe also makes room for the words
  camera.setViewOffset(width, height, width > 760 ? -.09*width*smoothstep(Math.log(d), Math.log(3000), Math.log(15000)) : 0, height*.035, width, height);
  camera.up.copy(frame.z);
  camera.lookAt(target);
  camera.updateMatrixWorld();
  const pixel = 2*Math.tan(degToRad(camera.fov/2))/height;   // how wide a pixel is, 1 km away

  // the sun, and whether the satellite is in the Earth's shadow
  const high = own.r.dot(sun)/own.r.length(), low = -Math.sqrt(1 - (EARTH/own.r.length())**2), lit = smoothstep(high, low, low + .06);
  sunlight.position.copy(sun); sunlight.intensity = 4.4*lit;
  fill.position.copy(camera.position).sub(target).normalize().addScaledVector(frame.z, .6); fill.intensity = lerp(.85, .35, lit);
  scene.environmentRotation.setFromQuaternion(frame.turn.clone());
  scene.environmentIntensity = lerp(.32, .8, smoothstep(high, -.15, .35));
  world.update(camera.position, sun, spin + TURN*t, pixel/ratio, clamp(Math.log2(1 + rate*7.5/60/9), 0, 5));

  // the models are true to size up close. from further away they are drawn larger, or nobody would see them
  const grow = (span, position, wanted) => .001*Math.max(1, wanted*pixel*camera.position.distanceTo(position)*1000/span);
  const small = Math.min(1, width/900), size = grow(satellite.span, own.r, 74*lerp(.8, 1, small));
  satellite.model.position.copy(own.r); satellite.model.quaternion.copy(self.turn); satellite.model.scale.setScalar(size);
  satellite.wings.rotation.y = Math.atan2(sun.dot(self.x), sun.dot(self.z));
  const flame = film.flame(s);
  satellite.burn(flame ? new Vector3(...flame.push) : new Vector3(1, 0, 0), flame ? flame.power : 0, s);
  stage.model.position.copy(other.r); stage.model.scale.setScalar(grow(stage.span, other.r, 46*lerp(.85, 1, small)));
  stage.model.quaternion.copy(frame.turn).multiply(new Quaternion().setFromEuler(new THREE.Euler(.6 + s*.31, .4 + s*.13, s*.23)));

  const apart = off/(pixel*Math.max(camera.position.distanceTo(planned.r), 1e-6));      // on the screen, in pixels
  ghost.model.visible = apart > 1;
  ghost.model.position.copy(planned.r); ghost.model.quaternion.copy(frame.turn); ghost.model.scale.setScalar(grow(ghost.span, planned.r, 74*lerp(.8, 1, small)));
  ghost.wings.rotation.y = Math.atan2(sun.dot(frame.x), sun.dot(frame.z));
  shadow.uniforms.opacity.value = smoothstep(apart, 1, 60);

  const others = Object.entries(run.debris).filter(([, rows]) => rows !== threat).slice(0, 16);
  others.forEach(([id, rows], i) => {
    const {r} = between(run.time, rows, t), big = grow(3, r, 13);
    pieces.setMatrixAt(i, new Matrix4().compose(r, new Quaternion().setFromEuler(new THREE.Euler(id*1.7 + s*.5, id*.9 + s*.3, id*2.3)), new Vector3(big, big, big)));
  });
  pieces.count = others.length; pieces.instanceMatrix.needsUpdate = true;
  if (crowd.rule.length) {
    const spots = crowd.points.geometry.attributes.position;
    crowd.rule.forEach(({radius, turn, phase, u, w}, i) => {
      const c = radius*Math.cos(phase + turn*t), k = radius*Math.sin(phase + turn*t);
      spots.setXYZ(i, c*u[0] + k*w[0], c*u[1] + k*w[1], c*u[2] + k*w[2]);
    });
    spots.needsUpdate = true;
    crowd.points.material.size = 3*ratio;
  }

  // from far away you see both orbits, from close by the two ways past each other
  const wide = smoothstep(Math.log(d), Math.log(150), Math.log(1500));
  drawOrbit(orbit, own, .95*wide);
  drawOrbit(debrisOrbit, other, .85*wide);
  local.position.copy(frame.r); local.quaternion.copy(frame.turn);
  const flown = s >= film.dodgeAt;
  loop.at.forEach(({t: when, p}, i) => loop.set(i, p.x, p.y, p.z, !flown ? 0 : when <= t ? .95 : .26));
  loop.show(flown ? 1 - wide : 0);
  const seen = smoothstep(s, film.alarmAt - .6, film.alarmAt + .8)*(1 - smoothstep(s, film.passAt + 4, film.passAt + 7));
  track.at.forEach((p, i) => track.set(i, p.x, p.y, p.z, Math.exp(-((p.distanceTo(focus)/(1.6*d))**2))));
  track.show(.8*seen*(1 - wide));

  // the gap between the two, while it matters
  const near = (1 - smoothstep(Math.abs(s - film.passAt), 2.2, 3.2))*(1 - smoothstep(between_, film.pass.km*5, film.pass.km*9));
  gap.mesh.position.copy(own.r);
  gap.set(0, 0, 0, 0, .9); gap.set(1, other.r.x - own.r.x, other.r.y - own.r.y, other.r.z - own.r.z, .9);
  gap.show(near*.75);

  const a = onScreen(own.r), b = onScreen(other.r), c = onScreen(planned.r), m = onScreen(own.r.clone().add(other.r).multiplyScalar(.5));
  const half = p => p.z > 0 ? clamp(.42*satellite.span*size/(pixel*p.z), 20, width*.32) : 20, close = Math.hypot(a.x - b.x, a.y - b.y) < 70;
  const dim = 1 - .999*smoothstep(s, film.dodgeAt + 1, film.dodgeAt + 1.6)*(d < .3 ? 1 : 0);
  put(tags[0], a, half(a) + 6, close ? -22 : 0, d < .2 ? 0 : 1);
  put(tags[1], b, clamp(.5*stage.span*stage.model.scale.x/(pixel*Math.max(b.z, 1e-6)), 14, width*.3) + 8, close ? 22 : 0, s > film.passAt + 4 && d < 3000 ? 0 : 1);
  put(tags[2], c, half(c)*.8 + 4, 20, apart > 60 && dim ? 1 : 0);
  tags[3].textContent = distance(between_);
  put(tags[3], m, 0, 0, near > .5 ? 1 : 0, true);

  renderer.render(scene, camera);
  tell(s, t, rate, d, pixel);
}


// ---------- words and numbers ----------

let said = '';
const textRight = element => { const range = document.createRange(); range.selectNodeContents(element); return range.getBoundingClientRect().right; };
const write = (element, text) => { if (element.textContent !== text) element.textContent = text; };

function tell(s, t, rate, d, pixel) {
  const now = film.line(s), head = typeof now.head === 'function' ? now.head(t, at.off) : now.head;
  if (said !== head) { said = head; $('headline').textContent = head; $('headline').className = now.tone || ''; write($('detail'), now.text); words = {right: Math.max($('headline').firstChild ? textRight($('headline')) : 0, textRight($('detail'))) + 10, bottom: $('story').getBoundingClientRect().bottom + 8}; }
  write($('n-time'), clock(t));
  write($('n-speed'), rate < 1e-4 ? 'paused' : rate < .7 ? `1/${rate > .4 ? 2 : Math.round(1/rate)}×` : `${rate < 10 ? rate.toFixed(1) : Math.round(rate)}×`);
  write($('n-debris'), distance(at.gap));
  write($('n-off'), distance(at.off));
  let i = run.time.length - 1;
  while (i > 0 && run.time[i] > t) i--;
  if (t === 0 && s < film.dodgeAt) i = 0;
  write($('n-fuel'), `${run.fuel[i].toFixed(2)} kg`);

  // a ruler: the largest round length that fits into 150 pixels
  const most = 150*pixel*d, ten = 10**Math.floor(Math.log10(most)), length = [5, 2, 1].find(n => n*ten <= most)*ten;
  $('scale').firstElementChild.style.width = `${(length/(pixel*d)).toFixed(0)}px`;
  write($('scale').lastElementChild, distance(length).replace('.00', '').replace('.0', ''));

  $('seek').value = s;
  $('seek').setAttribute('aria-valuetext', `${head}, ${clock(t)}`);
  paintCurve(s);
}

// the line under the film shows how far the satellite is from its planned orbit
function paintCurve(s) {
  const canvas = $('curve'), c = canvas.getContext('2d'), w = canvas.width, h = canvas.height, x = second => second/film.length*w;
  c.clearRect(0, 0, w, h);
  const top = Math.max(...film.offs), y = off => h - 2*ratio - (h - 8*ratio)*Math.sqrt(off/top);
  const shape = new Path2D();
  shape.moveTo(0, h);
  film.offs.forEach((off, i) => shape.lineTo(i/(film.offs.length - 1)*w, y(off)));
  shape.lineTo(w, h);
  c.fillStyle = 'rgba(143,233,238,.13)'; c.fill(shape);
  c.fillStyle = 'rgba(255,255,255,.14)'; c.fillRect(0, h - 2*ratio, w, 2*ratio);
  c.save(); c.beginPath(); c.rect(0, 0, x(s), h); c.clip();
  c.fillStyle = 'rgba(143,233,238,.42)'; c.fill(shape);
  c.fillStyle = SIG; c.fillRect(0, h - 2*ratio, w, 2*ratio);
  c.restore();
  for (const mark of film.marks) { c.fillStyle = mark.tone === 'find' ? FIND : mark.tone === 'sig' ? SIG : '#f2f7f5'; c.beginPath(); c.arc(x(mark.s), h - 1*ratio, 3.4*ratio, 0, 7); c.fill(); }
  c.fillStyle = '#fff'; c.fillRect(x(s) - ratio, 0, 2*ratio, h);
}


// ---------- playing ----------

let s = 0, playing = !calm, pace = 1, old = 0, stale = true, slow = 0, frames = 0;
const runs = [];

function play(on) { playing = on; $('play').classList.toggle('paused', !on); $('play').setAttribute('aria-label', on ? 'Pause' : 'Play'); }

function open(index) {
  load(runs[index]);
  film.offs = Array.from({length: 240}, (_, i) => { const t = film.time(i/239*film.length); return between(run.time, run.satellite, t).r.distanceTo(between(run.time, run.planned, t).r); });
  Object.assign(user, {yaw: 0, pitch: 0, zoom: 1});
  s = calm ? film.passAt : 0; said = ''; stale = true;
  $('seek').max = film.length;
  [...$('runs').children].forEach((button, i) => button.setAttribute('aria-pressed', i === index));
  $('marks').replaceChildren(...film.marks.map(mark => { const li = document.createElement('li'); li.textContent = mark.text; li.style.left = `${mark.s/film.length*100}%`; return li; }));
  tidy();
}

// hide the words under the line that would run into each other
function tidy() {
  let end = -99;
  for (const li of $('marks').children) { li.hidden = false; const box = li.getBoundingClientRect(); li.hidden = box.left < end + 8; if (!li.hidden) end = box.right; }
}

function resize() {
  width = innerWidth; height = innerHeight;
  renderer.setPixelRatio(ratio); renderer.setSize(width, height, false);
  camera.aspect = width/height;
  screen.value.set(width, height);
  $('curve').width = $('curve').clientWidth*ratio; $('curve').height = $('curve').clientHeight*ratio;
  if (film) tidy();
  stale = true;
}

function tick(now) {
  requestAnimationFrame(tick);
  const passed = Math.min((now - old)/1000, .1); old = now;
  if (playing) {
    s += passed*pace;
    if (s >= film.length) { s = film.length; play(false); }
    stale = true;
    // a slow computer gets fewer pixels, so that it still moves smoothly
    slow += passed; frames++;
    if (frames === 45) { if (slow/frames > .030 && ratio > .6) { ratio *= .8; resize(); } slow = frames = 0; }
  }
  if (stale) { stale = false; draw(s); }
}

const togglePlay = () => { if (!playing && s >= film.length) s = 0; play(!playing); stale = true; };
$('play').onclick = togglePlay;
$('pace').onclick = () => { pace = {1: 2, 2: .5, .5: 1}[pace]; $('pace').textContent = `${pace === .5 ? '½' : pace}×`; };
$('seek').oninput = event => { s = +event.target.value; stale = true; };
$('seek').step = .01;

// drag to turn, scroll or pinch to zoom, double-click to give the camera back
const fingers = new Map(), view = $('view');
view.onpointerdown = event => { view.setPointerCapture(event.pointerId); fingers.set(event.pointerId, [event.clientX, event.clientY]); };
view.onpointerup = view.onpointercancel = event => fingers.delete(event.pointerId);
view.onpointermove = event => {
  if (!fingers.has(event.pointerId)) return;
  const spread = () => { const [a, b] = [...fingers.values()]; return Math.hypot(a[0] - b[0], a[1] - b[1]); };
  const [x, y] = fingers.get(event.pointerId), before = fingers.size === 2 ? spread() : 0;
  fingers.set(event.pointerId, [event.clientX, event.clientY]);
  if (fingers.size === 2) user.zoom = clamp(user.zoom*before/Math.max(spread(), 1), 1e-5, 1e5);
  else { user.yaw -= (event.clientX - x)*.28; user.pitch += (event.clientY - y)*.22; }
  stale = true;
};
view.addEventListener('wheel', event => { event.preventDefault(); user.zoom = clamp(user.zoom*Math.exp(event.deltaY*(event.deltaMode ? .05 : .0014)), 1e-5, 1e5); stale = true; }, {passive: false});
view.ondblclick = () => { Object.assign(user, {yaw: 0, pitch: 0, zoom: 1}); stale = true; };
addEventListener('keydown', event => {
  if (event.target.closest('input, button') && event.key === ' ') return;
  if (event.key === ' ') togglePlay();
  else if (event.key === 'ArrowRight' && event.target !== $('seek')) s = Math.min(s + 2, film.length);
  else if (event.key === 'ArrowLeft' && event.target !== $('seek')) s = Math.max(s - 2, 0);
  else return;
  event.preventDefault(); stale = true;
});
addEventListener('resize', resize);


// ---------- starting ----------

function addRun(next, select) {
  runs.push(next);
  const button = document.createElement('button'), index = runs.length - 1;
  button.textContent = next.name;
  button.onclick = () => { $('own').hidden = true; open(index); play(!calm); };
  $('runs').append(button);
  if (select) button.click();
}

// with the API running, you can set up your own encounter
async function offerYourOwn() {
  const answer = await fetch('../').then(reply => reply.json()).catch(() => null);
  if (!answer?.message) return;
  const button = document.createElement('button'), form = $('own');
  button.textContent = 'Make your own';
  button.className = 'own';
  button.onclick = () => { form.hidden = !form.hidden; };
  $('runs').after(button);
  $('runs').append(button);
  for (const label of form.querySelectorAll('label')) {
    const input = label.querySelector('input'), show = () => { label.querySelector('output').textContent = input.value + input.dataset.unit; };
    input.oninput = show; show();
  }
  form.onsubmit = async event => {
    event.preventDefault();
    const go = form.querySelector('button'), wish = Object.fromEntries(new FormData(form));
    go.disabled = true; go.textContent = 'Planning';
    try {
      const reply = await fetch(`../replay?${new URLSearchParams(wish)}`);
      if (!reply.ok) throw new Error(reply.status);
      const mine = {name: `${wish.angle}° at ${wish.height} km`, text: `Your own encounter, ${wish.warning} minutes ahead.`, ...await reply.json()};
      form.hidden = true;
      runs.push(mine);
      open(runs.length - 1); play(!calm);
      button.setAttribute('aria-pressed', true);
      go.textContent = 'Plan and fly it';
    } catch { go.textContent = 'That did not work. Try again'; }
    go.disabled = false;
  };
}

ratio = Math.min(devicePixelRatio || 1, 2);
fetch('runs.json').then(reply => reply.json()).then(recorded => {
  recorded.forEach(next => addRun(next));
  resize(); open(0); play(!calm); tidy();
  THREE.DefaultLoadingManager.onLoad = () => { stale = true; };
  requestAnimationFrame(now => { old = now; tick(now); $('wait').classList.add('gone'); });
  offerYourOwn();
}).catch(error => { $('wait').textContent = 'The recorded runs could not be loaded.'; throw error; });

// for the tests, and for taking pictures of one moment
window.visualizer = {show(index, second, camera = {}) { play(false); open(index); s = second; Object.assign(user, camera); draw(s); return at; }, runs, at, film: () => film, freeze(newRatio) { ratio = newRatio; resize(); }};
