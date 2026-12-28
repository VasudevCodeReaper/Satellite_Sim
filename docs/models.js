// The satellite and the debris, built from simple shapes. Everything in here is in metres.
import * as THREE from './vendor/three.min.js';

// the same "random" numbers every time, so the models always look the same
let seed = 7;
const random = () => (seed = (seed*16807)%2147483647)/2147483647;

// textures are painted on a canvas, so there are no extra files to load
function paint(width, height, draw, color = true) {
  const canvas = document.createElement('canvas');
  canvas.width = width; canvas.height = height;
  draw(canvas.getContext('2d'), width, height);
  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.anisotropy = 8;
  if (color) texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

const crinkles = paint(256, 256, (c, w, h) => {
  c.fillStyle = '#808080'; c.fillRect(0, 0, w, h);
  for (let i = 0; i < 900; i++) {
    const x = random()*w, y = random()*h, s = 6 + random()*26, grey = Math.round(60 + random()*140);
    c.fillStyle = `rgba(${grey},${grey},${grey},.5)`;
    c.beginPath(); c.moveTo(x, y); c.lineTo(x + (random() - .5)*s*2, y + (random() - .5)*s*2); c.lineTo(x + (random() - .5)*s*2, y + (random() - .5)*s*2); c.fill();
  }
}, false);

const solarCells = paint(512, 384, (c, w, h) => {
  c.fillStyle = '#aab6c4'; c.fillRect(0, 0, w, h);
  const columns = 12, rows = 8, a = w/columns, b = h/rows;
  for (let i = 0; i < columns; i++) for (let j = 0; j < rows; j++) {
    const shade = random();
    const fill = c.createLinearGradient(i*a, j*b, (i + 1)*a, (j + 1)*b);
    fill.addColorStop(0, `rgb(${14 + shade*10},${28 + shade*16},${74 + shade*34})`);
    fill.addColorStop(1, `rgb(${22 + shade*14},${46 + shade*20},${112 + shade*40})`);
    c.fillStyle = fill; c.fillRect(i*a + 1.5, j*b + 1.5, a - 3, b - 3);
    c.fillStyle = 'rgba(190,210,235,.35)';
    for (let k = 1; k < 4; k++) c.fillRect(i*a + 1.5, j*b + k*b/4, a - 3, 1);
  }
});

// white radiator panels with their seams, screws and a hatch
const panels = paint(256, 256, (c, w, h) => {
  c.fillStyle = '#e6e9ea'; c.fillRect(0, 0, w, h);
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) { c.fillStyle = `rgba(120,132,142,${.04 + random()*.2})`; c.fillRect(i*64 + 2, j*64 + 2, 60, 60); }
  c.strokeStyle = '#7d8890'; c.lineWidth = 2;
  for (let i = 0; i <= 4; i++) { c.beginPath(); c.moveTo(i*64, 0); c.lineTo(i*64, h); c.moveTo(0, i*64); c.lineTo(w, i*64); c.stroke(); }
  c.fillStyle = '#5d676e';
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) for (const [x, y] of [[8, 8], [56, 8], [8, 56], [56, 56]]) c.fillRect(i*64 + x - 1, j*64 + y - 1, 3, 3);
  c.fillStyle = '#2a3036'; c.fillRect(72, 136, 48, 48);
  c.fillStyle = '#c9a04a'; c.fillRect(140, 72, 40, 16);
});

// the back of the solar wings: a frame of light ribs with cables
const ribs = paint(256, 256, (c, w, h) => {
  c.fillStyle = '#8f8a7c'; c.fillRect(0, 0, w, h);
  c.strokeStyle = '#cfc9b8'; c.lineWidth = 7;
  for (let i = 0; i <= 4; i++) { c.beginPath(); c.moveTo(i*64, 0); c.lineTo(i*64, h); c.moveTo(0, i*64); c.lineTo(w, i*64); c.stroke(); }
  c.lineWidth = 3; c.strokeStyle = '#6e6a5f';
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) { c.beginPath(); c.moveTo(i*64, j*64); c.lineTo(i*64 + 64, j*64 + 64); c.moveTo(i*64 + 64, j*64); c.lineTo(i*64, j*64 + 64); c.stroke(); }
  c.strokeStyle = '#c0562f'; c.lineWidth = 4; c.beginPath(); c.moveTo(0, 128); c.bezierCurveTo(80, 118, 170, 140, 256, 128); c.stroke();
});

const rocketSkin = paint(1024, 512, (c, w, h) => {
  c.fillStyle = '#c9cbc8'; c.fillRect(0, 0, w, h);
  c.fillStyle = '#2b2f33'; c.fillRect(0, h*.36, w, h*.05); c.fillRect(0, h*.9, w, h*.1);
  for (let i = 0; i < 8; i++) { c.fillStyle = 'rgba(70,74,78,.5)'; c.fillRect(i*w/8, 0, 2, h); }
  for (let i = 0; i < 6; i++) { c.fillStyle = 'rgba(70,74,78,.4)'; c.fillRect(0, i*h/6, w, 2); }
  for (let i = 0; i < 420; i++) {                                  // years of dirt, streaking down from the engine
    const x = random()*w, y = random()*h, length = 20 + random()*150;
    const streak = c.createLinearGradient(0, y, 0, y + length);
    streak.addColorStop(0, `rgba(${60 + random()*40},${48 + random()*20},38,${.05 + random()*.22})`); streak.addColorStop(1, 'rgba(60,50,40,0)');
    c.fillStyle = streak; c.fillRect(x, y, 1 + random()*9, length);
  }
  const burn = c.createLinearGradient(0, h, 0, h*.62);
  burn.addColorStop(0, 'rgba(18,14,12,.85)'); burn.addColorStop(1, 'rgba(18,14,12,0)');
  c.fillStyle = burn; c.fillRect(0, h*.62, w, h*.38);
});

const glow = paint(128, 128, (c, w) => {
  const fade = c.createRadialGradient(w/2, w/2, 0, w/2, w/2, w/2);
  fade.addColorStop(0, 'rgba(255,255,255,1)'); fade.addColorStop(.18, 'rgba(255,255,255,.55)'); fade.addColorStop(.5, 'rgba(255,255,255,.12)'); fade.addColorStop(1, 'rgba(255,255,255,0)');
  c.fillStyle = fade; c.fillRect(0, 0, w, w);
});

const metal = (color, roughness = .4, metalness = .9, extra = {}) => new THREE.MeshStandardMaterial({color, roughness, metalness, ...extra});
const gold = metal(0xf4b04c, .3, 1, {bumpMap: crinkles, bumpScale: 1.6});
const white = metal(0xe9ecec, .55, .05), panel = metal(0xffffff, .5, .15, {map: panels}), dark = metal(0x23272b, .5, .6), silver = metal(0xb9c0c6, .3, .95);

function part(parent, geometry, material, x = 0, y = 0, z = 0) {
  const mesh = new THREE.Mesh(geometry, material);
  mesh.position.set(x, y, z);
  parent.add(mesh);
  return mesh;
}
const rod = (parent, from, to, radius, material) => {
  const a = new THREE.Vector3(...from), b = new THREE.Vector3(...to);
  const mesh = part(parent, new THREE.CylinderGeometry(radius, radius, a.distanceTo(b), 10), material);
  mesh.position.copy(a).lerp(b, .5);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), b.clone().sub(a).normalize());
  return mesh;
};
const bowl = (radius, depth) => new THREE.LatheGeometry(Array.from({length: 17}, (_, i) => new THREE.Vector2(radius*i/16, depth*(i/16)**2)), 48);

// x is the direction of flight, y points sideways along the wings, z points away from the Earth
export function makeSatellite() {
  const model = new THREE.Group();

  part(model, new THREE.BoxGeometry(1.9, 1.7, 2.3), gold);
  part(model, new THREE.BoxGeometry(2, 1.8, .1), panel, 0, 0, 1.2);
  part(model, new THREE.BoxGeometry(2, 1.8, .1), silver, 0, 0, -1.2);
  part(model, new THREE.BoxGeometry(.06, 1.3, 1.7), panel, .98, 0, 0);
  part(model, new THREE.BoxGeometry(.06, 1.1, 1.3), dark, -.98, 0, .1);
  part(model, new THREE.CylinderGeometry(.2, .32, .34, 24, 1, true), metal(0x6a6460, .4, .9, {side: THREE.DoubleSide}), -1.12, 0, -.75).rotation.z = Math.PI/2;
  part(model, new THREE.BoxGeometry(1.3, .06, 1.5), dark, 0, -.88, 0);
  part(model, new THREE.BoxGeometry(1.3, .06, 1.5), dark, 0, .88, 0);

  // the dish looks down at the Earth
  const dish = new THREE.Group();
  part(dish, bowl(.95, .32), metal(0xf2f4f4, .45, .1, {side: THREE.DoubleSide})).rotation.x = -Math.PI/2;
  for (const turn of [0, 2.1, 4.2]) rod(dish, [.7*Math.cos(turn), .7*Math.sin(turn), -.18], [0, 0, -.85], .018, silver);
  part(dish, new THREE.CylinderGeometry(.09, .13, .18, 16), dark, 0, 0, -.85).rotation.x = Math.PI/2;
  dish.position.set(.35, 0, -1.55);
  model.add(dish);
  rod(model, [.35, 0, -1.2], [.35, 0, -1.6], .09, silver);

  // a camera, two star trackers and an antenna
  part(model, new THREE.CylinderGeometry(.24, .28, .6, 24), dark, -.6, .35, -1.45).rotation.x = Math.PI/2;
  part(model, new THREE.CylinderGeometry(.12, .16, .35, 16), white, -.55, .5, 1.4).rotation.x = Math.PI/2 - .5;
  part(model, new THREE.CylinderGeometry(.12, .16, .35, 16), white, -.55, -.5, 1.4).rotation.x = Math.PI/2 + .5;
  rod(model, [.6, 0, 1.2], [.9, 0, 2.6], .02, silver);

  // two wings of three panels each. they turn around the y axis, to face the sun
  const wings = new THREE.Group();
  const front = metal(0x9fb2d6, .32, .25, {map: solarCells}), back = metal(0xffffff, .7, .1, {map: ribs});
  for (const side of [-1, 1]) {
    rod(wings, [0, side*.85, 0], [0, side*1.6, 0], .06, silver);
    rod(wings, [0, side*1.6, 0], [.95, side*2.05, 0], .035, silver);
    rod(wings, [0, side*1.6, 0], [-.95, side*2.05, 0], .035, silver);
    for (let i = 0; i < 3; i++) {
      const panel = part(wings, new THREE.BoxGeometry(2.3, 2.05, .05), [silver, silver, silver, silver, front, back], 0, side*(3.1 + i*2.13), 0);
      panel.castShadow = false;
    }
  }
  model.add(wings);

  // the thruster flame. it always points away from where the burn pushes the satellite
  const flame = new THREE.Group();
  const fire = (radius, length, color, opacity) => {
    const mesh = part(flame, new THREE.ConeGeometry(radius, length, 24, 1, true).translate(0, -length/2, 0), new THREE.ShaderMaterial({
      uniforms: {color: {value: new THREE.Color(color)}, power: {value: 0}, size: {value: length}, opacity: {value: opacity}},
      vertexShader: '#include <common>\n#include <logdepthbuf_pars_vertex>\nvarying float far; varying float edge; uniform float size;\nvoid main(){ far = -position.y/size; vec4 p = modelViewMatrix*vec4(position,1.); edge = abs(dot(normalize(normalMatrix*normal),normalize(-p.xyz))); gl_Position = projectionMatrix*p;\n#include <logdepthbuf_vertex>\n}',
      fragmentShader: '#include <common>\n#include <logdepthbuf_pars_fragment>\nvarying float far; varying float edge; uniform vec3 color; uniform float power, opacity;\nvoid main(){\n#include <logdepthbuf_fragment>\n gl_FragColor = vec4(color, opacity*power*pow(1.-far,1.6)*pow(edge,1.3)); }',
      transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide
    }));
    return mesh;
  };
  const flames = [fire(1.7, 9, '#5fb8ff', .5), fire(.8, 6, '#bfe9ff', .9)];
  const flash = new THREE.Sprite(new THREE.SpriteMaterial({map: glow, color: '#bfe6ff', transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, opacity: 0}));
  flash.scale.setScalar(6);
  flame.add(flash);
  model.add(flame);

  const down = new THREE.Vector3(0, 1, 0);
  return {
    model, wings, span: 15,
    // push: direction of the burn in the model's own axes. power: 0 is off, 1 is full
    burn(push, power, flicker) {
      flame.visible = power > .01;
      if (!flame.visible) return;
      flame.quaternion.setFromUnitVectors(down, push);
      flame.position.copy(push).multiplyScalar(-1.1);
      flames.forEach((mesh, i) => { mesh.material.uniforms.power.value = power; mesh.scale.set(1, (.75 + .25*power)*(1 + .08*Math.sin(flicker*(37 + 11*i))), 1); });
      flash.material.opacity = .8*power;
    }
  };
}

// the upper stage of an old rocket: dead, dirty and tumbling
export function makeDebris() {
  const model = new THREE.Group();
  const skin = metal(0xffffff, .62, .25, {map: rocketSkin, bumpMap: crinkles, bumpScale: .6});
  part(model, new THREE.CylinderGeometry(1.35, 1.35, 5.4, 64, 1, true), skin);
  part(model, new THREE.SphereGeometry(1.35, 48, 16, 0, Math.PI*2, 0, Math.PI/2), metal(0x9a9d9b, .6, .4)).position.y = 2.7;
  part(model, new THREE.SphereGeometry(1.35, 48, 16, 0, Math.PI*2, 0, Math.PI/2), metal(0x55504a, .7, .5)).position.y = -2.7;
  model.children[1].scale.y = .4;
  model.children[2].rotation.x = Math.PI;
  model.children[2].scale.y = .7;

  // the ring that once held the cargo, with a piece torn out
  part(model, new THREE.CylinderGeometry(1.0, 1.36, .9, 48, 1, true, 0, 5.1), metal(0x3a3d40, .6, .7, {side: THREE.DoubleSide}), 0, 3.35, 0);
  for (const [turn, bend] of [[5.2, .5], [5.6, -.7], [6.0, .9]]) {
    const strip = part(model, new THREE.BoxGeometry(.3, 1.2, .03), metal(0x6b6f72, .5, .8), 1.12*Math.sin(turn), 3.5, 1.12*Math.cos(turn));
    strip.rotation.set(bend, turn, bend*.6);
  }

  // the engine
  const bell = Array.from({length: 20}, (_, i) => new THREE.Vector2(.2 + .75*Math.sqrt(i/19), -1.7*i/19));
  part(model, new THREE.LatheGeometry(bell, 48), metal(0x4b4441, .45, .9, {side: THREE.DoubleSide}), 0, -3.9, 0);
  part(model, new THREE.CylinderGeometry(.32, .32, .6, 24), dark, 0, -3.8, 0);
  for (let i = 0; i < 4; i++) {
    const turn = i*Math.PI/2 + .4;
    part(model, new THREE.SphereGeometry(.36, 24, 16), i%2 ? gold : silver, .95*Math.cos(turn), -3.75, .95*Math.sin(turn));
    rod(model, [.9*Math.cos(turn + .6), -3.2, .9*Math.sin(turn + .6)], [.35*Math.cos(turn + .6), -4.3, .35*Math.sin(turn + .6)], .05, silver);
  }
  return {model, span: 9.5};
}

// a small jagged piece, for the other debris
export function shard() {
  const geometry = new THREE.IcosahedronGeometry(1, 0), at = geometry.attributes.position;
  for (let i = 0; i < at.count; i++) {
    const wobble = .65 + .7*Math.abs(Math.sin(at.getX(i)*12.9 + at.getY(i)*78.2 + at.getZ(i)*37.7));
    at.setXYZ(i, at.getX(i)*wobble*1.5, at.getY(i)*wobble*.55, at.getZ(i)*wobble);
  }
  geometry.computeVertexNormals();
  return geometry;
}

export {glow};
