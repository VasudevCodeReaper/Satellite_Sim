// The Earth, its air, the sun and the stars. Everything in here is in kilometres, with the Earth in the middle.
import * as THREE from './vendor/three.min.js';
import {glow} from './models.js';

export const EARTH = 6378.137;

const noise = `
float hash(vec3 p) { p = fract(p*.3183099 + .1); p *= 17.; return fract(p.x*p.y*p.z*(p.x + p.y + p.z)); }
float noise(vec3 x) {
  vec3 i = floor(x), f = fract(x); f = f*f*(3. - 2.*f);
  return mix(mix(mix(hash(i), hash(i + vec3(1,0,0)), f.x), mix(hash(i + vec3(0,1,0)), hash(i + vec3(1,1,0)), f.x), f.y),
             mix(mix(hash(i + vec3(0,0,1)), hash(i + vec3(1,0,1)), f.x), mix(hash(i + vec3(0,1,1)), hash(i + vec3(1,1,1)), f.x), f.y), f.z);
}
float layers(vec3 p, int n) { float sum = 0., size = .5; for (int i = 0; i < n; i++) { sum += size*noise(p); p = p*2.03 + 7.1; size *= .5; } return sum; }`;

const vertexShader = `
#include <common>
#include <logdepthbuf_pars_vertex>
varying vec3 place;
void main() {
  vec4 world = modelMatrix*vec4(position, 1.);
  place = world.xyz;
  gl_Position = projectionMatrix*viewMatrix*world;
  #include <logdepthbuf_vertex>
}`;

const ground = `
#include <common>
#include <logdepthbuf_pars_fragment>
varying vec3 place;
uniform sampler2D day, night, clouds;
uniform vec3 eye, sun;
uniform float spin, pixel, rush;
${noise}

// a photo that is seen from very close would show square pixels. this draws a smooth curve through them
vec3 look(sampler2D map, vec2 uv, float level) {
  float whole = floor(max(level, 0.));
  if (level > 1.) return textureLod(map, uv, level).rgb;
  vec2 size = vec2(textureSize(map, int(whole))), at = uv*size - .5, i = floor(at), f = at - i;
  vec2 a = f*f, b = a*f, w0 = (1. - f)*(1. - f)*(1. - f)/6., w1 = (4. - 6.*a + 3.*b)/6., w3 = b/6., w2 = 1. - w0 - w1 - w3;
  vec2 g0 = w0 + w1, g1 = w2 + w3, h0 = (i - .5 + w1/g0)/size, h1 = (i + 1.5 + w3/g1)/size;
  return g0.y*(g0.x*textureLod(map, vec2(h0.x, h0.y), whole).rgb + g1.x*textureLod(map, vec2(h1.x, h0.y), whole).rgb)
       + g1.y*(g0.x*textureLod(map, vec2(h0.x, h1.y), whole).rgb + g1.x*textureLod(map, vec2(h1.x, h1.y), whole).rgb);
}

void main() {
  #include <logdepthbuf_fragment>
  vec3 n = normalize(place), toEye = eye - place;
  float far = length(toEye);
  vec3 v = toEye/far;
  float facing = max(dot(n, v), .015), high = dot(n, sun);

  // the same spot in latitude and longitude, on a globe that has turned by "spin"
  float c = cos(spin), s = sin(spin);
  vec3 g = vec3(c*n.x + s*n.y, c*n.y - s*n.x, n.z);
  vec2 uv = vec2(atan(g.y, g.x)/6.2831853 + .5, asin(clamp(g.z, -1., 1.))/3.1415927 + .5);
  float covers = far*pixel/sqrt(facing);                    // km of ground in one pixel
  float level = max(log2(covers/9.8), 0.) + rush;

  // up close the photos run out of detail, so some is made up: ragged edges for coasts and clouds
  float close = smoothstep(9., 2.5, covers)*(1. - min(rush, 1.)), fine = .47;
  vec2 ragged = vec2(0.);
  if (close > 0.) {
    ragged = close*(vec2(layers(g*230., 5), layers(g*230. + 31., 5)) - .47)/vec2(4096., 2048.);
    fine = layers(g*700. + 11., 5);
  }
  vec3 photo = look(day, uv + ragged*3., level), dark = look(night, uv + ragged*2., level);
  float cloud = smoothstep(.03, .8, look(clouds, uv + ragged*9., level).r);
  cloud = clamp(cloud + close*(fine - .47)*1.1*smoothstep(0., .3, cloud)*(1.2 - cloud), 0., 1.);

  float light = clamp(high*1.3 + .04, 0., 1.);
  float water = smoothstep(.02, .07, photo.b - photo.r)*smoothstep(.3, .15, photo.r);
  vec3 lit = pow(photo, vec3(.86))*1.35*light;
  lit += water*vec3(1., .88, .7)*pow(max(dot(reflect(-sun, n), v), 0.), 110.)*.42*(1. - cloud)*smoothstep(0., .1, high);
  lit = mix(lit, vec3(1.02, 1.02, 1.04)*(.05 + light), cloud*.88);

  float city = max(dark.r - dark.b*.7, 0.);
  vec3 unlit = dark*vec3(.42, .55, .6) + city*vec3(3.4, 2.1, 1.1)*mix(1., .35 + 1.3*noise(g*2600.), close);
  unlit = mix(unlit, unlit*.35 + vec3(.012, .026, .034), cloud*.75);

  float dusk = exp(-pow(high*8., 2.));
  vec3 color = mix(unlit, lit, smoothstep(-.1, .1, high)) + dusk*vec3(.26, .10, .04)*(.12 + cloud*.7);

  // the air in between gets thicker towards the edge
  vec3 air = mix(vec3(.02, .075, .10), vec3(.40, .66, 1.), smoothstep(-.1, .4, high)) + dusk*vec3(.30, .12, .04);
  color = mix(color, air, .06*smoothstep(-.1, .3, high) + .82*pow(1. - facing, 4.));
  gl_FragColor = vec4(1.08*(1. - exp(-1.5*color)), 1.);      // like film, it never burns out
}`;

const air = `
#include <common>
#include <logdepthbuf_pars_fragment>
varying vec3 place;
uniform vec3 eye, sun;
uniform float thick;
void main() {
  #include <logdepthbuf_fragment>
  vec3 d = normalize(place - eye), nearest = eye - d*dot(eye, d);   // where this line of sight comes closest to the Earth
  float away = length(nearest), h = max(away - ${EARTH.toFixed(3)}, 0.)/thick, high = dot(nearest/away, sun);
  float day = smoothstep(-.12, .3, high), dusk = exp(-pow((high + .05)*5., 2.));
  vec3 color = mix(vec3(.05, .22, .24), vec3(.42, .70, 1.), day)*exp(-h)*1.05;
  color += dusk*mix(vec3(1., .40, .12), vec3(.22, .40, .85), smoothstep(.2, 2.6, h))*exp(-h*.75);
  gl_FragColor = vec4(color, 1.);
}`;

export function makeSpace(renderer) {
  const space = new THREE.Group();
  const shared = {eye: {value: new THREE.Vector3()}, sun: {value: new THREE.Vector3(1, 0, 0)}};

  const loader = new THREE.TextureLoader();
  const map = file => { const t = loader.load(file); t.wrapS = THREE.RepeatWrapping; t.anisotropy = 4; return t; };
  const earth = new THREE.Mesh(new THREE.SphereGeometry(EARTH, 384, 192).rotateX(Math.PI/2), new THREE.ShaderMaterial({
    vertexShader, fragmentShader: ground,
    uniforms: {...shared, day: {value: map('earth-day.webp')}, night: {value: map('earth-night.webp')}, clouds: {value: map('clouds.webp')}, spin: {value: 0}, pixel: {value: .001}, rush: {value: 0}}
  }));
  const sky = new THREE.Mesh(new THREE.SphereGeometry(1, 192, 96), new THREE.ShaderMaterial({
    vertexShader, fragmentShader: air, uniforms: {...shared, thick: {value: 14}},
    side: THREE.BackSide, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending
  }));
  space.add(earth, sky);

  // stars, most of them faint
  let seed = 11;
  const random = () => (seed = (seed*16807)%2147483647)/2147483647;
  const stars = new THREE.Group();
  for (const [count, size] of [[3200, 1.7], [900, 2.5], [160, 4.2]]) {
    const at = [], tint = [];
    for (let i = 0; i < count; i++) {
      const z = 2*random() - 1, turn = 2*Math.PI*random(), flat = Math.sqrt(1 - z*z), bright = .4 + .6*random()**1.5, warm = random();
      at.push(4e5*flat*Math.cos(turn), 4e5*flat*Math.sin(turn), 4e5*z);
      tint.push(bright*(.8 + .2*warm), bright*.9, bright*(1 - .22*warm));
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(at, 3));
    geometry.setAttribute('color', new THREE.Float32BufferAttribute(tint, 3));
    stars.add(new THREE.Points(geometry, new THREE.PointsMaterial({size: size*renderer.getPixelRatio(), sizeAttenuation: false, vertexColors: true, map: glow, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending})));
  }
  const shine = (size, color, opacity) => {
    const sprite = new THREE.Sprite(new THREE.SpriteMaterial({map: glow, color, opacity, sizeAttenuation: false, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending}));
    sprite.scale.setScalar(size);
    return sprite;
  };
  const sunGlow = [shine(.12, '#fffaf0', 1), shine(.5, '#ffdcae', .75), shine(1.5, '#7fb8ff', .22)];
  space.add(stars, ...sunGlow);

  return {
    space, stars,
    // eye: where the camera is. pixel: how wide one pixel is, as an angle. rush: how fast time runs (it blurs the ground)
    update(eye, sun, spin, pixel, rush) {
      shared.eye.value.copy(eye); shared.sun.value.copy(sun);
      Object.assign(earth.material.uniforms.spin, {value: spin}); earth.material.uniforms.pixel.value = pixel; earth.material.uniforms.rush.value = rush;
      const toEdge = Math.sqrt(Math.max(eye.lengthSq() - EARTH**2, 1)), thick = Math.max(13, 5*toEdge*pixel);
      sky.material.uniforms.thick.value = thick;
      sky.scale.setScalar(Math.min(EARTH + 9*thick, Math.max(eye.length() - 40, EARTH + 60)));
      stars.position.copy(eye);
      for (const sprite of sunGlow) sprite.position.copy(sun).multiplyScalar(3e5).add(eye);
    }
  };
}
