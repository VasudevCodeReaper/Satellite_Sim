// Lines that keep the same width on the screen, however far away they are. Every point has its own strength.
import * as THREE from './vendor/three.min.js';

export const screen = {value: new THREE.Vector2(1, 1)};

export function makeLine(points, color, width) {
  const values = new Float32Array(points*4), buffer = new THREE.InstancedInterleavedBuffer(values, 4);
  buffer.setUsage(THREE.DynamicDrawUsage);
  const geometry = new THREE.InstancedBufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute([0, -1, 0, 1, -1, 0, 0, 1, 0, 1, 1, 0], 3));
  geometry.setAttribute('from', new THREE.InterleavedBufferAttribute(buffer, 4, 0));
  geometry.setAttribute('to', new THREE.InterleavedBufferAttribute(buffer, 4, 4));
  geometry.setIndex([0, 1, 2, 2, 1, 3]);

  const mesh = new THREE.Mesh(geometry, new THREE.ShaderMaterial({
    uniforms: {screen, color: {value: new THREE.Color(color)}, width: {value: width}, opacity: {value: 1}},
    vertexShader: `
      #include <common>
      #include <logdepthbuf_pars_vertex>
      attribute vec4 from, to;
      uniform vec2 screen;
      uniform float width;
      varying float strength, side;
      void main() {
        vec4 a = modelViewMatrix*vec4(from.xyz, 1.), b = modelViewMatrix*vec4(to.xyz, 1.);
        float edge = -.00002;                               // cut off what is behind the camera
        if (a.z > edge && b.z < edge) a = mix(a, b, (a.z - edge)/(a.z - b.z));
        else if (b.z > edge && a.z < edge) b = mix(b, a, (b.z - edge)/(b.z - a.z));
        vec4 p = projectionMatrix*a, q = projectionMatrix*b;
        vec2 along = (q.xy/q.w - p.xy/p.w)*screen;
        along /= max(length(along), .0001);
        gl_Position = mix(p, q, position.x);
        gl_Position.xy += vec2(-along.y, along.x)*position.y*(width + 1.)/screen*gl_Position.w;
        strength = mix(from.w, to.w, position.x);
        side = position.y*(width + 1.);
        #include <logdepthbuf_vertex>
      }`,
    fragmentShader: `
      #include <common>
      #include <logdepthbuf_pars_fragment>
      uniform vec3 color;
      uniform float width, opacity;
      varying float strength, side;
      void main() {
        #include <logdepthbuf_fragment>
        gl_FragColor = vec4(color, opacity*strength*clamp(width + 1. - abs(side), 0., 1.));
        #include <colorspace_fragment>
      }`,
    transparent: true, depthWrite: false, side: THREE.DoubleSide
  }));
  mesh.frustumCulled = false;
  geometry.instanceCount = 0;
  return {
    mesh, points,
    set(i, x, y, z, strength) { values[4*i] = x; values[4*i + 1] = y; values[4*i + 2] = z; values[4*i + 3] = strength; },
    show(opacity, count = points) {
      mesh.visible = opacity > .004;
      mesh.material.uniforms.opacity.value = opacity;
      geometry.instanceCount = Math.max(count - 1, 0);
      buffer.needsUpdate = true;
    }
  };
}
