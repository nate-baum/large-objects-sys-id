import * as THREE from 'three';
import { OrbitControls } from 'https://cdn.jsdelivr.net/npm/three@0.170.0/examples/jsm/controls/OrbitControls.js';

const data = await (await fetch(`./data/wheelbarrow.json?version=${Date.now()}`)).json();
const scene = new THREE.Scene(); scene.background = new THREE.Color(0x10141b);
const camera = new THREE.PerspectiveCamera(50, innerWidth / innerHeight, 0.01, 1000);
camera.position.set(2.8, 2.2, 2.8);
const renderer = new THREE.WebGLRenderer({ antialias: true }); renderer.setPixelRatio(devicePixelRatio); renderer.setSize(innerWidth, innerHeight); document.querySelector('#scene').append(renderer.domElement);
const controls = new OrbitControls(camera, renderer.domElement); controls.target.set(0, 0, 0.5); controls.update();
scene.add(new THREE.GridHelper(5, 20, 0x526176, 0x293544));
// Display the source Vicon frame (X/Y ground axes, Z up), mapped into Three's Y-up scene.
function sourceAxis(direction, color, name) {
  scene.add(new THREE.ArrowHelper(direction, new THREE.Vector3(), 0.8, color, 0.05, 0.025));
}
sourceAxis(new THREE.Vector3(1, 0, 0), 0xff4444, 'X');
sourceAxis(new THREE.Vector3(0, 0, -1), 0x44ff44, 'Y');
sourceAxis(new THREE.Vector3(0, 1, 0), 0x4488ff, 'Z');
if (!data.alignedFrames) throw new Error('wheelbarrow.json is stale. Run: python viewer/convert_wheelbarrow.py');
const points = new THREE.Group(); const rawPoints = new THREE.Group(); const referencePoints = new THREE.Group(); rawPoints.visible = false; referencePoints.visible = false; scene.add(points, rawPoints, referencePoints);
const alignedGeometry = new THREE.SphereGeometry(0.0075, 8, 6);
const ringCanvas = document.createElement('canvas'); ringCanvas.width = 64; ringCanvas.height = 64;
const ringContext = ringCanvas.getContext('2d'); ringContext.strokeStyle = '#ffffff'; ringContext.lineWidth = 5; ringContext.beginPath(); ringContext.arc(32, 32, 25, 0, Math.PI * 2); ringContext.stroke();
const ringTexture = new THREE.CanvasTexture(ringCanvas);
const ringMaterial = new THREE.SpriteMaterial({ map: ringTexture, transparent: true, depthTest: true });
const body = new THREE.Group(); scene.add(body);
const bodyAxisLength = 0.18;
const bodyAxes = [0xff3333, 0x33dd66, 0x3388ff].map(color => { const mesh = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, bodyAxisLength, 8), new THREE.MeshBasicMaterial({ color })); body.add(mesh); return mesh; });
function makeFrameGroup(length) { const group = new THREE.Group(); const axes = [0xff3333, 0x33dd66, 0x3388ff].map(color => { const mesh = new THREE.Mesh(new THREE.CylinderGeometry(0.003, 0.003, length, 8), new THREE.MeshBasicMaterial({ color })); group.add(mesh); return mesh; }); scene.add(group); return { group, axes, length }; }
const leftFrame = makeFrameGroup(0.18), rightFrame = makeFrameGroup(0.18), averageFrame = makeFrameGroup(0.18), contactFrame = makeFrameGroup(0.18);
const up = new THREE.Vector3(0, 1, 0), bodyOrigin = new THREE.Vector3(), bodyAxis = new THREE.Vector3();
const labels = [];
data.markers.forEach((name, i) => { const mesh = new THREE.Mesh(alignedGeometry, new THREE.MeshBasicMaterial({ color: 0xffffff })); const rawMesh = new THREE.Sprite(ringMaterial); rawMesh.scale.set(0.032, 0.032, 1); const referenceMesh = new THREE.Mesh(alignedGeometry, new THREE.MeshBasicMaterial({ color: 0x3388ff, wireframe: true })); points.add(mesh); rawPoints.add(rawMesh); referencePoints.add(referenceMesh); const label = document.createElement('span'); label.className = 'marker-label'; label.textContent = name; document.body.append(label); labels.push({ mesh, rawMesh, label }); });
data.staticReference.forEach(p => { /* initialized below with the same source-to-Three transform */ });
const timeline = document.querySelector('#timeline'), time = document.querySelector('#time'), play = document.querySelector('#play'), status = document.querySelector('#status');
let labelsVisible = false;
document.querySelector('#labels').onclick = event => { labelsVisible = !labelsVisible; event.currentTarget.textContent = `Labels: ${labelsVisible ? 'On' : 'Off'}`; event.currentTarget.setAttribute('aria-pressed', labelsVisible); labels.forEach(({ label }) => label.style.display = labelsVisible ? 'block' : 'none'); };
document.querySelector('#showRaw').onchange = e => rawPoints.visible = e.target.checked;
document.querySelector('#showAligned').onchange = e => points.visible = e.target.checked;
document.querySelector('#showReference').onchange = e => referencePoints.visible = e.target.checked;
data.staticReference.forEach((p, i) => referencePoints.children[i].position.set(p?.[0] ?? 0, p?.[2] ?? 0, -(p?.[1] ?? 0)));
timeline.max = data.frames.length - 1; let frame = 0, playing = false, last = performance.now();
function updateFrame(frameData, target) { if (!frameData) { target.group.visible = false; return; } target.group.visible = true; target.group.position.set(frameData.origin[0], frameData.origin[2], -frameData.origin[1]); frameData.axes.forEach((axis, i) => { bodyAxis.set(axis[0], axis[2], -axis[1]).normalize(); target.axes[i].position.copy(bodyAxis).multiplyScalar(target.length / 2); target.axes[i].quaternion.setFromUnitVectors(up, bodyAxis); }); }
function show(index) { frame = Math.round(Math.max(0, Math.min(data.frames.length - 1, index))); data.frames[frame].forEach((p, i) => { /* Source Vicon frame is Z-up; Three.js scene is Y-up. */ labels[i].rawMesh.position.set(p?.[0] ?? 0, p?.[2] ?? 0, -(p?.[1] ?? 0)); }); data.alignedFrames[frame].forEach((p, i) => { labels[i].mesh.position.set(p?.[0] ?? 0, p?.[2] ?? 0, -(p?.[1] ?? 0)); }); const bf = data.bodyFrames[frame]; if (bf) { bodyOrigin.set(bf.origin[0], bf.origin[2], -bf.origin[1]); body.position.copy(bodyOrigin); bf.axes.forEach((axis, i) => { bodyAxis.set(axis[0], axis[2], -axis[1]).normalize(); bodyAxes[i].position.copy(bodyAxis).multiplyScalar(bodyAxisLength / 2); bodyAxes[i].quaternion.setFromUnitVectors(up, bodyAxis); }); body.visible = true; } else body.visible = false; updateFrame(data.leftLoadCellFrames[frame], leftFrame); updateFrame(data.rightLoadCellFrames[frame], rightFrame); updateFrame(data.averageLoadCellFrames[frame], averageFrame); updateFrame(data.contactFrames[frame], contactFrame); const missing = data.frames[frame].filter(p => !p || p.some(value => value === null)).length; status.textContent = `frame ${frame + 1} · ${missing} raw missing · body ${bf ? 'valid' : 'invalid'}`; timeline.value = frame; time.textContent = `${(frame / data.fps).toFixed(1)} / ${data.duration.toFixed(1)} s`; }
timeline.oninput = () => show(+timeline.value); document.querySelector('#reset').onclick = () => { playing = false; play.textContent = 'Play'; show(0); controls.reset(); };
play.onclick = () => { playing = !playing; play.textContent = playing ? 'Pause' : 'Play'; };
document.querySelector('#speed').onchange = e => { playbackRate = +e.target.value; }; let playbackRate = 1;
addEventListener('resize', () => { camera.aspect = innerWidth / innerHeight; camera.updateProjectionMatrix(); renderer.setSize(innerWidth, innerHeight); });
function animate(now) { requestAnimationFrame(animate); const dt = (now - last) / 1000; last = now; if (playing) { show(frame + dt * data.fps * playbackRate); if (frame >= data.frames.length - 1) { playing = false; play.textContent = 'Play'; } } labels.forEach(({ mesh, label }) => { const projected = mesh.position.clone().project(camera); label.style.left = `${(projected.x * .5 + .5) * innerWidth}px`; label.style.top = `${(-projected.y * .5 + .5) * innerHeight}px`; label.style.display = labelsVisible && projected.z < 1 ? 'block' : 'none'; }); renderer.render(scene, camera); } show(0); animate(performance.now());
