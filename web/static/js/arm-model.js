// The arm's 3D model: braco_description's URDF and meshes (GET /model/...), the same files RViz and
// Gazebo draw, as a three.js tree. Metres, Z-up, in the URDF's `world` frame (the table surface).
//
// Only what our URDF uses: fixed and revolute joints (mimic too, for the gripper), one COLLADA mesh per visual. Another joint type
// or shape throws, so a change to the model cannot draw a wrong arm in silence.

import * as THREE from "three";
import { ColladaLoader } from "three/addons/loaders/ColladaLoader.js";

const URDF = "model/urdf/braco.urdf";
const PACKAGE = /^package:\/\/braco_description\//;

let loading = null;      // { robot, meshes }: parsed once, reused when the Arm page is opened again
let listeners = [];      // progress callbacks of the pages waiting for it
let progress = [0, 0];

function children(el, tag) {
  return [...el.children].filter((c) => c.tagName === tag);
}

function numbers(text, fallback) {
  return text ? text.trim().split(/\s+/).map(Number) : fallback;
}

// <origin xyz rpy> on an object: rpy is fixed-axis roll, pitch, yaw = Rz * Ry * Rx
function applyOrigin(object, el) {
  const [origin] = children(el, "origin");
  object.position.set(...numbers(origin?.getAttribute("xyz"), [0, 0, 0]));
  object.rotation.set(...numbers(origin?.getAttribute("rpy"), [0, 0, 0]), "ZYX");
}

async function fetchText(url) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(`${url}: HTTP ${r.status}`);
  return r.text();
}

function visualsOf(link) {
  return children(link, "visual").map((visual) => {
    const shape = children(visual, "geometry")[0].firstElementChild;
    if (shape.tagName !== "mesh") throw new Error(`URDF shape <${shape.tagName}> is not supported`);
    return {
      visual,
      url: shape.getAttribute("filename").replace(PACKAGE, "model/"),
      scale: numbers(shape.getAttribute("scale"), [1, 1, 1]),
    };
  });
}

function report(done, total) {
  progress = [done, total];
  listeners.forEach((f) => f(done, total));
}

async function load() {
  const robot = new DOMParser().parseFromString(await fetchText(URDF), "application/xml").documentElement;
  if (robot.tagName !== "robot") throw new Error(`${URDF} is not a URDF`);
  const urls = [...new Set(children(robot, "link").flatMap(visualsOf).map((v) => v.url))];
  const meshes = new Map();
  const loader = new ColladaLoader();
  report(0, urls.length);
  // Downloaded together, parsed one by one: each parse blocks the page, a fetch between them lets it breathe
  await Promise.all(urls.map(async (url) => {
    const text = await fetchText(url);
    await new Promise((resolve) => { setTimeout(resolve); });
    // Without the up axis the loader keeps the mesh as drawn, like RViz: the URDF's origin places it.
    // With it, every Z_UP file is turned to Y-up (and logs a warning).
    const { scene } = loader.parse(text.replace(/<up_axis>.*?<\/up_axis>/, ""), url.slice(0, url.lastIndexOf("/") + 1));
    meshes.set(url, scene);
    report(meshes.size, urls.length);
  }));
  return { robot, meshes };
}

// Resolves to { root, links, joints }: root is the `world` link, links by name, joints by name with
// setAngle(rad), which also turns the joints that mimic it, and its limits { lower, upper } (rad). onProgress(done, total) counts the meshes.
export async function loadArmModel(onProgress = () => {}) {
  if (!loading) {
    loading = load();
    loading.catch(() => { loading = null; });   // the next visit tries again
  }
  listeners.push(onProgress);
  if (progress[1]) onProgress(...progress);
  try {
    return build(await loading);
  } finally {
    listeners = listeners.filter((f) => f !== onProgress);
  }
}

// The geometries and materials are shared between builds: clone() copies only the tree.
function build({ robot, meshes }) {
  const links = {};
  for (const link of children(robot, "link")) {
    const group = new THREE.Group();
    for (const { visual, url, scale } of visualsOf(link)) {
      const placed = new THREE.Group();
      applyOrigin(placed, visual);
      placed.scale.set(...scale);
      placed.add(meshes.get(url).clone());
      group.add(placed);
    }
    links[link.getAttribute("name")] = group;
  }
  const joints = {};
  const mimics = [];
  for (const el of children(robot, "joint")) {
    const name = el.getAttribute("name");
    const type = el.getAttribute("type");
    const child = links[children(el, "child")[0].getAttribute("link")];
    const origin = new THREE.Group();
    applyOrigin(origin, el);
    origin.add(child);
    links[children(el, "parent")[0].getAttribute("link")].add(origin);
    if (type === "revolute") {
      const axis = new THREE.Vector3(...numbers(children(el, "axis")[0]?.getAttribute("xyz"), [1, 0, 0]));
      const [limit] = children(el, "limit");
      const followers = [];
      joints[name] = {
        link: child,
        lower: Number(limit.getAttribute("lower")),
        upper: Number(limit.getAttribute("upper")),
        followers,
        setAngle(rad) {
          child.quaternion.setFromAxisAngle(axis, rad);
          followers.forEach(({ joint, multiplier, offset }) => joint.setAngle(rad * multiplier + offset));
        },
      };
      const [mimic] = children(el, "mimic");
      if (mimic) mimics.push([name, mimic]);
    } else if (type !== "fixed") {
      throw new Error(`URDF joint type "${type}" is not supported (${name})`);
    }
  }
  for (const [name, mimic] of mimics) {
    joints[mimic.getAttribute("joint")].followers.push({
      joint: joints[name],
      multiplier: Number(mimic.getAttribute("multiplier") ?? 1),
      offset: Number(mimic.getAttribute("offset") ?? 0),
    });
  }
  return { root: links.world, links, joints };
}
