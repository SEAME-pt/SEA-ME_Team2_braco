// 3D view of the arm, driven by the live joint angles.
//
// The arm is braco_description's URDF and meshes (arm-model.js), the model RViz and Gazebo draw: the
// floor is the table surface. The fingers follow the gripper's value, and are open while it is unknown.
//
// Each joint has a ring around its axis in the joint's colour (same colours as the joint cards and the
// chart), red outside the limits, and a floating label that also says if the joint is locked (🔒) or free
// to move by hand (✋). A free joint's ring glows. The tool tip (tcp) leaves a fading trail.

import * as THREE from "three";
import { loadArmModel } from "./arm-model.js";
import { JOINTS, JOINT_LIMITS } from "./specs.js";

const SCALE = 10;                         // scene units per metre (the URDF is in metres)
const COLORS = [0xf59e0b, 0x3b82f6, 0x10b981, 0xec4899, 0x8b5cf6, 0x06b6d4];
// Ring of each joint, in its link's frame: radius and position along the joint's axis (m), at the seam
// between the two housings it turns. Read off the meshes: only the look, the pose is the URDF's.
const RINGS = [
  [0.0245, -0.0465], [0.0245, 0.031], [0.0235, 0.0325], [0.0215, -0.033], [0.020, -0.0375], [0.020, -0.0125],
];
const TRAIL_POINTS = 240;
const LABEL_STEP = 21;                    // px between two labels, one above the other
const VIEWS = {
  iso: { yaw: 0.75, pitch: 0.34, dist: 10.6 },
  front: { yaw: 0, pitch: 0.04, dist: 10.6 },
  side: { yaw: Math.PI / 2, pitch: 0.04, dist: 10.6 },
  top: { yaw: 0, pitch: 1.5, dist: 10.6 },
};

function isDark() {
  return getComputedStyle(document.documentElement).colorScheme === "dark";
}

export function createArm3D(container) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  container.prepend(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(38, 1, 0.1, 100);

  // ---- Lights and floor --------------------------------------------------------
  const hemi = new THREE.HemisphereLight(0xffffff, 0x8090a0, 1.3);
  scene.add(hemi);
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(3, 9, 4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  Object.assign(sun.shadow.camera, { left: -5, right: 5, top: 5, bottom: -5, near: 1, far: 20 });
  scene.add(sun);
  const rim = new THREE.DirectionalLight(0xffffff, 0.5);
  rim.position.set(-4, 3, -5);
  scene.add(rim);

  const floor = new THREE.Mesh(new THREE.CircleGeometry(4.5, 64), new THREE.ShadowMaterial({ opacity: 0.18 }));
  floor.rotation.x = -Math.PI / 2;
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.PolarGridHelper(4.5, 12, 6, 64);
  grid.material.transparent = true;
  scene.add(grid);

  // Reach circle: the 280 mm working radius from safety.md
  const reach = new THREE.Mesh(
    new THREE.RingGeometry(2.8 - 0.015, 2.8 + 0.015, 96),
    new THREE.MeshBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.6 }),
  );
  reach.rotation.x = -Math.PI / 2;
  reach.position.y = 0.002;
  scene.add(reach);

  // ---- Arm ---------------------------------------------------------------------
  const ringMats = COLORS.map((c) => new THREE.MeshStandardMaterial({
    color: c, roughness: 0.35, emissive: c, emissiveIntensity: 0.15,
  }));
  // The glow around the ring of a joint that is free to move by hand, pulsing
  const glowMats = COLORS.map((c) => new THREE.MeshBasicMaterial({ color: c, transparent: true, depthWrite: false }));
  const still = window.matchMedia("(prefers-reduced-motion: reduce)");
  const free = JOINTS.map(() => false);
  // The URDF is Z-up; the scene is Y-up.
  const robot = new THREE.Group();
  robot.rotation.x = -Math.PI / 2;
  robot.scale.setScalar(SCALE);
  scene.add(robot);
  let arm = null;       // { joints, gripper, rings, glows, tcp } once the meshes are here
  let disposed = false;

  const status = document.createElement("div");
  status.className = "j3d-status";
  container.appendChild(status);
  loadArmModel((done, total) => { status.textContent = `loading the 3D model… ${done}/${total}`; })
    .then(({ root, links, joints }) => {
      if (disposed) return;
      root.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
      const chain = JOINTS.map((_, i) => joints[`joint${i + 1}`]);
      const rings = chain.map(({ link }, i) => {
        const [radius, z] = RINGS[i];
        const ring = new THREE.Mesh(new THREE.TorusGeometry(radius, 0.0016, 12, 64), ringMats[i]);
        ring.position.z = z;
        link.add(ring);
        return ring;
      });
      const glows = rings.map((ring, i) => {
        const glow = new THREE.Mesh(new THREE.TorusGeometry(RINGS[i][0] + 0.004, 0.0075, 16, 64), glowMats[i]);
        ring.add(glow);
        return glow;
      });
      links.tcp.add(new THREE.AxesHelper(0.045));   // red X, green Y, blue Z of the tool
      robot.add(root);
      arm = { joints: chain, gripper: joints.gripper_controller, rings, glows, tcp: links.tcp };
      status.remove();
    })
    .catch((e) => {
      console.error(e);
      status.textContent = `3D model unavailable: ${e.message}`;
    });

  // ---- Tool tip trail ----------------------------------------------------------
  const trailPos = new Float32Array(TRAIL_POINTS * 3);
  const trailCol = new Float32Array(TRAIL_POINTS * 3);
  const trailGeo = new THREE.BufferGeometry();
  trailGeo.setAttribute("position", new THREE.BufferAttribute(trailPos, 3));
  trailGeo.setAttribute("color", new THREE.BufferAttribute(trailCol, 3));
  trailGeo.setDrawRange(0, 0);
  const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true }));
  scene.add(trail);
  const trailPts = [];
  const trailColor = new THREE.Color(COLORS[5]);
  let showTrail = true;

  function pushTrail() {
    const p = arm.tcp.getWorldPosition(new THREE.Vector3());
    const last = trailPts[trailPts.length - 1];
    if (last && last.distanceTo(p) < 0.01) return;
    trailPts.push(p);
    if (trailPts.length > TRAIL_POINTS) trailPts.shift();
    const bg = new THREE.Color(isDark() ? 0x161a21 : 0xffffff);
    trailPts.forEach((pt, i) => {
      pt.toArray(trailPos, i * 3);
      const t = (i + 1) / trailPts.length;   // old points fade into the background
      bg.clone().lerp(trailColor, t).toArray(trailCol, i * 3);
    });
    trailGeo.setDrawRange(0, trailPts.length);
    trailGeo.attributes.position.needsUpdate = true;
    trailGeo.attributes.color.needsUpdate = true;
  }

  // ---- Labels (HTML, projected each frame) -------------------------------------
  const labelLayer = document.createElement("div");
  labelLayer.className = "j3d-labels";
  container.appendChild(labelLayer);
  const labels = JOINTS.map((name, i) => {
    const el = document.createElement("span");
    el.className = "j3d-label";
    el.style.setProperty("--jc", `#${COLORS[i].toString(16).padStart(6, "0")}`);
    el.textContent = name;
    labelLayer.appendChild(el);
    return el;
  });
  let showLabels = true;

  // ---- Camera: drag to orbit, wheel to zoom, presets ----------------------------
  const view = { ...VIEWS.iso };
  const goal = { ...VIEWS.iso };
  let dragging = null;
  const el = renderer.domElement;
  el.style.cursor = "grab";
  el.addEventListener("pointerdown", (e) => {
    dragging = { x: e.clientX, y: e.clientY };
    el.setPointerCapture(e.pointerId);
    el.style.cursor = "grabbing";
  });
  el.addEventListener("pointerup", () => { dragging = null; el.style.cursor = "grab"; });
  el.addEventListener("pointermove", (e) => {
    if (!dragging) return;
    goal.yaw -= (e.clientX - dragging.x) * 0.008;
    goal.pitch = Math.max(-0.05, Math.min(1.5, goal.pitch + (e.clientY - dragging.y) * 0.006));
    Object.assign(view, { yaw: goal.yaw, pitch: goal.pitch });
    dragging = { x: e.clientX, y: e.clientY };
  });
  el.addEventListener("wheel", (e) => {
    e.preventDefault();
    goal.dist = Math.max(5, Math.min(18, goal.dist + e.deltaY * 0.01));
  }, { passive: false });
  el.addEventListener("dblclick", () => Object.assign(goal, VIEWS.iso));

  function applyTheme() {
    const dark = isDark();
    grid.material.color.set(dark ? 0x3a414d : 0xd5dae1);
    grid.material.opacity = dark ? 0.7 : 0.6;
    hemi.intensity = dark ? 1.1 : 1.3;
  }
  applyTheme();
  window.addEventListener("themechange", applyTheme);

  let zoomFit = 1;
  function resize() {
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    // narrow (phone) viewers: back off so the reach still fits sideways
    zoomFit = Math.max(1, 1.25 / camera.aspect);
  }
  const ro = new ResizeObserver(resize);
  ro.observe(container);
  resize();

  // ---- Animation --------------------------------------------------------------
  const target = [0, 0, 0, 0, 0, 0];
  const current = [0, 0, 0, 0, 0, 0];
  const gripper = { target: 1, current: 1 };   // 0 closed .. 1 open
  const lookAt = new THREE.Vector3(0, 2.8, 0);
  const tmp = new THREE.Vector3();
  let raf = 0;

  function frame() {
    raf = requestAnimationFrame(frame);
    const pulse = still.matches ? 0.6 : 0.6 + 0.25 * Math.sin(performance.now() / 250);
    for (let i = 0; i < 6; i++) {
      if (arm) arm.glows[i].visible = free[i];
      glowMats[i].opacity = pulse;
      current[i] += (target[i] - current[i]) * 0.25;
      arm?.joints[i].setAngle(THREE.MathUtils.degToRad(current[i]));
      const [lo, hi] = JOINT_LIMITS[i];
      const outside = current[i] < lo || current[i] > hi;
      ringMats[i].color.set(outside ? 0xff0000 : COLORS[i]);
      ringMats[i].emissive.set(outside ? 0xff0000 : COLORS[i]);
      ringMats[i].emissiveIntensity = outside ? 0.9 : 0.15;
    }
    gripper.current += (gripper.target - gripper.current) * 0.1;
    if (arm) {
      const { lower, upper } = arm.gripper;   // closed, open
      arm.gripper.setAngle(lower + (upper - lower) * gripper.current);
    }
    // ease the camera towards the chosen view; shortest way round for yaw
    const dy = Math.atan2(Math.sin(goal.yaw - view.yaw), Math.cos(goal.yaw - view.yaw));
    view.yaw += dy * 0.12;
    view.pitch += (goal.pitch - view.pitch) * 0.12;
    view.dist += (goal.dist - view.dist) * 0.12;
    const dist = view.dist * zoomFit;
    camera.position.set(
      dist * Math.cos(view.pitch) * Math.sin(view.yaw),
      lookAt.y + dist * Math.sin(view.pitch),
      dist * Math.cos(view.pitch) * Math.cos(view.yaw),
    );
    camera.lookAt(lookAt);
    scene.updateMatrixWorld();
    if (showTrail && arm) pushTrail();
    renderer.render(scene, camera);

    const w = container.clientWidth, h = container.clientHeight;
    const placed = [];
    labels.forEach((label, i) => {
      arm?.rings[i].getWorldPosition(tmp).project(camera);
      const visible = showLabels && arm && tmp.z < 1;
      label.style.display = visible ? "" : "none";
      if (visible) {
        const x = (tmp.x * 0.5 + 0.5) * w + 14, width = label.offsetWidth;
        let y = (-tmp.y * 0.5 + 0.5) * h - 10;
        // The wrist joints are close together: a label that would cover an earlier one goes above it
        for (let hit; (hit = placed.find((p) => x < p.x + p.width + 4 && p.x < x + width + 4
          && Math.abs(p.y - y) < LABEL_STEP));) y = hit.y - LABEL_STEP;
        placed.push({ x, y, width });
        label.style.transform = `translate(${x}px, ${y}px)`;
      }
    });
  }
  frame();

  return {
    setAngles(angles) {
      if (!angles) return;
      angles.forEach((a, i) => { target[i] = a; });
    },
    setGripper(percent) { gripper.target = percent == null ? 1 : percent / 100; },
    // Per joint: free to move by hand. null: not known, the label is only the name.
    setReleased(released) {
      labels.forEach((label, i) => {
        free[i] = !!released?.[i];
        label.textContent = released?.[i] == null ? JOINTS[i] : `${free[i] ? "✋" : "🔒"} ${JOINTS[i]}`;
        label.classList.toggle("free", free[i]);
      });
    },
    setView(name) {
      if (VIEWS[name]) Object.assign(goal, VIEWS[name]);
    },
    setLabels(on) { showLabels = on; },
    setTrail(on) {
      showTrail = on;
      trail.visible = on;
      if (!on) { trailPts.length = 0; trailGeo.setDrawRange(0, 0); }
    },
    dispose() {
      disposed = true;
      cancelAnimationFrame(raf);
      ro.disconnect();
      window.removeEventListener("themechange", applyTheme);
      // frees this renderer's GPU copies; the model itself stays in memory for the next visit
      scene.traverse((o) => {
        o.geometry?.dispose();
        [o.material].flat().forEach((m) => { m?.map?.dispose(); m?.dispose(); });
      });
      renderer.dispose();
      el.remove();
      labelLayer.remove();
      status.remove();
    },
  };
}
