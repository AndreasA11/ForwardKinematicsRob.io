// Project 3: forward kinematics visualizer.
// Subscribes to /xform_world and /tf, publishes /joint_states and /global_pose,
// and calls /param_server services using only plain browser JavaScript.
"use strict";

const bridge = new Bridge();
watchConnection(bridge);

const canvas = document.getElementById("view");
const ctx = canvas.getContext("2d");

const SAMPLE_URDFS = {
  arm: `<robot name="viz_3dof_arm">
  <link name="base_link"/>
  <link name="shoulder_link"/>
  <link name="elbow_link"/>
  <link name="wrist_link"/>
  <joint name="waist" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_link"/>
    <origin xyz="0 0 0.4" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14159" upper="3.14159"/>
  </joint>
  <joint name="shoulder" type="revolute">
    <parent link="shoulder_link"/>
    <child link="elbow_link"/>
    <origin xyz="0.6 0 0.2" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="elbow_link"/>
    <child link="wrist_link"/>
    <origin xyz="0.5 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5"/>
  </joint>
</robot>`,
  branch: `<robot name="viz_branching_bot">
  <link name="base_link"/>
  <link name="left_arm"/>
  <link name="left_tip"/>
  <link name="sensor_mast"/>
  <joint name="j_left" type="revolute">
    <parent link="base_link"/>
    <child link="left_arm"/>
    <origin xyz="0.3 0.4 0.2" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14"/>
  </joint>
  <joint name="j_tip" type="prismatic">
    <parent link="left_arm"/>
    <child link="left_tip"/>
    <origin xyz="0.4 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.3" upper="0.6"/>
  </joint>
  <joint name="j_mast" type="fixed">
    <parent link="base_link"/>
    <child link="sensor_mast"/>
    <origin xyz="-0.2 0 0.7" rpy="0 0.3 0"/>
  </joint>
</robot>`,
  prismatic: `<robot name="viz_gantry">
  <link name="world_base"/>
  <link name="carriage_x"/>
  <link name="carriage_y"/>
  <link name="quill_z"/>
  <joint name="axis_x" type="prismatic">
    <parent link="world_base"/>
    <child link="carriage_x"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-1.0" upper="1.0"/>
  </joint>
  <joint name="axis_y" type="prismatic">
    <parent link="carriage_x"/>
    <child link="carriage_y"/>
    <origin xyz="0 0 0.2" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.0" upper="1.0"/>
  </joint>
  <joint name="axis_z" type="prismatic">
    <parent link="carriage_y"/>
    <child link="quill_z"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.4" upper="0.6"/>
  </joint>
</robot>`,
};

// State received from the runtime
const state = {
  worldLinks: new Map(),    // link -> 16-element column-major matrix
  parentOf: new Map(),      // child_frame_id -> frame_id (from /tf)
  lastStamp: null,
  joints: [],               // [{ name, type, lower, upper, value }]
  camera: {
    yaw: 0.75,
    pitch: 0.45,
    distance: 3.2,
    target: [0, 0, 0.35],
  },
};

// -- Example round trip ----------------------------------------------------

document.getElementById("example").onclick = async () => {
  const out = document.getElementById("reply");
  out.textContent = "calling...";
  try {
    const reply = await bridge.call("/param_server/get_param", {
      name: "/robot_state_publisher/description_status",
    });
    const text = JSON.stringify(reply, null, 2);
    out.textContent = text.length > 4000 ? text.slice(0, 4000) + "\n... (cut at 4000 characters)" : text;
  } catch (error) {
    out.textContent = String(error);
  }
};

// -- URDF loading and joint slider generation ------------------------------

const urdfPreset = document.getElementById("urdfPreset");
const urdfInput = document.getElementById("urdfInput");
const urdfFile = document.getElementById("urdfFile");
const descStatus = document.getElementById("descStatus");
const descReply = document.getElementById("descReply");
const jointControls = document.getElementById("jointControls");

urdfInput.value = SAMPLE_URDFS[urdfPreset.value];
parseJointsFromUrdf(urdfInput.value);

urdfPreset.onchange = () => {
  urdfInput.value = SAMPLE_URDFS[urdfPreset.value] || "";
  parseJointsFromUrdf(urdfInput.value);
};

urdfFile.onchange = () => {
  const file = urdfFile.files && urdfFile.files[0];
  if (!file) return;
  const reader = new FileReader();
  reader.onload = () => {
    urdfInput.value = String(reader.result || "");
    parseJointsFromUrdf(urdfInput.value);
  };
  reader.readAsText(file);
};

function parseJointsFromUrdf(xmlText) {
  const parser = new DOMParser();
  const doc = parser.parseFromString(xmlText, "application/xml");
  if (doc.querySelector("parsererror")) {
    return;
  }
  const prevValues = new Map(state.joints.map((j) => [j.name, j.value]));
  const parsed = [];
  for (const el of doc.querySelectorAll("robot > joint")) {
    const name = el.getAttribute("name");
    const type = el.getAttribute("type");
    if (!name || (type !== "revolute" && type !== "continuous" && type !== "prismatic")) {
      continue;
    }
    const limitEl = el.querySelector("limit");
    let lower = type === "prismatic" ? -1.0 : -Math.PI;
    let upper = type === "prismatic" ? 1.0 : Math.PI;
    if (limitEl) {
      const l = parseFloat(limitEl.getAttribute("lower"));
      const u = parseFloat(limitEl.getAttribute("upper"));
      if (Number.isFinite(l)) lower = l;
      if (Number.isFinite(u)) upper = u;
      if (lower > upper) {
        [lower, upper] = [upper, lower];
      }
    }
    const prev = prevValues.has(name) ? prevValues.get(name) : 0;
    const clamped = Math.min(upper, Math.max(lower, prev));
    parsed.push({ name, type, lower, upper, value: clamped });
  }
  state.joints = parsed;
  renderJointControls();
}

function renderJointControls() {
  jointControls.innerHTML = "";
  if (state.joints.length === 0) {
    jointControls.textContent = "No movable joints in current URDF.";
    return;
  }
  for (const joint of state.joints) {
    const row = document.createElement("div");
    row.className = "joint-row";

    const meta = document.createElement("div");
    meta.className = "joint-meta";
    const nameSpan = document.createElement("span");
    nameSpan.textContent = `${joint.name} (${joint.type})`;
    const valSpan = document.createElement("span");
    valSpan.textContent = joint.value.toFixed(3);
    meta.append(nameSpan, valSpan);

    const slider = document.createElement("input");
    slider.type = "range";
    slider.min = String(joint.lower);
    slider.max = String(joint.upper);
    slider.step = String(Math.max(0.001, (joint.upper - joint.lower) / 200));
    slider.value = String(joint.value);
    slider.oninput = () => {
      joint.value = parseFloat(slider.value);
      valSpan.textContent = joint.value.toFixed(3);
      publishCurrentJoints();
    };

    row.append(meta, slider);
    jointControls.appendChild(row);
  }
}

let jointPublishInFlight = false;
let jointPublishQueued = false;

async function publishCurrentJoints() {
  if (jointPublishInFlight) {
    jointPublishQueued = true;
    return;
  }
  jointPublishInFlight = true;
  try {
    do {
      jointPublishQueued = false;
      const msg = {
        header: header(""),
        name: state.joints.map((j) => j.name),
        position: state.joints.map((j) => j.value),
      };
      await bridge.publish("/joint_states", "sensor_msgs/JointState", msg);
    } while (jointPublishQueued);
  } catch (error) {
    console.error("Failed to publish /joint_states:", error);
  } finally {
    jointPublishInFlight = false;
  }
}

document.getElementById("resetJoints").onclick = () => {
  for (const joint of state.joints) {
    joint.value = Math.min(joint.upper, Math.max(joint.lower, 0));
  }
  renderJointControls();
  publishCurrentJoints();
};

document.getElementById("publishJoints").onclick = () => {
  publishCurrentJoints();
};

document.getElementById("loadUrdf").onclick = async () => {
  const xmlText = urdfInput.value;
  parseJointsFromUrdf(xmlText);
  descStatus.textContent = "sending...";
  descStatus.className = "muted";
  try {
    const setReply = await bridge.call("/param_server/set_param", {
      name: "robot_description",
      value: xmlText,
    });
    if (!setReply.result) {
      descStatus.textContent = "set_param failed";
      descStatus.className = "bad";
      descReply.textContent = JSON.stringify(setReply, null, 2);
      return;
    }
    const targetVersion = setReply.values.version;
    const deadline = Date.now() + 3000;
    let statusVal = null;
    while (Date.now() < deadline) {
      const getReply = await bridge.call("/param_server/get_param", {
        name: "/robot_state_publisher/description_status",
      });
      if (getReply.result && getReply.values && getReply.values.value) {
        statusVal = getReply.values.value;
        if (statusVal.version >= targetVersion) break;
      }
      await new Promise((r) => setTimeout(r, 50));
    }
    descReply.textContent = JSON.stringify(statusVal, null, 2);
    if (statusVal && statusVal.accepted) {
      descStatus.textContent = `accepted v${statusVal.loaded_version} (root: ${statusVal.root_link})`;
      descStatus.className = "ok";
      state.parentOf.clear();
    } else {
      descStatus.textContent = statusVal ? `rejected: ${statusVal.error}` : "status timed out";
      descStatus.className = "bad";
    }
  } catch (error) {
    descStatus.textContent = String(error);
    descStatus.className = "bad";
  }
};

// -- Global pose controls --------------------------------------------------

async function sendGlobalPose(x, y, z, yaw) {
  const half = yaw * 0.5;
  await bridge.publish("/global_pose", "geometry_msgs/Pose", {
    position: { x, y, z },
    orientation: { x: 0, y: 0, z: Math.sin(half), w: Math.cos(half) },
  });
}

document.getElementById("applyGlobalPose").onclick = () => {
  const x = parseFloat(document.getElementById("gpX").value) || 0;
  const y = parseFloat(document.getElementById("gpY").value) || 0;
  const z = parseFloat(document.getElementById("gpZ").value) || 0;
  const yaw = parseFloat(document.getElementById("gpYaw").value) || 0;
  sendGlobalPose(x, y, z, yaw).catch((e) => console.error(e));
};

document.getElementById("resetGlobalPose").onclick = () => {
  document.getElementById("gpX").value = "0";
  document.getElementById("gpY").value = "0";
  document.getElementById("gpZ").value = "0";
  document.getElementById("gpYaw").value = "0";
  sendGlobalPose(0, 0, 0, 0).catch((e) => console.error(e));
};

// -- Topic subscriptions (/tf and /xform_world) ----------------------------

bridge.subscribe("/tf", "tf/tfMessage", (msg) => {
  const parentOf = new Map();
  for (const entry of msg.transforms || []) {
    if (entry.child_frame_id && entry.header && entry.header.frame_id) {
      parentOf.set(entry.child_frame_id, entry.header.frame_id);
    }
  }
  state.parentOf = parentOf;
  draw();
});

bridge.subscribe("/xform_world", "xform_world/MatrixTransformArray", (msg) => {
  const nextLinks = new Map();
  let stamp = null;
  for (const entry of msg.transforms || []) {
    if (entry.child_frame_id && Array.isArray(entry.matrix) && entry.matrix.length === 16) {
      nextLinks.set(entry.child_frame_id, entry.matrix);
      if (!stamp && entry.header && entry.header.stamp) {
        stamp = entry.header.stamp;
      }
    }
  }
  state.worldLinks = nextLinks;
  state.lastStamp = stamp;
  updatePoseTable();
  draw();
});

function updatePoseTable() {
  const tbody = document.getElementById("poseTable");
  const stats = document.getElementById("sceneStats");
  const count = state.worldLinks.size;
  const stampText = state.lastStamp ? `stamp ${state.lastStamp.sec}.${String(state.lastStamp.nanosec).padStart(9, "0")}` : "no stamp";
  stats.textContent = `${count} links, ${state.parentOf.size} /tf edges (${stampText})`;

  if (count === 0) {
    tbody.innerHTML = '<tr><td colspan="5" style="text-align:center">No links published yet</td></tr>';
    return;
  }
  const rows = [];
  for (const [link, m] of state.worldLinks.entries()) {
    const parent = state.parentOf.get(link) || "global_frame";
    rows.push(
      `<tr><td>${escapeHtml(link)}</td><td>${escapeHtml(parent)}</td>` +
      `<td>${m[12].toFixed(3)}</td><td>${m[13].toFixed(3)}</td><td>${m[14].toFixed(3)}</td></tr>`
    );
  }
  tbody.innerHTML = rows.join("");
}

function escapeHtml(text) {
  return String(text)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;");
}

// -- 3D Orbit Camera & Canvas Projection (Z-up) ----------------------------

const showGridEl = document.getElementById("showGrid");
const showAxesEl = document.getElementById("showAxes");
const showLabelsEl = document.getElementById("showLabels");
const axisScaleEl = document.getElementById("axisScale");

for (const el of [showGridEl, showAxesEl, showLabelsEl, axisScaleEl]) {
  el.addEventListener("input", draw);
}

document.getElementById("resetView").onclick = () => {
  state.camera = { yaw: 0.75, pitch: 0.45, distance: 3.2, target: [0, 0, 0.35] };
  draw();
};

let dragState = null;
canvas.addEventListener("mousedown", (e) => {
  dragState = {
    x: e.clientX,
    y: e.clientY,
    pan: e.shiftKey || e.button === 2,
  };
});
canvas.addEventListener("contextmenu", (e) => e.preventDefault());
window.addEventListener("mouseup", () => { dragState = null; });
window.addEventListener("mousemove", (e) => {
  if (!dragState) return;
  const dx = e.clientX - dragState.x;
  const dy = e.clientY - dragState.y;
  dragState.x = e.clientX;
  dragState.y = e.clientY;
  if (dragState.pan) {
    const scale = state.camera.distance * 0.002;
    const cy = Math.cos(state.camera.yaw);
    const sy = Math.sin(state.camera.yaw);
    state.camera.target[0] -= (-sy * dx) * scale;
    state.camera.target[1] -= (cy * dx) * scale;
    state.camera.target[2] += dy * scale;
  } else {
    state.camera.yaw -= dx * 0.008;
    state.camera.pitch = Math.max(-1.45, Math.min(1.45, state.camera.pitch + dy * 0.008));
  }
  draw();
});
canvas.addEventListener("wheel", (e) => {
  e.preventDefault();
  const factor = e.deltaY > 0 ? 1.1 : 0.91;
  state.camera.distance = Math.max(0.4, Math.min(25.0, state.camera.distance * factor));
  draw();
}, { passive: false });

function projectPoint(p) {
  const { yaw, pitch, distance, target } = state.camera;
  const dx = p[0] - target[0];
  const dy = p[1] - target[1];
  const dz = p[2] - target[2];

  // Camera basis in Z-up world: forward looks from eye toward target
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);

  // Eye direction from target: (cp*cy, cp*sy, sp)
  const fx = -cp * cy, fy = -cp * sy, fz = -sp;
  const rx = -sy, ry = cy, rz = 0; // right = normalize(forward x worldUp)
  const ux = fy * rz - fz * ry;
  const uy = fz * rx - fx * rz;
  const uz = fx * ry - fy * rx;

  const camX = dx * rx + dy * ry + dz * rz;
  const camY = dx * ux + dy * uy + dz * uz;
  const camZ = dx * fx + dy * fy + dz * fz + distance;

  if (camZ <= 0.05) return null;
  const focal = canvas.height * 0.95;
  return [
    canvas.width * 0.5 + (camX / camZ) * focal,
    canvas.height * 0.5 - (camY / camZ) * focal,
    camZ,
  ];
}

function drawLine3D(a, b, color, width = 1) {
  const pa = projectPoint(a);
  const pb = projectPoint(b);
  if (!pa || !pb) return;
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.beginPath();
  ctx.moveTo(pa[0], pa[1]);
  ctx.lineTo(pb[0], pb[1]);
  ctx.stroke();
}

function drawTriad(origin, m, len) {
  const axes = [
    [[m[0], m[1], m[2]], "#d93025"],   // X red
    [[m[4], m[5], m[6]], "#188038"],   // Y green
    [[m[8], m[9], m[10]], "#1a73e8"],  // Z blue
  ];
  for (const [dir, color] of axes) {
    drawLine3D(
      origin,
      [origin[0] + dir[0] * len, origin[1] + dir[1] * len, origin[2] + dir[2] * len],
      color,
      2
    );
  }
}

function draw() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  if (showGridEl.checked) {
    for (let i = -2; i <= 2; i += 0.5) {
      const color = Math.abs(i) < 1e-6 ? "#cccccc" : "#eaeaea";
      drawLine3D([i, -2, 0], [i, 2, 0], color, 1);
      drawLine3D([-2, i, 0], [2, i, 0], color, 1);
    }
    // Global frame axes at origin
    drawTriad([0, 0, 0], [1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1], 0.3);
  }

  if (state.worldLinks.size === 0) {
    ctx.fillStyle = "#666";
    ctx.font = "14px system-ui, sans-serif";
    ctx.fillText("No /xform_world transforms yet. Click 'Set robot_description' or send URDF via runtime.", 18, 28);
    return;
  }

  // Draw kinematic tree edges from /tf parent->child topology
  for (const [child, parent] of state.parentOf.entries()) {
    const mc = state.worldLinks.get(child);
    const mp = state.worldLinks.get(parent);
    if (!mc || !mp) continue;
    drawLine3D([mp[12], mp[13], mp[14]], [mc[12], mc[13], mc[14]], "#333333", 2.5);
  }

  // Depth-sort links back-to-front so labels/markers stack cleanly
  const axisLen = parseFloat(axisScaleEl.value) || 0.2;
  const items = [];
  for (const [name, m] of state.worldLinks.entries()) {
    const origin = [m[12], m[13], m[14]];
    const proj = projectPoint(origin);
    if (proj) items.push({ name, m, origin, proj });
  }
  items.sort((a, b) => b.proj[2] - a.proj[2]);

  ctx.font = "12px monospace";
  for (const item of items) {
    if (showAxesEl.checked) {
      drawTriad(item.origin, item.m, axisLen);
    }
    ctx.fillStyle = "#1d1d1b";
    ctx.beginPath();
    ctx.arc(item.proj[0], item.proj[1], 4, 0, Math.PI * 2);
    ctx.fill();
    if (showLabelsEl.checked) {
      ctx.fillStyle = "#1d1d1b";
      ctx.fillText(item.name, item.proj[0] + 7, item.proj[1] - 5);
    }
  }

  ctx.fillStyle = "#666";
  ctx.font = "11px system-ui, sans-serif";
  ctx.fillText("Drag: orbit | Shift+drag: pan | Scroll: zoom | RGB = XYZ", 12, canvas.height - 10);
}

draw();
