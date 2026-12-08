// Project 3: forward kinematics: a bare page for you to extend. It connects, shows the
// connection status and does one example round trip. Everything else is yours
// to write: the topics and services are in Project 3's spec/FK_API.md.
"use strict";

const bridge = new Bridge();
watchConnection(bridge);  // fills in id="connection"

const canvas = document.getElementById("view");
const ctx = canvas.getContext("2d");

// The example round trip: one service call, raw reply shown as text.
document.getElementById("example").onclick = async () => {
  const out = document.getElementById("reply");
  out.textContent = "calling...";
  try {
    const reply = await bridge.call("/param_server/get_param", {name: "/robot_state_publisher/description_status"});
    const text = JSON.stringify(reply, null, 2);
    out.textContent = text.length > 4000 ? text.slice(0, 4000) + "\n... (cut at 4000 characters)" : text;
  } catch (error) {
    out.textContent = String(error);
  }
};

// EXTEND HERE: subscribe to a topic your runtime publishes, for example
//   bridge.subscribe("/xform_world", "xform_world/MatrixTransformArray", (msg) => { ... })
// or publish to one / call a service, for example
//   bridge.publish("/joint_states", "sensor_msgs/JointState", msg)

function draw() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = "#888";
  ctx.font = "16px system-ui, sans-serif";
  ctx.fillText("EXTEND HERE: draw your robot's link frames (fk.js, draw()).", 20, 30);
  // EXTEND HERE: your drawing code.
}

draw();
