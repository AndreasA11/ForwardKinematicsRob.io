// Talks to your runtime through server.py (one TCP connection to 127.0.0.1:9095).
// Shared by every page. Messages are plain objects, exactly as in the course
// rosbridge protocol document. Course-supplied; change it as you like.
"use strict";

class Bridge {
  async _post(path, body) {
    const response = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    const reply = await response.json();
    if (!response.ok) throw new Error(reply.error || `${path}: HTTP ${response.status}`);
    return reply;
  }

  // Call a service; resolves to the whole service_response ({result, values, status}).
  call(service, args, timeout = 10) {
    return this._post("/api/call", { service, args, timeout });
  }

  // Publish one message (the topic is advertised the first time). `repeat`
  // sends a few copies, for a message that must not be lost, like a map.
  publish(topic, type, msg, repeat = 1) {
    return this._post("/api/publish", { topic, type, msg, repeat });
  }

  // Call onMessage(msg) with each new message on topic until the returned
  // stop() is called. Messages that arrive faster than the page polls are
  // skipped: you always get the newest one.
  subscribe(topic, type, onMessage) {
    let running = true;
    let seq = 0;
    const loop = async () => {
      while (running) {
        try {
          await this._post("/api/subscribe", { topic, type });
          while (running) {
            const response = await fetch(`/api/latest?topic=${encodeURIComponent(topic)}&after=${seq}`);
            const reply = await response.json();
            if (reply.seq < seq) break;  // server.py restarted: subscribe again
            if (reply.seq > seq) {
              seq = reply.seq;
              try { onMessage(reply.msg); } catch (error) { console.error(topic, error); }
            }
          }
        } catch (error) {
          await new Promise((resolve) => setTimeout(resolve, 1000));  // not connected yet: retry
        }
      }
    };
    loop();
    return () => { running = false; };
  }

  async status() {
    return (await fetch("/api/status")).json();
  }
}

// Shows connection state in an element with id="connection", if the page has one.
function watchConnection(bridge) {
  const element = document.getElementById("connection");
  if (!element) return;
  const update = async () => {
    try {
      const status = await bridge.status();
      element.textContent = status.connected ? `connected to ${status.gateway}` : status.error;
      element.className = status.connected ? "ok" : "bad";
    } catch (error) {
      element.textContent = "server.py is not running";
      element.className = "bad";
    }
  };
  update();
  setInterval(update, 2000);
}

// A ROS-like header, for messages you publish.
function header(frame_id = "") {
  const now = Date.now();
  return { stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 }, frame_id };
}

if (typeof module !== "undefined") module.exports = { Bridge, header };
