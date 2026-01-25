// === Soil Sensor Live Update ===
// Expects a ROS topic /soil_sensor (std_msgs/msg/String) with JSON payload, e.g.:
// {"ph":6.7,"moist":35.6,"k":98.75,"n":41.5,"p":9.8,"k2":98.75}
const soilFields = {
  ph: document.getElementById('npk-ph'),
  moist: document.getElementById('npk-moist'),
  k: document.getElementById('npk-k'),
  n: document.getElementById('npk-n'),
  p: document.getElementById('npk-p'),
  k2: document.getElementById('npk-k2'),
};

function updateSoilUI(data) {
  if (!data) return;
  if (soilFields.ph)    soilFields.ph.textContent    = data.ph !== undefined ? data.ph : '—';
  if (soilFields.moist) soilFields.moist.textContent = data.moist !== undefined ? data.moist + '%' : '—';
  if (soilFields.k)     soilFields.k.textContent     = data.k !== undefined ? data.k : '—';
  if (soilFields.n)     soilFields.n.textContent     = data.n !== undefined ? data.n : '—';
  if (soilFields.p)     soilFields.p.textContent     = data.p !== undefined ? data.p : '—';
  if (soilFields.k2)    soilFields.k2.textContent    = data.k2 !== undefined ? data.k2 : '—';
}

// Subscribe to /soil_sensor topic (std_msgs/msg/String, JSON)
try {
  const soilTopic = new ROSLIB.Topic({
    ros,
    name: '/soil_sensor',
    messageType: 'std_msgs/msg/String'
  });
  soilTopic.subscribe((msg) => {
    try {
      const data = JSON.parse(msg.data);
      updateSoilUI(data);
    } catch (e) {
      // ignore parse errors
    }
  });
} catch (_) {}
// === ROS Connection Setup ===
const ros = new ROSLIB.Ros({ url: 'ws://localhost:9090' });

const webStatusEl = document.getElementById('web-status');
const twistStatusEl = document.getElementById('twist-status');
const termEl = document.getElementById('terminal-output');

// Helps confirm the browser is running the latest JS
if (termEl) {
  const ts = new Date().toLocaleTimeString();
  termEl.value = `[${ts}] UI version: 2026-01-13\n` + termEl.value;
}

const sensorRosEl = document.getElementById('sensor-ros');
const sensorBatteryEl = document.getElementById('sensor-battery');
const sensorOdomEl = document.getElementById('sensor-odom');
const sensorImuEl = document.getElementById('sensor-imu');
const sensorLastEl = document.getElementById('sensor-last');

// New specialized sensor elements (U-Blox, BME688, Soil)
const ubloxFixEl = document.getElementById('ublox-fix');
const ubloxLocEl = document.getElementById('ublox-loc');
const ubloxSatsEl = document.getElementById('ublox-sats');

const bmeTempEl = document.getElementById('bme-temp');
const bmePresEl = document.getElementById('bme-pres');
const bmeHumEl = document.getElementById('bme-hum');
const bmeGasEl = document.getElementById('bme-gas');

const soilNEl = document.getElementById('soil-n');
const soilPEl = document.getElementById('soil-p');
const soilKEl = document.getElementById('soil-k');
const soilMoistEl = document.getElementById('soil-moist');

function setSensorText(el, text) {
  if (!el) return;
  el.textContent = text;
}

function setSensorLastUpdate() {
  if (!sensorLastEl) return;
  sensorLastEl.textContent = new Date().toLocaleTimeString();
}

function updateStatus(el, text, color = '#00ffcc') {
  el.textContent = text;
  el.style.color = color;
}

function logDebug(msg) {
  if (!termEl) return;
  const ts = new Date().toLocaleTimeString();
  termEl.value += `[${ts}] ${msg}\n`;
  termEl.scrollTop = termEl.scrollHeight;
}

ros.on('connection', () => {
  updateStatus(webStatusEl, 'Connected ✅');
  updateStatus(twistStatusEl, 'Idle ⚪', '#ccc');
  logDebug('✅ Connected to rosbridge.');
  setSensorText(sensorRosEl, 'Connected');
  setSensorLastUpdate();

  // initialize specialized sensors with placeholder values
  setSensorText(ubloxFixEl, '—');
  setSensorText(ubloxLocEl, '—');
  setSensorText(ubloxSatsEl, '—');

  setSensorText(bmeTempEl, '—');
  setSensorText(bmePresEl, '—');
  setSensorText(bmeHumEl, '—');
  setSensorText(bmeGasEl, '—');

  setSensorText(soilNEl, '—');
  setSensorText(soilPEl, '—');
  setSensorText(soilKEl, '—');
  setSensorText(soilMoistEl, '—');
});

ros.on('error', (e) => {
  updateStatus(webStatusEl, 'Error ❌', '#f55');
  updateStatus(twistStatusEl, 'Error ❌', '#f55');
  logDebug(`❌ ROS error: ${e}`);
  setSensorText(sensorRosEl, 'Error');
  setSensorLastUpdate();
});

ros.on('close', () => {
  updateStatus(webStatusEl, 'Disconnected ⚠️', '#fa0');
  updateStatus(twistStatusEl, 'Disconnected ⚠️', '#fa0');
  logDebug('⚠️ Disconnected from rosbridge.');
  setSensorText(sensorRosEl, 'Disconnected');
  setSensorLastUpdate();
});

// === Velocity Multipliers ===
let linearMul = 0.5;
let angularMul = 0.5;

const linSlider = document.getElementById('linear-slider');
const angSlider = document.getElementById('angular-slider');

if (linSlider && angSlider) {
  linearMul = parseFloat(linSlider.value);
  angularMul = parseFloat(angSlider.value);

  linSlider.addEventListener('input', (e) => {
    linearMul = parseFloat(e.target.value);
    document.getElementById('linear-val').textContent = linearMul.toFixed(1);
  });

  angSlider.addEventListener('input', (e) => {
    angularMul = parseFloat(e.target.value);
    document.getElementById('angular-val').textContent = angularMul.toFixed(1);
  });
}

// === CmdVel Publisher (TwistStamped) ===
const cmdVel = new ROSLIB.Topic({
  ros,
  name: '/cmd_vel',
  messageType: 'geometry_msgs/msg/TwistStamped'
});

function getROSTimestamp() {
  const now = Date.now();
  return {
    sec: Math.floor(now / 1000),
    nanosec: (now % 1000) * 1e6
  };
}

function buildTwistStamped(linX, angZ) {
  return new ROSLIB.Message({
    header: {
      frame_id: 'base_link',
      stamp: getROSTimestamp()
    },
    twist: {
      linear: { x: linX, y: 0.0, z: 0.0 },
      angular: { x: 0.0, y: 0.0, z: angZ }
    }
  });
}

function publishTwist(lx, az) {
  cmdVel.publish(buildTwistStamped(lx, az));
}

// === Sensor Data (best-effort subscriptions) ===
// These are optional and won't break if your robot uses different topics.
// Update the names/types here if needed.
const sensorTopics = {
  battery: {
    name: '/battery_state',
    messageType: 'sensor_msgs/msg/BatteryState'
  },
  odom: {
    name: '/odom',
    messageType: 'nav_msgs/msg/Odometry'
  },
  imu: {
    name: '/imu',
    messageType: 'sensor_msgs/msg/Imu'
  }
};

try {
  const batteryTopic = new ROSLIB.Topic({ ros, ...sensorTopics.battery });
  batteryTopic.subscribe((msg) => {
    const pct = typeof msg.percentage === 'number' && msg.percentage >= 0 ? msg.percentage * 100 : null;
    const volt = typeof msg.voltage === 'number' ? msg.voltage : null;
    const parts = [];
    if (pct !== null) parts.push(`${pct.toFixed(0)}%`);
    if (volt !== null) parts.push(`${volt.toFixed(2)}V`);
    setSensorText(sensorBatteryEl, parts.length ? parts.join(' · ') : 'OK');
    setSensorLastUpdate();
  });
} catch (_) {
  // ignore
}

try {
  const odomTopic = new ROSLIB.Topic({ ros, ...sensorTopics.odom });
  odomTopic.subscribe((msg) => {
    const p = msg?.pose?.pose?.position;
    if (p && typeof p.x === 'number' && typeof p.y === 'number') {
      setSensorText(sensorOdomEl, `x ${p.x.toFixed(2)}  y ${p.y.toFixed(2)}`);
    } else {
      setSensorText(sensorOdomEl, 'Receiving');
    }
    setSensorLastUpdate();
  });
} catch (_) {
  // ignore
}

try {
  const imuTopic = new ROSLIB.Topic({ ros, ...sensorTopics.imu });
  imuTopic.subscribe((msg) => {
    const av = msg?.angular_velocity;
    if (av && typeof av.x === 'number' && typeof av.y === 'number' && typeof av.z === 'number') {
      setSensorText(sensorImuEl, `ω ${av.x.toFixed(2)}, ${av.y.toFixed(2)}, ${av.z.toFixed(2)}`);
    } else {
      setSensorText(sensorImuEl, 'Receiving');
    }
    setSensorLastUpdate();
  });
} catch (_) {
  // ignore
}

// === On-screen Joystick (NippleJS) ===
const joystick = nipplejs.create({
  zone: document.getElementById('joystick-container'),
  mode: 'static',
  position: { left: '50%', top: '50%' },
  color: 'cyan',
  size: 180
});

joystick.on('move', (_, data) => {
  if (!data || !data.vector) return;
  const lin = data.vector.y * linearMul;
  const ang = -data.vector.x * angularMul;
  publishTwist(lin, ang);
  updateStatus(twistStatusEl, 'Active 🟢');
  logDebug(`🕹️ Nipple → lin ${lin.toFixed(2)}, ang ${ang.toFixed(2)}`);
});

joystick.on('end', () => {
  publishTwist(0, 0);
  updateStatus(twistStatusEl, 'Idle ⚪', '#ccc');
  logDebug('🛑 Nipple released – stop.');
});

// === Gamepad Control ===
let gamepadIdx = null;

window.addEventListener('gamepadconnected', (e) => {
  gamepadIdx = e.gamepad.index;
  logDebug(`🎮 Gamepad connected: ${e.gamepad.id}`);
  requestAnimationFrame(pollGamepad);
});

window.addEventListener('gamepaddisconnected', () => {
  gamepadIdx = null;
  logDebug('🔌 Gamepad disconnected.');
});

function pollGamepad() {
  const gp = navigator.getGamepads()[gamepadIdx];
  if (gp) {
    const x = gp.axes[0]; // left stick horizontal
    const y = gp.axes[1]; // left stick vertical
    const deadzone = 0.1;
    const lin = Math.abs(y) > deadzone ? -y * linearMul : 0;
    const ang = Math.abs(x) > deadzone ? -x * angularMul : 0;

    publishTwist(lin, ang);
    if (lin || ang) {
      updateStatus(twistStatusEl, 'Active 🟢');
      logDebug(`🎮 Pad → lin ${lin.toFixed(2)}, ang ${ang.toFixed(2)}`);
    } else {
      updateStatus(twistStatusEl, 'Idle ⚪', '#ccc');
    }
  }
  if (gamepadIdx !== null) requestAnimationFrame(pollGamepad);
}

// LIDAR viewer removed per user request

// === Camera Streams ===
const camTopics = {
  cam1: '/image_raw',
  cam2: '/image_raw',
  cam3: '/image_raw',
  cam4: '/image_raw'
};

Object.entries(camTopics).forEach(([id, topic]) => {
  const img = document.getElementById(id);
  if (!img) {
    logDebug(`⚠️ ${id} element not found in DOM.`);
    return;
  }

  const streamUrl = `http://localhost:8080/stream?topic=${topic}&type=ros_compressed&t=${Date.now()}-${id}`;
  logDebug(`📷 Setting ${id} → ${topic}`);
  img.src = streamUrl;
  img.onload = () => {
    img.style.opacity = 1;
    logDebug(`📷 ${id} stream OK.`);
  };
  img.onerror = () => {
    img.style.opacity = 0.2;
    img.alt = 'No stream';
    logDebug(`🚫 ${id} stream fail.`);
  };
});
