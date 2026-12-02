// ═══════════════════════════════════════════════════════
//  POLEBOT AMR — Operator / User Navigation Interface
//  Focused Role: Set Initial Pose (/initialpose) & Nav2 Goal (/navigate_to_pose)
// ═══════════════════════════════════════════════════════

const ROSBRIDGE_HOST = window.location.hostname || 'localhost';
const ROSBRIDGE_PORT = 9090;

let ws = null;
let wsConnected = false;

// Map & ROS state
let mapInfo = null;         // { width, height, resolution, origin: { position: {x, y} } }
let mapImageCanvas = null;  // Offscreen canvas for OccupancyGrid
let robotPose = null;       // { x, y, yaw }
let laserScan = null;       // sensor_msgs/msg/LaserScan
let globalPath = [];        // [{ x, y }, ...]
let robotLinearVel = 0;

// Operator interaction state
let operatorMode = 'view';  // 'view' | 'initial_pose' | 'goal'
let followRobot = false;
let pendingInitPose = null; // { x, y, yaw }
let pendingGoalPose = null; // { x, y, yaw }
let activeGoalPose = null;  // { x, y, yaw }
let activeActionId = null;
let requestCounter = 0;

// Dragging state (panning or arrow placement)
let isPointerDown = false;
let dragStartScreen = null;
let dragCurrentScreen = null;
let dragStartWorld = null;
let dragStartOffset = null;

// Viewport camera (pixels per meter + canvas center offset)
let cam = {
  scale: 35,     // px per meter
  offsetX: 0,    // screen X of world (0,0)
  offsetY: 0     // screen Y of world (0,0)
};
let hasAutoFitted = false;

const canvas = document.getElementById('nav-canvas');
const ctx = canvas.getContext('2d');
const stage = document.getElementById('canvas-stage');

// ── Session Display ───────────────────────────────────

(function initSessionInfo() {
  try {
    const s = JSON.parse(localStorage.getItem('polebot_auth_session') || '{}');
    if (s.displayName) {
      document.getElementById('user-display-name').textContent = s.displayName;
    }
  } catch (e) {}
})();

function logoutUser() {
  localStorage.removeItem('polebot_auth_session');
  window.location.href = '/login.html';
}

// ── Toast Helper ──────────────────────────────────────

let toastTimer = null;
function showToast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.classList.add('show');
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove('show'), 3200);
}

// ── ROSBridge WebSocket ───────────────────────────────

function connectROS() {
  const url = `${location.protocol === 'https:' ? 'wss' : 'ws'}://${ROSBRIDGE_HOST}:${ROSBRIDGE_PORT}`;
  ws = new WebSocket(url);

  ws.onopen = () => {
    wsConnected = true;
    const chip = document.getElementById('chip-ros');
    chip.classList.remove('disconnected');
    chip.classList.add('connected');
    document.getElementById('ros-status-text').textContent = 'Connected';

    // Subscribe to live ROS 2 topics
    sendROS({ op: 'subscribe', topic: '/map', type: 'nav_msgs/msg/OccupancyGrid', throttle_rate: 1000 });
    sendROS({ op: 'subscribe', topic: '/robot_pose_web', type: 'geometry_msgs/msg/PoseStamped', throttle_rate: 50 });
    sendROS({ op: 'subscribe', topic: '/amcl_pose', type: 'geometry_msgs/msg/PoseWithCovarianceStamped', throttle_rate: 100 });
    sendROS({ op: 'subscribe', topic: '/odom', type: 'nav_msgs/msg/Odometry', throttle_rate: 100 });
    sendROS({ op: 'subscribe', topic: '/scan', type: 'sensor_msgs/msg/LaserScan', throttle_rate: 150 });
    sendROS({ op: 'subscribe', topic: '/plan', type: 'nav_msgs/msg/Path', throttle_rate: 250 });
    sendROS({ op: 'subscribe', topic: '/navigate_to_pose/_action/status', type: 'action_msgs/msg/GoalStatusArray', throttle_rate: 400 });

    // Advertise /initialpose for 2D Pose Estimate
    sendROS({ op: 'advertise', topic: '/initialpose', type: 'geometry_msgs/msg/PoseWithCovarianceStamped' });
    // Battery telemetry (PZEM-017)
    sendROS({ op: 'subscribe', topic: '/battery/telemetry', type: 'std_msgs/msg/String', throttle_rate: 500 });
    sendROS({ op: 'subscribe', topic: '/battery_state', type: 'sensor_msgs/msg/BatteryState', throttle_rate: 1000 });
  };

  ws.onclose = () => {
    wsConnected = false;
    const chip = document.getElementById('chip-ros');
    chip.classList.remove('connected');
    chip.classList.add('disconnected');
    document.getElementById('ros-status-text').textContent = 'Disconnected';
    setTimeout(connectROS, 2500);
  };

  ws.onmessage = (event) => {
    try {
      handleROSMessage(JSON.parse(event.data));
    } catch (e) {}
  };
}

function sendROS(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify(obj));
  }
}

function quatToYaw(q) {
  if (!q) return 0;
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

let gotRobotPoseWeb = false;

function handleROSMessage(msg) {
  if (msg.op === 'publish') {
    if (msg.topic === '/map') {
      onMapReceived(msg.msg);
    } else if (msg.topic === '/robot_pose_web') {
      gotRobotPoseWeb = true;
      const p = msg.msg.pose;
      updateRobotPose(p.position.x, p.position.y, quatToYaw(p.orientation));
    } else if (msg.topic === '/amcl_pose' && !gotRobotPoseWeb) {
      const p = msg.msg.pose.pose;
      updateRobotPose(p.position.x, p.position.y, quatToYaw(p.orientation));
    } else if (msg.topic === '/odom') {
      const tw = msg.msg.twist && msg.msg.twist.twist;
      if (tw) {
        robotLinearVel = Math.hypot(tw.linear.x || 0, tw.linear.y || 0);
        document.getElementById('robot-speed').textContent = `${robotLinearVel.toFixed(2)} m/s`;
      }
      if (!gotRobotPoseWeb && !robotPose) {
        const p = msg.msg.pose.pose;
        updateRobotPose(p.position.x, p.position.y, quatToYaw(p.orientation));
      }
    } else if (msg.topic === '/scan') {
      laserScan = msg.msg;
    } else if (msg.topic === '/plan') {
      globalPath = (msg.msg.poses || []).map(ps => ({
        x: ps.pose.position.x,
        y: ps.pose.position.y
      }));
    } else if (msg.topic === '/navigate_to_pose/_action/status') {
      handleActionStatusArray(msg.msg);
    } else if (msg.topic === '/battery/telemetry') {
      try {
        updateUserBattery(JSON.parse(msg.msg.data));
      } catch (e) {}
    } else if (msg.topic === '/battery_state') {
      if (!window._gotUserBatteryJson) {
        updateUserBattery({
          online: msg.msg.present !== false,
          voltage: msg.msg.voltage || 0,
          current: Math.abs(msg.msg.current || 0),
          soc_pct: Math.round((msg.msg.percentage || 0) * 100),
          status: 'OK'
        });
      }
    }
  } else if (msg.op === 'action_feedback' && msg.action === '/navigate_to_pose') {
    const fb = msg.values || {};
    if (typeof fb.distance_remaining === 'number') {
      document.getElementById('nav-distance').textContent = `${fb.distance_remaining.toFixed(2)} m`;
    }
    if (fb.estimated_time_remaining) {
      const eta = (fb.estimated_time_remaining.sec || 0) + (fb.estimated_time_remaining.nanosec || 0) * 1e-9;
      document.getElementById('nav-eta').textContent = `${eta.toFixed(1)} s`;
    }
    setNavState('NAVIGATING', 'Robot sedang bergerak menuju titik goal...', 'state-navigating');
  } else if (msg.op === 'action_result' && msg.action === '/navigate_to_pose') {
    activeActionId = null;
    document.getElementById('btn-cancel-goal').disabled = true;
    const status = msg.status;
    if (status === 4 || msg.result === true) {
      setNavState('SUCCEEDED', 'Robot berhasil mencapai titik goal tujuan.', 'state-succeeded');
      showToast('✅ Robot telah sampai di tujuan!');
    } else if (status === 5) {
      setNavState('CANCELED', 'Navigasi dibatalkan oleh operator.', 'state-idle');
      showToast('⏹ Navigasi dibatalkan.');
    } else {
      setNavState('ABORTED', 'Navigasi dihentikan — periksa hambatan atau posisi awal.', 'state-failed');
    }
    updateButtons();
  }
}

function handleActionStatusArray(statusMsg) {
  const list = statusMsg.status_list || [];
  if (!list.length) return;
  const latest = list[list.length - 1];
  if (latest.status === 2) {
    setNavState('NAVIGATING', 'Nav2 aktif mengarahkan robot ke titik goal...', 'state-navigating');
    document.getElementById('btn-cancel-goal').disabled = false;
  } else if (latest.status === 4 && activeGoalPose) {
    setNavState('SUCCEEDED', 'Robot berhasil mencapai titik goal tujuan.', 'state-succeeded');
    document.getElementById('btn-cancel-goal').disabled = true;
    activeActionId = null;
  }
}

function updateRobotPose(x, y, yaw) {
  robotPose = { x, y, yaw };
  document.getElementById('pose-x').textContent = `${x.toFixed(2)} m`;
  document.getElementById('pose-y').textContent = `${y.toFixed(2)} m`;
  document.getElementById('pose-yaw').textContent = `${(yaw * 180 / Math.PI).toFixed(1)}°`;
  if (activeGoalPose) {
    const dist = Math.hypot(activeGoalPose.x - x, activeGoalPose.y - y);
    document.getElementById('nav-distance').textContent = `${dist.toFixed(2)} m`;
  }
}

function setNavState(label, subtitle, badgeClass) {
  const badge = document.getElementById('state-badge');
  badge.textContent = label;
  badge.className = `state-badge ${badgeClass}`;
  document.getElementById('nav-top-state').textContent = label;
  document.getElementById('nav-status-sub').textContent = subtitle;
}

function updateUserBattery(b) {
  const el = document.getElementById('battery-top-text');
  const chip = document.getElementById('chip-battery');
  if (!el || !b) return;
  if (b.pack_nominal_v !== undefined) window._gotUserBatteryJson = true;
  if (!b.online) {
    el.textContent = 'OFFLINE';
    el.style.color = '#94a3b8';
    return;
  }
  const soc = Math.round(Number(b.soc_pct || 0));
  const v = Number(b.voltage || 0);
  const a = Number(b.current || 0);
  el.textContent = `${soc}% · ${v.toFixed(1)}V`;
  if (b.status === 'CRITICAL' || b.low_alarm || soc < 15) {
    el.style.color = '#f87171';
  } else if (b.status === 'LOW' || soc < 30) {
    el.style.color = '#fbbf24';
  } else {
    el.style.color = '#4ade80';
  }
  if (chip) {
    chip.title = `PZEM-017 | ${v.toFixed(2)} V | ${a.toFixed(2)} A | ${Number(b.power_w || 0).toFixed(1)} W`;
  }
}

// ── OccupancyGrid Rendering ───────────────────────────

function onMapReceived(grid) {
  mapInfo = grid.info;
  const { width, height, resolution } = mapInfo;
  const data = grid.data;

  const off = document.createElement('canvas');
  off.width = width;
  off.height = height;
  const octx = off.getContext('2d');
  const img = octx.createImageData(width, height);
  const px = img.data;

  for (let y = 0; y < height; y++) {
    const srcRow = (height - 1 - y) * width;
    const dstRow = y * width;
    for (let x = 0; x < width; x++) {
      const val = data[srcRow + x];
      const i = (dstRow + x) * 4;
      if (val === -1) {
        // Unknown: deep slate
        px[i] = 15; px[i + 1] = 23; px[i + 2] = 42; px[i + 3] = 215;
      } else if (val >= 65) {
        // Occupied wall: bright cool slate/cyan border contrast
        px[i] = 56; px[i + 1] = 189; px[i + 2] = 248; px[i + 3] = 255;
      } else if (val === 0) {
        // Free space: clean light steel-white for clear readability
        px[i] = 226; px[i + 1] = 235; px[i + 2] = 245; px[i + 3] = 255;
      } else {
        const shade = Math.round(226 - (val / 100) * 160);
        px[i] = shade; px[i + 1] = shade + 6; px[i + 2] = shade + 14; px[i + 3] = 255;
      }
    }
  }
  octx.putImageData(img, 0, 0);
  mapImageCanvas = off;

  document.getElementById('stage-overlay').classList.add('hidden');
  document.getElementById('map-status-text').textContent = `${width}×${height} (${(resolution * 100).toFixed(0)} cm)`;

  if (!hasAutoFitted) {
    fitMapToCanvas();
    hasAutoFitted = true;
  }
}

// ── Coordinate Transforms ─────────────────────────────

function worldToScreen(wx, wy) {
  return {
    x: cam.offsetX + wx * cam.scale,
    y: cam.offsetY - wy * cam.scale
  };
}

function screenToWorld(sx, sy) {
  return {
    x: (sx - cam.offsetX) / cam.scale,
    y: (cam.offsetY - sy) / cam.scale
  };
}

function fitMapToCanvas() {
  if (!mapInfo) return;
  const wMeters = mapInfo.width * mapInfo.resolution;
  const hMeters = mapInfo.height * mapInfo.resolution;
  const ox = mapInfo.origin.position.x;
  const oy = mapInfo.origin.position.y;

  const pad = 48;
  const availW = Math.max(100, canvas.clientWidth - pad * 2);
  const availH = Math.max(100, canvas.clientHeight - pad * 2);

  cam.scale = Math.min(availW / wMeters, availH / hMeters);
  const cx = ox + wMeters / 2;
  const cy = oy + hMeters / 2;
  cam.offsetX = canvas.clientWidth / 2 - cx * cam.scale;
  cam.offsetY = canvas.clientHeight / 2 + cy * cam.scale;
}

function zoomCanvas(factor, centerX = canvas.clientWidth / 2, centerY = canvas.clientHeight / 2) {
  const before = screenToWorld(centerX, centerY);
  cam.scale = Math.max(8, Math.min(240, cam.scale * factor));
  cam.offsetX = centerX - before.x * cam.scale;
  cam.offsetY = centerY + before.y * cam.scale;
}

function toggleFollowRobot() {
  followRobot = !followRobot;
  document.getElementById('btn-follow').classList.toggle('active', followRobot);
}

// ── Operator Modes ────────────────────────────────────

function setOperatorMode(mode) {
  operatorMode = mode;
  document.getElementById('btn-mode-view').classList.toggle('active', mode === 'view');
  document.getElementById('btn-mode-init').classList.toggle('active', mode === 'initial_pose');
  document.getElementById('btn-mode-goal').classList.toggle('active', mode === 'goal');
  stage.classList.toggle('mode-placement', mode !== 'view');

  const hint = document.getElementById('mode-hint');
  if (mode === 'initial_pose') {
    hint.innerHTML = 'Mode: <strong style="color:#34d399">Set Posisi Awal</strong> — Klik pada posisi robot lalu tarik searah hadap depan robot';
  } else if (mode === 'goal') {
    hint.innerHTML = 'Mode: <strong style="color:#38bdf8">Tentukan Goal</strong> — Klik pada titik tujuan lalu tarik searah orientasi tiba robot';
  } else {
    hint.innerHTML = 'Mode: <strong>Pan / Geser</strong> — Seret peta untuk menggeser, scroll untuk zoom';
  }
}

function updateInitHeading(deg) {
  if (!pendingInitPose) return;
  pendingInitPose.yaw = (parseFloat(deg) || 0) * Math.PI / 180;
  refreshPosePreviews();
}

function updateGoalHeading(deg) {
  if (!pendingGoalPose) return;
  pendingGoalPose.yaw = (parseFloat(deg) || 0) * Math.PI / 180;
  refreshPosePreviews();
}

function refreshPosePreviews() {
  const initBox = document.getElementById('init-preview');
  const initText = document.getElementById('init-coord-text');
  if (pendingInitPose) {
    initBox.classList.add('ready-init');
    const deg = (pendingInitPose.yaw * 180 / Math.PI).toFixed(1);
    initText.textContent = `X: ${pendingInitPose.x.toFixed(2)} m  |  Y: ${pendingInitPose.y.toFixed(2)} m  |  Yaw: ${deg}°`;
    document.getElementById('init-yaw-input').value = deg;
  } else {
    initBox.classList.remove('ready-init');
    initText.textContent = 'Belum dipilih — gunakan alat "Set Posisi Awal" di peta';
  }

  const goalBox = document.getElementById('goal-preview');
  const goalText = document.getElementById('goal-coord-text');
  if (pendingGoalPose) {
    goalBox.classList.add('ready-goal');
    const deg = (pendingGoalPose.yaw * 180 / Math.PI).toFixed(1);
    goalText.textContent = `X: ${pendingGoalPose.x.toFixed(2)} m  |  Y: ${pendingGoalPose.y.toFixed(2)} m  |  Yaw: ${deg}°`;
    document.getElementById('goal-yaw-input').value = deg;
  } else {
    goalBox.classList.remove('ready-goal');
    goalText.textContent = 'Belum dipilih — gunakan alat "Tentukan Goal" di peta';
  }
  updateButtons();
}

function updateButtons() {
  document.getElementById('btn-publish-init').disabled = !(wsConnected && pendingInitPose);
  document.getElementById('btn-send-goal').disabled = !(wsConnected && pendingGoalPose);
}

// ── ROS Commands: Initial Pose & Nav2 Goal ────────────

function publishInitialPose() {
  if (!wsConnected || !pendingInitPose) return;
  const { x, y, yaw } = pendingInitPose;
  sendROS({
    op: 'publish',
    topic: '/initialpose',
    msg: {
      header: { frame_id: 'map' },
      pose: {
        pose: {
          position: { x, y, z: 0.0 },
          orientation: { x: 0.0, y: 0.0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
        },
        covariance: [
          0.25, 0, 0, 0, 0, 0,
          0, 0.25, 0, 0, 0, 0,
          0, 0, 0, 0, 0, 0,
          0, 0, 0, 0, 0, 0,
          0, 0, 0, 0, 0, 0,
          0, 0, 0, 0, 0, 0.068
        ]
      }
    }
  });
  showToast(`📍 Posisi awal ditetapkan di (${x.toFixed(2)}, ${y.toFixed(2)})`);
  setNavState('LOCALIZED', 'Posisi awal (2D Pose Estimate) telah dikirim ke AMCL.', 'state-succeeded');
  setOperatorMode('view');
}

function sendNavigationGoal() {
  if (!wsConnected || !pendingGoalPose) return;
  const { x, y, yaw } = pendingGoalPose;
  activeActionId = `user-nav-${Date.now()}-${++requestCounter}`;
  activeGoalPose = { ...pendingGoalPose };

  sendROS({
    op: 'send_action_goal',
    id: activeActionId,
    action: '/navigate_to_pose',
    action_type: 'nav2_msgs/action/NavigateToPose',
    feedback: true,
    args: {
      pose: {
        header: { frame_id: 'map' },
        pose: {
          position: { x, y, z: 0.0 },
          orientation: { x: 0.0, y: 0.0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
        }
      },
      behavior_tree: ''
    }
  });

  setNavState('NAVIGATING', `Mengirim robot ke target (${x.toFixed(2)} m, ${y.toFixed(2)} m)...`, 'state-navigating');
  document.getElementById('btn-cancel-goal').disabled = false;
  showToast(`🚀 Goal navigasi dikirim ke (${x.toFixed(2)}, ${y.toFixed(2)})`);
  setOperatorMode('view');
}

function cancelNavigationGoal() {
  if (!wsConnected || !activeActionId) return;
  sendROS({
    op: 'cancel_action_goal',
    id: activeActionId,
    action: '/navigate_to_pose'
  });
  setNavState('CANCELING', 'Membatalkan navigasi robot...', 'state-idle');
}

// ── Mouse / Pointer Interaction ───────────────────────

function getLocalPos(e) {
  const rect = canvas.getBoundingClientRect();
  return { x: e.clientX - rect.left, y: e.clientY - rect.top };
}

canvas.addEventListener('mousedown', (e) => {
  if (e.button !== 0) return;
  const pt = getLocalPos(e);
  isPointerDown = true;
  dragStartScreen = pt;
  dragCurrentScreen = pt;
  dragStartWorld = screenToWorld(pt.x, pt.y);
  dragStartOffset = { x: cam.offsetX, y: cam.offsetY };
  if (operatorMode === 'view') {
    followRobot = false;
    document.getElementById('btn-follow').classList.remove('active');
  }
});

canvas.addEventListener('mousemove', (e) => {
  const pt = getLocalPos(e);
  const w = screenToWorld(pt.x, pt.y);
  document.getElementById('cursor-coords').textContent = `Kursor Peta: X ${w.x.toFixed(2)} m, Y ${w.y.toFixed(2)} m`;

  if (!isPointerDown) return;
  dragCurrentScreen = pt;

  if (operatorMode === 'view') {
    cam.offsetX = dragStartOffset.x + (pt.x - dragStartScreen.x);
    cam.offsetY = dragStartOffset.y + (pt.y - dragStartScreen.y);
  }
});

window.addEventListener('mouseup', () => {
  if (!isPointerDown) return;
  isPointerDown = false;

  if (operatorMode === 'initial_pose' || operatorMode === 'goal') {
    const startW = dragStartWorld;
    const endW = screenToWorld(dragCurrentScreen.x, dragCurrentScreen.y);
    const dx = endW.x - startW.x;
    const dy = endW.y - startW.y;
    const yaw = Math.hypot(dx, dy) > 0.08 ? Math.atan2(dy, dx) : 0;

    if (operatorMode === 'initial_pose') {
      pendingInitPose = { x: startW.x, y: startW.y, yaw };
      showToast('Posisi awal dipilih — klik "Tetapkan Posisi Awal" untuk mengirim.');
    } else {
      pendingGoalPose = { x: startW.x, y: startW.y, yaw };
      showToast('Goal tujuan dipilih — klik "Kirim Goal" untuk memulai navigasi.');
    }
    refreshPosePreviews();
    setOperatorMode('view');
  }
});

canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const pt = getLocalPos(e);
  const factor = e.deltaY < 0 ? 1.15 : 1 / 1.15;
  zoomCanvas(factor, pt.x, pt.y);
}, { passive: false });

// ── Canvas Render Loop ────────────────────────────────

function resizeCanvas() {
  const dpr = window.devicePixelRatio || 1;
  const w = stage.clientWidth;
  const h = stage.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }
}

function drawArrow(wx, wy, yaw, color, label, radiusPx = 11) {
  const p = worldToScreen(wx, wy);
  const len = Math.max(26, Math.min(54, cam.scale * 0.75));
  const ex = p.x + Math.cos(yaw) * len;
  const ey = p.y - Math.sin(yaw) * len;

  ctx.save();
  // Outer glow ring
  ctx.beginPath();
  ctx.arc(p.x, p.y, radiusPx, 0, Math.PI * 2);
  ctx.fillStyle = color + '33';
  ctx.fill();
  ctx.lineWidth = 2.5;
  ctx.strokeStyle = color;
  ctx.stroke();

  // Heading shaft
  ctx.beginPath();
  ctx.moveTo(p.x, p.y);
  ctx.lineTo(ex, ey);
  ctx.lineWidth = 3.5;
  ctx.strokeStyle = color;
  ctx.stroke();

  // Arrow head
  const headLen = 10;
  const a1 = yaw + Math.PI * 0.82;
  const a2 = yaw - Math.PI * 0.82;
  ctx.beginPath();
  ctx.moveTo(ex, ey);
  ctx.lineTo(ex + Math.cos(a1) * headLen, ey - Math.sin(a1) * headLen);
  ctx.lineTo(ex + Math.cos(a2) * headLen, ey - Math.sin(a2) * headLen);
  ctx.closePath();
  ctx.fillStyle = color;
  ctx.fill();

  // Floating tag
  if (label) {
    ctx.font = '700 11px Inter, sans-serif';
    const tw = ctx.measureText(label).width + 14;
    const tx = p.x - tw / 2;
    const ty = p.y - radiusPx - 24;
    ctx.fillStyle = 'rgba(2, 6, 23, 0.88)';
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.roundRect(tx, ty, tw, 20, 6);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#f8fafc';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, p.x, ty + 10);
  }
  ctx.restore();
}

function drawRobot() {
  if (!robotPose) return;
  const p = worldToScreen(robotPose.x, robotPose.y);
  const wPx = Math.max(18, 0.56 * cam.scale);
  const hPx = Math.max(14, 0.44 * cam.scale);

  ctx.save();
  ctx.translate(p.x, p.y);
  ctx.rotate(-robotPose.yaw);

  // Soft cyan glow
  ctx.shadowColor = 'rgba(56, 189, 248, 0.7)';
  ctx.shadowBlur = 14;

  // AMR Chassis rectangle
  ctx.fillStyle = '#0ea5e9';
  ctx.strokeStyle = '#e0f2fe';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.roundRect(-wPx / 2, -hPx / 2, wPx, hPx, 5);
  ctx.fill();
  ctx.stroke();

  // Front direction triangle
  ctx.shadowBlur = 0;
  ctx.fillStyle = '#ffffff';
  ctx.beginPath();
  ctx.moveTo(wPx / 2 - 3, 0);
  ctx.lineTo(wPx / 2 - 11, -5);
  ctx.lineTo(wPx / 2 - 11, 5);
  ctx.closePath();
  ctx.fill();

  ctx.restore();

  // Label below robot
  ctx.save();
  ctx.font = '800 10.5px Inter, sans-serif';
  ctx.fillStyle = '#e0f2fe';
  ctx.textAlign = 'center';
  ctx.fillText('POLEBOT AMR', p.x, p.y + hPx / 2 + 14);
  ctx.restore();
}

function drawLaserScan() {
  if (!laserScan || !robotPose) return;
  const ranges = laserScan.ranges || [];
  const angleMin = laserScan.angle_min;
  const angleInc = laserScan.angle_increment;

  ctx.save();
  ctx.fillStyle = '#fb7185';
  for (let i = 0; i < ranges.length; i += 2) {
    const r = ranges[i];
    if (!Number.isFinite(r) || r < laserScan.range_min || r > laserScan.range_max) continue;
    const a = robotPose.yaw + angleMin + i * angleInc;
    const wx = robotPose.x + r * Math.cos(a);
    const wy = robotPose.y + r * Math.sin(a);
    const sp = worldToScreen(wx, wy);
    ctx.fillRect(sp.x - 1.5, sp.y - 1.5, 3, 3);
  }
  ctx.restore();
}

function drawGlobalPath() {
  if (!globalPath.length) return;
  ctx.save();
  ctx.beginPath();
  globalPath.forEach((pt, idx) => {
    const sp = worldToScreen(pt.x, pt.y);
    if (idx === 0) ctx.moveTo(sp.x, sp.y);
    else ctx.lineTo(sp.x, sp.y);
  });
  ctx.strokeStyle = '#22d3ee';
  ctx.lineWidth = 3.5;
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  ctx.shadowColor = 'rgba(34, 211, 238, 0.7)';
  ctx.shadowBlur = 8;
  ctx.stroke();
  ctx.restore();
}

function renderFrame() {
  resizeCanvas();
  const w = stage.clientWidth;
  const h = stage.clientHeight;
  ctx.clearRect(0, 0, w, h);

  if (followRobot && robotPose) {
    cam.offsetX = w / 2 - robotPose.x * cam.scale;
    cam.offsetY = h / 2 + robotPose.y * cam.scale;
  }

  // Draw map
  if (mapInfo && mapImageCanvas) {
    const ox = mapInfo.origin.position.x;
    const oy = mapInfo.origin.position.y;
    const mapW = mapInfo.width * mapInfo.resolution;
    const mapH = mapInfo.height * mapInfo.resolution;
    const topLeft = worldToScreen(ox, oy + mapH);
    const drawW = mapW * cam.scale;
    const drawH = mapH * cam.scale;

    ctx.save();
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapImageCanvas, topLeft.x, topLeft.y, drawW, drawH);
    ctx.restore();

    // Subtle 1m grid overlay over map
    ctx.save();
    ctx.strokeStyle = 'rgba(15, 23, 42, 0.14)';
    ctx.lineWidth = 1;
    const minX = Math.floor(ox);
    const maxX = Math.ceil(ox + mapW);
    const minY = Math.floor(oy);
    const maxY = Math.ceil(oy + mapH);
    for (let gx = minX; gx <= maxX; gx++) {
      const p1 = worldToScreen(gx, minY);
      const p2 = worldToScreen(gx, maxY);
      ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
    }
    for (let gy = minY; gy <= maxY; gy++) {
      const p1 = worldToScreen(minX, gy);
      const p2 = worldToScreen(maxX, gy);
      ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
    }
    ctx.restore();
  }

  // Global path
  drawGlobalPath();

  // Laser scan
  drawLaserScan();

  // Pending initial pose marker
  if (pendingInitPose) {
    drawArrow(pendingInitPose.x, pendingInitPose.y, pendingInitPose.yaw, '#10b981', 'Posisi Awal');
  }

  // Pending or active goal marker
  const goalMarker = pendingGoalPose || activeGoalPose;
  if (goalMarker) {
    drawArrow(goalMarker.x, goalMarker.y, goalMarker.yaw, '#f59e0b', 'Goal Tujuan');
  }

  // Live drag arrow preview
  if (isPointerDown && (operatorMode === 'initial_pose' || operatorMode === 'goal')) {
    const endW = screenToWorld(dragCurrentScreen.x, dragCurrentScreen.y);
    const dx = endW.x - dragStartWorld.x;
    const dy = endW.y - dragStartWorld.y;
    const yaw = Math.hypot(dx, dy) > 0.05 ? Math.atan2(dy, dx) : 0;
    const color = operatorMode === 'initial_pose' ? '#34d399' : '#fbbf24';
    const lbl = operatorMode === 'initial_pose' ? 'Set Posisi Awal...' : 'Set Goal...';
    drawArrow(dragStartWorld.x, dragStartWorld.y, yaw, color, lbl);
  }

  // Robot pose
  drawRobot();

  requestAnimationFrame(renderFrame);
}

// Expose helper for scripted verification/demos if needed
window.__polebotUserUI = {
  setInitPose: (x, y, yawRad) => { pendingInitPose = { x, y, yaw: yawRad }; refreshPosePreviews(); },
  setGoalPose: (x, y, yawRad) => { pendingGoalPose = { x, y, yaw: yawRad }; refreshPosePreviews(); },
  publishInitialPose,
  sendNavigationGoal,
  fitMapToCanvas
};

connectROS();
requestAnimationFrame(renderFrame);
