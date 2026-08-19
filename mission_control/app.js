/**
 * NASA JPL Open Source Rover (OSR) - Mission Control & 3D Web Digital Twin
 */

// Application State
const state = {
  telemetry: null,
  maxSpeed: 0.5,
  steerSens: 1.0,
  intuitiveMode: true,
  estop: false,
  camMode: 'follow', // 'follow', 'top', 'free'
  keysDown: {},
  joystickActive: false,
  joystickVector: { x: 0, y: 0 },
};

// DOM Elements
const dom = {
  serverStatus: document.getElementById('server-status'),
  statusText: document.getElementById('status-text'),
  headerBattery: document.getElementById('header-battery'),
  headerMode: document.getElementById('header-mode'),
  btnEstop: document.getElementById('btn-estop'),

  statPos: document.getElementById('stat-pos'),
  statHeading: document.getElementById('stat-heading'),
  statSpeed: document.getElementById('stat-speed'),
  statRadius: document.getElementById('stat-radius'),

  angleFL: document.getElementById('angle-fl'),
  angleFR: document.getElementById('angle-fr'),
  angleBL: document.getElementById('angle-bl'),
  angleBR: document.getElementById('angle-br'),
  barFL: document.getElementById('bar-fl'),
  barFR: document.getElementById('bar-fr'),
  barBL: document.getElementById('bar-bl'),
  barBR: document.getElementById('bar-br'),

  wLF: document.getElementById('w-lf'),
  wRF: document.getElementById('w-rf'),
  wLM: document.getElementById('w-lm'),
  wRM: document.getElementById('w-rm'),
  wLB: document.getElementById('w-lb'),
  wRB: document.getElementById('w-rb'),

  socBar: document.getElementById('soc-bar'),
  valVolt: document.getElementById('val-volt'),
  valCurr: document.getElementById('val-curr'),
  valWatt: document.getElementById('val-watt'),

  hudX: document.getElementById('hud-x'),
  hudY: document.getElementById('hud-y'),
  hudH: document.getElementById('hud-h'),

  btnCamFollow: document.getElementById('btn-cam-follow'),
  btnCamTop: document.getElementById('btn-cam-top'),
  btnCamReset: document.getElementById('btn-cam-reset'),

  mapCanvas: document.getElementById('map-canvas'),
  btnResetMap: document.getElementById('btn-reset-map'),

  toggleIntuitive: document.getElementById('toggle-intuitive'),
  sliderSpeed: document.getElementById('slider-speed'),
  sliderSteer: document.getElementById('slider-steer'),
  labelMaxSpeed: document.getElementById('label-max-speed'),
  labelSteerSens: document.getElementById('label-steer-sens'),

  joystickBase: document.getElementById('joystick-base'),
  joystickNipple: document.getElementById('joystick-nipple'),

  btnSpinL: document.getElementById('btn-spin-left'),
  btnSpinR: document.getElementById('btn-spin-right'),
  btnFwd: document.getElementById('btn-fwd'),
  btnRev: document.getElementById('btn-rev'),
  btnLeft: document.getElementById('btn-left'),
  btnRight: document.getElementById('btn-right'),
  btnStop: document.getElementById('btn-stop'),
};

// ==========================================
// 1. THREE.JS 3D ROVER SCENE SETUP
// ==========================================
let scene, camera, renderer, controls;
let roverGroup, chassisMesh;
const cornerKnuckles = {};
const wheelMeshes = {};
const wheelRotations = { lf: 0, lm: 0, lb: 0, rf: 0, rm: 0, rb: 0 };
let leftRockerGroup, rightRockerGroup;

function init3DScene() {
  const container = document.getElementById('canvas-container');
  const width = container.clientWidth;
  const height = container.clientHeight;

  // Scene
  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0a0706);
  scene.fog = new THREE.FogExp2(0x0a0706, 0.04);

  // Camera
  camera = new THREE.PerspectiveCamera(50, width / height, 0.1, 100);
  camera.position.set(-2.5, 2.0, 3.0);

  // Renderer
  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setSize(width, height);
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  container.appendChild(renderer.domElement);

  // OrbitControls
  controls = new THREE.OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.05;
  controls.maxPolarAngle = Math.PI / 2 - 0.05; // don't go below ground

  // Lighting
  const ambientLight = new THREE.AmbientLight(0xffd8be, 0.7);
  scene.add(ambientLight);

  const sunLight = new THREE.DirectionalLight(0xfff0e0, 1.3);
  sunLight.position.set(10, 15, 10);
  sunLight.castShadow = true;
  sunLight.shadow.mapSize.width = 2048;
  sunLight.shadow.mapSize.height = 2048;
  sunLight.shadow.camera.near = 0.5;
  sunLight.shadow.camera.far = 30;
  sunLight.shadow.camera.left = -5;
  sunLight.shadow.camera.right = 5;
  sunLight.shadow.camera.top = 5;
  sunLight.shadow.camera.bottom = -5;
  scene.add(sunLight);

  const fillLight = new THREE.DirectionalLight(0x00d2ff, 0.3);
  fillLight.position.set(-10, 5, -10);
  scene.add(fillLight);

  // Environment: Martian Terrain
  buildMartianEnvironment();

  // 3D Procedural JPL Rover Model
  buildRoverModel();

  window.addEventListener('resize', onWindowResize);
}

function buildMartianEnvironment() {
  // Martian Ground Grid
  const gridHelper = new THREE.GridHelper(40, 40, 0xff4800, 0x331810);
  gridHelper.position.y = -0.005;
  scene.add(gridHelper);

  // Ground Plane
  const groundGeo = new THREE.PlaneGeometry(60, 60, 64, 64);
  const groundMat = new THREE.MeshStandardMaterial({
    color: 0x8a3319,
    roughness: 0.9,
    metalness: 0.1,
    flatShading: true,
  });

  // Add subtle terrain bumps
  const pos = groundGeo.attributes.position;
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i);
    const y = pos.getY(i);
    if (Math.abs(x) > 2 || Math.abs(y) > 2) {
      pos.setZ(i, (Math.sin(x * 0.4) * Math.cos(y * 0.4) * 0.2) + (Math.sin(x * 1.5) * 0.05));
    }
  }
  groundGeo.computeVertexNormals();

  const groundMesh = new THREE.Mesh(groundGeo, groundMat);
  groundMesh.rotation.x = -Math.PI / 2;
  groundMesh.receiveShadow = true;
  scene.add(groundMesh);

  // Scatter Martian Rocks
  const rockGeo = new THREE.DodecahedronGeometry(0.12, 1);
  const rockMat = new THREE.MeshStandardMaterial({ color: 0x5a2012, roughness: 0.95 });
  for (let i = 0; i < 35; i++) {
    const rock = new THREE.Mesh(rockGeo, rockMat);
    const rx = (Math.random() - 0.5) * 30;
    const rz = (Math.random() - 0.5) * 30;
    if (Math.hypot(rx, rz) > 1.5) {
      const scale = 0.5 + Math.random() * 1.2;
      rock.scale.set(scale, scale * 0.6, scale);
      rock.position.set(rx, scale * 0.06, rz);
      rock.rotation.set(Math.random(), Math.random(), Math.random());
      rock.castShadow = true;
      rock.receiveShadow = true;
      scene.add(rock);
    }
  }
}

function buildRoverModel() {
  roverGroup = new THREE.Group();
  scene.add(roverGroup);

  // Materials
  const aluminumMat = new THREE.MeshStandardMaterial({ color: 0xd8dde4, metalness: 0.85, roughness: 0.25 });
  const darkAnodizedMat = new THREE.MeshStandardMaterial({ color: 0x1e222b, metalness: 0.7, roughness: 0.3 });
  const goldFoilMat = new THREE.MeshStandardMaterial({ color: 0xd4af37, metalness: 0.9, roughness: 0.2 });
  const treadMat = new THREE.MeshStandardMaterial({ color: 0x111317, roughness: 0.85 });
  const wheelRimMat = new THREE.MeshStandardMaterial({ color: 0x00d2ff, metalness: 0.8, roughness: 0.2 });
  const sensorMat = new THREE.MeshStandardMaterial({ color: 0xff4800, roughness: 0.2 });

  // 1. Central Body Chassis (Box)
  const bodyGeo = new THREE.BoxGeometry(0.42, 0.16, 0.28);
  chassisMesh = new THREE.Mesh(bodyGeo, darkAnodizedMat);
  chassisMesh.position.y = 0.25;
  chassisMesh.castShadow = true;
  roverGroup.add(chassisMesh);

  // Gold Avionics Top Plate
  const plateGeo = new THREE.BoxGeometry(0.38, 0.02, 0.24);
  const plate = new THREE.Mesh(plateGeo, goldFoilMat);
  plate.position.y = 0.09;
  chassisMesh.add(plate);

  // Mast & NavCam
  const mastBaseGeo = new THREE.CylinderGeometry(0.015, 0.015, 0.35, 12);
  const mast = new THREE.Mesh(mastBaseGeo, aluminumMat);
  mast.position.set(0.14, 0.25, 0.08);
  chassisMesh.add(mast);

  const headGeo = new THREE.BoxGeometry(0.08, 0.04, 0.08);
  const head = new THREE.Mesh(headGeo, aluminumMat);
  head.position.y = 0.18;
  mast.add(head);

  const eyeGeo = new THREE.CylinderGeometry(0.012, 0.012, 0.02, 12);
  const eyeL = new THREE.Mesh(eyeGeo, sensorMat);
  eyeL.rotation.z = Math.PI / 2;
  eyeL.position.set(0.04, 0, 0.02);
  head.add(eyeL);

  const eyeR = eyeL.clone();
  eyeR.position.set(0.04, 0, -0.02);
  head.add(eyeR);

  // Dimensions matching OSR specs:
  // d1 = 0.177 (half track y to corner wheels)
  // d2 = 0.310 (center to rear corner)
  // d3 = 0.274 (center to front corner)
  // d4 = 0.253 (half track y to middle wheel)
  // wheel_radius = 0.075

  // 2. Wheel Creation Helper
  function createWheelMesh() {
    const wheelGroup = new THREE.Group();
    // Tire
    const tireGeo = new THREE.CylinderGeometry(0.075, 0.075, 0.065, 24);
    const tire = new THREE.Mesh(tireGeo, treadMat);
    tire.rotation.x = Math.PI / 2;
    tire.castShadow = true;
    wheelGroup.add(tire);

    // Rim Hub
    const rimGeo = new THREE.CylinderGeometry(0.045, 0.045, 0.068, 16);
    const rim = new THREE.Mesh(rimGeo, wheelRimMat);
    rim.rotation.x = Math.PI / 2;
    wheelGroup.add(rim);

    // Spokes
    const spokeGeo = new THREE.BoxGeometry(0.01, 0.07, 0.07);
    const spoke = new THREE.Mesh(spokeGeo, aluminumMat);
    wheelGroup.add(spoke);

    return wheelGroup;
  }

  // 3. Left Rocker-Bogie
  leftRockerGroup = new THREE.Group();
  leftRockerGroup.position.set(0, 0.22, 0.16);
  roverGroup.add(leftRockerGroup);

  // Rocker Arm Left
  const rockerArmGeo = new THREE.BoxGeometry(0.45, 0.025, 0.025);
  const leftRockerArm = new THREE.Mesh(rockerArmGeo, aluminumMat);
  leftRockerArm.position.set(-0.02, 0, 0.02);
  leftRockerGroup.add(leftRockerArm);

  // 4. Right Rocker-Bogie
  rightRockerGroup = new THREE.Group();
  rightRockerGroup.position.set(0, 0.22, -0.16);
  roverGroup.add(rightRockerGroup);

  const rightRockerArm = new THREE.Mesh(rockerArmGeo, aluminumMat);
  rightRockerArm.position.set(-0.02, 0, -0.02);
  rightRockerGroup.add(rightRockerArm);

  // 5. Corner Knuckles (Servos) & Drive Wheels
  // Front-Left
  cornerKnuckles.fl = new THREE.Group();
  cornerKnuckles.fl.position.set(0.274, -0.145, 0.017);
  leftRockerGroup.add(cornerKnuckles.fl);
  wheelMeshes.lf = createWheelMesh();
  cornerKnuckles.fl.add(wheelMeshes.lf);

  // Back-Left
  cornerKnuckles.bl = new THREE.Group();
  cornerKnuckles.bl.position.set(-0.310, -0.145, 0.017);
  leftRockerGroup.add(cornerKnuckles.bl);
  wheelMeshes.lb = createWheelMesh();
  cornerKnuckles.bl.add(wheelMeshes.lb);

  // Mid-Left (Fixed steering)
  const midLeftMount = new THREE.Group();
  midLeftMount.position.set(0.0, -0.145, 0.093);
  leftRockerGroup.add(midLeftMount);
  wheelMeshes.lm = createWheelMesh();
  midLeftMount.add(wheelMeshes.lm);

  // Front-Right
  cornerKnuckles.fr = new THREE.Group();
  cornerKnuckles.fr.position.set(0.274, -0.145, -0.017);
  rightRockerGroup.add(cornerKnuckles.fr);
  wheelMeshes.rf = createWheelMesh();
  cornerKnuckles.fr.add(wheelMeshes.rf);

  // Back-Right
  cornerKnuckles.br = new THREE.Group();
  cornerKnuckles.br.position.set(-0.310, -0.145, -0.017);
  rightRockerGroup.add(cornerKnuckles.br);
  wheelMeshes.rb = createWheelMesh();
  cornerKnuckles.br.add(wheelMeshes.rb);

  // Mid-Right (Fixed steering)
  const midRightMount = new THREE.Group();
  midRightMount.position.set(0.0, -0.145, -0.093);
  rightRockerGroup.add(midRightMount);
  wheelMeshes.rm = createWheelMesh();
  midRightMount.add(wheelMeshes.rm);
}

function onWindowResize() {
  const container = document.getElementById('canvas-container');
  if (!container) return;
  const width = container.clientWidth;
  const height = container.clientHeight;
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
  renderer.setSize(width, height);
}

// ==========================================
// 2. TELEMETRY POLLING & UI SYNC
// ==========================================
async function fetchTelemetry() {
  try {
    const res = await fetch('/api/telemetry');
    if (!res.ok) throw new Error('Network error');
    const data = await res.json();
    state.telemetry = data;
    updateUI(data);
    update3DState(data);
    updateMap(data);

    dom.serverStatus.className = 'status-pill status-online';
    dom.statusText.textContent = 'LINK: ONLINE';
  } catch (err) {
    dom.serverStatus.className = 'status-pill';
    dom.statusText.textContent = 'LINK: OFFLINE (RECONNECTING)';
  }
}

function updateUI(t) {
  // Stats
  dom.statPos.textContent = `${t.pose.x.toFixed(2)}, ${t.pose.y.toFixed(2)} m`;
  dom.statHeading.textContent = `${t.pose.heading_deg.toFixed(1)}°`;
  dom.statSpeed.textContent = `${t.pose.speed_mps.toFixed(2)} m/s`;
  dom.statRadius.textContent = t.kinematics.turning_radius === 'INF' ? 'INF (STRAIGHT)' : `${t.kinematics.turning_radius} m`;

  // HUD Coords
  dom.hudX.textContent = t.pose.x.toFixed(2);
  dom.hudY.textContent = t.pose.y.toFixed(2);
  dom.hudH.textContent = `${t.pose.heading_deg.toFixed(1)}°`;

  // Battery
  dom.headerBattery.textContent = `${t.power.voltage.toFixed(1)}V (${t.power.soc_pct.toFixed(0)}%)`;
  dom.valVolt.textContent = `${t.power.voltage.toFixed(2)} V`;
  dom.valCurr.textContent = `${t.power.current.toFixed(2)} A`;
  dom.valWatt.textContent = `${t.power.power_watts.toFixed(2)} W`;
  dom.socBar.style.width = `${Math.max(0, Math.min(100, t.power.soc_pct))}%`;

  // Corner Angles
  const fl = t.corners.left_front_deg;
  const fr = t.corners.right_front_deg;
  const bl = t.corners.left_back_deg;
  const br = t.corners.right_back_deg;

  dom.angleFL.textContent = `${fl > 0 ? '+' : ''}${fl.toFixed(1)}°`;
  dom.angleFR.textContent = `${fr > 0 ? '+' : ''}${fr.toFixed(1)}°`;
  dom.angleBL.textContent = `${bl > 0 ? '+' : ''}${bl.toFixed(1)}°`;
  dom.angleBR.textContent = `${br > 0 ? '+' : ''}${br.toFixed(1)}°`;

  dom.barFL.style.width = `${Math.min(100, Math.max(0, 50 + (fl / 60) * 50))}%`;
  dom.barFR.style.width = `${Math.min(100, Math.max(0, 50 + (fr / 60) * 50))}%`;
  dom.barBL.style.width = `${Math.min(100, Math.max(0, 50 + (bl / 60) * 50))}%`;
  dom.barBR.style.width = `${Math.min(100, Math.max(0, 50 + (br / 60) * 50))}%`;

  // Wheel Speeds
  dom.wLF.textContent = `${t.drive_velocities.left_front_rads.toFixed(2)} rad/s`;
  dom.wRF.textContent = `${t.drive_velocities.right_front_rads.toFixed(2)} rad/s`;
  dom.wLM.textContent = `${t.drive_velocities.left_middle_rads.toFixed(2)} rad/s`;
  dom.wRM.textContent = `${t.drive_velocities.right_middle_rads.toFixed(2)} rad/s`;
  dom.wLB.textContent = `${t.drive_velocities.left_back_rads.toFixed(2)} rad/s`;
  dom.wRB.textContent = `${t.drive_velocities.right_back_rads.toFixed(2)} rad/s`;

  // E-Stop status
  if (t.kinematics.estop) {
    dom.btnEstop.classList.add('active');
    dom.btnEstop.textContent = 'E-STOP ACTIVE';
  } else {
    dom.btnEstop.classList.remove('active');
    dom.btnEstop.textContent = 'E-STOP';
  }
}

function update3DState(t) {
  if (!roverGroup) return;

  // Position & Heading
  roverGroup.position.x = t.pose.x;
  roverGroup.position.z = -t.pose.y; // invert for 3D coordinates
  roverGroup.rotation.y = (t.pose.heading_deg * Math.PI) / 180.0;

  // Steering Servo Knuckles Rotation (Yaw about Y axis)
  // Negative angles map to clockwise rotation
  if (cornerKnuckles.fl) cornerKnuckles.fl.rotation.y = (t.corners.left_front_deg * Math.PI) / 180.0;
  if (cornerKnuckles.fr) cornerKnuckles.fr.rotation.y = (t.corners.right_front_deg * Math.PI) / 180.0;
  if (cornerKnuckles.bl) cornerKnuckles.bl.rotation.y = (t.corners.left_back_deg * Math.PI) / 180.0;
  if (cornerKnuckles.br) cornerKnuckles.br.rotation.y = (t.corners.right_back_deg * Math.PI) / 180.0;

  // Suspension Rocker Articulation
  if (leftRockerGroup) leftRockerGroup.rotation.z = t.suspension.left_rocker_pitch;
  if (rightRockerGroup) rightRockerGroup.rotation.z = t.suspension.right_rocker_pitch;

  // Wheels Spin (integrate angular velocities)
  const dt = 0.05;
  wheelRotations.lf += t.drive_velocities.left_front_rads * dt;
  wheelRotations.lm += t.drive_velocities.left_middle_rads * dt;
  wheelRotations.lb += t.drive_velocities.left_back_rads * dt;
  wheelRotations.rf += t.drive_velocities.right_front_rads * dt;
  wheelRotations.rm += t.drive_velocities.right_middle_rads * dt;
  wheelRotations.rb += t.drive_velocities.right_back_rads * dt;

  if (wheelMeshes.lf) wheelMeshes.lf.rotation.z = -wheelRotations.lf;
  if (wheelMeshes.lm) wheelMeshes.lm.rotation.z = -wheelRotations.lm;
  if (wheelMeshes.lb) wheelMeshes.lb.rotation.z = -wheelRotations.lb;
  if (wheelMeshes.rf) wheelMeshes.rf.rotation.z = -wheelRotations.rf;
  if (wheelMeshes.rm) wheelMeshes.rm.rotation.z = -wheelRotations.rm;
  if (wheelMeshes.rb) wheelMeshes.rb.rotation.z = -wheelRotations.rb;

  // Follow Camera Handling
  if (state.camMode === 'follow') {
    const camOffset = new THREE.Vector3(-2.2, 1.8, 2.5);
    camOffset.applyAxisAngle(new THREE.Vector3(0, 1, 0), roverGroup.rotation.y);
    camera.position.lerp(roverGroup.position.clone().add(camOffset), 0.1);
    controls.target.lerp(roverGroup.position.clone().add(new THREE.Vector3(0, 0.25, 0)), 0.1);
  }
}

// ==========================================
// 3. 2D TRAJECTORY MAP CANVAS
// ==========================================
function updateMap(t) {
  const canvas = dom.mapCanvas;
  const ctx = canvas.getContext('2d');
  const w = canvas.width;
  const h = canvas.height;

  ctx.fillStyle = '#030508';
  ctx.fillRect(0, 0, w, h);

  // Grid lines
  ctx.strokeStyle = 'rgba(0, 210, 255, 0.08)';
  ctx.lineWidth = 1;
  const step = 20;
  for (let x = 0; x < w; x += step) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, h);
    ctx.stroke();
  }
  for (let y = 0; y < h; y += step) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(w, y);
    ctx.stroke();
  }

  // Center coordinate mapping (Scale: 1m = 25px)
  const scale = 25;
  const cx = w / 2;
  const cy = h / 2;

  // Origin Crosshair
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.2)';
  ctx.beginPath();
  ctx.moveTo(cx - 6, cy);
  ctx.lineTo(cx + 6, cy);
  ctx.moveTo(cx, cy - 6);
  ctx.lineTo(cx, cy + 6);
  ctx.stroke();

  // Trail path
  if (t.path_history && t.path_history.length > 1) {
    ctx.strokeStyle = '#00d2ff';
    ctx.lineWidth = 2;
    ctx.shadowBlur = 6;
    ctx.shadowColor = '#00d2ff';
    ctx.beginPath();
    for (let i = 0; i < t.path_history.length; i++) {
      const px = cx + t.path_history[i][0] * scale;
      const py = cy - t.path_history[i][1] * scale;
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.shadowBlur = 0;
  }

  // Rover Current Position & Heading
  const rx = cx + t.pose.x * scale;
  const ry = cy - t.pose.y * scale;
  const hdgRad = (t.pose.heading_deg * Math.PI) / 180.0;

  ctx.save();
  ctx.translate(rx, ry);
  ctx.rotate(-hdgRad);

  // Rover Body representation
  ctx.fillStyle = '#ff4800';
  ctx.beginPath();
  ctx.moveTo(8, 0);
  ctx.lineTo(-6, -5);
  ctx.lineTo(-3, 0);
  ctx.lineTo(-6, 5);
  ctx.closePath();
  ctx.fill();

  ctx.restore();
}

// ==========================================
// 4. TELEOPERATION & USER CONTROLS
// ==========================================
async function sendCommand(linear_x, angular_z, angular_y = 0.0) {
  try {
    await fetch('/api/cmd_vel', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        linear_x: Number(linear_x.toFixed(3)),
        angular_z: Number(angular_z.toFixed(3)),
        angular_y: Number(angular_y.toFixed(3)),
        intuitive: state.intuitiveMode,
      }),
    });
  } catch (err) {
    console.error('Failed to send command', err);
  }
}

function processControls() {
  if (state.estop) return;

  let vx = 0;
  let wz = 0;
  let wy = 0;

  // Keyboard processing
  if (state.keysDown['w'] || state.keysDown['ArrowUp']) vx += state.maxSpeed;
  if (state.keysDown['s'] || state.keysDown['ArrowDown']) vx -= state.maxSpeed;
  if (state.keysDown['a'] || state.keysDown['ArrowLeft']) wz += 1.2 * state.steerSens;
  if (state.keysDown['d'] || state.keysDown['ArrowRight']) wz -= 1.2 * state.steerSens;
  if (state.keysDown['q']) wy += 0.8;
  if (state.keysDown['e']) wy -= 0.8;

  // Joystick processing (if active)
  if (state.joystickActive) {
    vx += -state.joystickVector.y * state.maxSpeed;
    wz += -state.joystickVector.x * 1.5 * state.steerSens;
  }

  sendCommand(vx, wz, wy);
}

// Setup Event Listeners
function setupControls() {
  // Keyboard
  window.addEventListener('keydown', (e) => {
    state.keysDown[e.key.toLowerCase()] = true;
    if (e.key === ' ') {
      e.preventDefault();
      toggleEstop();
    }
  });

  window.addEventListener('keyup', (e) => {
    state.keysDown[e.key.toLowerCase()] = false;
  });

  // Intuitive Mode Toggle
  dom.toggleIntuitive.addEventListener('change', (e) => {
    state.intuitiveMode = e.target.checked;
    dom.headerMode.textContent = state.intuitiveMode ? 'INTUITIVE' : 'PURE MATH';
  });

  // Speed and Sensitivity Sliders
  dom.sliderSpeed.addEventListener('input', (e) => {
    state.maxSpeed = parseFloat(e.target.value);
    dom.labelMaxSpeed.textContent = `${state.maxSpeed.toFixed(2)} m/s`;
  });

  dom.sliderSteer.addEventListener('input', (e) => {
    state.steerSens = parseFloat(e.target.value);
    dom.labelSteerSens.textContent = `${state.steerSens.toFixed(1)}x`;
  });

  // E-Stop Button
  dom.btnEstop.addEventListener('click', toggleEstop);

  async function toggleEstop() {
    state.estop = !state.estop;
    try {
      await fetch('/api/estop', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ estop: state.estop }),
      });
    } catch (err) {
      console.error(err);
    }
  }

  // Reset Map
  dom.btnResetMap.addEventListener('click', async () => {
    try {
      await fetch('/api/reset_odom');
    } catch (err) {
      console.error(err);
    }
  });

  // Camera Buttons
  dom.btnCamFollow.addEventListener('click', () => {
    state.camMode = 'follow';
    dom.btnCamFollow.classList.add('active');
    dom.btnCamTop.classList.remove('active');
  });

  dom.btnCamTop.addEventListener('click', () => {
    state.camMode = 'top';
    dom.btnCamTop.classList.add('active');
    dom.btnCamFollow.classList.remove('active');
    if (roverGroup) {
      camera.position.set(roverGroup.position.x, 6, roverGroup.position.z + 0.01);
      controls.target.copy(roverGroup.position);
    }
  });

  dom.btnCamReset.addEventListener('click', () => {
    state.camMode = 'free';
    dom.btnCamFollow.classList.remove('active');
    dom.btnCamTop.classList.remove('active');
    camera.position.set(-2.5, 2.0, 3.0);
    controls.target.set(0, 0.25, 0);
  });

  // Directional Buttons
  dom.btnFwd.addEventListener('mousedown', () => sendCommand(state.maxSpeed, 0));
  dom.btnRev.addEventListener('mousedown', () => sendCommand(-state.maxSpeed, 0));
  dom.btnLeft.addEventListener('mousedown', () => sendCommand(state.maxSpeed * 0.7, 1.2));
  dom.btnRight.addEventListener('mousedown', () => sendCommand(state.maxSpeed * 0.7, -1.2));
  dom.btnSpinL.addEventListener('mousedown', () => sendCommand(0, 0, 0.8));
  dom.btnSpinR.addEventListener('mousedown', () => sendCommand(0, 0, -0.8));
  dom.btnStop.addEventListener('mousedown', () => sendCommand(0, 0, 0));

  window.addEventListener('mouseup', () => {
    if (!state.joystickActive && Object.keys(state.keysDown).every((k) => !state.keysDown[k])) {
      sendCommand(0, 0, 0);
    }
  });

  // Touch / Mouse Joystick Setup
  setupJoystick();
}

function setupJoystick() {
  const base = dom.joystickBase;
  const nipple = dom.joystickNipple;
  const maxRadius = 45;

  function handleMove(clientX, clientY) {
    const rect = base.getBoundingClientRect();
    const centerX = rect.left + rect.width / 2;
    const centerY = rect.top + rect.height / 2;

    let dx = clientX - centerX;
    let dy = clientY - centerY;
    const dist = Math.hypot(dx, dy);

    if (dist > maxRadius) {
      dx = (dx / dist) * maxRadius;
      dy = (dy / dist) * maxRadius;
    }

    nipple.style.transform = `translate(${dx}px, ${dy}px)`;
    state.joystickVector = {
      x: dx / maxRadius,
      y: dy / maxRadius,
    };
  }

  function start(e) {
    state.joystickActive = true;
    const clientX = e.touches ? e.touches[0].clientX : e.clientX;
    const clientY = e.touches ? e.touches[0].clientY : e.clientY;
    handleMove(clientX, clientY);
  }

  function end() {
    state.joystickActive = false;
    state.joystickVector = { x: 0, y: 0 };
    nipple.style.transform = 'translate(0px, 0px)';
    sendCommand(0, 0, 0);
  }

  base.addEventListener('mousedown', start);
  base.addEventListener('touchstart', start, { passive: false });

  window.addEventListener('mousemove', (e) => {
    if (state.joystickActive) handleMove(e.clientX, e.clientY);
  });

  window.addEventListener('touchmove', (e) => {
    if (state.joystickActive) handleMove(e.touches[0].clientX, e.touches[0].clientY);
  }, { passive: false });

  window.addEventListener('mouseup', end);
  window.addEventListener('touchend', end);
}

// ==========================================
// 5. MAIN ANIMATION & REFRESH LOOP
// ==========================================
function animate() {
  requestAnimationFrame(animate);
  controls.update();
  renderer.render(scene, camera);
}

// Initialization
window.addEventListener('DOMContentLoaded', () => {
  init3DScene();
  setupControls();
  animate();

  // 20 Hz telemetry polling & control tick
  setInterval(fetchTelemetry, 50);
  setInterval(processControls, 60);
});
