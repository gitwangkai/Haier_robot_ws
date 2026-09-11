/**
 * HAIER S01 ROBOT URDF 3D KINEMATICS & VISUALIZER ENGINE
 * Full CAD Mesh Integration (49 Links, 48 Joints)
 * Apple Minimalist Design System
 */

// Global State
let scene, camera, renderer, controls;
let robotRoot = null;

// Global Model Selection State ('5dof' = ROHand 5-Finger 96L, '3dof' = Classic 49L)
let currentModelKey = "5dof";

function getActiveRobotData() {
  if (currentModelKey === "5dof" && window.HAIER_ROBOT_5DOF_DATA) {
    return window.HAIER_ROBOT_5DOF_DATA;
  }
  return window.HAIER_ROBOT_DATA;
}

const linkNodes = {};      // linkName -> THREE.Group
const jointGroups = {};    // jointName -> THREE.Group (articulation pivot)
const linkMeshes = {};     // linkName -> Array of THREE.Mesh
const jointLimits = {};    // jointName -> { lower, upper, axis, type, defaultVal }

let raycaster, mouse;
let selectedLinkName = "base_link";
let gridHelper;
let majorGridHelper = null;
let arenaEnvironmentGroup = null;

// Motion & Preset Simulation State
let currentPreset = "manual"; // Default to Manual Tuning Mode ('manual')
let motionTime = 0;
let lastTimestamp = performance.now();

const motionState = {
  linearVel: 0.00,   // m/s (default 0.00)
  angularVel: 0.00,  // rad/s (default 0.00)
  wheelBase: 0.3615, // meters between left & right wheels (-0.18075 to +0.18075)
  wheelRadius: 0.065,// meters
  wheelLAngle: 0,
  wheelRAngle: 0,
  leftGrasp: 0,      // 0 to 100%
  rightGrasp: 0,     // 0 to 100%
  laserAngle: 0,
  worldX: 0,
  worldY: 0,
  chassisYaw: 0
};

// Visual Layer Toggles
const layers = {
  meshes: true,
  wheels: true,
  lidar: true,
  cameras: true,
  ultrasonic: true,
  cliffs: true,
  tf: true,
  grid: true,
  wireframe: false
};

// Dynamic visual elements
let lidarBeam = null;
let lidarRing = null;
let cam1Frustum = null;
let cam2Frustum = null;
let sonarWaves = [];
let cliffBeams = [];
let faceScreenMesh = null;
let faceCanvas = null;
let faceCtx = null;
let faceTexture = null;

// Odometry Trajectory Trail State
const trailState = {
  enabled: true,
  maxPoints: 3000,
  minDistSq: 0.0004, // 2cm
  totalDistance: 0,
  pointsCenter: [],
  pointsWheelL: [],
  pointsWheelR: [],
  pointsYaw: [],
  lineCenter: null,
  lineWheelL: null,
  lineWheelR: null,
  ribbonCenter: null,
  puckWheelL: null,
  puckWheelR: null,
  trailGroup: null,
  lastPos: new THREE.Vector3(0, 0, 0)
};

// Autonomous Patrol Navigation State
const patrolState = {
  mode: "none", // 'none', 'figure8', 'square', 'slalom'
  elapsed: 0
};

// Dexterous Hand Gesture & Smooth Tweening State
let activeTargetHand = "both"; // "both", "left", "right"
let activeGestureKey = "open";
let rpsGameActive = false;
let rpsAutoCycle = false;
let rpsBattleInProgress = false;
let rpsLastChangeTime = 0;
const rpsChoices = ["rock", "peace", "open"];
const rpsLabels = { rock: "石头 ✊", peace: "剪刀 ✌️", open: "布 🖐️" };
let rpsCurrentChoiceKey = "rock";
let rpsScores = { player: 0, robot: 0 };

const fingerTweenState = {
  left: { th_opp: 0, th_flex: 0, if: 0, mf: 0, rf: 0, lf: 0 },
  right: { th_opp: 0, th_flex: 0, if: 0, mf: 0, rf: 0, lf: 0 },
  targets: {
    left: { th_opp: 0, th_flex: 0, if: 0, mf: 0, rf: 0, lf: 0 },
    right: { th_opp: 0, th_flex: 0, if: 0, mf: 0, rf: 0, lf: 0 }
  }
};

// ============================================================================
// INITIALIZATION
// ============================================================================

window.addEventListener("DOMContentLoaded", () => {
  initThree();
  buildKinematicsTree();
  setupFaceDisplay();
  loadAllCADMeshes();
  setupSensorsAndVisuals();
  createSteeringVisualReference();
  setupUIControls();
  resetAllJoints();
  const is5Dof = currentModelKey === "5dof";
  const badgeTotal = document.getElementById("badge-total-links");
  if (badgeTotal) badgeTotal.textContent = is5Dof ? "96 LINKS" : "49 LINKS";
  buildHierarchyTreeUI();
  renderURDFCode();
  selectLink("base_link");
  animate();
});

// Setup Three.js Scene, Camera, Studio Lighting
function initThree() {
  const container = document.getElementById("webgl-canvas") || document.getElementById("canvas-container");

  // Scene
  scene = new THREE.Scene();
  scene.background = new THREE.Color(0xedf0f5); // Soft Apple Studio Light Gray

  // Camera - ROS coordinate convention (Z is Up, X is Forward, Y is Left)
  camera = new THREE.PerspectiveCamera(45, container.clientWidth / container.clientHeight, 0.05, 300);
  camera.up.set(0, 0, 1);
  camera.position.set(1.9, -2.2, 1.4);

  // WebGL Renderer
  renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
  renderer.setSize(container.clientWidth, container.clientHeight);
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.outputEncoding = THREE.sRGBEncoding;
  container.appendChild(renderer.domElement);

  // OrbitControls
  controls = new THREE.OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0, 0.65);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.maxPolarAngle = Math.PI / 2 + 0.04; // Keep above floor
  controls.minDistance = 0.2;
  controls.maxDistance = 90.0;

  // Studio Lighting (Apple Daylight Photography Setup)
  const ambientLight = new THREE.AmbientLight(0xffffff, 0.65);
  scene.add(ambientLight);

  const keyLight = new THREE.DirectionalLight(0xffffff, 0.95);
  keyLight.position.set(8.0, -8.0, 16.0);
  keyLight.castShadow = true;
  keyLight.shadow.mapSize.width = 2048;
  keyLight.shadow.mapSize.height = 2048;
  keyLight.shadow.camera.near = 0.5;
  keyLight.shadow.camera.far = 80;
  keyLight.shadow.camera.left = -35;
  keyLight.shadow.camera.right = 35;
  keyLight.shadow.camera.top = 35;
  keyLight.shadow.camera.bottom = -35;
  keyLight.shadow.bias = -0.0001;
  scene.add(keyLight);

  const fillLight = new THREE.DirectionalLight(0xd9e2ef, 0.45);
  fillLight.position.set(-8.0, 8.0, 10.0);
  scene.add(fillLight);

  const rimLight = new THREE.DirectionalLight(0x8fa8d6, 0.4);
  rimLight.position.set(0.0, 12.0, 8.0);
  scene.add(rimLight);

  // Expansive 120m Robotic Proving Ground & High-Tech Showroom Arena
  setupArenaEnvironment();

  // Setup Odometry Trajectory Light Trail
  setupOdometryTrail();

  // Raycaster for 3D picking
  raycaster = new THREE.Raycaster();
  mouse = new THREE.Vector2();

  renderer.domElement.addEventListener("pointerdown", onCanvasPointerDown);
  window.addEventListener("resize", onWindowResize);
}

// ============================================================================
// EXPANSIVE ROBOTIC PROVING GROUND & HIGH-TECH SHOWROOM ARENA (120m x 120m)
// ============================================================================

function setupArenaEnvironment() {
  if (arenaEnvironmentGroup) {
    scene.remove(arenaEnvironmentGroup);
  }
  arenaEnvironmentGroup = new THREE.Group();
  arenaEnvironmentGroup.name = "arena_environment_group";

  // 1. Expansive High-Tech Ground Floor Plane (160m x 160m)
  const floorGeo = new THREE.PlaneGeometry(160, 160);
  const floorMat = new THREE.MeshStandardMaterial({
    color: 0xedf0f5,
    roughness: 0.90,
    metalness: 0.04
  });
  const floorMesh = new THREE.Mesh(floorGeo, floorMat);
  floorMesh.receiveShadow = true;
  floorMesh.position.z = -0.003;
  arenaEnvironmentGroup.add(floorMesh);

  // 2. Multi-tier High-Definition Spatial Navigation Grid
  // 1-meter fine grid over 120m arena
  gridHelper = new THREE.GridHelper(120, 120, 0x0071e3, 0xdce2ec);
  gridHelper.rotation.x = Math.PI / 2;
  gridHelper.position.z = -0.002;
  arenaEnvironmentGroup.add(gridHelper);

  // 10-meter major coordinate grid
  majorGridHelper = new THREE.GridHelper(120, 12, 0x0071e3, 0x96add0);
  majorGridHelper.rotation.x = Math.PI / 2;
  majorGridHelper.position.z = -0.0018;
  arenaEnvironmentGroup.add(majorGridHelper);

  // 3. Coordinate Axes Line Markers across Arena
  const xAxisGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(-60, 0, -0.0015),
    new THREE.Vector3(60, 0, -0.0015)
  ]);
  const xAxisMat = new THREE.LineBasicMaterial({ color: 0xff3b30, transparent: true, opacity: 0.5, linewidth: 2 });
  const xAxisLine = new THREE.Line(xAxisGeo, xAxisMat);
  arenaEnvironmentGroup.add(xAxisLine);

  const yAxisGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, -60, -0.0015),
    new THREE.Vector3(0, 60, -0.0015)
  ]);
  const yAxisMat = new THREE.LineBasicMaterial({ color: 0x0071e3, transparent: true, opacity: 0.5, linewidth: 2 });
  const yAxisLine = new THREE.Line(yAxisGeo, yAxisMat);
  arenaEnvironmentGroup.add(yAxisLine);

  // 4. S01 Home Docking Base (原点启航/充电坞站) at (0, 0)
  const dockPadGroup = new THREE.Group();
  dockPadGroup.position.set(0, 0, -0.0012);

  // Outer Docking Ring (Radius 1.8m)
  const dockRingOuter = new THREE.Mesh(
    new THREE.RingGeometry(1.78, 1.84, 64),
    new THREE.MeshBasicMaterial({ color: 0x0071e3, transparent: true, opacity: 0.5, side: THREE.DoubleSide })
  );
  dockPadGroup.add(dockRingOuter);

  // Middle Docking Ring (Radius 0.9m)
  const dockRingMid = new THREE.Mesh(
    new THREE.RingGeometry(0.88, 0.92, 48),
    new THREE.MeshBasicMaterial({ color: 0x00f0ff, transparent: true, opacity: 0.6, side: THREE.DoubleSide })
  );
  dockPadGroup.add(dockRingMid);

  // Center Contact Pad (Radius 0.35m)
  const dockCenter = new THREE.Mesh(
    new THREE.CircleGeometry(0.35, 32),
    new THREE.MeshBasicMaterial({ color: 0x0071e3, transparent: true, opacity: 0.08, side: THREE.DoubleSide })
  );
  dockPadGroup.add(dockCenter);

  // 4 Corner Alignment Brackets
  [
    [-1.2, -1.2], [1.2, -1.2], [1.2, 1.2], [-1.2, 1.2]
  ].forEach(([cx, cy]) => {
    const bracket = new THREE.Mesh(
      new THREE.RingGeometry(0.08, 0.12, 16),
      new THREE.MeshBasicMaterial({ color: 0x0071e3, transparent: true, opacity: 0.45, side: THREE.DoubleSide })
    );
    bracket.position.set(cx, cy, 0);
    dockPadGroup.add(bracket);
  });

  // Docking Directional Chevron (+X Forward Arrow)
  const chevronGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0.5, -0.25, 0),
    new THREE.Vector3(0.75, 0, 0),
    new THREE.Vector3(0.5, 0.25, 0)
  ]);
  const chevronMat = new THREE.LineBasicMaterial({ color: 0x0071e3, transparent: true, opacity: 0.7, linewidth: 2 });
  dockPadGroup.add(new THREE.Line(chevronGeo, chevronMat));

  arenaEnvironmentGroup.add(dockPadGroup);

  // 5. Radar Concentric Distance Circles (全域距离测绘标尺: 5m, 10m, 20m, 30m, 50m)
  const radarRadii = [
    { r: 5.0, color: 0x0071e3, opacity: 0.35 },
    { r: 10.0, color: 0x0071e3, opacity: 0.30 },
    { r: 20.0, color: 0x0071e3, opacity: 0.25 },
    { r: 30.0, color: 0x0071e3, opacity: 0.20 },
    { r: 50.0, color: 0xff9500, opacity: 0.40 } // Outer perimeter
  ];

  radarRadii.forEach(({ r, color, opacity }) => {
    const ringMesh = new THREE.Mesh(
      new THREE.RingGeometry(r - 0.03, r + 0.03, 128),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity, side: THREE.DoubleSide })
    );
    ringMesh.position.z = -0.0014;
    arenaEnvironmentGroup.add(ringMesh);
  });

  // 6. Navigation Waypoint Holographic Beacons
  const waypoints = [
    { name: "WP-Alpha", x: 6.0, y: 5.0, color: 0x0071e3 },
    { name: "WP-Beta", x: -6.0, y: 5.0, color: 0x34c759 },
    { name: "WP-Gamma", x: -6.0, y: -5.0, color: 0xaf52de },
    { name: "WP-Delta", x: 6.0, y: -5.0, color: 0xff9500 }
  ];

  waypoints.forEach(wp => {
    const wpGroup = new THREE.Group();
    wpGroup.position.set(wp.x, wp.y, 0);

    // Ground Ring
    const wpRing = new THREE.Mesh(
      new THREE.RingGeometry(0.35, 0.42, 32),
      new THREE.MeshBasicMaterial({ color: wp.color, transparent: true, opacity: 0.65, side: THREE.DoubleSide })
    );
    wpRing.position.z = -0.001;
    wpGroup.add(wpRing);

    // Ground Spot
    const wpSpot = new THREE.Mesh(
      new THREE.CircleGeometry(0.12, 16),
      new THREE.MeshBasicMaterial({ color: wp.color, transparent: true, opacity: 0.5, side: THREE.DoubleSide })
    );
    wpSpot.position.z = -0.0009;
    wpGroup.add(wpSpot);

    // Holographic Vertical Light Column
    const colGeo = new THREE.CylinderGeometry(0.02, 0.02, 1.2, 8);
    const colMat = new THREE.MeshBasicMaterial({ color: wp.color, transparent: true, opacity: 0.25 });
    const colMesh = new THREE.Mesh(colGeo, colMat);
    colMesh.position.set(0, 0, 0.6);
    colMesh.rotation.x = Math.PI / 2;
    wpGroup.add(colMesh);

    // Floating Octahedron Apex Marker
    const apexGeo = new THREE.OctahedronGeometry(0.08);
    const apexMat = new THREE.MeshBasicMaterial({ color: wp.color, transparent: true, opacity: 0.85, wireframe: true });
    const apexMesh = new THREE.Mesh(apexGeo, apexMat);
    apexMesh.position.set(0, 0, 1.25);
    wpGroup.add(apexMesh);

    arenaEnvironmentGroup.add(wpGroup);
  });

  scene.add(arenaEnvironmentGroup);
}

// ============================================================================
// BUILD KINEMATICS TF TREE (49 LINKS / 48 JOINTS)
// ============================================================================

function buildKinematicsTree() {
  robotRoot = new THREE.Group();
  robotRoot.name = "haier_robot_root";
  scene.add(robotRoot);

  if (typeof motionState !== "undefined") {
    if (typeof motionState.worldX === "number") robotRoot.position.x = motionState.worldX;
    if (typeof motionState.worldY === "number") robotRoot.position.y = motionState.worldY;
    if (typeof motionState.chassisYaw === "number") robotRoot.rotation.z = motionState.chassisYaw;
  }

  const robotData = getActiveRobotData();
  if (!robotData) {
    console.error("Robot data not found for model: " + currentModelKey);
    return;
  }

  // 1. Create all link groups first
  for (const [linkName, linkInfo] of Object.entries(robotData.links)) {
    const linkGroup = new THREE.Group();
    linkGroup.name = "link_" + linkName;
    linkGroup.userData = { linkName: linkName, linkInfo: linkInfo };
    linkNodes[linkName] = linkGroup;
    linkMeshes[linkName] = [];
  }

  // Root is base_footprint
  const rootLink = linkNodes["base_footprint"] || linkNodes["base_link"];
  robotRoot.add(rootLink);

  // Add Contact Shadow Disk directly beneath base_footprint
  const shadowDiskGeo = new THREE.CircleGeometry(0.32, 32);
  const shadowDiskMat = new THREE.MeshBasicMaterial({
    color: 0x000000,
    transparent: true,
    opacity: 0.12,
    side: THREE.DoubleSide
  });
  const shadowDisk = new THREE.Mesh(shadowDiskGeo, shadowDiskMat);
  shadowDisk.position.set(0, 0, 0.001);
  rootLink.add(shadowDisk);

  const footprintRingGeo = new THREE.RingGeometry(0.24, 0.252, 48);
  const footprintRingMat = new THREE.MeshBasicMaterial({
    color: 0x0071e3,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.3
  });
  const footprintRing = new THREE.Mesh(footprintRingGeo, footprintRingMat);
  footprintRing.position.set(0, 0, 0.002);
  rootLink.add(footprintRing);

  // 2. Connect links through joint hierarchy
  for (const [jointName, jointInfo] of Object.entries(robotData.joints)) {
    const parentNode = linkNodes[jointInfo.parent];
    const childNode = linkNodes[jointInfo.child];

    if (!parentNode || !childNode) {
      console.warn(`Joint ${jointName}: parent or child missing!`, jointInfo);
      continue;
    }

    // Joint Fixed Origin Pivot
    const jointOriginGroup = new THREE.Group();
    jointOriginGroup.name = "origin_" + jointName;
    jointOriginGroup.position.set(jointInfo.xyz[0], jointInfo.xyz[1], jointInfo.xyz[2]);
    jointOriginGroup.rotation.set(jointInfo.rpy[0], jointInfo.rpy[1], jointInfo.rpy[2], "ZYX");
    parentNode.add(jointOriginGroup);

    // Joint Articulation Pivot (Rotates around joint axis)
    const articGroup = new THREE.Group();
    articGroup.name = "joint_" + jointName;
    articGroup.userData = {
      jointName: jointName,
      jointInfo: jointInfo,
      linkName: jointInfo.child,
      currentAngle: 0.0
    };
    jointOriginGroup.add(articGroup);

    // Child Link hangs beneath articulation group
    articGroup.add(childNode);

    // Store joint reference
    jointGroups[jointName] = articGroup;
    jointLimits[jointName] = {
      lower: jointInfo.lower || 0,
      upper: jointInfo.upper || 0,
      axis: jointInfo.axis || [0, 0, 1],
      type: jointInfo.type
    };

    // Add visual coordinate axes indicator (TF marker)
    const tfAxes = new THREE.AxesHelper(0.08);
    tfAxes.name = "tf_axes";
    tfAxes.visible = false; // Hidden by default to avoid visual clutter
    childNode.add(tfAxes);
  }
}

// ============================================================================
// LOAD ALL 45 REAL CAD STL MESHES (PARALLEL HTTP LOADER)
// ============================================================================

function loadAllCADMeshes() {
  const loader = new THREE.STLLoader();
  const robotData = getActiveRobotData();
  const meshEntries = Object.entries(robotData.links).filter(([_, info]) => !!info.mesh);

  const totalMeshes = meshEntries.length;
  let loadedCount = 0;
  const hudStatus = document.getElementById("hud-load-status");

  hudStatus.textContent = `加载 CAD 实物网格 (0/${totalMeshes})...`;

  meshEntries.forEach(([linkName, info]) => {
    const meshPath = info.mesh; // e.g. "haier_robot_urdf/meshes/base_link.stl"
    const linkGroup = linkNodes[linkName];

    loader.load(
      meshPath,
      (geometry) => {
        geometry.computeVertexNormals();

        // Assign Apple aesthetic material based on link purpose
        const material = createAppleMaterialForLink(linkName);

        const mesh = new THREE.Mesh(geometry, material);
        mesh.name = "cad_mesh_" + linkName;
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        mesh.userData = { linkName: linkName };

        linkGroup.add(mesh);
        linkMeshes[linkName].push(mesh);

        loadedCount++;
        hudStatus.textContent = `加载 CAD 实物网格 (${loadedCount}/${totalMeshes})...`;

        if (loadedCount >= totalMeshes) {
          hudStatus.textContent = "CAD 实物模型全部就绪";
          console.log("All 45 Haier Robot CAD meshes loaded successfully!");
        }
      },
      undefined,
      (err) => {
        console.warn(`Failed loading mesh ${meshPath} for link ${linkName}`, err);
        loadedCount++;
      }
    );
  });
}

// Generate Apple Design Industrial Materials
function createAppleMaterialForLink(linkName) {
  // 1. Base Link (Apple Ceramic White Body)
  if (linkName === "base_link") {
    return new THREE.MeshStandardMaterial({
      color: 0xf6f7fa,
      roughness: 0.28,
      metalness: 0.12,
      name: "mat_base_chassis"
    });
  }

  // 2. Wheels (Space Gray Matte Rubber with High Traction)
  if (linkName.includes("wheel")) {
    return new THREE.MeshStandardMaterial({
      color: 0x24262b,
      roughness: 0.82,
      metalness: 0.15,
      name: "mat_wheels"
    });
  }

  // 3. Neck / Gimbal Joint (Anodized Silver Aluminum)
  if (linkName === "bozi_Link") {
    return new THREE.MeshStandardMaterial({
      color: 0xd4d7e0,
      metalness: 0.65,
      roughness: 0.25,
      name: "mat_neck_aluminum"
    });
  }

  // 4. Head Display Screen Tablet (Glossy Obsidian Bezel)
  if (linkName === "pingmu_Link") {
    return new THREE.MeshStandardMaterial({
      color: 0x18191c,
      metalness: 0.88,
      roughness: 0.12,
      name: "mat_head_screen"
    });
  }

  // 5. Cameras & Optical Units
  if (linkName.includes("camer") || linkName.includes("camera")) {
    return new THREE.MeshStandardMaterial({
      color: 0x222327,
      metalness: 0.75,
      roughness: 0.25,
      name: "mat_camera_body"
    });
  }

  // 6. Bluesea LiDAR Puck
  if (linkName.includes("leidar") || linkName.includes("scan")) {
    return new THREE.MeshStandardMaterial({
      color: 0x222428,
      metalness: 0.8,
      roughness: 0.25,
      name: "mat_lidar"
    });
  }

  // 7. Arm Bases (Anodized Silver Brackets)
  if (linkName.includes("arm_base")) {
    return new THREE.MeshStandardMaterial({
      color: 0xd6d9e0,
      metalness: 0.6,
      roughness: 0.28,
      name: "mat_arm_base"
    });
  }

  // 8. Arm Joints (J1 ~ J5 - White Ceramic with Silver/Space Gray Accents)
  if (linkName.includes("arm_J1") || linkName.includes("arm_J3") || linkName.includes("arm_J5")) {
    return new THREE.MeshStandardMaterial({
      color: 0xf6f7fa,
      roughness: 0.26,
      metalness: 0.12,
      name: "mat_arm_white"
    });
  }
  if (linkName.includes("arm_J2") || linkName.includes("arm_J4")) {
    return new THREE.MeshStandardMaterial({
      color: 0xd2d5dd,
      metalness: 0.55,
      roughness: 0.3,
      name: "mat_arm_silver"
    });
  }

  // 9. Wrists (Titanium / Silver Aluminum)
  if (linkName.includes("wrist")) {
    return new THREE.MeshStandardMaterial({
      color: 0xc8cbd4,
      metalness: 0.7,
      roughness: 0.25,
      name: "mat_wrist"
    });
  }

  // 10.1 ROHand LiteS 5-Finger Dexterous Hand Parts
  if (linkName.includes("rohand_") && linkName.includes("base_link")) {
    return new THREE.MeshStandardMaterial({
      color: 0x9ca0ab, // Apple Space Gray / Anodized Titanium Palm Chassis
      metalness: 0.70,
      roughness: 0.28,
      name: "mat_rohand_base"
    });
  }
  if (linkName.includes("rohand_") && (linkName.includes("slider") || linkName.includes("connecting") || linkName.includes("th_root"))) {
    return new THREE.MeshStandardMaterial({
      color: 0x767a84, // Graphite / Anodized Titanium Mechanism Accents
      metalness: 0.75,
      roughness: 0.26,
      name: "mat_rohand_slider"
    });
  }
  if (linkName.includes("rohand_")) {
    return new THREE.MeshStandardMaterial({
      color: 0xf5f6fa, // Ceramic Bionic Finger Bone Shell
      metalness: 0.12,
      roughness: 0.28,
      name: "mat_rohand_finger"
    });
  }

  // 10. Fingers & Grippers (Ceramic White with Soft Touch Polymer)
  if (linkName.includes("finger")) {
    return new THREE.MeshStandardMaterial({
      color: 0xf2f4f8,
      roughness: 0.35,
      metalness: 0.1,
      name: "mat_finger"
    });
  }

  // 11. Cliff & Sonar & IR Sensors
  if (linkName.includes("xuanya") || linkName.includes("chaosheng") || linkName.includes("hongwai") || linkName.includes("IMU")) {
    return new THREE.MeshStandardMaterial({
      color: 0x3a3c42,
      metalness: 0.7,
      roughness: 0.3,
      name: "mat_sensor"
    });
  }

  // Default fallback
  return new THREE.MeshStandardMaterial({
    color: 0xe0e3ea,
    roughness: 0.3,
    metalness: 0.2
  });
}

// ============================================================================
// ACTIVE SCREEN DISPLAY TEXTURE (Friendly Robot Eyes)
// ============================================================================

function setupFaceDisplay() {
  const pingmuGroup = linkNodes["pingmu_Link"];
  if (!pingmuGroup) return;

  faceCanvas = document.createElement("canvas");
  faceCanvas.width = 640;
  faceCanvas.height = 480;
  faceCtx = faceCanvas.getContext("2d");

  faceTexture = new THREE.CanvasTexture(faceCanvas);
  faceTexture.encoding = THREE.sRGBEncoding;

  // Screen Geometry accurately calibrated to fit the full physical display bezel of pingmu_Link.stl
  // Exact screen area: width = 0.295m, height = 0.225m (perfectly fits inside 0.322m x 0.233m CAD front glass)
  const screenGeo = new THREE.PlaneGeometry(0.295, 0.225);
  const screenMat = new THREE.MeshBasicMaterial({
    map: faceTexture,
    transparent: true,
    opacity: 0.99,
    side: THREE.FrontSide, // Front only, natural backface culling
    depthTest: true,
    depthWrite: false,     // Prevents depth buffer conflicts
    polygonOffset: true,
    polygonOffsetFactor: -2.0,
    polygonOffsetUnits: -6.0
  });

  faceScreenMesh = new THREE.Mesh(screenGeo, screenMat);
  faceScreenMesh.renderOrder = 999; // Render on top of pingmu_Link mesh

  // Exact CAD normal of the tilted front screen is (0.948811, 0, 0.315844)
  const normal = new THREE.Vector3(0.948811, 0, 0.315844).normalize();
  const up = new THREE.Vector3(-0.315844, 0, 0.948811).normalize();
  // Right-handed basis: right x up = normal (+Z of PlaneGeometry faces user)
  const right = new THREE.Vector3(0, 1, 0); 

  const rotMatrix = new THREE.Matrix4().makeBasis(right, up, normal);
  faceScreenMesh.rotation.setFromRotationMatrix(rotMatrix);

  // Positioned directly flush on the front curved glass plane
  // Center: normal projection = 0.0553m (0.05mm above CAD maximum crest 0.05525m), up projection = 0.05195m
  const xMid = 0.03606;
  const yMid = 0.0;
  const zMid = 0.06676;
  faceScreenMesh.position.set(xMid, yMid, zMid);

  pingmuGroup.add(faceScreenMesh);

  drawRobotFace(0);
}

function drawRobotFace(timeSec) {
  if (!faceCtx) return;
  const t = (typeof timeSec === "number" && Number.isFinite(timeSec)) ? Math.abs(timeSec) : 0;

  // Clear background to fully transparent
  faceCtx.clearRect(0, 0, 640, 480);

  // Rounded bezel display area (seamlessly fits inside physical rounded bezel)
  faceCtx.save();
  pathRoundedRect(faceCtx, 12, 12, 616, 456, 32);
  faceCtx.clip();

  // Background: Deep Obsidian Dark with Subtle Radial Glow
  const bgGrad = faceCtx.createRadialGradient(320, 240, 40, 320, 240, 360);
  bgGrad.addColorStop(0, "#0d1424");
  bgGrad.addColorStop(1, "#070a10");
  faceCtx.fillStyle = bgGrad;
  faceCtx.fillRect(0, 0, 640, 480);

  // Subtle Futuristic Digital Hex / Grid Pattern
  faceCtx.strokeStyle = "rgba(0, 113, 227, 0.12)";
  faceCtx.lineWidth = 1;
  for (let x = 0; x < 640; x += 40) {
    faceCtx.beginPath();
    faceCtx.moveTo(x, 0);
    faceCtx.lineTo(x, 480);
    faceCtx.stroke();
  }
  for (let y = 0; y < 480; y += 40) {
    faceCtx.beginPath();
    faceCtx.moveTo(0, y);
    faceCtx.lineTo(640, y);
    faceCtx.stroke();
  }

  // Top Status Bar (Apple Style System Status)
  faceCtx.fillStyle = "rgba(255, 255, 255, 0.65)";
  faceCtx.font = "600 13px -apple-system, BlinkMacSystemFont, 'SF Pro Display', sans-serif";
  faceCtx.fillText("HAIER S01 • AUTONOMOUS ROS2", 36, 38);

  // Online indicator dot
  faceCtx.fillStyle = "#34c759";
  faceCtx.beginPath();
  faceCtx.arc(24, 34, 4.5, 0, Math.PI * 2);
  faceCtx.fill();

  // Right telemetry
  faceCtx.fillStyle = "rgba(255, 255, 255, 0.55)";
  faceCtx.font = "12px var(--font-mono, monospace)";
  faceCtx.fillText("BAT 98% ⚡  5G  SLAM ACTIVE", 430, 38);

  // Bottom Subtitle & Face Modes
  if (currentPreset === "heart" || (currentPreset === "gesture" && activeGestureKey === "heart")) {
    // 1. Glowing Pink Heart Eyes (♥♥)
    const heartPulse = 1.0 + Math.sin(t * 5.0) * 0.08;
    const heartSize = 72 * heartPulse;

    faceCtx.shadowColor = "#ff2d55";
    faceCtx.shadowBlur = 25;
    drawHeart(faceCtx, 180, 205, heartSize, "#ff2d55");
    drawHeart(faceCtx, 460, 205, heartSize, "#ff2d55");

    // Blushing Pink Cheeks
    faceCtx.shadowBlur = 10;
    faceCtx.fillStyle = "rgba(255, 45, 85, 0.35)";
    faceCtx.beginPath();
    faceCtx.ellipse(135, 275, 26, 14, 0, 0, Math.PI * 2);
    faceCtx.ellipse(505, 275, 26, 14, 0, 0, Math.PI * 2);
    faceCtx.fill();

    // Sweet Smile
    faceCtx.shadowBlur = 8;
    faceCtx.shadowColor = "#ff2d55";
    faceCtx.strokeStyle = "#ff7597";
    faceCtx.lineWidth = 4;
    faceCtx.beginPath();
    faceCtx.arc(320, 310, 45, Math.PI * 0.2, Math.PI * 0.8);
    faceCtx.stroke();
    faceCtx.shadowBlur = 0;

    faceCtx.fillStyle = "rgba(255, 117, 151, 0.9)";
    faceCtx.font = "600 12px -apple-system, BlinkMacSystemFont, 'SF Pro Display', sans-serif";
    faceCtx.fillText("💖 SWEET HEART INTERACTION • 比心互动 💖", 185, 435);
  } else if (currentPreset === "bow") {
    // 2. Gentle Closed Crescent Eyes (◠‿◠) for Polite Bow
    faceCtx.shadowColor = "#56ccf2";
    faceCtx.shadowBlur = 18;
    faceCtx.strokeStyle = "#56ccf2";
    faceCtx.lineWidth = 7;
    faceCtx.lineCap = "round";

    faceCtx.beginPath();
    faceCtx.arc(180, 225, 36, Math.PI * 1.15, Math.PI * 1.85);
    faceCtx.stroke();

    faceCtx.beginPath();
    faceCtx.arc(460, 225, 36, Math.PI * 1.15, Math.PI * 1.85);
    faceCtx.stroke();

    faceCtx.beginPath();
    faceCtx.arc(320, 320, 40, Math.PI * 0.25, Math.PI * 0.75);
    faceCtx.stroke();
    faceCtx.shadowBlur = 0;

    faceCtx.fillStyle = "rgba(86, 204, 242, 0.85)";
    faceCtx.font = "600 12px -apple-system, BlinkMacSystemFont, 'SF Pro Display', sans-serif";
    faceCtx.fillText("HOSPITALITY BOW • 鞠躬致意 欢迎贵宾", 205, 435);
  } else if (currentPreset === "gesture" && activeGestureKey === "ok") {
    // 3. Playful Winking Eyes for OK Gesture (^_-)
    faceCtx.shadowColor = "#34c759";
    faceCtx.shadowBlur = 18;

    // Left Eye: Open with bright green glow
    faceCtx.fillStyle = "#34c759";
    drawRoundedRect(faceCtx, 140, 180, 80, 80, 40);
    faceCtx.fillStyle = "#ffffff";
    faceCtx.beginPath();
    faceCtx.arc(170, 210, 10, 0, Math.PI * 2);
    faceCtx.fill();

    // Right Eye: Playful Wink Crescent
    faceCtx.strokeStyle = "#34c759";
    faceCtx.lineWidth = 8;
    faceCtx.lineCap = "round";
    faceCtx.beginPath();
    faceCtx.arc(460, 220, 36, Math.PI * 0.2, Math.PI * 0.8);
    faceCtx.stroke();

    // Cheerful Smile
    faceCtx.beginPath();
    faceCtx.arc(320, 310, 42, Math.PI * 0.15, Math.PI * 0.85);
    faceCtx.stroke();
    faceCtx.shadowBlur = 0;

    faceCtx.fillStyle = "rgba(52, 199, 89, 0.9)";
    faceCtx.font = "600 12px -apple-system, BlinkMacSystemFont, 'SF Pro Display', sans-serif";
    faceCtx.fillText("👌 ALL SYSTEMS GO • 完美OK手势", 225, 435);
  } else if (rpsGameActive || rpsBattleInProgress) {
    // 4. Rock Paper Scissors Game Battle Face
    const glowCol = rpsBattleInProgress ? "#ff9500" : "#00f0ff";
    faceCtx.shadowColor = glowCol;
    faceCtx.shadowBlur = 20;

    // Center Large Emoji / Icon
    const emojiMap = { rock: "✊", peace: "✌️", open: "🖐️" };
    const curEmoji = emojiMap[rpsCurrentChoiceKey] || "✊";
    
    faceCtx.font = "78px -apple-system, BlinkMacSystemFont, sans-serif";
    faceCtx.textAlign = "center";
    faceCtx.fillText(curEmoji, 320, 245);
    faceCtx.textAlign = "start"; // restore

    // Glowing Cheerful Eyes
    faceCtx.fillStyle = glowCol;
    drawRoundedRect(faceCtx, 120, 190, 56, 56, 28);
    drawRoundedRect(faceCtx, 464, 190, 56, 56, 28);

    faceCtx.shadowBlur = 0;
    faceCtx.fillStyle = "#ffffff";
    faceCtx.font = "600 14px -apple-system, BlinkMacSystemFont, sans-serif";
    if (rpsBattleInProgress) {
      faceCtx.fillStyle = "#ff9500";
      faceCtx.fillText("⚡ 剪刀石头布 对决中... ⚡", 225, 435);
    } else {
      faceCtx.fillText(`🤖 机器人出拳: ${rpsLabels[rpsCurrentChoiceKey]}`, 220, 435);
    }
  } else {
    // 3. Default or Guide Eyes (Blue OLED with specular highlights)
    const isGuide = currentPreset === "guide";
    const gazeX = isGuide ? 30 : Math.sin(t * 0.9) * 14;
    const gazeY = isGuide ? -6 : Math.cos(t * 0.6) * 6;

    const blinkCycle = (t % 3.5);
    const isBlinking = !isGuide && (blinkCycle > 3.3);
    const blinkFactor = isBlinking ? Math.max(0.08, 1.0 - (blinkCycle - 3.3) / 0.1) : 1.0;

    const eyeW = 96;
    const eyeH = Math.max(8, 92 * blinkFactor);
    const eyeY = 220 + gazeY - eyeH / 2;
    const eyeRadius = Math.min(36, eyeH / 2);

    const glow = 18 + Math.sin(t * 4) * 4;
    faceCtx.shadowColor = "#0071e3";
    faceCtx.shadowBlur = glow;

    // Left Eye
    const leftEyeX = 180 + gazeX - eyeW / 2;
    const eyeGradL = faceCtx.createLinearGradient(leftEyeX, eyeY, leftEyeX, eyeY + eyeH);
    eyeGradL.addColorStop(0, "#56ccf2");
    eyeGradL.addColorStop(1, "#0071e3");
    faceCtx.fillStyle = eyeGradL;
    drawRoundedRect(faceCtx, leftEyeX, eyeY, eyeW, eyeH, eyeRadius);

    // Right Eye
    const rightEyeX = 460 + gazeX - eyeW / 2;
    const eyeGradR = faceCtx.createLinearGradient(rightEyeX, eyeY, rightEyeX, eyeY + eyeH);
    eyeGradR.addColorStop(0, "#56ccf2");
    eyeGradR.addColorStop(1, "#0071e3");
    faceCtx.fillStyle = eyeGradR;
    drawRoundedRect(faceCtx, rightEyeX, eyeY, eyeW, eyeH, eyeRadius);

    // Specular Highlights
    if (!isBlinking) {
      faceCtx.shadowBlur = 0;
      faceCtx.fillStyle = "rgba(255, 255, 255, 0.75)";
      faceCtx.beginPath();
      faceCtx.arc(leftEyeX + 32, eyeY + 28, 9, 0, Math.PI * 2);
      faceCtx.arc(rightEyeX + 32, eyeY + 28, 9, 0, Math.PI * 2);
      faceCtx.fill();

      faceCtx.fillStyle = "rgba(255, 255, 255, 0.45)";
      faceCtx.beginPath();
      faceCtx.arc(leftEyeX + 58, eyeY + 54, 5, 0, Math.PI * 2);
      faceCtx.arc(rightEyeX + 58, eyeY + 54, 5, 0, Math.PI * 2);
      faceCtx.fill();
    }

    // Friendly Smile Wave
    faceCtx.shadowBlur = 8;
    faceCtx.shadowColor = "#0071e3";
    faceCtx.strokeStyle = "rgba(56, 189, 248, 0.75)";
    faceCtx.lineWidth = 3.5;
    faceCtx.beginPath();
    const smileY = 360 + Math.sin(t * 2.5) * 3;
    faceCtx.moveTo(270, smileY);
    faceCtx.quadraticCurveTo(320, smileY + 22, 370, smileY);
    faceCtx.stroke();
    faceCtx.shadowBlur = 0;

    // Subtitle
    faceCtx.fillStyle = "rgba(255, 255, 255, 0.4)";
    faceCtx.font = "11px -apple-system, BlinkMacSystemFont, 'SF Pro Display', sans-serif";
    if (rpsGameActive) {
      faceCtx.fillStyle = "rgba(0, 240, 255, 0.85)";
      faceCtx.fillText(`✊✌️🖐️ 猜拳对决: ${rpsLabels[rpsCurrentChoiceKey]}`, 220, 435);
    } else if (isGuide) {
      faceCtx.fillText("EXHIBITION GUIDE • NAVIGATION POINTER", 195, 435);
    } else {
      faceCtx.fillText("EMBODIED SERVICE ROBOT • DUAL 6-DOF ARMS", 195, 435);
    }
  }

  faceCtx.restore();

  if (faceTexture) faceTexture.needsUpdate = true;
}

function drawHeart(ctx, x, y, size, color) {
  ctx.save();
  ctx.fillStyle = color;
  ctx.beginPath();
  const topH = size * 0.3;
  ctx.moveTo(x, y + topH);
  ctx.bezierCurveTo(x, y - topH * 0.5, x - size / 2, y - topH * 0.5, x - size / 2, y + topH);
  ctx.bezierCurveTo(x - size / 2, y + (size + topH) / 2, x, y + size * 0.85, x, y + size);
  ctx.bezierCurveTo(x, y + size * 0.85, x + size / 2, y + (size + topH) / 2, x + size / 2, y + topH);
  ctx.bezierCurveTo(x + size / 2, y - topH * 0.5, x, y - topH * 0.5, x, y + topH);
  ctx.closePath();
  ctx.fill();

  // Specular sheen dot
  ctx.fillStyle = "rgba(255, 255, 255, 0.65)";
  ctx.beginPath();
  ctx.arc(x - size * 0.22, y + size * 0.22, size * 0.1, 0, Math.PI * 2);
  ctx.fill();
  ctx.restore();
}

function pathRoundedRect(ctx, x, y, width, height, radius) {
  ctx.beginPath();
  ctx.moveTo(x + radius, y);
  ctx.lineTo(x + width - radius, y);
  ctx.quadraticCurveTo(x + width, y, x + width, y + radius);
  ctx.lineTo(x + width, y + height - radius);
  ctx.quadraticCurveTo(x + width, y + height, x + width - radius, y + height);
  ctx.lineTo(x + radius, y + height);
  ctx.quadraticCurveTo(x, y + height, x, y + height - radius);
  ctx.lineTo(x, y + radius);
  ctx.quadraticCurveTo(x, y, x + radius, y);
  ctx.closePath();
}

function drawRoundedRect(ctx, x, y, width, height, radius) {
  pathRoundedRect(ctx, x, y, width, height, radius);
  ctx.fill();
}

// ============================================================================
// SENSORS & FOV VISION OVERLAYS
// ============================================================================

function setupSensorsAndVisuals() {
  // 1. LiDAR 360° Scan Ring & Rotating Laser Beam on leidar_Link
  const lidarGroup = linkNodes["leidar_Link"] || linkNodes["base_scan"];
  if (lidarGroup) {
    // 360° Point Cloud Scan Disk on horizontal XY plane
    const ringGeo = new THREE.RingGeometry(0.12, 1.8, 48);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0x0071e3,
      transparent: true,
      opacity: 0.1,
      side: THREE.DoubleSide
    });
    lidarRing = new THREE.Mesh(ringGeo, ringMat);
    lidarRing.position.set(0, 0, 0.015);
    lidarGroup.add(lidarRing);

    // Rotating Laser Beam Line strictly on horizontal XY plane
    const beamGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0.015),
      new THREE.Vector3(1.8, 0, 0.015)
    ]);
    const beamMat = new THREE.LineBasicMaterial({
      color: 0x0071e3,
      linewidth: 2,
      transparent: true,
      opacity: 0.85
    });
    lidarBeam = new THREE.Line(beamGeo, beamMat);
    lidarGroup.add(lidarBeam);
  }

  // 2. Lower Camera (camer2_Link) FOV Visual Cone
  const cam2Group = linkNodes["camer2_Link"];
  if (cam2Group) {
    cam2Frustum = createCameraFrustum(0.7, 0.45, 0.5, 0xff9500);
    cam2Group.add(cam2Frustum);
  }

  // 3. Upper Camera (camer1_Link) FOV Visual Cone
  const cam1Group = linkNodes["camer1_Link"];
  if (cam1Group) {
    cam1Frustum = createCameraFrustum(0.7, 0.45, 0.6, 0x0071e3);
    cam1Group.add(cam1Frustum);
  }

  // 4. Ultrasonic Sonar Wave Rings on chaosheng_Link
  const chaoshengGroup = linkNodes["chaosheng_Link"];
  if (chaoshengGroup) {
    for (let i = 0; i < 3; i++) {
      const waveGeo = new THREE.RingGeometry(0.04 + i * 0.08, 0.045 + i * 0.08, 24, 1, 0, Math.PI);
      const waveMat = new THREE.MeshBasicMaterial({
        color: 0x0071e3,
        transparent: true,
        opacity: 0.4 - i * 0.1,
        side: THREE.DoubleSide
      });
      const waveMesh = new THREE.Mesh(waveGeo, waveMat);
      waveMesh.rotation.y = -Math.PI / 2; // Face forward
      waveMesh.position.set(0.02 + i * 0.06, 0, 0);
      chaoshengGroup.add(waveMesh);
      sonarWaves.push(waveMesh);
    }
  }

  // 5. 4-Way Cliff Sensor Lasers on xuanya1 ~ xuanya4
  ["xuanya1_Link", "xuanya2_Link", "xuanya3_Link", "xuanya4_Link"].forEach((cName) => {
    const cGroup = linkNodes[cName];
    if (cGroup) {
      // In xuanya_Link local frame:
      // Due to rpy = [0, pi/2, 0] (Pitch = 90 deg around Y):
      // +X points straight DOWN toward the floor (world -Z)
      // +Z points straight FORWARD (world +X)
      // +Y points LEFT (world +Y)
      // Distance from sensor aperture to floor in +X direction is ~0.0350m

      // Downward red laser beam (from sensor aperture to floor)
      const beamLength = 0.0350;
      const laserGeo = new THREE.CylinderGeometry(0.0015, 0.0015, beamLength, 8);
      const laserMat = new THREE.MeshBasicMaterial({
        color: 0xff3b30,
        transparent: true,
        opacity: 0.85
      });
      const laser = new THREE.Mesh(laserGeo, laserMat);
      // Align cylinder axis (default Y) to local +X axis (downward):
      laser.rotation.z = -Math.PI / 2;
      laser.position.set(beamLength / 2, 0, 0);
      cGroup.add(laser);

      // Red ground spot (地面红外光斑) lying FLAT on the floor
      const spotGroup = new THREE.Group();
      // Position at ground plane level (0.0348m down in +X, leaving 0.2mm to avoid grid z-fighting)
      spotGroup.position.set(0.0348, 0, 0);
      // Align disc normal (default +Z) to +X so it lies parallel to horizontal floor:
      spotGroup.rotation.y = Math.PI / 2;

      // Inner bright probe disc
      const coreGeo = new THREE.CircleGeometry(0.015, 32);
      const coreMat = new THREE.MeshBasicMaterial({
        color: 0xff3b30,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.85
      });
      const coreMesh = new THREE.Mesh(coreGeo, coreMat);
      spotGroup.add(coreMesh);

      // Outer soft halo ring
      const haloGeo = new THREE.RingGeometry(0.015, 0.026, 32);
      const haloMat = new THREE.MeshBasicMaterial({
        color: 0xff453a,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.35
      });
      const haloMesh = new THREE.Mesh(haloGeo, haloMat);
      spotGroup.add(haloMesh);

      cGroup.add(spotGroup);
      cliffBeams.push({ laser, spot: spotGroup, halo: haloMesh });
    }
  });
}

function createCameraFrustum(fovX, fovY, depth, hexColor) {
  const group = new THREE.Group();
  const halfW = Math.tan(fovX / 2) * depth;
  const halfH = Math.tan(fovY / 2) * depth;

  // Frustum pyramid geometry
  const p0 = new THREE.Vector3(0, 0, 0);
  const p1 = new THREE.Vector3(depth, halfW, halfH);
  const p2 = new THREE.Vector3(depth, -halfW, halfH);
  const p3 = new THREE.Vector3(depth, -halfW, -halfH);
  const p4 = new THREE.Vector3(depth, halfW, -halfH);

  const points = [
    p0, p1, p2, p0, p3, p4, p0,
    p1, p4, p3, p2, p1
  ];

  const lineGeo = new THREE.BufferGeometry().setFromPoints(points);
  const lineMat = new THREE.LineBasicMaterial({ color: hexColor, transparent: true, opacity: 0.35 });
  const lines = new THREE.Line(lineGeo, lineMat);
  group.add(lines);

  return group;
}

// ============================================================================
// GROUND STEERING & CHASSIS ROTATION VISUAL REFERENCE SYSTEM
// ============================================================================

let steeringReferenceGroup = null;
let dynamicTurnArc = null;
let headingArrow = null;

function createSteeringVisualReference() {
  if (steeringReferenceGroup) {
    scene.remove(steeringReferenceGroup);
  }

  steeringReferenceGroup = new THREE.Group();
  steeringReferenceGroup.name = "steering_reference_group";
  steeringReferenceGroup.position.set(0, 0, 0.002);

  // 1. Fixed Ground Compass Dial (360° 方位基准罗盘)
  const ringGeo = new THREE.RingGeometry(0.38, 0.388, 64);
  const ringMat = new THREE.MeshBasicMaterial({
    color: 0x0071e3,
    transparent: true,
    opacity: 0.35,
    side: THREE.DoubleSide
  });
  const ringMesh = new THREE.Mesh(ringGeo, ringMat);
  steeringReferenceGroup.add(ringMesh);

  // 4 Cardinal Direction Tick Marks on the Ground (前/后/左/右基准)
  [0, Math.PI / 2, Math.PI, -Math.PI / 2].forEach((angle, idx) => {
    const tickGeo = new THREE.PlaneGeometry(0.045, 0.005);
    const tickMat = new THREE.MeshBasicMaterial({
      color: idx === 0 ? 0xff3b30 : 0x0071e3,
      transparent: true,
      opacity: 0.75,
      side: THREE.DoubleSide
    });
    const tick = new THREE.Mesh(tickGeo, tickMat);
    tick.position.set(Math.cos(angle) * 0.385, Math.sin(angle) * 0.385, 0);
    tick.rotation.z = angle;
    steeringReferenceGroup.add(tick);
  });

  // 2. Dynamic Heading Arrow Group (随机器人旋转的航向指示)
  headingArrow = new THREE.Group();
  const arrowConeGeo = new THREE.ConeGeometry(0.035, 0.08, 16);
  arrowConeGeo.rotateZ(-Math.PI / 2); // Point along +X (robot front)
  const arrowConeMat = new THREE.MeshBasicMaterial({ color: 0x0071e3 });
  const arrowCone = new THREE.Mesh(arrowConeGeo, arrowConeMat);
  arrowCone.position.set(0.385, 0, 0);
  headingArrow.add(arrowCone);

  // Heading Pointer Line
  const lineGeo = new THREE.PlaneGeometry(0.36, 0.004);
  const lineMat = new THREE.MeshBasicMaterial({ color: 0x0071e3, transparent: true, opacity: 0.6, side: THREE.DoubleSide });
  const lineMesh = new THREE.Mesh(lineGeo, lineMat);
  lineMesh.position.set(0.18, 0, 0);
  headingArrow.add(lineMesh);

  steeringReferenceGroup.add(headingArrow);

  // 3. Dynamic Turning Swirl Arc (角速度转弯动态指示光弧)
  const arcGeo = new THREE.RingGeometry(0.32, 0.35, 48, 1, 0, Math.PI * 0.6);
  const arcMat = new THREE.MeshBasicMaterial({
    color: 0xff9500,
    transparent: true,
    opacity: 0.85,
    side: THREE.DoubleSide
  });
  dynamicTurnArc = new THREE.Mesh(arcGeo, arcMat);
  dynamicTurnArc.visible = false;
  steeringReferenceGroup.add(dynamicTurnArc);

  scene.add(steeringReferenceGroup);
}

function updateSteeringVisualReference(angularVel, chassisYaw, delta) {
  if (headingArrow) {
    headingArrow.rotation.z = chassisYaw;
  }

  if (dynamicTurnArc) {
    if (Math.abs(angularVel) > 0.05) {
      dynamicTurnArc.visible = true;
      const isLeft = angularVel > 0;
      dynamicTurnArc.material.color.setHex(isLeft ? 0x0071e3 : 0xff9500);
      dynamicTurnArc.rotation.z += (isLeft ? 1 : -1) * Math.abs(angularVel) * delta * 1.5;
    } else {
      dynamicTurnArc.visible = false;
    }
  }
}

// ============================================================================
// FORWARD KINEMATICS CONTROL FUNCTIONS
// ============================================================================

// Rotate a joint by angleRad around its URDF specified axis vector
function setJointAngle(jointName, angleRad) {
  const articGroup = jointGroups[jointName];
  if (!articGroup) return;

  const jointInfo = articGroup.userData.jointInfo;
  const rawAxis = jointInfo.axis || [0, 0, 1];
  const axis = new THREE.Vector3(rawAxis[0], rawAxis[1], rawAxis[2]).normalize();

  if (jointInfo.type === "prismatic") {
    // Linear displacement along prismatic axis (angleRad is displacement in meters)
    articGroup.position.copy(axis.clone().multiplyScalar(angleRad));
  } else {
    articGroup.quaternion.setFromAxisAngle(axis, angleRad);
  }
  articGroup.userData.currentAngle = angleRad;
}

function getJointAngle(jointName) {
  const articGroup = jointGroups[jointName];
  return articGroup ? (articGroup.userData.currentAngle || 0) : 0;
}

// Dexterous Hand Grasp (Supports 5-Finger ROHand & 3-Finger Gripper)
// Low-level joint articulation application
function applySingleFingerJoints(side, fingerKey, val) {
  const is5Dof = currentModelKey === "5dof";
  const pre = side === "left" ? "rohand_l_" : "rohand_r_";
  const sidePre = side === "left" ? "l" : "r";

  if (is5Dof) {
    if (fingerKey === "th_opp") {
      // Opposition rotation (0° ~ 60°)
      const rad = THREE.MathUtils.degToRad(val);
      setJointAngle(pre + "th_root_link", rad);
      const valEl = document.getElementById(`val-${sidePre}-th-opp`);
      if (valEl) valEl.textContent = `${Math.round(val)}°`;
    } else if (fingerKey === "th_flex") {
      // Thumb flexion curl (0% ~ 100%)
      const pct = Math.max(0, Math.min(100, val)) / 100.0;
      const thFlex = -pct * 0.55;
      setJointAngle(pre + "th_proximal_link", thFlex);
      setJointAngle(pre + "th_distal_link", thFlex);
      setJointAngle(pre + "th_connecting_link", thFlex);
      const valEl = document.getElementById(`val-${sidePre}-th-flex`);
      if (valEl) valEl.textContent = `${Math.round(val)}%`;
    } else if (["if", "mf", "rf", "lf"].includes(fingerKey)) {
      // Four finger flexion (0% ~ 100%) - can curl to MAXIMUM tight fist (1.22 rad / 1.10 rad)
      const pct = Math.max(0, Math.min(100, val)) / 100.0;
      const fProx = pct * 1.22;
      const fDist = pct * 1.10;
      const fLink = pct * 1.18;

      setJointAngle(pre + fingerKey + "_proximal_link", fProx);
      setJointAngle(pre + fingerKey + "_distal_link", fDist);
      setJointAngle(pre + fingerKey + "_connecting_link", fLink);
      setJointAngle(pre + fingerKey + "_slider_abpart_link", fLink);
      setJointAngle(pre + fingerKey + "_slider_link", 0);

      const valEl = document.getElementById(`val-${sidePre}-${fingerKey}`);
      if (valEl) valEl.textContent = `${Math.round(val)}%`;
    }
  } else {
    // 3-Finger Classic Gripper (食指 if, 中指 mf, 拇指 th_flex/th_opp)
    const pct = Math.max(0, Math.min(100, val)) / 100.0;

    if (fingerKey === "if") {
      // Index Finger (食指)
      if (side === "left") {
        setJointAngle("left_index_finger_1_joint", pct * 1.22);
        setJointAngle("left_index_finger_2_joint", -pct * 1.39);
      } else {
        setJointAngle("right_index_finger_1_joint", pct * 1.22);
        setJointAngle("right_index_finger_2_joint", pct * 1.39);
      }
      const valEl = document.getElementById(`val-${sidePre}-if`);
      if (valEl) valEl.textContent = `${Math.round(val)}%`;
    } else if (fingerKey === "mf") {
      // Middle Finger (中指)
      if (side === "left") {
        setJointAngle("left_middle_finger_1_joint", pct * 1.22);
        setJointAngle("left_middle_finger_2_joint", -pct * 1.39);
      } else {
        setJointAngle("right_middle_finger_1_joint", -pct * 1.22);
        setJointAngle("right_middle_finger_2_joint", -pct * 1.39);
      }
      const valEl = document.getElementById(`val-${sidePre}-mf`);
      if (valEl) valEl.textContent = `${Math.round(val)}%`;
    } else if (fingerKey === "th_flex") {
      // Thumb (大拇指)
      if (side === "left") {
        setJointAngle("left_thumb_finger_1_joint", pct * 1.1);
        setJointAngle("left_thumb_finger_2_joint", pct * 1.2);
      } else {
        setJointAngle("right_thumb_finger_1_joint", pct * 1.1);
        setJointAngle("right_thumb_finger_2_joint", -pct * 1.2);
      }
      const valEl = document.getElementById(`val-${sidePre}-th-flex`);
      if (valEl) valEl.textContent = `${Math.round(val)}%`;
    }
  }

  // Synchronize range slider value in UI
  const sliderKey = fingerKey === "th_opp" ? "th-opp" : (fingerKey === "th_flex" ? "th-flex" : fingerKey);
  const sliderEl = document.getElementById(`slider-${sidePre}-${sliderKey}`);
  if (sliderEl && Math.abs(parseFloat(sliderEl.value) - val) > 0.5) {
    sliderEl.value = val;
  }
}

// Individual Finger Drive with Smooth Tween Interpolation (Universal 5-DoF / 3-DoF)
function setSingleFinger(side, fingerKey, val, immediate = false) {
  if (!fingerTweenState || !fingerTweenState.targets || !fingerTweenState.targets[side]) return;

  fingerTweenState.targets[side][fingerKey] = val;

  if (immediate) {
    fingerTweenState[side][fingerKey] = val;
    applySingleFingerJoints(side, fingerKey, val);
  }
}

// 60FPS Smooth Tweening loop for fingers (Universal 5-DoF / 3-DoF)
function updateFingerTween(delta) {
  const rate = Math.min(1.0, delta * 14.0); // 14.0/s smooth organic response
  const is5Dof = currentModelKey === "5dof";
  const keys = is5Dof
    ? ["th_opp", "th_flex", "if", "mf", "rf", "lf"]
    : ["th_flex", "if", "mf"];

  ["left", "right"].forEach(side => {
    keys.forEach(k => {
      const cur = fingerTweenState[side][k];
      const tgt = fingerTweenState.targets[side][k];
      if (Math.abs(tgt - cur) > 0.15) {
        const next = cur + (tgt - cur) * rate;
        fingerTweenState[side][k] = next;
        applySingleFingerJoints(side, k, next);
      }
    });
  });
}

// Master Grasp with Phased Sequential Kinematics (四指先握拳至最大，随后大拇指内扣锁紧)
function setHandGrasp(side, percent) {
  const p = Math.max(0, Math.min(100, percent)) / 100.0;

  if (currentModelKey === "5dof") {
    const pre = side === "left" ? "rohand_l_" : "rohand_r_";
    const sidePre = side === "left" ? "l" : "r";
    if (side === "left") motionState.leftGrasp = percent;
    else motionState.rightGrasp = percent;

    // Phased Sequential Grasp Kinematics:
    // Stage 1 (p: 0% -> 65%): Four fingers curl progressively into MAXIMUM tight fist (MCP ~70°, PIP/DIP ~63°)
    // Stage 2 (p: 65% -> 100%): Four fingers maintain maximum clench, thumb sweeps inward across curled fingers
    const pFingers = Math.min(1.0, p / 0.65);
    let pThumb = 0;
    if (p < 0.40) {
      pThumb = (p / 0.40) * 0.12; // relaxed ready position
    } else {
      pThumb = 0.12 + ((p - 0.40) / 0.60) * 0.88; // strong inward curl over fingers
    }

    // Four finger angles (maximum clench achieved at pFingers = 1.0)
    const fProx = pFingers * 1.22;
    const fDist = pFingers * 1.10;
    const fLink = pFingers * 1.18;

    // Index Finger
    setJointAngle(pre + "if_proximal_link", fProx);
    setJointAngle(pre + "if_distal_link", fDist);
    setJointAngle(pre + "if_connecting_link", fLink);
    setJointAngle(pre + "if_slider_abpart_link", fLink);

    // Middle Finger
    setJointAngle(pre + "mf_proximal_link", fProx);
    setJointAngle(pre + "mf_distal_link", fDist);
    setJointAngle(pre + "mf_connecting_link", fLink);
    setJointAngle(pre + "mf_slider_abpart_link", fLink);

    // Ring Finger
    setJointAngle(pre + "rf_proximal_link", fProx);
    setJointAngle(pre + "rf_distal_link", fDist);
    setJointAngle(pre + "rf_connecting_link", fLink);
    setJointAngle(pre + "rf_slider_abpart_link", fLink);

    // Little Finger
    setJointAngle(pre + "lf_proximal_link", fProx);
    setJointAngle(pre + "lf_distal_link", fDist);
    setJointAngle(pre + "lf_connecting_link", fLink);
    setJointAngle(pre + "lf_slider_abpart_link", fLink);

    // Sliders locked safely inside housing
    setJointAngle(pre + "if_slider_link", 0);
    setJointAngle(pre + "mf_slider_link", 0);
    setJointAngle(pre + "rf_slider_link", 0);
    setJointAngle(pre + "lf_slider_link", 0);
    setJointAngle(pre + "th_slider_link", 0);

    // Thumb: Opposition + Inward Clasp
    const thRoot = 0.15 + pThumb * 0.70;
    const thFlex = -pThumb * 0.55;

    setJointAngle(pre + "th_root_link", thRoot);
    setJointAngle(pre + "th_proximal_link", thFlex);
    setJointAngle(pre + "th_distal_link", thFlex);
    setJointAngle(pre + "th_connecting_link", thFlex);

    // Synchronize Individual Finger Sliders in UI
    const oppDeg = Math.round(THREE.MathUtils.radToDeg(thRoot));
    const thFlexPct = Math.round(pThumb * 100);
    const fingPct = Math.round(pFingers * 100);

    const sOpp = document.getElementById(`slider-${sidePre}-th-opp`);
    if (sOpp) sOpp.value = oppDeg;
    const vOpp = document.getElementById(`val-${sidePre}-th-opp`);
    if (vOpp) vOpp.textContent = `${oppDeg}°`;

    const sThFlex = document.getElementById(`slider-${sidePre}-th-flex`);
    if (sThFlex) sThFlex.value = thFlexPct;
    const vThFlex = document.getElementById(`val-${sidePre}-th-flex`);
    if (vThFlex) vThFlex.textContent = `${thFlexPct}%`;

    ["if", "mf", "rf", "lf"].forEach(fk => {
      const sF = document.getElementById(`slider-${sidePre}-${fk}`);
      if (sF) sF.value = fingPct;
      const vF = document.getElementById(`val-${sidePre}-${fk}`);
      if (vF) vF.textContent = `${fingPct}%`;
    });

    if (fingerTweenState && fingerTweenState[side]) {
      fingerTweenState[side] = {
        th_opp: oppDeg,
        th_flex: thFlexPct,
        if: fingPct,
        mf: fingPct,
        rf: fingPct,
        lf: fingPct
      };
      fingerTweenState.targets[side] = { ...fingerTweenState[side] };
    }
  } else {
    // Classic 3-finger Gripper (顺次抓握: 0-70%食中双指先闭合包络，70-100%拇指强力内扣锁紧夹取)
    if (side === "left") motionState.leftGrasp = percent;
    else motionState.rightGrasp = percent;

    const pFingers = Math.min(1.0, p / 0.70);
    const pThumb = p < 0.35 ? (p / 0.35) * 0.15 : 0.15 + ((p - 0.35) / 0.65) * 0.85;

    if (side === "left") {
      setJointAngle("left_index_finger_1_joint", pFingers * 1.22);
      setJointAngle("left_index_finger_2_joint", -pFingers * 1.39);
      setJointAngle("left_middle_finger_1_joint", pFingers * 1.22);
      setJointAngle("left_middle_finger_2_joint", -pFingers * 1.39);
      setJointAngle("left_thumb_finger_1_joint", pThumb * 1.1);
      setJointAngle("left_thumb_finger_2_joint", pThumb * 1.2);
    } else {
      setJointAngle("right_index_finger_1_joint", pFingers * 1.22);
      setJointAngle("right_index_finger_2_joint", pFingers * 1.39);
      setJointAngle("right_middle_finger_1_joint", -pFingers * 1.22);
      setJointAngle("right_middle_finger_2_joint", -pFingers * 1.39);
      setJointAngle("right_thumb_finger_1_joint", pThumb * 1.1);
      setJointAngle("right_thumb_finger_2_joint", -pThumb * 1.2);
    }

    // Synchronize UI sliders and finger state
    const sidePre = side === "left" ? "l" : "r";
    const fingPct = Math.round(pFingers * 100);
    const thPct = Math.round(pThumb * 100);

    const sThFlex = document.getElementById(`slider-${sidePre}-th-flex`);
    if (sThFlex) sThFlex.value = thPct;
    const vThFlex = document.getElementById(`val-${sidePre}-th-flex`);
    if (vThFlex) vThFlex.textContent = `${thPct}%`;

    const sIf = document.getElementById(`slider-${sidePre}-if`);
    if (sIf) sIf.value = fingPct;
    const vIf = document.getElementById(`val-${sidePre}-if`);
    if (vIf) vIf.textContent = `${fingPct}%`;

    const sMf = document.getElementById(`slider-${sidePre}-mf`);
    if (sMf) sMf.value = fingPct;
    const vMf = document.getElementById(`val-${sidePre}-mf`);
    if (vMf) vMf.textContent = `${fingPct}%`;

    if (fingerTweenState && fingerTweenState[side]) {
      fingerTweenState[side].if = fingPct;
      fingerTweenState[side].mf = fingPct;
      fingerTweenState[side].th_flex = thPct;
      fingerTweenState.targets[side] = { ...fingerTweenState[side] };
    }
  }
}

// Reset all joints back to home rest pose
function resetAllJoints() {
  for (const jName of Object.keys(jointGroups)) {
    setJointAngle(jName, 0);
  }
  setHandGrasp("left", 0);
  setHandGrasp("right", 0);

  // Update UI Sliders
  document.getElementById("slider-bozi-pitch").value = 0;
  document.getElementById("val-bozi-pitch").textContent = "0.0°";

  document.getElementById("slider-left-grasp").value = 0;
  document.getElementById("val-left-grasp").textContent = "0%";
  document.getElementById("slider-l-j1").value = 0;
  document.getElementById("val-l-j1").textContent = "0.0°";
  document.getElementById("slider-l-j2").value = 3;
  document.getElementById("val-l-j2").textContent = "3.0°";
  document.getElementById("slider-l-j3").value = 0;
  document.getElementById("val-l-j3").textContent = "0.0°";
  document.getElementById("slider-l-j4").value = 2;
  document.getElementById("val-l-j4").textContent = "2.0°";
  document.getElementById("slider-l-j5").value = 0;
  document.getElementById("val-l-j5").textContent = "0.0°";
  document.getElementById("slider-l-j6").value = 0;
  document.getElementById("val-l-j6").textContent = "0.0°";

  document.getElementById("slider-right-grasp").value = 0;
  document.getElementById("val-right-grasp").textContent = "0%";
  document.getElementById("slider-r-j1").value = 0;
  document.getElementById("val-r-j1").textContent = "0.0°";
  document.getElementById("slider-r-j2").value = 3;
  document.getElementById("val-r-j2").textContent = "3.0°";
  document.getElementById("slider-r-j3").value = 0;
  document.getElementById("val-r-j3").textContent = "0.0°";
  document.getElementById("slider-r-j4").value = 2;
  document.getElementById("val-r-j4").textContent = "2.0°";
  document.getElementById("slider-r-j5").value = 0;
  document.getElementById("val-r-j5").textContent = "0.0°";
  document.getElementById("slider-r-j6").value = 0;
  document.getElementById("val-r-j6").textContent = "0.0°";
}

// ============================================================================
// ODOMETRY TRAIL SYSTEM (发光行驶轨迹拖尾 & 霓虹双车辙光带)
// ============================================================================

function setupOdometryTrail() {
  if (trailState.trailGroup) {
    scene.remove(trailState.trailGroup);
  }
  trailState.trailGroup = new THREE.Group();
  trailState.trailGroup.name = "odometry_trail_group";
  scene.add(trailState.trailGroup);

  // Center Glowing Ribbon Mesh: Electric Cyber Cyan (Additive Blending)
  const ribbonGeo = new THREE.BufferGeometry();
  const maxRibbonVerts = trailState.maxPoints * 2;
  const posArray = new Float32Array(maxRibbonVerts * 3);
  const colorArray = new Float32Array(maxRibbonVerts * 3);
  ribbonGeo.setAttribute("position", new THREE.BufferAttribute(posArray, 3));
  ribbonGeo.setAttribute("color", new THREE.BufferAttribute(colorArray, 3));
  
  const ribbonMat = new THREE.MeshBasicMaterial({
    vertexColors: true,
    transparent: true,
    blending: THREE.AdditiveBlending,
    side: THREE.DoubleSide,
    depthWrite: false
  });
  trailState.ribbonCenter = new THREE.Mesh(ribbonGeo, ribbonMat);
  trailState.trailGroup.add(trailState.ribbonCenter);

  // Center High-Glow Core Line
  const matCenterLine = new THREE.LineBasicMaterial({
    color: 0x00f0ff,
    linewidth: 2,
    transparent: true,
    opacity: 0.95
  });
  trailState.lineCenter = new THREE.Line(new THREE.BufferGeometry(), matCenterLine);
  trailState.trailGroup.add(trailState.lineCenter);

  // Left & Right Wheel Tracks: Deep Tech Blue Glowing Tracks
  const matWheels = new THREE.LineBasicMaterial({
    color: 0x0071e3,
    linewidth: 2,
    transparent: true,
    opacity: 0.82
  });
  trailState.lineWheelL = new THREE.Line(new THREE.BufferGeometry(), matWheels);
  trailState.lineWheelR = new THREE.Line(new THREE.BufferGeometry(), matWheels);
  trailState.trailGroup.add(trailState.lineWheelL);
  trailState.trailGroup.add(trailState.lineWheelR);

  // Wheel Contact Glowing Ground Pucks (跟随左右轮落地点)
  const puckGeo = new THREE.RingGeometry(0.015, 0.045, 24);
  const puckMatL = new THREE.MeshBasicMaterial({
    color: 0x00f0ff,
    transparent: true,
    opacity: 0.75,
    side: THREE.DoubleSide,
    depthWrite: false
  });
  const puckMatR = puckMatL.clone();
  trailState.puckWheelL = new THREE.Mesh(puckGeo, puckMatL);
  trailState.puckWheelR = new THREE.Mesh(puckGeo, puckMatR);
  trailState.puckWheelL.position.set(0, 0.17, 0.002);
  trailState.puckWheelR.position.set(0, -0.17, 0.002);
  trailState.trailGroup.add(trailState.puckWheelL);
  trailState.trailGroup.add(trailState.puckWheelR);
}

function updateOdometryTrail(worldX, worldY, yaw) {
  if (!trailState.enabled || !trailState.lineCenter) return;

  const curPos = new THREE.Vector3(worldX, worldY, 0.003);
  const stepDist = curPos.distanceTo(trailState.lastPos);
  
  // Real-time Wheel Contact Pucks Update
  const halfTrack = 0.17; // half of wheel base 0.34m
  const sinY = Math.sin(yaw);
  const cosY = Math.cos(yaw);
  const puckLX = worldX - halfTrack * sinY;
  const puckLY = worldY + halfTrack * cosY;
  const puckRX = worldX + halfTrack * sinY;
  const puckRY = worldY - halfTrack * cosY;

  if (trailState.puckWheelL) trailState.puckWheelL.position.set(puckLX, puckLY, 0.002);
  if (trailState.puckWheelR) trailState.puckWheelR.position.set(puckRX, puckRY, 0.002);

  // Check minimum step distance
  if (stepDist < 0.018 && trailState.pointsCenter.length > 0) return;
  trailState.lastPos.copy(curPos);

  if (stepDist > 0.001) {
    trailState.totalDistance += stepDist;
    const distEl = document.getElementById("val-trail-dist");
    if (distEl) distEl.textContent = trailState.totalDistance.toFixed(2);
  }

  const ptCenter = new THREE.Vector3(worldX, worldY, 0.003);
  const ptWheelL = new THREE.Vector3(puckLX, puckLY, 0.002);
  const ptWheelR = new THREE.Vector3(puckRX, puckRY, 0.002);

  trailState.pointsCenter.push(ptCenter);
  trailState.pointsWheelL.push(ptWheelL);
  trailState.pointsWheelR.push(ptWheelR);
  trailState.pointsYaw.push(yaw);

  if (trailState.pointsCenter.length > trailState.maxPoints) {
    trailState.pointsCenter.shift();
    trailState.pointsWheelL.shift();
    trailState.pointsWheelR.shift();
    trailState.pointsYaw.shift();
  }

  const nPts = trailState.pointsCenter.length;

  // 1. Update Core Lines
  trailState.lineCenter.geometry.setFromPoints(trailState.pointsCenter);
  trailState.lineWheelL.geometry.setFromPoints(trailState.pointsWheelL);
  trailState.lineWheelR.geometry.setFromPoints(trailState.pointsWheelR);

  // 2. Update Glowing Ribbon Quad Strip
  if (trailState.ribbonCenter && nPts >= 2) {
    const geo = trailState.ribbonCenter.geometry;
    const posAttr = geo.attributes.position;
    const colAttr = geo.attributes.color;
    const halfW = 0.024; // 48mm total ribbon width

    let vertIdx = 0;
    const indexArr = [];

    for (let i = 0; i < nPts; i++) {
      const p = trailState.pointsCenter[i];
      const yAng = trailState.pointsYaw[i];
      const sY = Math.sin(yAng);
      const cY = Math.cos(yAng);

      // Perpendicular vector to heading
      const perpX = -sY * halfW;
      const perpY = cY * halfW;

      // Left vertex
      posAttr.setXYZ(vertIdx, p.x - perpX, p.y - perpY, 0.0025);
      // Right vertex
      posAttr.setXYZ(vertIdx + 1, p.x + perpX, p.y + perpY, 0.0025);

      // Gradient falloff from tail (0) to head (0.9)
      const ratio = i / Math.max(1, nPts - 1);
      const intensity = Math.pow(ratio, 1.4);
      const r = 0.0 * intensity;
      const g = 0.94 * intensity;
      const b = 1.0 * intensity;

      colAttr.setXYZ(vertIdx, r, g, b);
      colAttr.setXYZ(vertIdx + 1, r, g, b);

      if (i < nPts - 1) {
        const v0 = vertIdx;
        const v1 = vertIdx + 1;
        const v2 = vertIdx + 2;
        const v3 = vertIdx + 3;
        indexArr.push(v0, v1, v2);
        indexArr.push(v1, v3, v2);
      }

      vertIdx += 2;
    }

    geo.setIndex(indexArr);
    posAttr.needsUpdate = true;
    colAttr.needsUpdate = true;
    geo.computeVertexNormals();
  }

  const countEl = document.getElementById("val-trail-count");
  if (countEl) countEl.textContent = nPts;
}

function clearOdometryTrail() {
  trailState.pointsCenter.length = 0;
  trailState.pointsWheelL.length = 0;
  trailState.pointsWheelR.length = 0;
  trailState.pointsYaw.length = 0;
  trailState.totalDistance = 0;
  if (trailState.lineCenter) trailState.lineCenter.geometry.setFromPoints([]);
  if (trailState.lineWheelL) trailState.lineWheelL.geometry.setFromPoints([]);
  if (trailState.lineWheelR) trailState.lineWheelR.geometry.setFromPoints([]);
  if (trailState.ribbonCenter) {
    trailState.ribbonCenter.geometry.setIndex([]);
    trailState.ribbonCenter.geometry.attributes.position.needsUpdate = true;
  }
  const countEl = document.getElementById("val-trail-count");
  if (countEl) countEl.textContent = "0";
  const distEl = document.getElementById("val-trail-dist");
  if (distEl) distEl.textContent = "0.00";
}

// ============================================================================
// ROHAND DEXTEROUS HAND GESTURES ENGINE & RPS GAME
// ============================================================================

function setDexterousGesture(gestureKey) {
  activeGestureKey = gestureKey;
  currentPreset = "gesture";

  // Deselect preset buttons in UI to indicate manual gesture focus
  document.querySelectorAll(".preset-btn").forEach((b) => b.classList.remove("active"));
  
  // Stop driving while showcasing hand gestures
  motionState.linearVel = 0;
  motionState.angularVel = 0;
  updateVelocityInputs();

  const is5Dof = currentModelKey === "5dof";
  const sides = activeTargetHand === "both" ? ["left", "right"] : [activeTargetHand];

  sides.forEach(side => {
    if (is5Dof) {
      switch (gestureKey) {
        case "ok":
          setSingleFinger(side, "th_opp", 48);
          setSingleFinger(side, "th_flex", 68);
          setSingleFinger(side, "if", 68);
          setSingleFinger(side, "mf", 0);
          setSingleFinger(side, "rf", 0);
          setSingleFinger(side, "lf", 0);
          break;
        case "heart":
          // Korean Finger Heart (🫰)
          setSingleFinger(side, "th_opp", 28);
          setSingleFinger(side, "th_flex", 36);
          setSingleFinger(side, "if", 42);
          setSingleFinger(side, "mf", 88);
          setSingleFinger(side, "rf", 92);
          setSingleFinger(side, "lf", 96);
          break;
        case "thumb":
          setSingleFinger(side, "th_opp", 0);
          setSingleFinger(side, "th_flex", 0);
          setSingleFinger(side, "if", 100);
          setSingleFinger(side, "mf", 100);
          setSingleFinger(side, "rf", 100);
          setSingleFinger(side, "lf", 100);
          break;
        case "peace":
          setSingleFinger(side, "th_opp", 25);
          setSingleFinger(side, "th_flex", 90);
          setSingleFinger(side, "if", 0);
          setSingleFinger(side, "mf", 0);
          setSingleFinger(side, "rf", 100);
          setSingleFinger(side, "lf", 100);
          break;
        case "pinch":
          setSingleFinger(side, "th_opp", 55);
          setSingleFinger(side, "th_flex", 52);
          setSingleFinger(side, "if", 52);
          setSingleFinger(side, "mf", 20);
          setSingleFinger(side, "rf", 40);
          setSingleFinger(side, "lf", 60);
          break;
        case "rock":
          setSingleFinger(side, "th_opp", 38);
          setSingleFinger(side, "th_flex", 100);
          setSingleFinger(side, "if", 100);
          setSingleFinger(side, "mf", 100);
          setSingleFinger(side, "rf", 100);
          setSingleFinger(side, "lf", 100);
          break;
        case "open":
          setSingleFinger(side, "th_opp", 0);
          setSingleFinger(side, "th_flex", 0);
          setSingleFinger(side, "if", 0);
          setSingleFinger(side, "mf", 0);
          setSingleFinger(side, "rf", 0);
          setSingleFinger(side, "lf", 0);
          break;
      }
    } else {
      // Classic 3-Finger Gripper Gestures
      switch (gestureKey) {
        case "ok":
          // OK手势: 拇指与食指捏合闭合成环，中指独自挺拔伸展
          setSingleFinger(side, "th_flex", 75);
          setSingleFinger(side, "if", 75);
          setSingleFinger(side, "mf", 0);
          break;
        case "heart":
          // 指尖比心: 拇指与食指交叉心尖，中指微卷收缩为底
          setSingleFinger(side, "th_flex", 45);
          setSingleFinger(side, "if", 50);
          setSingleFinger(side, "mf", 85);
          break;
        case "thumb":
          // 点赞肯定: 拇指竖直高耸挺拔，食指中指闭合成拳
          setSingleFinger(side, "th_flex", 0);
          setSingleFinger(side, "if", 100);
          setSingleFinger(side, "mf", 100);
          break;
        case "peace":
          // 胜利比耶 (剪刀): 食指中指完全挺拔展立，拇指内收扣紧
          setSingleFinger(side, "th_flex", 100);
          setSingleFinger(side, "if", 0);
          setSingleFinger(side, "mf", 0);
          break;
        case "pinch":
          // 精密对捏: 拇指与食指指尖微碰捏合，中指轻展让位
          setSingleFinger(side, "th_flex", 55);
          setSingleFinger(side, "if", 55);
          setSingleFinger(side, "mf", 12);
          break;
        case "rock":
          // 坚毅握拳 (石头): 拇指、食指、中指全部坚毅敛拳闭合
          setSingleFinger(side, "th_flex", 100);
          setSingleFinger(side, "if", 100);
          setSingleFinger(side, "mf", 100);
          break;
        case "open":
          // 一键全开 (布): 拇指、食指、中指三指全部完全舒展张开
          setSingleFinger(side, "th_flex", 0);
          setSingleFinger(side, "if", 0);
          setSingleFinger(side, "mf", 0);
          break;
      }
    }
  });
}

function updateRPSGame(t) {
  if (!rpsAutoCycle || rpsBattleInProgress) return;
  if (t - rpsLastChangeTime > 2.0) {
    rpsLastChangeTime = t;
    const randIdx = Math.floor(Math.random() * rpsChoices.length);
    rpsCurrentChoiceKey = rpsChoices[randIdx];
    setDexterousGesture(rpsCurrentChoiceKey);
    const textEl = document.getElementById("rps-current-text");
    if (textEl) textEl.textContent = `循环展示: 机器人当前出拳为 [${rpsLabels[rpsCurrentChoiceKey]}]`;
  }
}

function playRPSBattle(userChoice) {
  if (rpsBattleInProgress) return;
  rpsBattleInProgress = true;
  rpsAutoCycle = false;
  rpsGameActive = true;
  currentPreset = "gesture";

  const bannerEl = document.getElementById("rps-current-text");
  const bannerBox = document.getElementById("rps-battle-banner");
  if (bannerEl) bannerEl.textContent = "3... 2... 1... 机器人出拳中！";
  if (bannerBox) {
    bannerBox.style.background = "rgba(0,113,227,0.15)";
    bannerBox.style.color = "var(--apple-blue)";
  }

  // 3-beat rhythm shake
  let count = 0;
  const shakeInterval = setInterval(() => {
    count++;
    const intermediate = (count % 2 === 0) ? "rock" : "open";
    setDexterousGesture(intermediate);
    if (count >= 4) {
      clearInterval(shakeInterval);
      finishRPSBattle(userChoice);
    }
  }, 220);
}

function finishRPSBattle(userChoice) {
  const choices = ["rock", "peace", "open"];
  const robotChoice = choices[Math.floor(Math.random() * choices.length)];
  rpsCurrentChoiceKey = robotChoice;
  setDexterousGesture(robotChoice);

  const bannerEl = document.getElementById("rps-current-text");
  const bannerBox = document.getElementById("rps-battle-banner");

  let outcome = "draw";
  if (userChoice === robotChoice) {
    outcome = "draw";
  } else if (
    (userChoice === "rock" && robotChoice === "peace") ||
    (userChoice === "peace" && robotChoice === "open") ||
    (userChoice === "open" && robotChoice === "rock")
  ) {
    outcome = "win";
  } else {
    outcome = "lose";
  }

  if (outcome === "win") {
    rpsScores.player++;
    if (bannerEl) bannerEl.innerHTML = `🎉 <b>您获胜！</b> 您出[${rpsLabels[userChoice]}] 胜过 机器人[${rpsLabels[robotChoice]}]！`;
    if (bannerBox) {
      bannerBox.style.background = "rgba(52,199,89,0.18)";
      bannerBox.style.color = "#248a3d";
    }
  } else if (outcome === "lose") {
    rpsScores.robot++;
    if (bannerEl) bannerEl.innerHTML = `🤖 <b>机器人胜！</b> 机器人出[${rpsLabels[robotChoice]}] 赢过 您[${rpsLabels[userChoice]}]！`;
    if (bannerBox) {
      bannerBox.style.background = "rgba(255,45,85,0.18)";
      bannerBox.style.color = "#d6193e";
    }
  } else {
    if (bannerEl) bannerEl.innerHTML = `🤝 <b>双方平局！</b> 同样出拳 [${rpsLabels[userChoice]}]！`;
    if (bannerBox) {
      bannerBox.style.background = "rgba(0,113,227,0.12)";
      bannerBox.style.color = "var(--apple-blue)";
    }
  }

  const pScoreEl = document.getElementById("rps-score-player");
  const rScoreEl = document.getElementById("rps-score-robot");
  if (pScoreEl) pScoreEl.textContent = rpsScores.player;
  if (rScoreEl) rScoreEl.textContent = rpsScores.robot;

  setTimeout(() => {
    rpsBattleInProgress = false;
  }, 900);
}

function resetRPSScore() {
  rpsScores.player = 0;
  rpsScores.robot = 0;
  const pScoreEl = document.getElementById("rps-score-player");
  const rScoreEl = document.getElementById("rps-score-robot");
  if (pScoreEl) pScoreEl.textContent = "0";
  if (rScoreEl) rScoreEl.textContent = "0";
  const bannerEl = document.getElementById("rps-current-text");
  const bannerBox = document.getElementById("rps-battle-banner");
  if (bannerEl) bannerEl.textContent = "比分已重置，请点击下方出拳挑战机器人！";
  if (bannerBox) {
    bannerBox.style.background = "rgba(255,255,255,0.7)";
    bannerBox.style.color = "var(--text-primary)";
  }
}

function stopRPSGame() {
  rpsGameActive = false;
  rpsAutoCycle = false;
  rpsBattleInProgress = false;
  const bar = document.getElementById("rps-interactive-bar");
  if (bar) bar.style.display = "none";
}

function toggleRPSGame() {
  rpsGameActive = !rpsGameActive;
  const bar = document.getElementById("rps-interactive-bar");
  if (bar) bar.style.display = rpsGameActive ? "flex" : "none";
  if (rpsGameActive) {
    currentPreset = "gesture";
    const bannerEl = document.getElementById("rps-current-text");
    if (bannerEl) bannerEl.textContent = "猜拳小游戏已就绪！请点击下方出拳与机器人对决！";
  }
}

// ============================================================================
// MAIN ANIMATION LOOP & PRESET DYNAMICS
// ============================================================================

function animate(now) {
  requestAnimationFrame(animate);

  const currentTime = (typeof now === "number" && Number.isFinite(now)) ? now : performance.now();
  if (lastTimestamp === 0 || !Number.isFinite(lastTimestamp)) {
    lastTimestamp = currentTime;
  }
  const delta = Math.min(Math.max((currentTime - lastTimestamp) / 1000, 0.001), 0.1);
  lastTimestamp = currentTime;
  motionTime += delta;

  // 1. Digital Face Screen Animation
  drawRobotFace(motionTime);

  // Smooth Finger Tweening (60FPS Organic Interpolation)
  updateFingerTween(delta);

  // 2. Continuous Differential Drive Wheels & Chassis Steering Kinematics
  const isDrivingMode = currentPreset === "drive";
  const hasChassisVelocity = Math.abs(motionState.linearVel) > 0.001 || Math.abs(motionState.angularVel) > 0.001;
  const shouldDrive = isDrivingMode || hasChassisVelocity;

  if (shouldDrive) {
    // Autonomous Patrol Navigation Trajectory Engine (Expansive Proving Ground)
    if (isDrivingMode) {
      patrolState.elapsed += delta;
      
      if (patrolState.mode === "figure8") {
        // Spacious Lemniscate of Gerono (Radius ~ 4.5m x 2.2m)
        const t = patrolState.elapsed * 0.35;
        const tgtX = 4.5 * Math.sin(t);
        const tgtY = 2.2 * Math.sin(2 * t);
        const errX = tgtX - motionState.worldX;
        const errY = tgtY - motionState.worldY;
        const vx_des = 4.5 * 0.35 * Math.cos(t) + errX * 1.2;
        const vy_des = 2.2 * 0.70 * Math.cos(2 * t) + errY * 1.2;
        const desYaw = Math.atan2(vy_des, vx_des);
        let diffYaw = desYaw - motionState.chassisYaw;
        while (diffYaw > Math.PI) diffYaw -= Math.PI * 2;
        while (diffYaw < -Math.PI) diffYaw += Math.PI * 2;
        motionState.linearVel = Math.max(0.18, Math.min(0.42, Math.hypot(vx_des, vy_des)));
        motionState.angularVel = Math.max(-1.2, Math.min(1.2, diffYaw * 2.2));
      } else if (patrolState.mode === "square") {
        // Spacious Closed Square Waypoints: [-3.5m, +3.5m] (7m x 7m perimeter inspection)
        const sqPts = [
          { x: 3.5, y: -3.5 },
          { x: 3.5, y: 3.5 },
          { x: -3.5, y: 3.5 },
          { x: -3.5, y: -3.5 }
        ];
        if (typeof patrolState.sqIdx !== "number") patrolState.sqIdx = 0;
        const targetPt = sqPts[patrolState.sqIdx];
        const dxSq = targetPt.x - motionState.worldX;
        const dySq = targetPt.y - motionState.worldY;
        const distSq = Math.hypot(dxSq, dySq);
        
        if (distSq < 0.25) {
          patrolState.sqIdx = (patrolState.sqIdx + 1) % 4;
        }
        
        const nextPt = sqPts[patrolState.sqIdx];
        const toTargetAngle = Math.atan2(nextPt.y - motionState.worldY, nextPt.x - motionState.worldX);
        let yawErr = toTargetAngle - motionState.chassisYaw;
        while (yawErr > Math.PI) yawErr -= Math.PI * 2;
        while (yawErr < -Math.PI) yawErr += Math.PI * 2;
        
        if (Math.abs(yawErr) > 0.25) {
          // In-place pivot turn towards next waypoint
          motionState.linearVel = 0.08;
          motionState.angularVel = Math.max(-1.1, Math.min(1.1, Math.sign(yawErr) * 0.95));
        } else {
          // Straight line driving along square edge
          motionState.linearVel = 0.35;
          motionState.angularVel = yawErr * 1.6;
        }
      } else if (patrolState.mode === "slalom") {
        // Spacious S-curve slalom course (5.0m x 2.2m)
        const t = patrolState.elapsed * 0.32;
        const tgtX = 5.0 * Math.sin(t);
        const tgtY = 2.2 * Math.sin(3 * t);
        const errX = tgtX - motionState.worldX;
        const errY = tgtY - motionState.worldY;
        const vx_des = 5.0 * 0.32 * Math.cos(t) + errX * 1.2;
        const vy_des = 2.2 * 0.96 * Math.cos(3 * t) + errY * 1.2;
        const desYaw = Math.atan2(vy_des, vx_des);
        let diffYaw = desYaw - motionState.chassisYaw;
        while (diffYaw > Math.PI) diffYaw -= Math.PI * 2;
        while (diffYaw < -Math.PI) diffYaw += Math.PI * 2;
        motionState.linearVel = Math.max(0.18, Math.min(0.40, Math.hypot(vx_des, vy_des)));
        motionState.angularVel = Math.max(-1.2, Math.min(1.2, diffYaw * 2.2));
      } else {
        // Default Cruise Mode (底盘巡航移动): Smooth circular inspection orbit (Radius = 4.0m)
        const t = patrolState.elapsed * 0.25;
        const orbitR = 4.0;
        const tgtX = orbitR * Math.cos(t);
        const tgtY = orbitR * Math.sin(t);
        const errX = tgtX - motionState.worldX;
        const errY = tgtY - motionState.worldY;
        const vx_des = -orbitR * 0.25 * Math.sin(t) + errX * 1.2;
        const vy_des = orbitR * 0.25 * Math.cos(t) + errY * 1.2;
        const desYaw = Math.atan2(vy_des, vx_des);
        let diffYaw = desYaw - motionState.chassisYaw;
        while (diffYaw > Math.PI) diffYaw -= Math.PI * 2;
        while (diffYaw < -Math.PI) diffYaw += Math.PI * 2;
        motionState.linearVel = Math.max(0.18, Math.min(0.35, Math.hypot(vx_des, vy_des)));
        motionState.angularVel = Math.max(-1.0, Math.min(1.0, diffYaw * 2.0));
      }
      updateVelocityInputs();
    }

    // Safety Electronic Fence & Automatic Boundary Restoring Guard (Expanded 50m Proving Ground)
    const distFromOrigin = Math.hypot(motionState.worldX, motionState.worldY);
    const ARENA_RADIUS = 50.0;
    const WARNING_RADIUS = 45.0;

    if (distFromOrigin > WARNING_RADIUS) {
      // Steer robot back inward toward map center if approaching outer perimeter
      // Crucially, KEEP LINEAR VELOCITY so it continues cruising gracefully in an arc!
      const angleToCenter = Math.atan2(-motionState.worldY, -motionState.worldX);
      let headingErr = angleToCenter - motionState.chassisYaw;
      while (headingErr > Math.PI) headingErr -= Math.PI * 2;
      while (headingErr < -Math.PI) headingErr += Math.PI * 2;
      motionState.angularVel = Math.max(-1.2, Math.min(1.2, headingErr * 1.5));
    }
    if (distFromOrigin > ARENA_RADIUS) {
      // Soft clamp inside ground perimeter without zeroing velocity
      motionState.worldX = (motionState.worldX / distFromOrigin) * ARENA_RADIUS;
      motionState.worldY = (motionState.worldY / distFromOrigin) * ARENA_RADIUS;
    }

    const v = motionState.linearVel;
    const w = motionState.angularVel;
    const L = motionState.wheelBase;
    const r = motionState.wheelRadius;

    // Differential wheel linear speeds
    const vL = v - (w * L) / 2;
    const vR = v + (w * L) / 2;

    const wL = vL / r; // rad/s
    const wR = vR / r;

    motionState.wheelLAngle += wL * delta;
    motionState.wheelRAngle += wR * delta;

    setJointAngle("left_wheel_joint", motionState.wheelLAngle);
    setJointAngle("right_wheel_joint", motionState.wheelRAngle);

    // Continuous Chassis Heading (Yaw) Integration
    if (typeof motionState.chassisYaw !== "number") motionState.chassisYaw = 0;
    motionState.chassisYaw += w * delta;

    // Rotate robot in 3D scene so turning is physically and visually apparent
    if (robotRoot) {
      robotRoot.rotation.z = motionState.chassisYaw;
    }

    // Odometry World Position Integration
    if (typeof motionState.worldX !== "number") {
      motionState.worldX = 0;
      motionState.worldY = 0;
    }
    const dx = v * Math.cos(motionState.chassisYaw) * delta;
    const dy = v * Math.sin(motionState.chassisYaw) * delta;
    motionState.worldX += dx;
    motionState.worldY += dy;

    if (robotRoot) {
      robotRoot.position.x = motionState.worldX;
      robotRoot.position.y = motionState.worldY;
    }

    if (steeringReferenceGroup) {
      steeringReferenceGroup.position.set(motionState.worldX, motionState.worldY, 0.001);
    }

    // Camera smoothly follows robot focus
    if (controls && controls.target) {
      controls.target.x = motionState.worldX;
      controls.target.y = motionState.worldY;
      controls.target.z = 0.65;
      camera.position.x += dx;
      camera.position.y += dy;
    }

    // Update Odometry Light Trail
    updateOdometryTrail(motionState.worldX, motionState.worldY, motionState.chassisYaw);

    // Update Ground Steering Visual References
    updateSteeringVisualReference(w, motionState.chassisYaw, delta);

    // Update HUD RPM
    const rpmL = Math.round((wL * 60) / (2 * Math.PI));
    const rpmR = Math.round((wR * 60) / (2 * Math.PI));
    const hudRpmEl = document.getElementById("hud-rpm");
    if (hudRpmEl) hudRpmEl.textContent = `${rpmL} / ${rpmR} RPM`;
  } else {
    // When idle / stopped, hold HUD at 0 RPM and keep steering reference orientation aligned
    const hudRpmEl = document.getElementById("hud-rpm");
    if (hudRpmEl) hudRpmEl.textContent = "0 / 0 RPM";
    updateSteeringVisualReference(0, motionState.chassisYaw || 0, delta);
  }

  // RPS Interactive Game Loop
  if (rpsGameActive) {
    updateRPSGame(motionTime);
  }

  // 3. Preset Animations
  if (currentPreset === "wave") {
    // Upright, friendly, human-like waving motion (自然仿人高位招手致意)
    const waveCycle = Math.sin(motionTime * 4.5);
    
    // Right arm: upper arm raised beside head in an open, welcoming, natural humanoid wave
    setJointAngle("right_arm_J1_joint", THREE.MathUtils.degToRad(48)); // Shoulder pitch forward/up
    setJointAngle("right_arm_J2_joint", THREE.MathUtils.degToRad(58)); // Shoulder abduct outward (clears head by 26cm)
    setJointAngle("right_arm_J3_joint", 0);
    setJointAngle("right_arm_J4_joint", THREE.MathUtils.degToRad(85)); // Elbow bent ~85° upright
    setJointAngle("right_arm_J5_joint", THREE.MathUtils.degToRad(-25)); // Forearm rotated so palm faces forward
    setJointAngle("right_arm_J6_wrist_1_joint", waveCycle * 0.16);     // Wrist waving left and right

    // Hand fingers: naturally open in a friendly wave gesture
    setHandGrasp("right", 15 + waveCycle * 10);

    // Head: friendly nod and pleasant tilt towards user
    setJointAngle("bozi_joint", THREE.MathUtils.degToRad(8 + Math.sin(motionTime * 2.0) * 4));

    // Left arm: naturally relaxed at side
    setJointAngle("left_arm_J1_joint", 0);
    setJointAngle("left_arm_J2_joint", THREE.MathUtils.degToRad(8));
    setJointAngle("left_arm_J4_joint", THREE.MathUtils.degToRad(10));
    setHandGrasp("left", 0);
  } else if (currentPreset === "welcome") {
    // Both arms open hospitably
    const breath = Math.sin(motionTime * 1.5) * 0.05;
    setJointAngle("left_arm_J1_joint", THREE.MathUtils.degToRad(25 + breath * 10));
    setJointAngle("left_arm_J2_joint", THREE.MathUtils.degToRad(40));
    setJointAngle("left_arm_J4_joint", THREE.MathUtils.degToRad(35));
    setHandGrasp("left", 10);

    setJointAngle("right_arm_J1_joint", THREE.MathUtils.degToRad(25 + breath * 10));
    setJointAngle("right_arm_J2_joint", THREE.MathUtils.degToRad(40));
    setJointAngle("right_arm_J4_joint", THREE.MathUtils.degToRad(35));
    setHandGrasp("right", 10);

    setJointAngle("bozi_joint", THREE.MathUtils.degToRad(8 + breath * 5));
  } else if (currentPreset === "bow") {
    // Respectful Hospitality Bow (双臂下垂微收，头颈端庄深躬)
    const bowCycle = Math.sin(motionTime * 1.6);
    const bowAngle = -14 - Math.max(0, bowCycle) * 6; // -14° to -20°
    setJointAngle("bozi_joint", THREE.MathUtils.degToRad(bowAngle));

    // Arms slightly forward, elbows bent 22°, resting neatly along thighs
    const armPitch = 12 + Math.max(0, bowCycle) * 4;
    setJointAngle("left_arm_J1_joint", THREE.MathUtils.degToRad(armPitch));
    setJointAngle("left_arm_J2_joint", THREE.MathUtils.degToRad(10));
    setJointAngle("left_arm_J4_joint", THREE.MathUtils.degToRad(22));
    setJointAngle("left_arm_J5_joint", THREE.MathUtils.degToRad(12));

    setJointAngle("right_arm_J1_joint", THREE.MathUtils.degToRad(armPitch));
    setJointAngle("right_arm_J2_joint", THREE.MathUtils.degToRad(10));
    setJointAngle("right_arm_J4_joint", THREE.MathUtils.degToRad(22));
    setJointAngle("right_arm_J5_joint", THREE.MathUtils.degToRad(-12));

    // Fingers together, straight and polite
    setHandGrasp("left", 0);
    setHandGrasp("right", 0);
  } else if (currentPreset === "guide") {
    // Exhibition Guidance & Direction Pointing (右臂前展导览，头颈注视前方)
    const guideSway = Math.sin(motionTime * 2.2) * 0.05;

    // Right arm extended forward-right at 42° with palm tilted welcomingly upward
    setJointAngle("right_arm_J1_joint", THREE.MathUtils.degToRad(38));
    setJointAngle("right_arm_J2_joint", THREE.MathUtils.degToRad(42));
    setJointAngle("right_arm_J3_joint", 0);
    setJointAngle("right_arm_J4_joint", THREE.MathUtils.degToRad(24 + guideSway * 8));
    setJointAngle("right_arm_J5_joint", THREE.MathUtils.degToRad(-35)); // Palm turned up and forward
    setJointAngle("right_arm_J6_wrist_1_joint", THREE.MathUtils.degToRad(10));

    // Left arm resting politely by hip
    setJointAngle("left_arm_J1_joint", THREE.MathUtils.degToRad(6));
    setJointAngle("left_arm_J2_joint", THREE.MathUtils.degToRad(8));
    setJointAngle("left_arm_J4_joint", THREE.MathUtils.degToRad(14));

    // Right hand fingers straight together
    setSingleFinger("right", "th_opp", 15);
    setSingleFinger("right", "th_flex", 15);
    setSingleFinger("right", "if", 0);
    setSingleFinger("right", "mf", 0);
    setSingleFinger("right", "rf", 0);
    setSingleFinger("right", "lf", 0);
    setHandGrasp("left", 0);

    // Head: attentive, looking in direction of tour
    setJointAngle("bozi_joint", THREE.MathUtils.degToRad(10 + Math.sin(motionTime * 1.8) * 3));
  } else if (currentPreset === "heart") {
    // Sweet Heart-Shaped Arm Pose (双臂胸前合拢拱起心形，双眼切换粉红爱心)
    const heartPulse = Math.sin(motionTime * 3.2);

    setJointAngle("left_arm_J1_joint", THREE.MathUtils.degToRad(42 + heartPulse * 2));
    setJointAngle("left_arm_J2_joint", THREE.MathUtils.degToRad(24));
    setJointAngle("left_arm_J3_joint", THREE.MathUtils.degToRad(-8));
    setJointAngle("left_arm_J4_joint", THREE.MathUtils.degToRad(98 + heartPulse * 3));
    setJointAngle("left_arm_J5_joint", THREE.MathUtils.degToRad(45));
    setJointAngle("left_arm_J6_wrist_1_joint", THREE.MathUtils.degToRad(-26));

    setJointAngle("right_arm_J1_joint", THREE.MathUtils.degToRad(42 + heartPulse * 2));
    setJointAngle("right_arm_J2_joint", THREE.MathUtils.degToRad(24));
    setJointAngle("right_arm_J3_joint", THREE.MathUtils.degToRad(8));
    setJointAngle("right_arm_J4_joint", THREE.MathUtils.degToRad(98 + heartPulse * 3));
    setJointAngle("right_arm_J5_joint", THREE.MathUtils.degToRad(-45));
    setJointAngle("right_arm_J6_wrist_1_joint", THREE.MathUtils.degToRad(26));

    // Finger tips curved inwards to form heart apex
    setSingleFinger("left", "th_opp", 25);
    setSingleFinger("left", "th_flex", 35);
    setSingleFinger("left", "if", 35);
    setSingleFinger("left", "mf", 45);
    setSingleFinger("left", "rf", 55);
    setSingleFinger("left", "lf", 65);

    setSingleFinger("right", "th_opp", 25);
    setSingleFinger("right", "th_flex", 35);
    setSingleFinger("right", "if", 35);
    setSingleFinger("right", "mf", 45);
    setSingleFinger("right", "rf", 55);
    setSingleFinger("right", "lf", 65);

    // Head playful tilt
    setJointAngle("bozi_joint", THREE.MathUtils.degToRad(12 + Math.sin(motionTime * 2.5) * 4));
  } else if (currentPreset === "taichi") {
    // Harmonic Tai Chi Wave
    const t = motionTime * 1.8;
    setJointAngle("left_arm_J1_joint", Math.sin(t) * 0.45);
    setJointAngle("left_arm_J2_joint", Math.abs(Math.sin(t)) * 0.5 + 0.15);
    setJointAngle("left_arm_J4_joint", Math.cos(t) * 0.4 + 0.5);

    setJointAngle("right_arm_J1_joint", -Math.sin(t) * 0.45);
    setJointAngle("right_arm_J2_joint", Math.abs(Math.cos(t)) * 0.5 + 0.15);
    setJointAngle("right_arm_J4_joint", Math.sin(t) * 0.4 + 0.5);

    setJointAngle("bozi_joint", Math.sin(t * 0.8) * 0.2);
  } else if (currentPreset === "grasp") {
    // Cyclically open and close 3-finger hands
    const graspP = (Math.sin(motionTime * 2.5) + 1) * 50; // 0% to 100%
    setHandGrasp("left", graspP);
    setHandGrasp("right", graspP);

    // Slightly bring hands in front
    setJointAngle("left_arm_J1_joint", THREE.MathUtils.degToRad(20));
    setJointAngle("left_arm_J4_joint", THREE.MathUtils.degToRad(50));
    setJointAngle("right_arm_J1_joint", THREE.MathUtils.degToRad(20));
    setJointAngle("right_arm_J4_joint", THREE.MathUtils.degToRad(50));
  } else if (currentPreset === "gesture") {
    // Elevate target showcased arm(s) forward so hand and fingers are clearly presented at chest/eye level
    const sway = Math.sin(motionTime * 2.2) * 0.02;
    const sides = activeTargetHand === "both" ? ["left", "right"] : [activeTargetHand];

    if (sides.includes("right")) {
      setJointAngle("right_arm_J1_joint", THREE.MathUtils.degToRad(36));
      setJointAngle("right_arm_J2_joint", THREE.MathUtils.degToRad(24));
      setJointAngle("right_arm_J3_joint", 0);
      setJointAngle("right_arm_J4_joint", THREE.MathUtils.degToRad(76 + sway * 5));
      setJointAngle("right_arm_J5_joint", THREE.MathUtils.degToRad(-30));
      setJointAngle("right_arm_J6_wrist_1_joint", THREE.MathUtils.degToRad(5));
    }
    if (sides.includes("left")) {
      setJointAngle("left_arm_J1_joint", THREE.MathUtils.degToRad(36));
      setJointAngle("left_arm_J2_joint", THREE.MathUtils.degToRad(24));
      setJointAngle("left_arm_J3_joint", 0);
      setJointAngle("left_arm_J4_joint", THREE.MathUtils.degToRad(76 + sway * 5));
      setJointAngle("left_arm_J5_joint", THREE.MathUtils.degToRad(30));
      setJointAngle("left_arm_J6_wrist_1_joint", THREE.MathUtils.degToRad(-5));
    }
    // Head looks towards showcased hand
    setJointAngle("bozi_joint", THREE.MathUtils.degToRad(9));
  }

  // Update RPS Game Cycle
  updateRPSGame(motionTime);

  // 4. LiDAR Rotation
  if (lidarBeam && layers.lidar) {
    motionState.laserAngle += delta * 12.0; // Rapid 360 rotation
    lidarBeam.rotation.z = motionState.laserAngle;
  }

  // 5. Ultrasonic Sonar Wave pulse
  if (sonarWaves.length > 0 && layers.ultrasonic) {
    sonarWaves.forEach((w, i) => {
      const pulse = ((motionTime * 2.0 + i * 0.33) % 1.0);
      w.scale.set(1 + pulse * 1.5, 1 + pulse * 1.5, 1);
      w.material.opacity = (1.0 - pulse) * 0.45;
    });
  }

  // 6. 4-Way Cliff Sensor Ground Spot Subtle Breathing Pulse
  if (cliffBeams.length > 0 && layers.cliffs) {
    const spotPulse = 1.0 + Math.sin(motionTime * 5.0) * 0.12;
    cliffBeams.forEach(b => {
      if (b.halo) b.halo.scale.set(spotPulse, spotPulse, 1);
    });
  }

  controls.update();
  renderer.render(scene, camera);
}

// Check which link was clicked via raycaster
function onPointerDown(event) {
  onCanvasPointerDown(event);
}

// ============================================================================
// DYNAMIC ROBOT MODEL SWITCHER (5-DoF ROHand <-> 3-DoF Gripper)
// ============================================================================

function switchRobotModel(modelKey) {
  if (currentModelKey === modelKey && robotRoot) return;
  currentModelKey = modelKey;

  // 1. Cleanup old scene objects safely
  if (robotRoot) {
    scene.remove(robotRoot);
    robotRoot = null;
  }
  if (faceScreenMesh) {
    if (faceScreenMesh.parent) {
      faceScreenMesh.parent.remove(faceScreenMesh);
    }
    faceScreenMesh = null;
  }
  sonarWaves.length = 0;
  cliffBeams.length = 0;

  Object.keys(linkNodes).forEach(k => delete linkNodes[k]);
  Object.keys(jointGroups).forEach(k => delete jointGroups[k]);
  Object.keys(linkMeshes).forEach(k => delete linkMeshes[k]);
  Object.keys(jointLimits).forEach(k => delete jointLimits[k]);

  // 2. Rebuild Kinematics Tree with selected model
  buildKinematicsTree();
  setupFaceDisplay();
  loadAllCADMeshes();
  setupSensorsAndVisuals();
  createSteeringVisualReference();
  buildHierarchyTreeUI();
  renderURDFCode();

  // 3. Update Header Badges and Text
  const is5Dof = modelKey === "5dof";
  const title = is5Dof ? "Haier S01 · ROHand 五指" : "Haier S01 经典三指夹爪";
  const totalLinks = is5Dof ? "96 LINKS" : "49 LINKS";
  const urdfTitle = is5Dof ? "haier_robot_5dof_hand.urdf 源码 (3410 行)" : "haier_robot_urdf.urdf 源码 (2587 行)";

  const mainTitleEl = document.getElementById("main-model-title");
  if (mainTitleEl) mainTitleEl.textContent = title;
  const badgeModelLinks = document.getElementById("badge-model-links");
  if (badgeModelLinks) badgeModelLinks.textContent = totalLinks;
  const badgeTotal = document.getElementById("badge-total-links");
  if (badgeTotal) badgeTotal.textContent = totalLinks;
  const urdfTitleEl = document.getElementById("urdf-title-text");
  if (urdfTitleEl) urdfTitleEl.textContent = urdfTitle;
  const treeLinkCountEl = document.getElementById("tree-link-count");
  if (treeLinkCountEl) treeLinkCountEl.textContent = is5Dof ? "(96 连杆)" : "(49 连杆)";

  // Update Model Switcher button active styling
  const btn5Dof = document.getElementById("btn-model-5dof");
  const btn3Dof = document.getElementById("btn-model-3dof");
  if (btn5Dof) btn5Dof.classList.toggle("active", is5Dof);
  if (btn3Dof) btn3Dof.classList.toggle("active", !is5Dof);

  const badgeFingersL = document.getElementById("badge-fingers-l");
  if (badgeFingersL) badgeFingersL.textContent = is5Dof ? "5 FINGERS (ROHand)" : "3 FINGERS";
  const badgeFingersR = document.getElementById("badge-fingers-r");
  if (badgeFingersR) badgeFingersR.textContent = is5Dof ? "5 FINGERS (ROHand)" : "3 FINGERS";

  const labelLeftHand = document.getElementById("label-left-hand-title");
  if (labelLeftHand) labelLeftHand.textContent = is5Dof ? "左手五指高仿真抓握联动" : "左手三指灵巧抓握联动";
  const labelRightHand = document.getElementById("label-right-hand-title");
  if (labelRightHand) labelRightHand.textContent = is5Dof ? "右手五指高仿真抓握联动" : "右手三指灵巧抓握联动";

  // Dynamic Gestures Card Header & Button Labels
  const labelGesturesTitle = document.getElementById("label-gestures-title");
  if (labelGesturesTitle) {
    labelGesturesTitle.textContent = is5Dof ? "ROHand 五指经典灵巧手势速选" : "经典三指灵巧手势速选";
  }
  const labelOpenSub = document.getElementById("label-gesture-open-sub");
  if (labelOpenSub) {
    labelOpenSub.textContent = is5Dof ? "五指舒展" : "三指舒展";
  }

  // Dynamic Master Grasp Hint Ticks
  const hintLGrasp = document.getElementById("hint-left-grasp-ticks");
  if (hintLGrasp) {
    hintLGrasp.innerHTML = is5Dof
      ? `<span>0% 开手</span><span>65% 四指握拳至大</span><span>100% 拇指内扣锁紧</span>`
      : `<span>0% 完全张开</span><span>70% 双指闭合包络</span><span>100% 拇指内扣锁紧</span>`;
  }
  const hintRGrasp = document.getElementById("hint-right-grasp-ticks");
  if (hintRGrasp) {
    hintRGrasp.innerHTML = is5Dof
      ? `<span>0% 开手</span><span>65% 四指握拳至大</span><span>100% 拇指内扣锁紧</span>`
      : `<span>0% 完全张开</span><span>70% 双指闭合包络</span><span>100% 拇指内扣锁紧</span>`;
  }

  // Single Finger Drawers on Arms Tab (Keep visible for both, adapt sliders)
  const cardLSingle = document.getElementById("card-l-single-fingers");
  if (cardLSingle) cardLSingle.style.display = "block";
  const cardRSingle = document.getElementById("card-r-single-fingers");
  if (cardRSingle) cardRSingle.style.display = "block";

  const labelLSingle = document.getElementById("label-l-single-title");
  if (labelLSingle) labelLSingle.textContent = is5Dof ? "左手五指独立驱动微调" : "左手三指独立驱动微调";
  const labelRSingle = document.getElementById("label-r-single-title");
  if (labelRSingle) labelRSingle.textContent = is5Dof ? "右手五指独立驱动微调" : "右手三指独立驱动微调";

  ["l", "r"].forEach(s => {
    const rowRf = document.getElementById(`slider-${s}-rf`)?.closest(".control-group");
    if (rowRf) rowRf.style.display = is5Dof ? "block" : "none";
    const rowLf = document.getElementById(`slider-${s}-lf`)?.closest(".control-group");
    if (rowLf) rowLf.style.display = is5Dof ? "block" : "none";
    const rowThOpp = document.getElementById(`slider-${s}-th-opp`)?.closest(".control-group");
    if (rowThOpp) rowThOpp.style.display = is5Dof ? "block" : "none";
  });

  resetAllJoints();
  selectLink("base_link");
}

function setupUIControls() {
  // Cupertino Segmented Tab Navigation
  document.querySelectorAll(".tab-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".tab-btn").forEach((b) => b.classList.remove("active"));
      document.querySelectorAll(".tab-content").forEach((c) => c.classList.remove("active"));

      btn.classList.add("active");
      const target = document.getElementById(btn.dataset.tab);
      if (target) target.classList.add("active");
    });
  });

  // Model Switcher Segmented Buttons
  document.getElementById("btn-model-5dof")?.addEventListener("click", () => switchRobotModel("5dof"));
  document.getElementById("btn-model-3dof")?.addEventListener("click", () => switchRobotModel("3dof"));

  // Preset Buttons
  const presetMap = {
    "preset-drive": "drive",
    "preset-wave": "wave",
    "preset-welcome": "welcome",
    "preset-bow": "bow",
    "preset-guide": "guide",
    "preset-heart": "heart",
    "preset-taichi": "taichi",
    "preset-grasp": "grasp",
    "preset-manual": "manual"
  };

  Object.entries(presetMap).forEach(([id, preset]) => {
    const el = document.getElementById(id);
    if (!el) return;
    el.addEventListener("click", () => {
      document.querySelectorAll(".preset-btn").forEach((b) => b.classList.remove("active"));
      el.classList.add("active");
      currentPreset = preset;
      stopRPSGame();
      cancelPatrolMode();
      if (preset !== "drive" && preset !== "manual") {
        motionState.linearVel = 0;
        motionState.angularVel = 0;
        updateVelocityInputs();
      }
      if (preset === "manual") {
        motionState.linearVel = 0;
        motionState.angularVel = 0;
        updateVelocityInputs();
      }
      if (preset === "drive") {
        patrolState.elapsed = 0;
      }
      if (preset === "manual" || preset === "drive") {
        resetAllJoints();
      }
    });
  });

  // Odometry Trajectory Trail Controls
  document.getElementById("btn-toggle-trail")?.addEventListener("click", () => {
    trailState.enabled = !trailState.enabled;
    if (trailState.trailGroup) trailState.trailGroup.visible = trailState.enabled;
    const badge = document.getElementById("badge-trail-status");
    const btn = document.getElementById("btn-toggle-trail");
    if (badge) {
      badge.textContent = trailState.enabled ? "已启用" : "已隐藏";
      badge.className = trailState.enabled ? "badge badge-green" : "badge";
    }
    if (btn) {
      btn.innerHTML = trailState.enabled ? '<i class="fa-solid fa-eye"></i> 隐藏轨迹' : '<i class="fa-solid fa-eye-slash"></i> 显示轨迹';
    }
  });

  document.getElementById("btn-clear-trail")?.addEventListener("click", () => {
    clearOdometryTrail();
  });

  document.getElementById("btn-reset-pos")?.addEventListener("click", () => {
    motionState.worldX = 0;
    motionState.worldY = 0;
    motionState.chassisYaw = 0;
    if (robotRoot) {
      robotRoot.position.set(0, 0, 0);
      robotRoot.rotation.z = 0;
    }
    if (steeringReferenceGroup) {
      steeringReferenceGroup.position.set(0, 0, 0.001);
    }
    if (controls) {
      controls.target.set(0, 0, 0.65);
      camera.position.set(1.9, -2.2, 1.4);
    }
    clearOdometryTrail();
  });

  // Target Hand Toggle in Tab 2
  ["both", "l", "r"].forEach(hand => {
    document.getElementById(`btn-hand-target-${hand}`)?.addEventListener("click", (e) => {
      document.querySelectorAll(".target-hand-btn").forEach(b => b.classList.remove("active"));
      e.target.classList.add("active");
      activeTargetHand = hand === "both" ? "both" : (hand === "l" ? "left" : "right");
    });
  });

  // Dexterous Gesture Buttons
  const gestureMap = {
    "gesture-ok": "ok",
    "gesture-heart": "heart",
    "gesture-thumb": "thumb",
    "gesture-peace": "peace",
    "gesture-pinch": "pinch",
    "gesture-rock": "rock",
    "gesture-open": "open"
  };
  Object.entries(gestureMap).forEach(([id, gKey]) => {
    document.getElementById(id)?.addEventListener("click", () => {
      document.querySelectorAll(".gesture-card").forEach(c => c.classList.remove("active"));
      document.getElementById(id)?.classList.add("active");
      stopRPSGame();
      setDexterousGesture(gKey);
    });
  });

  document.getElementById("gesture-rps")?.addEventListener("click", () => {
    document.querySelectorAll(".gesture-card").forEach(c => c.classList.remove("active"));
    document.getElementById("gesture-rps")?.classList.add("active");
    toggleRPSGame();
  });

  document.getElementById("btn-rps-rock")?.addEventListener("click", () => playRPSBattle("rock"));
  document.getElementById("btn-rps-scissors")?.addEventListener("click", () => playRPSBattle("peace"));
  document.getElementById("btn-rps-paper")?.addEventListener("click", () => playRPSBattle("open"));

  document.getElementById("btn-rps-toggle-auto")?.addEventListener("click", () => {
    rpsAutoCycle = !rpsAutoCycle;
    const modeBadge = document.getElementById("rps-mode-badge");
    const autoBtn = document.getElementById("btn-rps-toggle-auto");
    const bannerEl = document.getElementById("rps-current-text");
    if (rpsAutoCycle) {
      if (modeBadge) {
        modeBadge.textContent = "自动循环";
        modeBadge.className = "badge badge-cyan";
      }
      if (autoBtn) autoBtn.innerHTML = '<i class="fa-solid fa-gamepad"></i> 切换为手动对战';
      if (bannerEl) bannerEl.textContent = "正在自动循环演示石头剪刀布...";
      rpsLastChangeTime = 0;
    } else {
      if (modeBadge) {
        modeBadge.textContent = "人机对战";
        modeBadge.className = "badge badge-purple";
      }
      if (autoBtn) autoBtn.innerHTML = '<i class="fa-solid fa-arrows-rotate"></i> 切换为自动循环';
      if (bannerEl) bannerEl.textContent = "请点击下方出拳，与机器人一决胜负！";
    }
  });

  document.getElementById("btn-rps-reset-score")?.addEventListener("click", () => {
    resetRPSScore();
  });

  // Centralized Manual Chassis Drive Dispatcher
  function engageManualDrive(linearVal, angularVal) {
    if (patrolState.mode !== "none") {
      patrolState.mode = "none";
      updatePatrolUI();
    }
    if (currentPreset !== "manual") {
      currentPreset = "manual";
      document.querySelectorAll(".preset-btn").forEach((b) => b.classList.remove("active"));
      document.getElementById("preset-manual")?.classList.add("active");
    }
    if (typeof linearVal === "number") {
      motionState.linearVel = Math.max(-0.8, Math.min(0.8, linearVal));
    }
    if (typeof angularVal === "number") {
      motionState.angularVel = Math.max(-1.5, Math.min(1.5, angularVal));
    }
    updateVelocityInputs();
  }

  // Virtual Joystick D-pad (Manual drive immediately takes effect in 3D)
  document.getElementById("btn-drive-fwd")?.addEventListener("click", () => {
    let nextV = motionState.linearVel <= 0 ? 0.25 : Math.min(motionState.linearVel + 0.15, 0.8);
    engageManualDrive(nextV, undefined);
  });
  document.getElementById("btn-drive-rev")?.addEventListener("click", () => {
    let nextV = motionState.linearVel >= 0 ? -0.25 : Math.max(motionState.linearVel - 0.15, -0.6);
    engageManualDrive(nextV, undefined);
  });
  document.getElementById("btn-drive-left")?.addEventListener("click", () => {
    let nextW = motionState.angularVel <= 0 ? 0.40 : Math.min(motionState.angularVel + 0.30, 1.5);
    engageManualDrive(undefined, nextW);
  });
  document.getElementById("btn-drive-right")?.addEventListener("click", () => {
    let nextW = motionState.angularVel >= 0 ? -0.40 : Math.max(motionState.angularVel - 0.30, -1.5);
    engageManualDrive(undefined, nextW);
  });
  document.getElementById("btn-drive-stop")?.addEventListener("click", () => {
    engageManualDrive(0.0, 0.0);
  });

  const quickStop = document.getElementById("btn-quick-stop");
  if (quickStop) {
    quickStop.addEventListener("click", () => {
      engageManualDrive(0.0, 0.0);
    });
  }

  const quickCruise = document.getElementById("btn-quick-cruise");
  if (quickCruise) {
    quickCruise.addEventListener("click", () => {
      engageManualDrive(0.30, 0.0);
    });
  }

  // Speed Sliders
  document.getElementById("slider-linear-vel")?.addEventListener("input", (e) => {
    engageManualDrive(parseFloat(e.target.value), undefined);
  });
  document.getElementById("slider-angular-vel")?.addEventListener("input", (e) => {
    engageManualDrive(undefined, parseFloat(e.target.value));
  });

  // Keyboard Navigation Controls (Arrow Keys, WASD, Space to brake)
  window.addEventListener("keydown", (e) => {
    if (["INPUT", "TEXTAREA", "SELECT"].includes(document.activeElement?.tagName)) return;
    if (e.key === "ArrowUp" || e.key === "w" || e.key === "W") {
      let nextV = motionState.linearVel <= 0 ? 0.20 : Math.min(motionState.linearVel + 0.10, 0.8);
      engageManualDrive(nextV, undefined);
      e.preventDefault();
    } else if (e.key === "ArrowDown" || e.key === "s" || e.key === "S") {
      let nextV = motionState.linearVel >= 0 ? -0.20 : Math.max(motionState.linearVel - 0.10, -0.6);
      engageManualDrive(nextV, undefined);
      e.preventDefault();
    } else if (e.key === "ArrowLeft" || e.key === "a" || e.key === "A") {
      let nextW = motionState.angularVel <= 0 ? 0.35 : Math.min(motionState.angularVel + 0.25, 1.5);
      engageManualDrive(undefined, nextW);
      e.preventDefault();
    } else if (e.key === "ArrowRight" || e.key === "d" || e.key === "D") {
      let nextW = motionState.angularVel >= 0 ? -0.35 : Math.max(motionState.angularVel - 0.25, -1.5);
      engageManualDrive(undefined, nextW);
      e.preventDefault();
    } else if (e.key === " " || e.key === "Spacebar") {
      engageManualDrive(0.0, 0.0);
      e.preventDefault();
    }
  });

  // Autonomous Patrol Navigation Routes
  document.getElementById("btn-patrol-figure8")?.addEventListener("click", () => setPatrolMode("figure8"));
  document.getElementById("btn-patrol-square")?.addEventListener("click", () => setPatrolMode("square"));
  document.getElementById("btn-patrol-slalom")?.addEventListener("click", () => setPatrolMode("slalom"));

  // Wheel Angles (Manual)
  document.getElementById("slider-wheel-l-angle").addEventListener("input", (e) => {
    const rad = THREE.MathUtils.degToRad(parseFloat(e.target.value));
    setJointAngle("left_wheel_joint", rad);
    document.getElementById("val-wheel-l-angle").textContent = `${e.target.value}°`;
  });
  document.getElementById("slider-wheel-r-angle").addEventListener("input", (e) => {
    const rad = THREE.MathUtils.degToRad(parseFloat(e.target.value));
    setJointAngle("right_wheel_joint", rad);
    document.getElementById("val-wheel-r-angle").textContent = `${e.target.value}°`;
  });

  // Head Pitch (bozi_joint)
  document.getElementById("slider-bozi-pitch").addEventListener("input", (e) => {
    const rad = THREE.MathUtils.degToRad(parseFloat(e.target.value));
    setJointAngle("bozi_joint", rad);
    document.getElementById("val-bozi-pitch").textContent = `${e.target.value}°`;
  });
  document.getElementById("btn-reset-head").addEventListener("click", () => {
    setJointAngle("bozi_joint", 0);
    document.getElementById("slider-bozi-pitch").value = 0;
    document.getElementById("val-bozi-pitch").textContent = "0.0°";
  });

  // Left Arm & Grasp Controls
  document.getElementById("slider-left-grasp").addEventListener("input", (e) => {
    setHandGrasp("left", parseFloat(e.target.value));
    document.getElementById("val-left-grasp").textContent = `${e.target.value}%`;
  });
  setupSliderJoint("slider-l-j1", "val-l-j1", "left_arm_J1_joint");
  setupSliderJoint("slider-l-j2", "val-l-j2", "left_arm_J2_joint");
  setupSliderJoint("slider-l-j3", "val-l-j3", "left_arm_J3_joint");
  setupSliderJoint("slider-l-j4", "val-l-j4", "left_arm_J4_joint");
  setupSliderJoint("slider-l-j5", "val-l-j5", "left_arm_J5_joint");
  setupSliderJoint("slider-l-j6", "val-l-j6", "left_arm_J6_wrist_1_joint");

  document.getElementById("btn-reset-left-arm").addEventListener("click", () => {
    ["left_arm_J1_joint", "left_arm_J2_joint", "left_arm_J3_joint", "left_arm_J4_joint", "left_arm_J5_joint", "left_arm_J6_wrist_1_joint"].forEach(j => setJointAngle(j, 0));
    setHandGrasp("left", 0);
    document.getElementById("slider-left-grasp").value = 0;
    document.getElementById("val-left-grasp").textContent = "0%";
    document.getElementById("slider-l-j1").value = 0; document.getElementById("val-l-j1").textContent = "0.0°";
    document.getElementById("slider-l-j2").value = 3; document.getElementById("val-l-j2").textContent = "3.0°";
    document.getElementById("slider-l-j3").value = 0; document.getElementById("val-l-j3").textContent = "0.0°";
    document.getElementById("slider-l-j4").value = 2; document.getElementById("val-l-j4").textContent = "2.0°";
    document.getElementById("slider-l-j5").value = 0; document.getElementById("val-l-j5").textContent = "0.0°";
    document.getElementById("slider-l-j6").value = 0; document.getElementById("val-l-j6").textContent = "0.0°";
  });

  // Left Hand Individual Finger Sliders (immediate = true for 0-latency human drag)
  document.getElementById("slider-l-th-opp")?.addEventListener("input", (e) => setSingleFinger("left", "th_opp", parseFloat(e.target.value), true));
  document.getElementById("slider-l-th-flex")?.addEventListener("input", (e) => setSingleFinger("left", "th_flex", parseFloat(e.target.value), true));
  document.getElementById("slider-l-if")?.addEventListener("input", (e) => setSingleFinger("left", "if", parseFloat(e.target.value), true));
  document.getElementById("slider-l-mf")?.addEventListener("input", (e) => setSingleFinger("left", "mf", parseFloat(e.target.value), true));
  document.getElementById("slider-l-rf")?.addEventListener("input", (e) => setSingleFinger("left", "rf", parseFloat(e.target.value), true));
  document.getElementById("slider-l-lf")?.addEventListener("input", (e) => setSingleFinger("left", "lf", parseFloat(e.target.value), true));
  document.getElementById("btn-reset-l-fingers")?.addEventListener("click", () => setHandGrasp("left", 0));

  // Right Arm & Grasp Controls
  document.getElementById("slider-right-grasp").addEventListener("input", (e) => {
    setHandGrasp("right", parseFloat(e.target.value));
    document.getElementById("val-right-grasp").textContent = `${e.target.value}%`;
  });
  setupSliderJoint("slider-r-j1", "val-r-j1", "right_arm_J1_joint");
  setupSliderJoint("slider-r-j2", "val-r-j2", "right_arm_J2_joint");
  setupSliderJoint("slider-r-j3", "val-r-j3", "right_arm_J3_joint");
  setupSliderJoint("slider-r-j4", "val-r-j4", "right_arm_J4_joint");
  setupSliderJoint("slider-r-j5", "val-r-j5", "right_arm_J5_joint");
  setupSliderJoint("slider-r-j6", "val-r-j6", "right_arm_J6_wrist_1_joint");

  document.getElementById("btn-reset-right-arm").addEventListener("click", () => {
    ["right_arm_J1_joint", "right_arm_J2_joint", "right_arm_J3_joint", "right_arm_J4_joint", "right_arm_J5_joint", "right_arm_J6_wrist_1_joint"].forEach(j => setJointAngle(j, 0));
    setHandGrasp("right", 0);
    document.getElementById("slider-right-grasp").value = 0;
    document.getElementById("val-right-grasp").textContent = "0%";
    document.getElementById("slider-r-j1").value = 0; document.getElementById("val-r-j1").textContent = "0.0°";
    document.getElementById("slider-r-j2").value = 3; document.getElementById("val-r-j2").textContent = "3.0°";
    document.getElementById("slider-r-j3").value = 0; document.getElementById("val-r-j3").textContent = "0.0°";
    document.getElementById("slider-r-j4").value = 2; document.getElementById("val-r-j4").textContent = "2.0°";
    document.getElementById("slider-r-j5").value = 0; document.getElementById("val-r-j5").textContent = "0.0°";
    document.getElementById("slider-r-r-j6") && (document.getElementById("slider-r-j6").value = 0);
    document.getElementById("val-r-j6").textContent = "0.0°";
  });

  // Right Hand Individual Finger Sliders (immediate = true for 0-latency human drag)
  document.getElementById("slider-r-th-opp")?.addEventListener("input", (e) => setSingleFinger("right", "th_opp", parseFloat(e.target.value), true));
  document.getElementById("slider-r-th-flex")?.addEventListener("input", (e) => setSingleFinger("right", "th_flex", parseFloat(e.target.value), true));
  document.getElementById("slider-r-if")?.addEventListener("input", (e) => setSingleFinger("right", "if", parseFloat(e.target.value), true));
  document.getElementById("slider-r-mf")?.addEventListener("input", (e) => setSingleFinger("right", "mf", parseFloat(e.target.value), true));
  document.getElementById("slider-r-rf")?.addEventListener("input", (e) => setSingleFinger("right", "rf", parseFloat(e.target.value), true));
  document.getElementById("slider-r-lf")?.addEventListener("input", (e) => setSingleFinger("right", "lf", parseFloat(e.target.value), true));
  document.getElementById("btn-reset-r-fingers")?.addEventListener("click", () => setHandGrasp("right", 0));

  // Sensor Calibration Pitch Controls
  document.getElementById("slider-cam2-pitch").addEventListener("input", (e) => {
    const val = parseFloat(e.target.value);
    const rad = THREE.MathUtils.degToRad(val);
    setJointAngle("camer2_joint", rad);
    document.getElementById("val-cam2-pitch").textContent = `${val.toFixed(1)}°`;
  });
  document.getElementById("slider-cam1-pitch").addEventListener("input", (e) => {
    const val = parseFloat(e.target.value);
    const rad = THREE.MathUtils.degToRad(val);
    setJointAngle("camer1_joint", rad);
    document.getElementById("val-cam1-pitch").textContent = `${val.toFixed(1)}°`;
  });

  // Top Bar Camera Views (Smoothly Tracking Robot at Any Position)
  document.getElementById("btn-cam-iso")?.addEventListener("click", () => setCameraView(2.2, -2.5, 1.6));
  document.getElementById("btn-cam-front")?.addEventListener("click", () => setCameraView(2.8, 0.0, 0.7));
  document.getElementById("btn-cam-top")?.addEventListener("click", () => setCameraView(0.01, 0.0, 4.2));
  document.getElementById("btn-cam-side")?.addEventListener("click", () => setCameraView(0.0, -3.0, 0.7));
  document.getElementById("btn-cam-reset")?.addEventListener("click", () => {
    setCameraView(2.2, -2.5, 1.6);
  });
  document.getElementById("btn-cam-arena")?.addEventListener("click", () => {
    controls.target.set(0, 0, 0);
    camera.position.set(0.1, -36.0, 30.0);
    controls.update();
  });

  // ROS2 Export & High-Res Snapshot
  document.getElementById("btn-export-ros2")?.addEventListener("click", () => openROS2ExportModal());
  document.getElementById("btn-take-snapshot")?.addEventListener("click", () => captureSceneSnapshot());
  document.getElementById("btn-close-modal")?.addEventListener("click", () => closeROS2ExportModal());
  document.getElementById("btn-copy-ros2-cmd")?.addEventListener("click", () => copyROS2Cmd());
  document.getElementById("btn-copy-ros2-yaml")?.addEventListener("click", () => copyROS2Yaml());

  document.getElementById("modal-ros2-export")?.addEventListener("click", (e) => {
    if (e.target.id === "modal-ros2-export") closeROS2ExportModal();
  });

  window.addEventListener("keydown", (e) => {
    if (e.key === "Escape") closeROS2ExportModal();
  });

  // Layer Toggles
  setupLayerToggles();
}

function setupSliderJoint(sliderId, labelId, jointName) {
  const slider = document.getElementById(sliderId);
  const label = document.getElementById(labelId);
  if (!slider || !label) return;

  slider.addEventListener("input", (e) => {
    const val = parseFloat(e.target.value);
    const rad = THREE.MathUtils.degToRad(val);
    setJointAngle(jointName, rad);
    label.textContent = `${val.toFixed(1)}°`;
  });
}

function updateVelocityInputs() {
  document.getElementById("slider-linear-vel").value = motionState.linearVel;
  document.getElementById("val-linear-vel").textContent = `${motionState.linearVel.toFixed(2)} m/s`;
  document.getElementById("hud-linear").textContent = `${motionState.linearVel.toFixed(2)} m/s`;

  document.getElementById("slider-angular-vel").value = motionState.angularVel;
  const degSec = (Math.abs(motionState.angularVel) * 180 / Math.PI).toFixed(1);
  const turnLabel = Math.abs(motionState.angularVel) < 0.05
    ? "直行 ⬆"
    : (motionState.angularVel > 0 ? `左转 ↺ (+${degSec}°/s)` : `右转 ↻ (-${degSec}°/s)`);
  document.getElementById("val-angular-vel").textContent = `${motionState.angularVel.toFixed(2)} rad/s (${turnLabel})`;
  document.getElementById("hud-angular").textContent = `${motionState.angularVel.toFixed(2)} rad/s (${turnLabel})`;
}

function setCameraView(relX, relY, relZ) {
  const baseX = typeof motionState.worldX === "number" ? motionState.worldX : 0;
  const baseY = typeof motionState.worldY === "number" ? motionState.worldY : 0;
  controls.target.set(baseX, baseY, 0.65);
  camera.position.set(baseX + relX, baseY + relY, relZ);
  controls.update();
}

function setupLayerToggles() {
  document.getElementById("layer-meshes").addEventListener("change", (e) => {
    layers.meshes = e.target.checked;
    Object.values(linkMeshes).flat().forEach(m => m.visible = layers.meshes);
  });

  document.getElementById("layer-wheels").addEventListener("change", (e) => {
    layers.wheels = e.target.checked;
    ["left_wheel_Link", "right_wheel_Link"].forEach(ln => {
      (linkMeshes[ln] || []).forEach(m => m.visible = layers.wheels);
    });
  });

  document.getElementById("layer-lidar").addEventListener("change", (e) => {
    layers.lidar = e.target.checked;
    if (lidarRing) lidarRing.visible = layers.lidar;
    if (lidarBeam) lidarBeam.visible = layers.lidar;
  });

  document.getElementById("layer-cameras").addEventListener("change", (e) => {
    layers.cameras = e.target.checked;
    if (cam1Frustum) cam1Frustum.visible = layers.cameras;
    if (cam2Frustum) cam2Frustum.visible = layers.cameras;
  });

  document.getElementById("layer-ultrasonic").addEventListener("change", (e) => {
    layers.ultrasonic = e.target.checked;
    sonarWaves.forEach(w => w.visible = layers.ultrasonic);
  });

  document.getElementById("layer-cliffs").addEventListener("change", (e) => {
    layers.cliffs = e.target.checked;
    cliffBeams.forEach(b => {
      b.laser.visible = layers.cliffs;
      b.spot.visible = layers.cliffs;
    });
  });

  document.getElementById("layer-tf").addEventListener("change", (e) => {
    layers.tf = e.target.checked;
    scene.traverse(obj => {
      if (obj.name === "tf_axes") obj.visible = layers.tf;
    });
  });

  document.getElementById("layer-grid").addEventListener("change", (e) => {
    layers.grid = e.target.checked;
    if (arenaEnvironmentGroup) arenaEnvironmentGroup.visible = layers.grid;
    if (gridHelper) gridHelper.visible = layers.grid;
  });

  document.getElementById("layer-wireframe").addEventListener("change", (e) => {
    layers.wireframe = e.target.checked;
    Object.values(linkMeshes).flat().forEach(m => {
      if (m.material) m.material.wireframe = layers.wireframe;
    });
  });
}

// ============================================================================
// HIERARCHY TREE UI & SELECTION (49 LINKS)
// ============================================================================

function buildHierarchyTreeUI() {
  const container = document.getElementById("kinematics-tree-container");
  if (!container) return;

  const robotData = getActiveRobotData();
  const childrenMap = {};

  for (const j of Object.values(robotData.joints)) {
    if (!childrenMap[j.parent]) childrenMap[j.parent] = [];
    childrenMap[j.parent].push(j.child);
  }

  const buildSubTree = (linkName, depth = 1) => {
    const children = childrenMap[linkName] || [];
    let html = "";

    children.forEach((childName) => {
      const childInfo = robotData.links[childName] || {};
      const jointInfo = Object.values(robotData.joints).find(j => j.child === childName) || {};

      let badgeClass = "badge-purple";
      if (jointInfo.type === "continuous") badgeClass = "badge-green";
      else if (jointInfo.type === "revolute") badgeClass = "badge-blue";

      let icon = "fa-cube";
      if (childName.includes("wheel")) icon = "fa-circle-dot";
      else if (childName.includes("camer")) icon = "fa-camera";
      else if (childName.includes("arm")) icon = "fa-robot";
      else if (childName.includes("finger") || childName.includes("rohand")) icon = "fa-hand";
      else if (childName.includes("leidar")) icon = "fa-satellite";
      else if (childName.includes("pingmu")) icon = "fa-tv";

      html += `
        <div class="tree-item" data-link="${childName}" style="padding-left: ${16 + depth * 14}px;" onclick="selectLink('${childName}')">
          <div class="tree-item-title">
            <i class="fa-solid ${icon}"></i>
            <span>${childName}</span>
          </div>
          <span class="badge ${badgeClass}">${jointInfo.type || "link"}</span>
        </div>
      `;

      html += buildSubTree(childName, depth + 1);
    });
    return html;
  };

  container.innerHTML = `
    <div class="tree-item selected" data-link="base_footprint" onclick="selectLink('base_footprint')">
      <div class="tree-item-title">
        <i class="fa-solid fa-crosshairs"></i>
        <strong>base_footprint (Root)</strong>
      </div>
      <span class="badge badge-purple">ROOT</span>
    </div>
    ${buildSubTree("base_footprint")}
  `;
}

// Select a link from Tree or 3D Canvas
function selectLink(linkName) {
  selectedLinkName = linkName;
  const robotData = getActiveRobotData();
  const linkInfo = robotData.links[linkName];
  if (!linkInfo) return;

  // Highlight in Tree
  document.querySelectorAll(".tree-item").forEach((el) => {
    el.classList.toggle("selected", el.dataset.link === linkName);
  });

  // Find joint leading to this link
  const jointInfo = Object.values(robotData.joints).find(j => j.child === linkName);

  // Update Inspector Card
  document.getElementById("insp-name").textContent = linkName;
  document.getElementById("insp-mesh").textContent = linkInfo.mesh ? linkInfo.mesh.split("/").pop() : "None (Virtual Frame)";
  document.getElementById("hud-active-link").textContent = linkName;

  if (jointInfo) {
    document.getElementById("insp-type").textContent = `SolidWorks Joint (${jointInfo.type})`;
    document.getElementById("insp-joint").textContent = jointInfo.name;
    document.getElementById("insp-parent").textContent = jointInfo.parent;
    document.getElementById("insp-xyz").textContent = jointInfo.xyz.map(v => v.toFixed(4)).join(" ") + " m";
    document.getElementById("insp-rpy").textContent = jointInfo.rpy.map(v => v.toFixed(3)).join(" ") + " rad";
    document.getElementById("insp-axis").textContent = jointInfo.axis ? jointInfo.axis.join(" ") : "None";
    document.getElementById("insp-limits").textContent =
      jointInfo.type === "revolute" ? `${(jointInfo.lower * 180 / Math.PI).toFixed(1)}° ~ ${(jointInfo.upper * 180 / Math.PI).toFixed(1)}°` :
      jointInfo.type === "prismatic" ? `Prismatic ${(jointInfo.lower * 1000).toFixed(0)} ~ ${(jointInfo.upper * 1000).toFixed(0)} mm` :
      (jointInfo.type === "continuous" ? "Continuous 360°" : "Fixed");
  } else {
    document.getElementById("insp-type").textContent = "Root Link (World Ground Reference)";
    document.getElementById("insp-joint").textContent = "None (Root)";
    document.getElementById("insp-parent").textContent = "World";
    document.getElementById("insp-xyz").textContent = "0 0 0 m";
    document.getElementById("insp-rpy").textContent = "0 0 0 rad";
    document.getElementById("insp-axis").textContent = "None";
    document.getElementById("insp-limits").textContent = "None";
  }

  // Update TF marker on selected link
  scene.traverse(obj => {
    if (obj.name === "tf_axes") {
      obj.visible = layers.tf || (obj.parent && obj.parent.userData.linkName === linkName);
    }
  });

  // Highlight corresponding XML line in URDF source
  highlightURDFCode(linkName);
}

// 3D Canvas Click Selection (Raycasting)
function onCanvasPointerDown(e) {
  const container = document.getElementById("webgl-canvas") || document.getElementById("canvas-container");
  const rect = container.getBoundingClientRect();

  mouse.x = ((e.clientX - rect.left) / container.clientWidth) * 2 - 1;
  mouse.y = -((e.clientY - rect.top) / container.clientHeight) * 2 + 1;

  raycaster.setFromCamera(mouse, camera);

  const meshes = Object.values(linkMeshes).flat();
  const intersects = raycaster.intersectObjects(meshes, true);

  if (intersects.length > 0) {
    let topMesh = intersects[0].object;
    while (topMesh && !topMesh.userData.linkName && topMesh.parent) {
      topMesh = topMesh.parent;
    }
    if (topMesh && topMesh.userData.linkName) {
      selectLink(topMesh.userData.linkName);
    }
  }
}

function onWindowResize() {
  const container = document.getElementById("webgl-canvas") || document.getElementById("canvas-container");
  camera.aspect = container.clientWidth / container.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(container.clientWidth, container.clientHeight);
}

// ============================================================================
// LIVE URDF XML SOURCE VIEWER (2587 LINES)
// ============================================================================

async function renderURDFCode() {
  const container = document.getElementById("urdf-code-container");
  if (!container) return;

  const urdfPath = currentModelKey === "5dof"
    ? "haier_robot_urdf/urdf/haier_robot_5dof_hand.urdf"
    : "haier_robot_urdf/urdf/haier_robot_urdf.urdf";

  try {
    const res = await fetch(urdfPath);
    if (!res.ok) throw new Error("HTTP status " + res.status);
    const xml = await res.text();
    const lines = xml.split("\n");
    let html = "";

    lines.forEach((line, idx) => {
      let safe = line
        .replace(/&/g, "&amp;")
        .replace(/</g, "&lt;")
        .replace(/>/g, "&gt;");

      safe = safe.replace(/(\s+)([a-zA-Z0-9_:-]+)=(\".*?\")/g, '$1<span class="xml-attr">$2</span>=<span class="xml-val">$3</span>');
      safe = safe.replace(/(&lt;\/?[a-zA-Z0-9_:-]+)/g, '<span class="xml-tag">$1</span>');

      html += `<div class="urdf-line" id="xml-line-${idx}" data-raw="${line.replace(/"/g, "&quot;")}">${safe}</div>`;
    });

    container.innerHTML = html;

    if (selectedLinkName) {
      highlightURDFCode(selectedLinkName);
    }
  } catch (err) {
    console.warn("Failed to fetch URDF code:", err);
    if (window.HAIER_URDF_XML) {
      const lines = window.HAIER_URDF_XML.split("\n");
      let html = "";
      lines.forEach((line, idx) => {
        let safe = line.replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;");
        safe = safe.replace(/(\s+)([a-zA-Z0-9_:-]+)=(\".*?\")/g, '$1<span class="xml-attr">$2</span>=<span class="xml-val">$3</span>');
        safe = safe.replace(/(&lt;\/?[a-zA-Z0-9_:-]+)/g, '<span class="xml-tag">$1</span>');
        html += `<div class="urdf-line" id="xml-line-${idx}" data-raw="${line.replace(/"/g, "&quot;")}">${safe}</div>`;
      });
      container.innerHTML = html;
    }
  }
}

// Highlight the block in URDF viewer
function highlightURDFCode(linkName) {
  document.querySelectorAll(".urdf-line").forEach((el) => el.classList.remove("xml-highlight"));

  const container = document.getElementById("urdf-code-container");
  let firstMatchEl = null;

  document.querySelectorAll(".urdf-line").forEach((el) => {
    const raw = el.getAttribute("data-raw") || "";
    if (raw.includes(`name="${linkName}"`) || raw.includes(`child link="${linkName}"`)) {
      el.classList.add("xml-highlight");
      if (!firstMatchEl) firstMatchEl = el;
    }
  });

  if (firstMatchEl && container) {
    firstMatchEl.scrollIntoView({ behavior: "smooth", block: "center" });
  }
}

// ============================================================================
// AUTONOMOUS PATROL NAVIGATION CONTROLS
// ============================================================================

function setPatrolMode(mode) {
  if (patrolState.mode === mode) {
    cancelPatrolMode();
    return;
  }
  patrolState.mode = mode;
  patrolState.elapsed = 0;
  currentPreset = "drive";
  document.querySelectorAll(".preset-btn").forEach(b => b.classList.remove("active"));
  document.getElementById("preset-drive")?.classList.add("active");
  updatePatrolUI();
  showToast(`已启动 ${getPatrolModeTitle(mode)} 自动巡检导航`);
}

function cancelPatrolMode() {
  if (patrolState.mode === "none") return;
  patrolState.mode = "none";
  patrolState.elapsed = 0;
  motionState.linearVel = 0;
  motionState.angularVel = 0;
  updateVelocityInputs();
  updatePatrolUI();
}

function getPatrolModeTitle(mode) {
  if (mode === "figure8") return "8字回环巡检";
  if (mode === "square") return "矩形闭环巡检";
  if (mode === "slalom") return "S弯避障巡检";
  return "手动遥控";
}

function updatePatrolUI() {
  const badge = document.getElementById("badge-patrol-status");
  const b8 = document.getElementById("btn-patrol-figure8");
  const bSq = document.getElementById("btn-patrol-square");
  const bSl = document.getElementById("btn-patrol-slalom");

  [b8, bSq, bSl].forEach(b => b?.classList.remove("active"));
  if (badge) {
    if (patrolState.mode === "none") {
      badge.textContent = "手动遥控";
      badge.className = "badge";
    } else {
      badge.textContent = getPatrolModeTitle(patrolState.mode) + " 运行中";
      badge.className = "badge badge-blue";
    }
  }
  if (patrolState.mode === "figure8") b8?.classList.add("active");
  if (patrolState.mode === "square") bSq?.classList.add("active");
  if (patrolState.mode === "slalom") bSl?.classList.add("active");
}

// ============================================================================
// ROS2 EXPORT MODAL & PAYLOAD GENERATION
// ============================================================================

function generateROS2Payload() {
  const robotData = getActiveRobotData();
  const jointKeys = Object.keys(robotData.joints || {}).filter(jName => {
    const j = robotData.joints[jName];
    return j && (j.type === "revolute" || j.type === "continuous" || j.type === "prismatic");
  });

  // Sort logically: neck/bozi, left arm, right arm, fingers/hands, sensors, wheels
  jointKeys.sort((a, b) => {
    const priority = (name) => {
      if (name.includes("bozi")) return 1;
      if (name.includes("left_arm")) return 2;
      if (name.includes("right_arm")) return 3;
      if (name.includes("rohand") || name.includes("finger")) return 4;
      if (name.includes("camer")) return 5;
      if (name.includes("wheel")) return 6;
      return 7;
    };
    const pa = priority(a);
    const pb = priority(b);
    if (pa !== pb) return pa - pb;
    return a.localeCompare(b);
  });

  const positions = jointKeys.map(jName => {
    const val = getJointAngle(jName);
    return Number(val.toFixed(4));
  });

  // 1. ROS2 topic pub command (JointTrajectory)
  const jointNamesJson = JSON.stringify(jointKeys);
  const positionsJson = JSON.stringify(positions);
  const ros2Cmd = `ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory '{
  header: {
    stamp: {sec: 0, nanosec: 0},
    frame_id: "base_footprint"
  },
  joint_names: ${jointNamesJson},
  points: [{
    positions: ${positionsJson},
    time_from_start: {sec: 2, nanosec: 0}
  }]
}'`;

  // 2. YAML dictionary
  let yamlStr = `haier_s01_robot_pose:\n  ros__parameters:\n    model: "${currentModelKey === '5dof' ? 'haier_s01_5dof' : 'haier_s01_3dof'}"\n    timestamp: "${new Date().toISOString()}"\n    joints:\n`;
  jointKeys.forEach(jName => {
    const val = getJointAngle(jName);
    yamlStr += `      ${jName}: ${val.toFixed(4)}\n`;
  });

  return { ros2Cmd, yamlStr };
}

function openROS2ExportModal() {
  const { ros2Cmd, yamlStr } = generateROS2Payload();
  const cmdEl = document.getElementById("code-ros2-cmd");
  const yamlEl = document.getElementById("code-ros2-yaml");
  if (cmdEl) cmdEl.textContent = ros2Cmd;
  if (yamlEl) yamlEl.textContent = yamlStr;

  const modal = document.getElementById("modal-ros2-export");
  if (modal) modal.classList.add("active");
}

function closeROS2ExportModal() {
  const modal = document.getElementById("modal-ros2-export");
  if (modal) modal.classList.remove("active");
}

function copyROS2Cmd() {
  const cmdEl = document.getElementById("code-ros2-cmd");
  if (!cmdEl) return;
  if (navigator.clipboard && navigator.clipboard.writeText) {
    navigator.clipboard.writeText(cmdEl.textContent).then(() => {
      showToast("ROS2 命令行已复制到剪贴板！");
    }).catch(() => {
      copyTextFallback(cmdEl.textContent, "ROS2 命令行已复制到剪贴板！");
    });
  } else {
    copyTextFallback(cmdEl.textContent, "ROS2 命令行已复制到剪贴板！");
  }
}

function copyROS2Yaml() {
  const yamlEl = document.getElementById("code-ros2-yaml");
  if (!yamlEl) return;
  if (navigator.clipboard && navigator.clipboard.writeText) {
    navigator.clipboard.writeText(yamlEl.textContent).then(() => {
      showToast("YAML 关节配置已复制到剪贴板！");
    }).catch(() => {
      copyTextFallback(yamlEl.textContent, "YAML 关节配置已复制到剪贴板！");
    });
  } else {
    copyTextFallback(yamlEl.textContent, "YAML 关节配置已复制到剪贴板！");
  }
}

function copyTextFallback(text, successMsg) {
  const ta = document.createElement("textarea");
  ta.value = text;
  document.body.appendChild(ta);
  ta.select();
  document.execCommand("copy");
  document.body.removeChild(ta);
  showToast(successMsg);
}

// ============================================================================
// HIGH-RES 4K SCENE SNAPSHOT CAPTURE
// ============================================================================

function captureSceneSnapshot() {
  try {
    renderer.render(scene, camera);
    const dataUrl = renderer.domElement.toDataURL("image/png");
    const link = document.createElement("a");
    const timestamp = new Date().toISOString().replace(/[:.]/g, "-").slice(0, 19);
    link.download = `haier_s01_snapshot_${timestamp}.png`;
    link.href = dataUrl;
    document.body.appendChild(link);
    link.click();
    document.body.removeChild(link);
    showToast("4K 高清视口快照已成功导出保存！");
  } catch (err) {
    console.error("Snapshot capture error:", err);
    showToast("快照导出失败，请重试");
  }
}

// ============================================================================
// FLOATING TOAST NOTIFICATION
// ============================================================================

let toastTimer = null;
function showToast(msg) {
  const toast = document.getElementById("toast-msg");
  const textEl = document.getElementById("toast-text");
  if (!toast) return;
  if (textEl) textEl.textContent = msg;
  toast.classList.add("show");
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => {
    toast.classList.remove("show");
  }, 2500);
}
