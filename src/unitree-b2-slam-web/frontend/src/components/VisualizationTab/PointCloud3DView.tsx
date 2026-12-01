import { forwardRef, useCallback, useEffect, useImperativeHandle, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { Edge as TopologyEdge, Node as TopologyNode, Odometry, Trajectory, VizCloud } from '../../types';

export interface RelocalizationPose {
  x: number;
  y: number;
  z?: number;
  yaw: number;
}

export interface PointCloud3DViewHandle {
  focusRobot: () => void;
  resetView: () => void;
}

export interface PointCloudLayer {
  id: string;
  cloud: VizCloud;
  color: number;
  opacity?: number;
  pointSize?: number;
}

export interface LiveSceneTransform {
  x: number;
  y: number;
  z: number;
  roll: number;
  pitch: number;
  yaw: number;
}

const EMPTY_PCD_LAYERS: PointCloudLayer[] = [];

interface PointCloud3DViewProps {
  odometry: Odometry | null;
  trajectory: Trajectory | null;
  worldCloud: VizCloud | null;
  bodyCloud: VizCloud | null;
  pcdMap: VizCloud | null;          // 持久 PCD 地图层
  mapPreview?: boolean;
  pcdLayers?: PointCloudLayer[];
  cloudResetKey?: number | string;   // 建图切换或重新开始时清空实时点云缓存
  requiredDisplayFrame?: string;     // 设置后，仅绘制已由后端转换到该 frame 的实时数据。
  liveTransform?: LiveSceneTransform;
  liveSegmentKey?: number | string | null;
  liveHistoryResetKey?: number | string;
  liveUpdatesPaused?: boolean;
  preserveLiveDataWhenEmpty?: boolean;
  worldCloudMaxPoints?: number;
  topologyNodes?: TopologyNode[];    // 当前地图绑定的拓扑点
  topologyEdges?: TopologyEdge[];    // 当前地图绑定的拓扑边
  selectedTopologyNodeNames?: string[];
  onTopologyNodeClick?: (nodeName: string) => void;
  relocalizationMode: boolean;
  relocalizationPose: RelocalizationPose | null;
  onRelocalizationPoseChange: (pose: RelocalizationPose) => void;
}

const CAMERA_OFFSET = new THREE.Vector3(8, -10, 6);

// 世界点云累积参数
const WORLD_CLOUD_MAX_POINTS = 220000;        // 前端累计全局点云上限，控制浏览器负载
const WORLD_CLOUD_DOWNSAMPLE_RES = 0.45;      // 前端再稀疏化分辨率，让全局地图更暗、更轻
const WORLD_CLOUD_RETENTION_MS = 3600 * 1000; // 世界点云保留 3600 秒

// 体云持久化：保留最近 N 帧 body 点云，避免闪烁
const BODY_CLOUD_HISTORY_FRAMES = 5;
const BODY_CLOUD_MAX_DISPLAY_POINTS = 22000;

interface WorldCloudEntry {
  point: { x: number; y: number; z: number };
  key: string;
  receivedAtMs: number;
}

function getYaw(odometry: Odometry): number {
  const q = odometry.pose.pose.orientation;
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

function getRobotPosition(odometry: Odometry | null): THREE.Vector3 | null {
  if (!odometry) { return null; }
  const position = odometry.pose.pose.position;
  return new THREE.Vector3(position.x, position.y, position.z);
}

function buildCloudGeometry(points: Array<{ x: number; y: number; z: number }>): THREE.BufferGeometry {
  const geo = new THREE.BufferGeometry();
  const vertices = new Float32Array(points.length * 3);
  points.forEach((p, i) => {
    vertices[i * 3]     = p.x;
    vertices[i * 3 + 1] = p.y;
    vertices[i * 3 + 2] = p.z;
  });
  geo.setAttribute('position', new THREE.BufferAttribute(vertices, 3));
  geo.computeBoundingSphere();
  return geo;
}

function disposeMaterial(material: THREE.Material | THREE.Material[]): void {
  const materials = Array.isArray(material) ? material : [material];
  materials.forEach((mat) => {
    const maybeTextured = mat as THREE.Material & { map?: THREE.Texture };
    if (maybeTextured.map) {
      maybeTextured.map.dispose();
    }
    mat.dispose();
  });
}

function disposeObjectTree(object: THREE.Object3D): void {
  object.traverse((child) => {
    const mesh = child as THREE.Mesh;
    if (mesh.geometry instanceof THREE.BufferGeometry) {
      mesh.geometry.dispose();
    }
    if (mesh.material) {
      disposeMaterial(mesh.material);
    }
  });
}

function cloneObjectTree(object: THREE.Object3D): THREE.Object3D {
  const clone = object.clone(true);
  clone.traverse((child) => {
    const renderable = child as THREE.Mesh;
    if (renderable.geometry instanceof THREE.BufferGeometry) {
      renderable.geometry = renderable.geometry.clone();
    }
    if (renderable.material) {
      renderable.material = Array.isArray(renderable.material)
        ? renderable.material.map((material) => material.clone())
        : renderable.material.clone();
    }
  });
  return clone;
}

function sceneTransformMatrix(transform?: LiveSceneTransform): THREE.Matrix4 {
  if (!transform) { return new THREE.Matrix4(); }
  const cr = Math.cos(transform.roll); const sr = Math.sin(transform.roll);
  const cp = Math.cos(transform.pitch); const sp = Math.sin(transform.pitch);
  const cy = Math.cos(transform.yaw); const sy = Math.sin(transform.yaw);
  return new THREE.Matrix4().set(
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, transform.x,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, transform.y,
    -sp, cp * sr, cp * cr, transform.z,
    0, 0, 0, 1,
  );
}

function createTextSprite(text: string, color: string): THREE.Sprite {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 128;
  const context = canvas.getContext('2d');
  if (context) {
    context.clearRect(0, 0, canvas.width, canvas.height);
    context.font = '600 42px sans-serif';
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.lineWidth = 8;
    context.strokeStyle = 'rgba(16, 20, 24, 0.85)';
    context.strokeText(text, canvas.width / 2, canvas.height / 2);
    context.fillStyle = color;
    context.fillText(text, canvas.width / 2, canvas.height / 2);
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.minFilter = THREE.LinearFilter;
  const material = new THREE.SpriteMaterial({ map: texture, transparent: true, depthWrite: false });
  const sprite = new THREE.Sprite(material);
  sprite.scale.set(1.4, 0.35, 1);
  return sprite;
}

function mergeCloudFrames(
  frames: Array<Array<{ x: number; y: number; z: number }>>,
  maxTotal: number,
): Array<{ x: number; y: number; z: number }> {
  // 合并多帧点云，最多保留 maxTotal 个点，从最新帧开始取
  const result: Array<{ x: number; y: number; z: number }> = [];
  for (let i = frames.length - 1; i >= 0 && result.length < maxTotal; i--) {
    const frame = frames[i];
    for (let j = frame.length - 1; j >= 0 && result.length < maxTotal; j--) {
      result.push(frame[j]);
    }
  }
  return result;
}

function cloudMatchesDisplayFrame(cloud: VizCloud | null, requiredDisplayFrame?: string): boolean {
  if (!requiredDisplayFrame) { return true; }
  return cloud?.display_frame === requiredDisplayFrame && cloud.map_coordinate_ready === true;
}

function odometryMatchesDisplayFrame(odometry: Odometry | null, requiredDisplayFrame?: string): boolean {
  if (!requiredDisplayFrame) { return true; }
  return odometry?.display_frame === requiredDisplayFrame && odometry.map_coordinate_ready === true;
}

function trajectoryMatchesDisplayFrame(trajectory: Trajectory | null, requiredDisplayFrame?: string): boolean {
  if (!requiredDisplayFrame) { return true; }
  return trajectory?.display_frame === requiredDisplayFrame && trajectory.map_coordinate_ready === true;
}

const PointCloud3DView = forwardRef<PointCloud3DViewHandle, PointCloud3DViewProps>(
  (
    {
      odometry,
      trajectory,
      worldCloud,
      bodyCloud,
      pcdMap,
      mapPreview = false,
      pcdLayers = EMPTY_PCD_LAYERS,
      cloudResetKey = 0,
      requiredDisplayFrame,
      liveTransform,
      liveSegmentKey = null,
      liveHistoryResetKey = 0,
      liveUpdatesPaused = false,
      preserveLiveDataWhenEmpty = false,
      worldCloudMaxPoints = WORLD_CLOUD_MAX_POINTS,
      topologyNodes = [],
      topologyEdges = [],
      selectedTopologyNodeNames = [],
      onTopologyNodeClick,
      relocalizationMode,
      relocalizationPose,
      onRelocalizationPoseChange,
    },
    ref
  ) => {
    const containerRef = useRef<HTMLDivElement | null>(null);
    const rendererRef = useRef<THREE.WebGLRenderer | null>(null);
    const sceneRef = useRef<THREE.Scene | null>(null);
    const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
    const controlsRef = useRef<OrbitControls | null>(null);

    // Geometry refs
    const worldGeometryRef = useRef<THREE.BufferGeometry | null>(null);
    const bodyGeometryRef = useRef<THREE.BufferGeometry | null>(null);
    const pcdGeometryRef = useRef<THREE.BufferGeometry | null>(null);
    const pcdPointsRef = useRef<THREE.Points | null>(null);
    const pcdLayersGroupRef = useRef<THREE.Group | null>(null);
    const currentLiveGroupRef = useRef<THREE.Group | null>(null);
    const frozenLiveGroupRef = useRef<THREE.Group | null>(null);
    const trajectoryGeometryRef = useRef<THREE.BufferGeometry | null>(null);
    const trajectoryLineRef = useRef<THREE.Line | null>(null);
    const robotBodyRef = useRef<THREE.Mesh | null>(null);
    const robotArrowRef = useRef<THREE.ArrowHelper | null>(null);
    const relocMarkerRef = useRef<THREE.Group | null>(null);
    const topologyGroupRef = useRef<THREE.Group | null>(null);

    const animationRef = useRef<number | null>(null);
    const autoFramedRef = useRef(false);

    // Body cloud history: 存储最近 N 帧的 body 点（世界坐标系变换后）
    const bodyCloudHistoryRef = useRef<Array<Array<{ x: number; y: number; z: number }>>>([]);

    // World cloud persistence: 保存 3600 秒内的 world 点
    const accumulatedWorldEntriesRef = useRef<WorldCloudEntry[]>([]);
    const accumulatedWorldVoxelKeysRef = useRef<Set<string>>(new Set());
    const lastWorldCloudStampRef = useRef<number | null>(null);
    const worldDisplayFrameRef = useRef<string | null>(null);
    const bodyDisplayFrameRef = useRef<string | null>(null);
    const liveSegmentKeyRef = useRef<number | string | null>(null);
    const liveHistoryResetKeyRef = useRef<number | string | null>(null);

    const relocalizationModeRef = useRef(relocalizationMode);
    const relocalizationPoseRef = useRef<RelocalizationPose | null>(relocalizationPose);
    const dragStartRef = useRef<THREE.Vector3 | null>(null);
    const pointerDownScreenRef = useRef<{ x: number; y: number } | null>(null);
    const onRelocalizationPoseChangeRef = useRef(onRelocalizationPoseChange);
    const onTopologyNodeClickRef = useRef(onTopologyNodeClick);

    const setCameraFrame = useCallback((target: THREE.Vector3, radius: number) => {
      const camera = cameraRef.current;
      const controls = controlsRef.current;
      if (!camera || !controls) { return; }
      const distance = Math.max(4, radius * 1.8);
      const offset = CAMERA_OFFSET.clone().normalize().multiplyScalar(distance);
      controls.target.copy(target);
      camera.position.copy(target).add(offset);
      camera.near = 0.03;
      camera.far = Math.max(200, distance * 10);
      camera.updateProjectionMatrix();
      controls.update();
    }, []);

    const previewOverviewDistance = useRef(0);

    // Preview from above, fitting both axes at the highest point in the cloud.
    const fitPreview = useCallback(() => {
      const bounds = pcdGeometryRef.current?.boundingBox;
      const camera = cameraRef.current;
      const controls = controlsRef.current;
      if (!bounds || bounds.isEmpty() || !camera || !controls) { return; }
      const center = bounds.getCenter(new THREE.Vector3());
      const span = bounds.getSize(new THREE.Vector3());
      const halfFov = THREE.MathUtils.degToRad(camera.fov / 2);
      const clearance = 1.1 * Math.max(span.x / camera.aspect, span.y, 1) / (2 * Math.tan(halfFov));
      controls.target.copy(center);
      // OrbitControls uses Z-up. A tiny Y offset keeps north at the top.
      camera.position.set(center.x, center.y - clearance * 0.00001, bounds.max.z + clearance);
      previewOverviewDistance.current = controls.getDistance();
      camera.far = Math.max(200, (clearance + span.z) * 10);
      camera.updateProjectionMatrix();
      controls.update();
    }, []);
    const previewAutoFit = useRef(false);

    const resetView = useCallback(() => {
      const points = pcdLayers.length > 0
        ? pcdLayers.flatMap((layer) => layer.cloud.points)
        : (accumulatedWorldEntriesRef.current.length > 0
          ? accumulatedWorldEntriesRef.current.map((entry) => entry.point)
          : (pcdMap?.points ?? []));
      const robot = getRobotPosition(odometry);
      if (points.length > 0) {
        const box = new THREE.Box3();
        for (const pt of points) {
          box.expandByPoint(new THREE.Vector3(pt.x, pt.y, pt.z));
        }
        const center = new THREE.Vector3();
        const size = new THREE.Vector3();
        box.getCenter(center);
        box.getSize(size);
        setCameraFrame(center, Math.max(size.x, size.y, size.z, 3));
        return;
      }
      setCameraFrame(robot ?? new THREE.Vector3(0, 0, 0), 5);
    }, [odometry, pcdLayers, setCameraFrame, pcdMap]);

    const focusRobot = useCallback(() => {
      const robot = getRobotPosition(odometry);
      setCameraFrame(robot ?? new THREE.Vector3(0, 0, 0), 5);
    }, [odometry, setCameraFrame]);

    useImperativeHandle(ref, () => ({ focusRobot, resetView }), [focusRobot, resetView]);

    useEffect(() => { relocalizationModeRef.current = relocalizationMode; if (controlsRef.current) controlsRef.current.enabled = !relocalizationMode; }, [relocalizationMode]);
    useEffect(() => { onRelocalizationPoseChangeRef.current = onRelocalizationPoseChange; }, [onRelocalizationPoseChange]);
    useEffect(() => { onTopologyNodeClickRef.current = onTopologyNodeClick; }, [onTopologyNodeClick]);
    useEffect(() => { relocalizationPoseRef.current = relocalizationPose; }, [relocalizationPose]);

    // ---- 初始化 Three.js 场景 ----
    useEffect(() => {
      const container = containerRef.current;
      if (!container) { return; }

      const scene = new THREE.Scene();
      scene.background = new THREE.Color(0x101418);
      sceneRef.current = scene;

      const camera = new THREE.PerspectiveCamera(60, 1, 0.03, 500);
      camera.up.set(0, 0, 1);
      camera.position.copy(CAMERA_OFFSET);
      cameraRef.current = camera;

      const renderer = new THREE.WebGLRenderer({ antialias: true });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
      renderer.setSize(container.clientWidth, container.clientHeight);
      rendererRef.current = renderer;
      container.appendChild(renderer.domElement);

      const controls = new OrbitControls(camera, renderer.domElement);
      controls.enableDamping = true;
      controls.dampingFactor = 0.08;
      controls.screenSpacePanning = false;
      controls.target.set(0, 0, 0);
      controlsRef.current = controls;

      const grid = new THREE.GridHelper(40, 40, 0x506070, 0x26313a);
      grid.rotateX(Math.PI / 2);
      scene.add(grid);

      const axes = new THREE.AxesHelper(1.5);
      scene.add(axes);

      const frozenLiveGroup = new THREE.Group();
      frozenLiveGroupRef.current = frozenLiveGroup;
      scene.add(frozenLiveGroup);

      const currentLiveGroup = new THREE.Group();
      currentLiveGroup.matrixAutoUpdate = false;
      currentLiveGroupRef.current = currentLiveGroup;
      scene.add(currentLiveGroup);

      // ---- World cloud: 稀疏、暗色的全局/累计点云 ----
      const worldGeometry = new THREE.BufferGeometry();
      const worldMaterial = new THREE.PointsMaterial({
        color: 0x526873,
        size: 0.052,
        sizeAttenuation: true,
        transparent: true,
        opacity: 0.38,
        depthWrite: false,
      });
      const worldPoints = new THREE.Points(worldGeometry, worldMaterial);
      worldGeometryRef.current = worldGeometry;
      currentLiveGroup.add(worldPoints);

      // ---- Body cloud: 当前局部点云，亮色突出实时建图效果 ----
      const bodyGeometry = new THREE.BufferGeometry();
      const bodyMaterial = new THREE.PointsMaterial({
        color: 0xfff176,
        size: 0.12,
        sizeAttenuation: true,
        transparent: true,
        opacity: 0.96,
        depthWrite: false,
      });
      const bodyPoints = new THREE.Points(bodyGeometry, bodyMaterial);
      bodyGeometryRef.current = bodyGeometry;
      currentLiveGroup.add(bodyPoints);

      // ---- PCD 持久地图：保存后的全局地图同样用低亮度显示 ----
      const pcdGeometry = new THREE.BufferGeometry();
      const pcdMaterial = new THREE.PointsMaterial({
        color: 0x6f7f74,
        size: 0.065,
        sizeAttenuation: true,
        transparent: true,
        opacity: 0.46,
        depthWrite: false,
      });
      const pcdPoints = new THREE.Points(pcdGeometry, pcdMaterial);
      pcdGeometryRef.current = pcdGeometry;
      pcdPointsRef.current = pcdPoints;
      scene.add(pcdPoints);

      const pcdLayersGroup = new THREE.Group();
      pcdLayersGroupRef.current = pcdLayersGroup;
      scene.add(pcdLayersGroup);

      // ---- 轨迹 ----
      const trajectoryGeometry = new THREE.BufferGeometry();
      const trajectoryMaterial = new THREE.LineBasicMaterial({ color: 0x49d17d, linewidth: 2 });
      const trajectoryLine = new THREE.Line(trajectoryGeometry, trajectoryMaterial);
      trajectoryLine.visible = false;
      trajectoryGeometryRef.current = trajectoryGeometry;
      trajectoryLineRef.current = trajectoryLine;
      currentLiveGroup.add(trajectoryLine);

      // ---- 机器人标记 ----
      const robotMaterial = new THREE.MeshBasicMaterial({ color: 0xffb74d });
      const robotBody = new THREE.Mesh(new THREE.SphereGeometry(0.18, 24, 16), robotMaterial);
      robotBody.visible = false;
      robotBodyRef.current = robotBody;
      currentLiveGroup.add(robotBody);

      const robotArrow = new THREE.ArrowHelper(
        new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0), 0.7, 0xff7043, 0.22, 0.12
      );
      robotArrow.visible = false;
      robotArrowRef.current = robotArrow;
      currentLiveGroup.add(robotArrow);

      // ---- 重定位标记 ----
      const relocMarker = new THREE.Group();
      const markerBody = new THREE.Mesh(
        new THREE.SphereGeometry(0.16, 24, 16),
        new THREE.MeshBasicMaterial({ color: 0xff4081 })
      );
      relocMarker.add(markerBody);
      const markerArrow = new THREE.ArrowHelper(
        new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.06), 1.0, 0xff4081, 0.26, 0.14
      );
      relocMarker.add(markerArrow);
      relocMarker.visible = false;
      relocMarkerRef.current = relocMarker;
      scene.add(relocMarker);

      // ---- 拓扑节点和边覆盖层 ----
      const topologyGroup = new THREE.Group();
      topologyGroupRef.current = topologyGroup;
      scene.add(topologyGroup);

      // ---- 重定位射线交互 ----
      const raycaster = new THREE.Raycaster();
      const pointer = new THREE.Vector2();
      const groundPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
      const hitPoint = new THREE.Vector3();

      const setPointerFromEvent = (event: PointerEvent) => {
        const rect = renderer.domElement.getBoundingClientRect();
        pointer.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
        pointer.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
      };

      const eventToGroundPoint = (event: PointerEvent): THREE.Vector3 | null => {
        setPointerFromEvent(event);
        raycaster.setFromCamera(pointer, camera);
        const hit = raycaster.ray.intersectPlane(groundPlane, hitPoint);
        return hit ? hit.clone() : null;
      };

      const pickTopologyNode = (event: PointerEvent): string | null => {
        const group = topologyGroupRef.current;
        if (!group || !onTopologyNodeClickRef.current) { return null; }
        setPointerFromEvent(event);
        raycaster.setFromCamera(pointer, camera);
        const hits = raycaster.intersectObjects(group.children, true);
        for (const hit of hits) {
          let object: THREE.Object3D | null = hit.object;
          while (object && object !== group) {
            if (typeof object.userData.nodeName === 'string') {
              return object.userData.nodeName;
            }
            object = object.parent;
          }
        }
        return null;
      };

      const publishRelocPose = (origin: THREE.Vector3, target?: THREE.Vector3) => {
        const yaw = target
          ? Math.atan2(target.y - origin.y, target.x - origin.x)
          : relocalizationPoseRef.current?.yaw ?? 0;
        onRelocalizationPoseChangeRef.current({
          x: origin.x,
          y: origin.y,
          z: relocalizationPoseRef.current?.z,
          yaw,
        });
      };

      const handlePointerDown = (event: PointerEvent) => {
        if (!relocalizationModeRef.current) {
          pointerDownScreenRef.current = { x: event.clientX, y: event.clientY };
          return;
        }
        const point = eventToGroundPoint(event);
        if (!point) { return; }
        event.preventDefault();
        dragStartRef.current = point;
        publishRelocPose(point);
      };
      const handlePointerMove = (event: PointerEvent) => {
        if (!relocalizationModeRef.current || !dragStartRef.current) { return; }
        const point = eventToGroundPoint(event);
        if (!point) { return; }
        event.preventDefault();
        publishRelocPose(dragStartRef.current, point);
      };
      const handlePointerUp = (event: PointerEvent) => {
        if (!relocalizationModeRef.current) {
          const start = pointerDownScreenRef.current;
          pointerDownScreenRef.current = null;
          if (start && Math.hypot(event.clientX - start.x, event.clientY - start.y) <= 5) {
            const nodeName = pickTopologyNode(event);
            if (nodeName) {
              event.preventDefault();
              onTopologyNodeClickRef.current?.(nodeName);
            }
          }
          return;
        }
        if (!relocalizationModeRef.current || !dragStartRef.current) { return; }
        const point = eventToGroundPoint(event);
        if (point) { publishRelocPose(dragStartRef.current, point); }
        dragStartRef.current = null;
      };

      renderer.domElement.addEventListener('pointerdown', handlePointerDown);
      renderer.domElement.addEventListener('pointermove', handlePointerMove);
      renderer.domElement.addEventListener('pointerup', handlePointerUp);
      renderer.domElement.addEventListener('pointerleave', handlePointerUp);

      const stopPreviewAutoFit = () => { previewAutoFit.current = false; };
      const updatePreviewPointSize = () => {
        if (previewOverviewDistance.current > 0) {
          const magnification = previewOverviewDistance.current / Math.max(controls.getDistance(), 0.001);
          pcdMaterial.size = THREE.MathUtils.clamp(1.8 * Math.sqrt(magnification), 1.8, 6);
        }
      };
      controls.addEventListener('start', stopPreviewAutoFit);
      controls.addEventListener('change', updatePreviewPointSize);
      const resize = () => {
        const width = Math.max(1, container.clientWidth);
        const height = Math.max(1, container.clientHeight);
        renderer.setSize(width, height);
        camera.aspect = width / height;
        camera.updateProjectionMatrix();
        if (previewAutoFit.current) { fitPreview(); }
      };
      const resizeObserver = new ResizeObserver(resize);
      resizeObserver.observe(container);
      resize();

      const animate = () => {
        controls.update();
        renderer.render(scene, camera);
        animationRef.current = requestAnimationFrame(animate);
      };
      animate();

      return () => {
        if (animationRef.current !== null) { cancelAnimationFrame(animationRef.current); }
        controls.removeEventListener('start', stopPreviewAutoFit);
        controls.removeEventListener('change', updatePreviewPointSize);
        resizeObserver.disconnect();
        controls.dispose();
        renderer.domElement.removeEventListener('pointerdown', handlePointerDown);
        renderer.domElement.removeEventListener('pointermove', handlePointerMove);
        renderer.domElement.removeEventListener('pointerup', handlePointerUp);
        renderer.domElement.removeEventListener('pointerleave', handlePointerUp);
        worldGeometry.dispose();
        worldMaterial.dispose();
        bodyGeometry.dispose();
        bodyMaterial.dispose();
        pcdGeometry.dispose();
        pcdMaterial.dispose();
        trajectoryGeometry.dispose();
        trajectoryMaterial.dispose();
        robotBody.geometry.dispose();
        robotMaterial.dispose();
        if (topologyGroupRef.current) {
          disposeObjectTree(topologyGroupRef.current);
        }
        if (frozenLiveGroupRef.current) {
          disposeObjectTree(frozenLiveGroupRef.current);
        }
        markerBody.geometry.dispose();
        const markerBodyMat = markerBody.material;
        if (Array.isArray(markerBodyMat)) {
          markerBodyMat.forEach((m) => m.dispose());
        } else {
          markerBodyMat.dispose();
        }
        renderer.dispose();
        container.removeChild(renderer.domElement);
      };
    }, [fitPreview]);

    const clearCurrentLiveLayer = useCallback(() => {
      accumulatedWorldEntriesRef.current = [];
      accumulatedWorldVoxelKeysRef.current = new Set();
      bodyCloudHistoryRef.current = [];
      lastWorldCloudStampRef.current = null;
      worldDisplayFrameRef.current = null;
      bodyDisplayFrameRef.current = null;

      const worldGeometry = worldGeometryRef.current;
      const bodyGeometry = bodyGeometryRef.current;
      const trajectoryGeometry = trajectoryGeometryRef.current;
      const trajectoryLine = trajectoryLineRef.current;
      const robotBody = robotBodyRef.current;
      const robotArrow = robotArrowRef.current;
      for (const geometry of [worldGeometry, bodyGeometry, trajectoryGeometry]) {
        if (!geometry) { continue; }
        geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
        geometry.computeBoundingSphere();
      }
      if (trajectoryLine) { trajectoryLine.visible = false; }
      if (robotBody) { robotBody.visible = false; }
      if (robotArrow) { robotArrow.visible = false; }
    }, []);

    const clearFrozenLiveLayers = useCallback(() => {
      const group = frozenLiveGroupRef.current;
      if (!group) { return; }
      while (group.children.length > 0) {
        const child = group.children[0];
        group.remove(child);
        disposeObjectTree(child);
      }
    }, []);

    const freezeCurrentLiveLayer = useCallback(() => {
      const current = currentLiveGroupRef.current;
      const frozen = frozenLiveGroupRef.current;
      const worldCount = worldGeometryRef.current?.getAttribute('position')?.count ?? 0;
      const bodyCount = bodyGeometryRef.current?.getAttribute('position')?.count ?? 0;
      const pathCount = trajectoryGeometryRef.current?.getAttribute('position')?.count ?? 0;
      if (!current || !frozen || worldCount + bodyCount + pathCount === 0) { return; }
      const snapshot = new THREE.Group();
      snapshot.matrixAutoUpdate = false;
      snapshot.matrix.copy(current.matrix);
      snapshot.matrixWorldNeedsUpdate = true;
      for (const child of current.children.slice(0, 3)) {
        snapshot.add(cloneObjectTree(child));
      }
      frozen.add(snapshot);
    }, []);

    useEffect(() => {
      const current = currentLiveGroupRef.current;
      if (!current) { return; }

      if (liveHistoryResetKeyRef.current !== liveHistoryResetKey) {
        clearFrozenLiveLayers();
        clearCurrentLiveLayer();
        liveHistoryResetKeyRef.current = liveHistoryResetKey;
        liveSegmentKeyRef.current = liveSegmentKey;
      } else if (liveSegmentKeyRef.current !== liveSegmentKey) {
        freezeCurrentLiveLayer();
        clearCurrentLiveLayer();
        liveSegmentKeyRef.current = liveSegmentKey;
      }

      current.matrix.copy(sceneTransformMatrix(liveTransform));
      current.matrixWorldNeedsUpdate = true;
    }, [
      clearCurrentLiveLayer,
      clearFrozenLiveLayers,
      freezeCurrentLiveLayer,
      liveHistoryResetKey,
      liveSegmentKey,
      liveTransform,
    ]);

    useEffect(() => {
      clearCurrentLiveLayer();
      autoFramedRef.current = false;
    }, [clearCurrentLiveLayer, cloudResetKey]);

    // ---- World cloud 多帧累积：前端体素去重，避免轮询重复帧和浏览器过载 ----
    useEffect(() => {
      const geometry = worldGeometryRef.current;
      if (!geometry) { return; }
      if (
        liveUpdatesPaused
        || (preserveLiveDataWhenEmpty && (
          !worldCloud
          || worldCloud.map_coordinate_ready !== true
          || worldCloud.points.length === 0
        ))
      ) { return; }
      const displayFrame = worldCloud?.display_frame ?? null;
      if (worldDisplayFrameRef.current !== displayFrame) {
        worldDisplayFrameRef.current = displayFrame;
        accumulatedWorldEntriesRef.current = [];
        accumulatedWorldVoxelKeysRef.current = new Set();
        lastWorldCloudStampRef.current = null;
        geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
        geometry.computeBoundingSphere();
      }
      if (!cloudMatchesDisplayFrame(worldCloud, requiredDisplayFrame)) {
        return;
      }
      const newPoints = worldCloud?.points ?? [];
      if (newPoints.length === 0) { return; }

      const stamp = worldCloud?.header?.stamp ?? null;
      if (stamp !== null && stamp === lastWorldCloudStampRef.current) {
        return;
      }
      lastWorldCloudStampRef.current = stamp;

      const nowMs = Date.now();
      let accumulator = accumulatedWorldEntriesRef.current.filter(
        (entry) => nowMs - entry.receivedAtMs <= WORLD_CLOUD_RETENTION_MS
      );
      const voxelKeys = new Set(accumulator.map((entry) => entry.key));

      for (const p of newPoints) {
        const key = `${Math.round(p.x / WORLD_CLOUD_DOWNSAMPLE_RES)},${Math.round(p.y / WORLD_CLOUD_DOWNSAMPLE_RES)},${Math.round(p.z / WORLD_CLOUD_DOWNSAMPLE_RES)}`;
        if (!voxelKeys.has(key)) {
          voxelKeys.add(key);
          accumulator.push({ point: p, key, receivedAtMs: nowMs });
        }
      }

      if (accumulator.length > worldCloudMaxPoints) {
        // 超过阈值时用更粗的体素重新压缩一次。
        const voxelMap = new Map<string, WorldCloudEntry>();
        for (const entry of accumulator) {
          const p = entry.point;
          const key = `${Math.round(p.x / (WORLD_CLOUD_DOWNSAMPLE_RES * 1.5))},${Math.round(p.y / (WORLD_CLOUD_DOWNSAMPLE_RES * 1.5))},${Math.round(p.z / (WORLD_CLOUD_DOWNSAMPLE_RES * 1.5))}`;
          if (!voxelMap.has(key)) {
            voxelMap.set(key, { ...entry, key });
          }
        }
        accumulator = Array.from(voxelMap.values()).slice(-worldCloudMaxPoints);
      } else {
        accumulator = accumulator.slice(-worldCloudMaxPoints);
      }

      accumulatedWorldEntriesRef.current = accumulator;
      accumulatedWorldVoxelKeysRef.current = new Set(accumulator.map((entry) => entry.key));
      const displayPoints = accumulator.map((entry) => entry.point);

      if (displayPoints.length === 0) { return; }

      const newGeo = buildCloudGeometry(displayPoints);
      geometry.setAttribute('position', newGeo.getAttribute('position')!);
      geometry.computeBoundingSphere();

      if (!autoFramedRef.current && !(mapPreview && pcdMap?.points.length)) {
        autoFramedRef.current = true;
        resetView();
      }
    }, [
      liveUpdatesPaused,
      preserveLiveDataWhenEmpty,
      requiredDisplayFrame,
      mapPreview,
      pcdMap,
      resetView,
      worldCloud,
      worldCloudMaxPoints,
    ]);

    // ---- Body cloud 多帧累积 ----
    useEffect(() => {
      const geometry = bodyGeometryRef.current;
      if (!geometry) { return; }
      if (
        liveUpdatesPaused
        || (preserveLiveDataWhenEmpty && (
          !bodyCloud
          || bodyCloud.map_coordinate_ready !== true
          || bodyCloud.points.length === 0
        ))
      ) { return; }
      const displayFrame = bodyCloud?.display_frame ?? null;
      if (bodyDisplayFrameRef.current !== displayFrame) {
        bodyDisplayFrameRef.current = displayFrame;
        bodyCloudHistoryRef.current = [];
        geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
        geometry.computeBoundingSphere();
      }
      if (!cloudMatchesDisplayFrame(bodyCloud, requiredDisplayFrame)) {
        return;
      }

      const rawPoints = bodyCloud?.points ?? [];

      if (rawPoints.length > 0) {
        // 后端已经按 TF 转到显示坐标系，前端只负责缓存和绘制。
        const history = bodyCloudHistoryRef.current;
        history.push(rawPoints);
        while (history.length > BODY_CLOUD_HISTORY_FRAMES) {
          history.shift();
        }

        // 合并历史帧
        const merged = mergeCloudFrames(history, BODY_CLOUD_MAX_DISPLAY_POINTS);
        const newGeo = buildCloudGeometry(merged);
        geometry.setAttribute('position', newGeo.getAttribute('position')!);
        geometry.computeBoundingSphere();
      }
      // rawPoints 为空时保留历史帧
    }, [bodyCloud, liveUpdatesPaused, preserveLiveDataWhenEmpty, requiredDisplayFrame]);

    // ---- PCD 地图层更新 ----
    useEffect(() => {
      const geometry = pcdGeometryRef.current;
      const pointsObj = pcdPointsRef.current;
      if (!geometry || !pointsObj) { return; }
      previewAutoFit.current = false;
      previewOverviewDistance.current = 0;
      if (controlsRef.current) { controlsRef.current.zoomToCursor = mapPreview; }
      const material = pointsObj.material as THREE.PointsMaterial;
      if (material.sizeAttenuation !== !mapPreview) {
        material.sizeAttenuation = !mapPreview;
        material.needsUpdate = true;
      }
      material.size = mapPreview ? 1.8 : 0.065;
      material.opacity = mapPreview ? 0.92 : 0.46;
      material.color.setHex(mapPreview ? 0xbad8ce : 0x6f7f74);
      const points = pcdLayers.length > 0 ? [] : (pcdMap?.points ?? []);
      if (points.length > 0) {
        const newGeo = buildCloudGeometry(points);
        geometry.setAttribute('position', newGeo.getAttribute('position')!);
        geometry.computeBoundingSphere();
        pointsObj.visible = true;
        if (mapPreview) {
          geometry.computeBoundingBox();
          previewAutoFit.current = true;
          fitPreview();
          return;
        }
      } else {
        pointsObj.visible = false;
      }
    }, [pcdLayers.length, pcdMap, mapPreview, fitPreview]);

    useEffect(() => {
      if (!mapPreview && !pcdLayers.length && pcdMap?.points.length
        && !autoFramedRef.current && accumulatedWorldEntriesRef.current.length === 0) {
        autoFramedRef.current = true;
        resetView();
      }
    }, [mapPreview, pcdLayers.length, pcdMap, resetView]);

    useEffect(() => {
      const group = pcdLayersGroupRef.current;
      if (!group) { return; }
      while (group.children.length > 0) {
        const child = group.children[0];
        group.remove(child);
        disposeObjectTree(child);
      }
      pcdLayers.forEach((layer) => {
        if (layer.cloud.points.length === 0) { return; }
        const geometry = buildCloudGeometry(layer.cloud.points);
        const material = new THREE.PointsMaterial({
          color: layer.color,
          size: layer.pointSize ?? 0.07,
          sizeAttenuation: true,
          transparent: true,
          opacity: layer.opacity ?? 0.55,
          depthWrite: false,
        });
        group.add(new THREE.Points(geometry, material));
      });
      if (pcdLayers.some((layer) => layer.cloud.points.length > 0) && !autoFramedRef.current) {
        autoFramedRef.current = true;
        resetView();
      }
    }, [pcdLayers, resetView]);

    // ---- 轨迹更新 ----
    useEffect(() => {
      const geometry = trajectoryGeometryRef.current;
      const line = trajectoryLineRef.current;
      if (!geometry || !line) { return; }
      if (
        liveUpdatesPaused
        || (preserveLiveDataWhenEmpty && (
          !trajectory
          || trajectory.map_coordinate_ready !== true
          || trajectory.points.length === 0
        ))
      ) { return; }
      if (!trajectoryMatchesDisplayFrame(trajectory, requiredDisplayFrame)) {
        line.visible = false;
        return;
      }
      const pts = trajectory?.points ?? [];
      line.visible = pts.length > 1;
      if (pts.length > 1) {
        const vertices = new Float32Array(pts.length * 3);
        pts.forEach((point, index) => {
          vertices[index * 3]     = point.x;
          vertices[index * 3 + 1] = point.y;
          vertices[index * 3 + 2] = point.z ?? 0;
        });
        geometry.setAttribute('position', new THREE.BufferAttribute(vertices, 3));
        geometry.computeBoundingSphere();
      }
    }, [
      liveUpdatesPaused,
      preserveLiveDataWhenEmpty,
      requiredDisplayFrame,
      trajectory,
    ]);

    // ---- 拓扑节点和边覆盖层 ----
    useEffect(() => {
      const group = topologyGroupRef.current;
      if (!group) { return; }

      while (group.children.length > 0) {
        const child = group.children[0];
        group.remove(child);
        disposeObjectTree(child);
      }

      const nodeByName = new Map(topologyNodes.map((node) => [node.name, node]));
      const selectedSet = new Set(selectedTopologyNodeNames);

      topologyEdges.forEach((edge) => {
        const start = nodeByName.get(edge.start_node);
        const end = nodeByName.get(edge.end_node);
        if (!start || !end) { return; }
        const geometry = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(start.x, start.y, start.z + 0.08),
          new THREE.Vector3(end.x, end.y, end.z + 0.08),
        ]);
        const isSwitch = edge.edge_type === 'map_switch';
        const material = isSwitch
          ? new THREE.LineDashedMaterial({
            color: 0xffd54f,
            transparent: true,
            opacity: 1,
            dashSize: 0.18,
            gapSize: 0.12,
          })
          : new THREE.LineBasicMaterial({
            color: edge.source_map === 'map2' ? 0xff8a65 : 0x4fd1ff,
            transparent: true,
            opacity: 0.72,
          });
        const line = new THREE.Line(geometry, material);
        if (isSwitch) { line.computeLineDistances(); }
        group.add(line);
      });

      topologyNodes.forEach((node) => {
        const selected = selectedSet.has(node.name);
        const common = node.is_common_point === true;
        const baseColor = node.source_map === 'map2' ? 0xff8a65 : 0x00e5ff;
        const color = selected || common ? 0xfff176 : baseColor;
        const labelColor = selected || common ? '#fff176' : node.source_map === 'map2' ? '#ffab91' : '#7defff';
        const nodeGroup = new THREE.Group();
        nodeGroup.position.set(node.x, node.y, node.z);

        const marker = new THREE.Mesh(
          new THREE.SphereGeometry(selected || common ? 0.28 : 0.20, 24, 16),
          new THREE.MeshBasicMaterial({ color })
        );
        marker.position.set(0, 0, 0.18);
        marker.userData.nodeName = node.name;
        nodeGroup.add(marker);

        const direction = new THREE.Vector3(Math.cos(node.yaw), Math.sin(node.yaw), 0).normalize();
        const arrow = new THREE.ArrowHelper(
          direction,
          new THREE.Vector3(0, 0, 0.22),
          selected ? 1.05 : 0.82,
          color,
          selected ? 0.26 : 0.20,
          selected ? 0.14 : 0.10
        );
        arrow.userData.nodeName = node.name;
        nodeGroup.add(arrow);

        const label = createTextSprite(node.name, labelColor);
        label.position.set(0, 0, selected ? 0.68 : 0.56);
        label.userData.nodeName = node.name;
        nodeGroup.add(label);

        nodeGroup.userData.nodeName = node.name;
        group.add(nodeGroup);
      });
    }, [selectedTopologyNodeNames, topologyEdges, topologyNodes]);

    // ---- 机器人位置更新 ----
    useEffect(() => {
      const robotBody = robotBodyRef.current;
      const robotArrow = robotArrowRef.current;
      if (!robotBody || !robotArrow) { return; }
      if (
        liveUpdatesPaused
        || (preserveLiveDataWhenEmpty && (
          !odometry || odometry.map_coordinate_ready !== true
        ))
      ) { return; }
      if (!odometryMatchesDisplayFrame(odometry, requiredDisplayFrame)) {
        robotBody.visible = false;
        robotArrow.visible = false;
        return;
      }
      const robot = getRobotPosition(odometry);
      if (!robot || !odometry) {
        robotBody.visible = false;
        robotArrow.visible = false;
        return;
      }
      const yaw = getYaw(odometry);
      const direction = new THREE.Vector3(Math.cos(yaw), Math.sin(yaw), 0).normalize();
      robotBody.position.copy(robot);
      robotArrow.position.copy(robot);
      robotArrow.setDirection(direction);
      robotBody.visible = true;
      robotArrow.visible = true;
    }, [
      liveUpdatesPaused,
      odometry,
      preserveLiveDataWhenEmpty,
      requiredDisplayFrame,
    ]);

    // ---- 重定位标记 ----
    useEffect(() => {
      const relocMarker = relocMarkerRef.current;
      if (!relocMarker) { return; }
      if (!relocalizationPose) { relocMarker.visible = false; return; }
      relocMarker.position.set(
        relocalizationPose.x,
        relocalizationPose.y,
        (relocalizationPose.z ?? 0) + 0.04,
      );
      relocMarker.rotation.z = relocalizationPose.yaw;
      relocMarker.visible = true;
    }, [relocalizationPose]);

    return (
      <div
        ref={containerRef}
        style={{
          width: '100%', height: '100%', minHeight: mapPreview ? 0 : 520,
          overflow: 'hidden', background: '#101418',
          cursor: relocalizationMode ? 'crosshair' : 'grab',
        }}
      />
    );
  }
);

export default PointCloud3DView;
