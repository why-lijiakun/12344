import axios from 'axios';
import type {
  Feedback,
  Node,
  Edge,
  SystemStatus,
  NavigationTarget,
  NavigationTargets,
  NavigationConfig,
  NavigationTask,
  CurrentPosition,
  TopologyMap,
  Odometry,
  Trajectory,
  VizCloud,
  VizCloudBundle,
  MappingConfig,
  MapCatalogConfig,
  MapInfo,
  RelocalizationConfig,
  TopologyTeachConfirm,
  TopologyTeachSession,
  TopologyTeachTarget,
  CompositeNavigationTarget,
  CompositeTopology,
  CompositeTopologyCreate,
  CompositeTopologySummary,
} from '../types';

const API_BASE_URL = import.meta.env.VITE_API_BASE_URL || 'http://localhost:8000/api';

const apiClient = axios.create({
  baseURL: API_BASE_URL,
  timeout: 0, // 关闭前端固定超时，避免大 PCD 预览加载超过 10 秒被 axios 主动中断。
  headers: {
    'Content-Type': 'application/json',
  },
});

// ==================== 建图 API ====================

export const mappingAPI = {
  start: (config?: MappingConfig) =>
    apiClient.post<Feedback>('/mapping/start', config || { pcdmap_index: [] }),
  stop: () => apiClient.post<Feedback>('/mapping/stop'),
};

// ==================== 地图管理 API ====================

export const mapsAPI = {
  getConfig: () => apiClient.get<MapCatalogConfig>('/maps/config'),
  list: () => apiClient.get<MapInfo[]>('/maps'),
  get: (mapName: string) => apiClient.get<MapInfo>(`/maps/${encodeURIComponent(mapName)}`),
  preview: (mapName: string, maxPoints = 100000) =>
    apiClient.get<VizCloud>(`/maps/${encodeURIComponent(mapName)}/preview`, {
      params: { max_points: maxPoints },
    }),
  select: (mapName: string) => apiClient.post<Feedback>('/maps/select', { map_name: mapName }),
  delete: (mapName: string) => apiClient.delete<Feedback>(`/maps/${encodeURIComponent(mapName)}`),
};

export const compositeTopologyAPI = {
  list: () => apiClient.get<CompositeTopologySummary[]>('/composite-topologies'),
  get: (name: string) => apiClient.get<CompositeTopology>(`/composite-topologies/${encodeURIComponent(name)}`),
  create: (request: CompositeTopologyCreate) => apiClient.post<Feedback>('/composite-topologies', request),
  delete: (name: string) => apiClient.delete<Feedback>(`/composite-topologies/${encodeURIComponent(name)}`),
  navigate: (name: string, target: CompositeNavigationTarget) =>
    apiClient.post<Feedback>(`/composite-topologies/${encodeURIComponent(name)}/navigate`, target),
};

// ==================== 重定位 API ====================

export const relocalizationAPI = {
  start: (config?: RelocalizationConfig) =>
    apiClient.post<Feedback>('/reloc/start', config || { pcdmap_index: [] }),
  init: (config: RelocalizationConfig) =>
    apiClient.post<Feedback>('/reloc/init', config),
  check: () => apiClient.get<Feedback>('/reloc/check'),
  stop: () => apiClient.post<Feedback>('/reloc/stop'),
};

// ==================== 导航 API ====================

export const navigationAPI = {
  start: (config?: NavigationConfig) => apiClient.post<Feedback>('/nav/start', config || {}),
  getProfiles: () => apiClient.get<string[]>("/profiles"),
  single: (target: NavigationTarget) =>
    apiClient.post<Feedback>('/nav/single', target),
  multiLoop: (targets: NavigationTargets) =>
    apiClient.post<Feedback>('/nav/multi-loop', targets),
  multiOnce: (targets: NavigationTargets) =>
    apiClient.post<Feedback>('/nav/multi-once', targets),
  pause: () => apiClient.post<Feedback>('/nav/pause'),
  resume: () => apiClient.post<Feedback>('/nav/resume'),
  returnToStart: () => apiClient.post<Feedback>('/nav/return'),
  stop: () => apiClient.post<Feedback>('/nav/stop'),
  uploadWaypoints: (file: File) => {
    const formData = new FormData();
    formData.append('file', file);
    return apiClient.post<Feedback>('/nav/waypoints', formData, {
      headers: { 'Content-Type': 'multipart/form-data' },
    });
  },
};

// ==================== 速度桥 API ====================

export const bridgeAPI = {
  stop: () => apiClient.post<Feedback>('/bridge/stop'),
  run: () => apiClient.post<Feedback>('/bridge/run'),
};

// ==================== 拓扑 API ====================

export const topologyAPI = {
  addNode: (node: Node, mapName?: string) =>
    apiClient.post<Feedback>('/topo/node', node, { params: mapName ? { map_name: mapName } : {} }),
  addEdge: (edge: Edge, mapName?: string) =>
    apiClient.post<Feedback>('/topo/edge', edge, { params: mapName ? { map_name: mapName } : {} }),
  deleteItem: (name: string, mapName?: string) =>
    apiClient.delete<Feedback>(`/topo/${name}`, { params: mapName ? { map_name: mapName } : {} }),
  queryItem: (name: string) => apiClient.get(`/topo/query/${name}`),
  getAllNodes: () => apiClient.get<Node[]>('/topo/nodes'),
  getAllEdges: () => apiClient.get<Edge[]>('/topo/edges'),
  // 拓扑地图文件操作
  getMap: (mapName?: string) =>
    apiClient.get<TopologyMap>('/topo/map', { params: mapName ? { map_name: mapName } : {} }),
  loadMap: (map: TopologyMap) => apiClient.post<Feedback>('/topo/map/load', map),
  saveMap: (mapName?: string) =>
    apiClient.post<Feedback>('/topo/map/save', null, { params: mapName ? { map_name: mapName } : {} }),
  clearMap: (mapName?: string) =>
    apiClient.post<Feedback>('/topo/map/clear', null, { params: mapName ? { map_name: mapName } : {} }),
  startTeachMove: (target: TopologyTeachTarget) =>
    apiClient.post<Feedback>('/topo/teach/start', target),
  getTeachStatus: () => apiClient.get<TopologyTeachSession | null>('/topo/teach/status'),
  confirmTeachNode: (confirm?: TopologyTeachConfirm) =>
    apiClient.post<Feedback>('/topo/teach/confirm', confirm || {}),
  cancelTeachMove: () => apiClient.post<Feedback>('/topo/teach/cancel'),
};

// ==================== 状态 API ====================

export const statusAPI = {
  getStatus: () => apiClient.get<SystemStatus>('/status'),
  getFeedback: (limit = 20) =>
    apiClient.get<Feedback[]>('/feedback', { params: { limit } }),
};

// ==================== 实时位置 API ====================

export const positionAPI = {
  getCurrent: () => apiClient.get<CurrentPosition>('/position/current'),
  recordWaypoint: (name: string, connectFrom?: string | null, mapName?: string | null) =>
    apiClient.post<Feedback>('/position/record-waypoint', null, {
      params: {
        name,
        ...(connectFrom ? { connect_from: connectFrom } : {}),
        ...(mapName ? { map_name: mapName } : {}),
      },
    }),
};

// ==================== 导航任务 API ====================

export const taskAPI = {
  create: (task: NavigationTask) => apiClient.post<Feedback>('/task/create', task),
  getAll: (mapName?: string) =>
    apiClient.get<NavigationTask[]>('/task/list', { params: mapName ? { map_name: mapName } : {} }),
  getById: (taskId: string) => apiClient.get<NavigationTask>(`/task/${taskId}`),
  update: (taskId: string, task: NavigationTask) =>
    apiClient.put<Feedback>(`/task/${taskId}`, task),
  delete: (taskId: string) => apiClient.delete<Feedback>(`/task/${taskId}`),
  execute: (taskId: string) => apiClient.post<Feedback>(`/task/${taskId}/execute`),
};

// ==================== 真实 ROS 数据 API ====================

export const rosAPI = {
  getOdom: (navigationVisualSessionId?: number | null) => apiClient.get<Odometry>('/ros/odom', {
    params: navigationVisualSessionId == null ? {} : { navigation_visual_session_id: navigationVisualSessionId },
  }),
  getVizCloud: (navigationVisualSessionId?: number | null) => apiClient.get<VizCloudBundle>('/ros/viz-cloud', {
    params: navigationVisualSessionId == null ? {} : { navigation_visual_session_id: navigationVisualSessionId },
  }),
  getTrajectory: (navigationVisualSessionId?: number | null) => apiClient.get<Trajectory>('/ros/trajectory', {
    params: navigationVisualSessionId == null ? {} : { navigation_visual_session_id: navigationVisualSessionId },
  }),
  loadPCD: (pcdPath: string, maxPoints = 50000) =>
    apiClient.post<VizCloud>('/ros/load-pcd', null, {
      params: { pcd_path: pcdPath, max_points: maxPoints },
    }),
};

export default apiClient;
