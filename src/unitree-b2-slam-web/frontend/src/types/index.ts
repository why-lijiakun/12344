// API 类型定义

export interface Feedback {
  index: string;
  feedback: number; // 0=failure, 1=success, 2=waiting
  state: number;    // 0=idle, 2=mapping, 3=navigation, 4=relocation_open, etc.
  notice: string;
  details?: Record<string, unknown> | null;
}

export interface Node {
  name: string;
  x: number;
  y: number;
  z: number;
  roll?: number;
  pitch?: number;
  yaw: number;
  source_map?: 'map1' | 'map2' | null;
  source_node?: string | null;
  is_common_point?: boolean | null;
  requires_map_switch?: boolean | null;
  switch_point_id?: string | null;
}

export interface Edge {
  name: string;
  start_node: string;
  end_node: string;
  length: number;
  speed: number;
  avoid_method?: number;
  weight?: number | null;
  bidirectional?: boolean;
  obstacle_policy?: string;
  gait?: string;
  [key: string]: unknown;
}

export interface NavigationStatus {
  active: boolean;
  state: string;
  goal_node?: string | null;
  current_node?: string | null;
  target_node?: string | null;
  distance_remaining?: number | null;
  obstacle_wait_count?: number;
  message?: string;
  planned_nodes?: string[];
  updated_at?: string | null;
}

export interface NavigationVisualSession {
  id: number;
  active: boolean;
  active_id?: number | null;
}

export interface SafetyEvidenceStates {
  Q: string;
  C: string;
  G: string;
  P: string;
  O: string;
  H: string;
}

export interface NavigationSafetyStatus {
  event_id: number;
  route_id: number;
  segment_index: number;
  global_state: number;
  state: string;
  internal_phase: number;
  phase: string;
  evidence: SafetyEvidenceStates;
  evidence_values?: Record<string, number>;
  speed_scale: number;
  fault_code: string;
  reason: string;
  updated_at?: string | null;
}

export interface SafetyEvent {
  event_id: number;
  status: NavigationSafetyStatus;
  trigger_category: number;
  trigger_level: number;
  observed_translation: number;
  observed_yaw: number;
  threshold_translation: number;
  threshold_yaw: number;
  innovation_along: number;
  innovation_cross: number;
  innovation_yaw: number;
  odom_net_translation: number;
  odom_cumulative_path: number;
  odom_net_yaw: number;
  odom_cumulative_yaw: number;
  quality_sequence: number;
  recovery_level: number;
  recovery_result: string;
  updated_at?: string | null;
}

export interface VisualizationStreamHealth {
  received: boolean;
  stamp?: number | null;
  point_count?: number;
  source_frame?: string | null;
  display_frame?: string | null;
  transform_error?: string | null;
  map_coordinate_ready?: boolean;
}

export interface VisualizationHealth {
  world?: VisualizationStreamHealth;
  body?: VisualizationStreamHealth;
  trajectory?: VisualizationStreamHealth;
  odom?: VisualizationStreamHealth;
}

export interface SystemStatus {
  state: number;
  state_name: string;
  node_count: number;
  edge_count: number;
  index: string;
  feedback: number;
  notice: string;
  mapping_running: boolean;
  relocalization_running: boolean;
  navigation_running?: boolean;
  navigation_backend?: string;
  bridge_motion_enabled?: boolean | null;
  localization_locked?: boolean;
  navigation_status?: NavigationStatus;
  navigation_safety?: NavigationSafetyStatus | null;
  latest_safety_event?: SafetyEvent | null;
  navigation_visual_session?: NavigationVisualSession;
  visualization_health?: VisualizationHealth;
  active_navigation_map_name?: string | null;
  active_navigation_topology_path?: string | null;
  topology_path?: string | null;
  last_map_name?: string | null;
  last_map_dir?: string | null;
  last_map_path?: string | null;
  selected_map_name?: string | null;
  selected_map_path?: string | null;
  localizer_mode?: 'managed' | 'external' | null;
  composite_navigation?: {
    active: boolean;
    name: string;
    session_id?: string;
    status: string;
    current_map_name?: string;
    target_node?: string;
    planned_nodes?: string[];
    error?: string | null;
    updated_at?: string;
  } | null;
}

export interface PoseInput {
  x: number;
  y: number;
  yaw: number;
}

export interface NavigationTarget {
  node_name: string;
}

export interface NavigationTargets {
  node_names: string[];
  mode: 'loop' | 'once';
}

export interface NavigationConfig {
  map_name?: string;
  save_root?: string;
  save_dir?: string;
  map_path?: string;
  localizer_mode?: 'managed' | 'external';
  robot_profile?: string;
  start_g1_bridge?: boolean;
  start_scan_clear?: boolean;
  nav2_autostart?: boolean;
  use_rviz?: boolean;
  use_sim_time?: boolean;
  nav2_params_file?: string;
  topo_nav_params_file?: string;
  topology_file?: string;
}

export interface NavigationTask {
  id: string;
  name: string;
  node_names: string[];
  mode: 'loop' | 'once';
  created_at: string;
  updated_at?: string;
  map_name?: string | null;
}

export interface CurrentPosition {
  x: number;
  y: number;
  z: number;
  roll: number;
  pitch: number;
  yaw: number;
  timestamp: string;
}

export interface PathPoint {
  x: number;
  y: number;
  z: number;
  yaw: number;
}

export interface TopologyTeachTarget {
  node_name: string;
  x: number;
  y: number;
  z?: number;
  yaw?: number;
  connect_from?: string | null;
  path_step?: number;
  obstacle_policy?: 'stop';
}

export interface TopologyTeachConfirm {
  node_name?: string | null;
  connect_from?: string | null;
  create_edge?: boolean;
  edge_speed?: number;
  edge_avoid_method?: number;
  target_tolerance?: number;
}

export interface TopologyTeachSession {
  id: string;
  map_name?: string | null;
  status: string;
  target_node_name: string;
  connect_from?: string | null;
  start_pose: CurrentPosition;
  target_pose: Node;
  path_points: PathPoint[];
  obstacle_policy: 'stop';
  updated_at: string;
}

export interface TopologyMap {
  map_name?: string | null;
  nodes: Node[];
  edges: Edge[];
  tasks?: NavigationTask[];
  metadata?: Record<string, unknown>;
}

export interface CompositePose {
  x: number;
  y: number;
  z: number;
  roll: number;
  pitch: number;
  yaw: number;
}

export interface CompositeMapEntry {
  id: 'map1' | 'map2';
  map_name: string;
  map_dir: string;
  pcd_path: string;
  topology_path: string;
  transform_to_reference: CompositePose;
  source_signature: string;
}

export interface CompositeSwitchPoint {
  id: string;
  type: 'map_switch';
  map1_node: string;
  map2_node: string;
  map1_source_node: string;
  map2_source_node: string;
  bidirectional: boolean;
}

export interface CompositeEdge extends Edge {
  edge_type: 'topology' | 'map_switch';
  source_map?: 'map1' | 'map2' | null;
  switch_point_id?: string | null;
}

export interface CompositeTopology {
  schema_version: number;
  name: string;
  reference_map: 'map1';
  maps: CompositeMapEntry[];
  switch_points: CompositeSwitchPoint[];
  nodes: Node[];
  edges: CompositeEdge[];
  metadata?: Record<string, unknown> | null;
}

export interface CompositeTopologySummary {
  name: string;
  path: string;
  map_names: string[];
  node_count: number;
  edge_count: number;
  stale: boolean;
  modified_at: number;
}

export interface CompositeTopologyCreate {
  name: string;
  map1_name: string;
  map1_anchor_node: string;
  map2_name: string;
  map2_anchor_node: string;
}

export interface CompositeNavigationTarget {
  target_node: string;
  start_node?: string;
}

export interface MapInfo {
  name: string;
  dir: string;
  pcd_path: string;
  yaml_path?: string | null;
  pgm_path?: string | null;
  topology_path?: string | null;
  has_pcd: boolean;
  has_yaml: boolean;
  has_pgm: boolean;
  has_topology: boolean;
  has_patches: boolean;
  patch_count: number;
  size_bytes: number;
  modified_at: number;
}

export interface MapCatalogConfig {
  project_root: string;
  map_root: string;
  global_map_name: string;
  global_yaml_name: string;
  global_pgm_name: string;
  map_basename: string;
  navigation_launch_file: string;
}

// ==================== Configuration Types ====================

export interface MappingConfig {
  pcdmap_index: number[];
  map_name?: string;
  save_root?: string;
  save_dir?: string;
  save_patches?: boolean;
  use_lio?: boolean;
  frontend_visualization?: boolean;
  rviz?: boolean;
  lio_config_file?: string;
  pgo_config_file?: string;
  robot_profile?: string;
}

export interface RelocalizationConfig {
  pcdmap_index: number[];
  map_name?: string;
  save_root?: string;
  save_dir?: string;
  map_path?: string;
  x?: number;
  y?: number;
  z?: number;
  yaw?: number;
  use_localizer_rviz?: boolean;
  use_sim_time?: boolean;
  robot_profile?: string;
}

export interface VisualizationConfig {
  odom_topic: string;
  path_topic: string;
  world_cloud_topic: string;
  body_cloud_topic: string;
  max_cloud_points: number;
}

export const SystemState = {
  IDLE: 0,
  ERROR: -1,
  MAPPING: 2,
  NAVIGATION: 3,
  RELOCATION_OPEN: 4,
  LOCALIZATION_COMPLETE: 5,
  NAVIGATION_NODE_OPEN: 6,
} as const;

export type SystemState = (typeof SystemState)[keyof typeof SystemState];

export const SystemStateNames: Record<number, string> = {
  0: '空闲',
  '-1': '错误',
  2: '建图中',
  3: '导航中',
  4: '重定位开启',
  5: '定位完成',
  6: '导航节点开启',
};

// ==================== ROS Message Types ====================

export interface ROSHeader {
  seq: number;
  stamp: number;
  frame_id: string;
}

export interface Position {
  x: number;
  y: number;
  z: number;
}

export interface Orientation {
  x: number;
  y: number;
  z: number;
  w: number;
}

export interface Pose {
  position: Position;
  orientation: Orientation;
}

export interface PoseWithCovariance {
  pose: Pose;
  covariance: number[];
}

export interface Twist {
  linear: Position;
  angular: Position;
}

export interface TwistWithCovariance {
  twist: Twist;
  covariance: number[];
}

// Odometry (nav_msgs/Odometry)
export interface Odometry {
  header: ROSHeader;
  child_frame_id: string;
  pose: PoseWithCovariance;
  twist: TwistWithCovariance;
  display_frame?: string;
  transform_applied?: boolean;
  transform_error?: string | null;
  map_coordinate_ready?: boolean;
}

// Trajectory Point
export interface TrajectoryPoint {
  x: number;
  y: number;
  z?: number;
}

export interface Trajectory {
  points: TrajectoryPoint[];
  count: number;
  display_frame?: string;
  transform_applied?: boolean;
  transform_error?: string | null;
  map_coordinate_ready?: boolean;
}

export interface VizCloudPoint {
  x: number;
  y: number;
  z: number;
}

export interface VizCloud {
  header: ROSHeader;
  topic: string;
  points: VizCloudPoint[];
  count: number;
  max_points: number;
  raw_count?: number;
  downsample_method?: string;
  source_frame?: string;
  display_frame?: string;
  transform_applied?: boolean;
  transform_error?: string | null;
  map_coordinate_ready?: boolean;
}

export interface VizCloudBundle {
  world: VizCloud;
  body: VizCloud;
  header: ROSHeader;
  topic: string;
  points: VizCloudPoint[];
  count: number;
  max_points: number;
}
