import { useCallback, useEffect, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardActionArea,
  CardContent,
  Chip,
  CircularProgress,
  FormControl,
  IconButton,
  InputLabel,
  MenuItem,
  Select,
  Stack,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import CheckCircleIcon from '@mui/icons-material/CheckCircle';
import MyLocationIcon from '@mui/icons-material/MyLocation';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import PlayCircleIcon from '@mui/icons-material/PlayCircle';
import RefreshIcon from '@mui/icons-material/Refresh';
import StopIcon from '@mui/icons-material/Stop';
import StopCircleIcon from '@mui/icons-material/StopCircle';
import { bridgeAPI, mapsAPI, navigationAPI, relocalizationAPI, statusAPI, topologyAPI } from '../../services/api';
import { getCachedPreview, setCachedPreview } from '../../services/mapPreviewCache';
import type { Edge, Feedback, MapInfo, Node, Odometry, SystemStatus, VizCloud } from '../../types';
import { SystemState } from '../../types';
import { useLiveRosView } from '../../hooks/useLiveRosView';
import PointCloud3DView, {
  type RelocalizationPose,
} from '../VisualizationTab/PointCloud3DView';

function bodyYaw(odometry: Odometry | null): number {
  if (!odometry) return 0;
  const q = odometry.pose.pose.orientation;
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

interface NavigationFeedbackDetails {
  pid?: number;
  log_path?: string;
  localizer_pid?: number | null;
  localizer_log_path?: string | null;
  map_name?: string;
  map_path?: string;
  topology_path?: string | null;
  valid?: boolean;
}

function formatBytes(value: number) {
  if (value < 1024) { return `${value} B`; }
  const mb = value / 1024 / 1024;
  return `${mb.toFixed(mb >= 10 ? 0 : 1)} MB`;
}

function safetySeverity(state?: string): 'success' | 'info' | 'warning' | 'error' {
  if (state === 'FAULT_LOCKED') { return 'error'; }
  if (state === 'PROTECTIVE_STOP' || state === 'RECOVERING') { return 'warning'; }
  if (state === 'NORMAL') { return 'success'; }
  return 'info';
}

const ROBOT_PROFILES = [
  { value: 'g1', label: 'G1' },
  { value: 'go2', label: 'Go2' },
  { value: 'a2', label: 'A2' },
];

interface NavigationTabProps {
  active?: boolean;
}

export default function NavigationTab({ active = true }: NavigationTabProps) {
  const lastLoadedMapRef = useRef('');
  const [maps, setMaps] = useState<MapInfo[]>([]);
  const [selectedMapName, setSelectedMapName] = useState('');
  const [previewCloud, setPreviewCloud] = useState<VizCloud | null>(null);
  const [robotProfile, setRobotProfile] = useState('g1');
  const [selectedPose, setSelectedPose] = useState<RelocalizationPose | null>(null);
  const [relocalizationMode, setRelocalizationMode] = useState(false);
  const [localizerMode, setLocalizerMode] = useState<'managed' | 'external'>('managed');
  const [navigationStarted, setNavigationStarted] = useState(false);
  const [relocalizationLocked, setRelocalizationLocked] = useState(false);
  const [topologyNodes, setTopologyNodes] = useState<Node[]>([]);
  const [topologyEdges, setTopologyEdges] = useState<Edge[]>([]);
  const [selectedTargetNode, setSelectedTargetNode] = useState('');
  const [backendStatus, setBackendStatus] = useState<SystemStatus | null>(null);
  const [loading, setLoading] = useState(false);
  const [previewLoading, setPreviewLoading] = useState(false);
  const [feedback, setFeedback] = useState<Feedback | null>(null);
  const [error, setError] = useState<string | null>(null);
  const feedbackDetails = feedback?.details as NavigationFeedbackDetails | undefined;
  const selectedMap = maps.find((entry) => entry.name === selectedMapName) ?? null;
  const selectedMapModifiedAt = selectedMap?.modified_at;
  const canSelectTargetNode = navigationStarted && relocalizationLocked;
  const navigationStatus = backendStatus?.navigation_status ?? null;
  const navigationSafety = backendStatus?.navigation_safety ?? null;
  const latestSafetyEvent = backendStatus?.latest_safety_event ?? null;
  const bridgeMotionEnabled = backendStatus?.bridge_motion_enabled ?? null;
  const navigationVisualSession = backendStatus?.navigation_visual_session;
  const navigationVisualSessionId = navigationVisualSession?.active
    ? navigationVisualSession.active_id ?? null
    : null;
  const liveView = useLiveRosView(active && navigationVisualSessionId !== null, 700, navigationVisualSessionId);
  const bodyPoseReady = liveView.odometry?.display_frame === 'map'
    && liveView.odometry.map_coordinate_ready === true;

  const applyBackendStatus = useCallback((status: SystemStatus) => {
    setBackendStatus(status);
    if (status.localizer_mode === 'managed' || status.localizer_mode === 'external') {
      setLocalizerMode(status.localizer_mode);
    }
    const backendNavigationStarted = Boolean(
      status.navigation_running
      || status.state === SystemState.NAVIGATION_NODE_OPEN
      || status.state === SystemState.NAVIGATION
      || status.state === SystemState.LOCALIZATION_COMPLETE
    );
    setNavigationStarted(backendNavigationStarted);
    const locked = Boolean(status.localization_locked);
    setRelocalizationLocked(locked);
    if (!backendNavigationStarted || !locked) {
      setSelectedTargetNode('');
    }
  }, []);

  const refreshBackendStatus = useCallback(async () => {
    const response = await statusAPI.getStatus();
    applyBackendStatus(response.data);
    return response.data;
  }, [applyBackendStatus]);

  const updateRelocalizationPose = (field: keyof RelocalizationPose, rawValue: string) => {
    if (field === 'z' && rawValue.trim() === '') {
      setSelectedPose((current) => current ? { ...current, z: undefined } : current);
      return;
    }
    const value = Number(rawValue);
    if (!Number.isFinite(value)) {
      return;
    }
    setSelectedPose((current) => ({
      x: current?.x ?? 0,
      y: current?.y ?? 0,
      z: current?.z,
      yaw: current?.yaw ?? 0,
      [field]: value,
    }));
  };

  const loadMaps = useCallback(async () => {
    setLoading(true);
    setError(null);
    try {
      const [mapsResponse, statusResponse] = await Promise.all([
        mapsAPI.list(),
        statusAPI.getStatus(),
      ]);
      setMaps(mapsResponse.data);
      applyBackendStatus(statusResponse.data);
      const backendMapName = statusResponse.data.active_navigation_map_name || statusResponse.data.selected_map_name || '';
      setSelectedMapName((current) => {
        if (current && mapsResponse.data.some((entry) => entry.name === current)) { return current; }
        if (backendMapName && mapsResponse.data.some((entry) => entry.name === backendMapName)) {
          return backendMapName;
        }
        return mapsResponse.data[0]?.name || '';
      });
    } catch (err) {
      setError(err instanceof Error ? err.message : '地图列表加载失败');
    } finally {
      setLoading(false);
    }
  }, [applyBackendStatus]);

  const loadPreview = useCallback(async (mapName: string, modifiedAt?: number) => {
    if (!mapName) { return; }
    setPreviewLoading(true);
    setError(null);
    try {
      let preview = getCachedPreview(mapName, modifiedAt);
      const topologyResponse = await topologyAPI.getMap(mapName);
      if (!preview) {
        const previewResponse = await mapsAPI.preview(mapName, 200000);
        preview = previewResponse.data;
        setCachedPreview(mapName, preview, modifiedAt);
      }
      setPreviewCloud(preview);
      setTopologyNodes(topologyResponse.data.nodes);
      setTopologyEdges(topologyResponse.data.edges);
      setSelectedTargetNode('');
      setRelocalizationLocked(false);
    } catch (err) {
      lastLoadedMapRef.current = '';
      setError(err instanceof Error ? err.message : '地图预览加载失败');
      setPreviewCloud(null);
      setTopologyNodes([]);
      setTopologyEdges([]);
      setSelectedTargetNode('');
    } finally {
      setPreviewLoading(false);
    }
  }, []);

  useEffect(() => {
    if (!active) { return; }
    loadMaps();
  }, [active, loadMaps]);

  useEffect(() => {
    if (!active) { return; }
    refreshBackendStatus().catch(() => undefined);
    const interval = window.setInterval(() => {
      refreshBackendStatus().catch(() => undefined);
    }, 1500);
    return () => window.clearInterval(interval);
  }, [active, refreshBackendStatus]);

  // 导航已启动但尚未锁定时，自动轮询 /reloc/check，把后端 state 同步到 LOCALIZATION_COMPLETE。
  // 大图 ICP 对齐耗时较长，这里替代“一直手动点检查锁定”，锁定后自动停止轮询。
  useEffect(() => {
    if (!active || !navigationStarted || relocalizationLocked) {
      return;
    }
    let cancelled = false;
    let timer: number | undefined;
    const poll = async () => {
      if (cancelled) {
        return;
      }
      try {
        const response = await relocalizationAPI.check();
        if (cancelled) {
          return;
        }
        if (response.data.feedback === 1) {
          setFeedback(response.data);
          setRelocalizationLocked(true);
          await refreshBackendStatus();
          return;
        }
      } catch {
        // 单次轮询失败静默忽略，下一轮继续重试。
      }
      if (!cancelled) {
        timer = window.setTimeout(poll, 2000);
      }
    };
    timer = window.setTimeout(poll, 800);
    return () => {
      cancelled = true;
      if (timer !== undefined) {
        window.clearTimeout(timer);
      }
    };
  }, [active, navigationStarted, relocalizationLocked, refreshBackendStatus]);

  useEffect(() => {
    if (!active || !selectedMapName || selectedMapModifiedAt === undefined) { return; }
    const mapVersion = `${selectedMapName}:${selectedMapModifiedAt}`;
    if (lastLoadedMapRef.current !== mapVersion) {
      lastLoadedMapRef.current = mapVersion;
      loadPreview(selectedMapName, selectedMapModifiedAt);
      return;
    }
    topologyAPI.getMap(selectedMapName)
      .then((response) => {
        setTopologyNodes(response.data.nodes);
        setTopologyEdges(response.data.edges);
      })
      .catch(() => undefined);
  }, [active, loadPreview, selectedMapModifiedAt, selectedMapName]);

  const handleSelectMap = (map: MapInfo) => {
    const isSameMap = selectedMapName === map.name;
    if (isSameMap) {
      return;
    }
    setSelectedMapName(map.name);
    setSelectedPose(null);
    setNavigationStarted(false);
    setRelocalizationLocked(false);
    setSelectedTargetNode('');
    liveView.reset();
  };

  const handleStartNavigation = async () => {
    if (!selectedMap) {
      setError('请先选择地图');
      return;
    }
    setLoading(true);
    setError(null);
    try {
      const response = await navigationAPI.start({
        map_name: selectedMap.name,
        robot_profile: robotProfile,
        localizer_mode: localizerMode,
        start_g1_bridge: true,
        use_sim_time: false,
      });
      setFeedback(response.data);
      await refreshBackendStatus();
      setRelocalizationLocked(false);
      setSelectedTargetNode('');
    } catch (err) {
      setError(err instanceof Error ? err.message : '导航启动失败');
    } finally {
      setLoading(false);
    }
  };

  const handleSendRelocalization = async () => {
    if (!selectedMap || !selectedPose) {
      setError('请先选择地图和初始位姿');
      return;
    }
    setLoading(true);
    setError(null);
    try {
      const response = await relocalizationAPI.init({
        pcdmap_index: [],
        map_name: selectedMap.name,
        x: selectedPose.x,
        y: selectedPose.y,
        z: selectedPose.z,
        yaw: selectedPose.yaw,
      });
      setFeedback(response.data);
      await refreshBackendStatus();
      setRelocalizationLocked(false);
      setSelectedTargetNode('');
    } catch (err) {
      setError(err instanceof Error ? err.message : '重定位请求失败');
    } finally {
      setLoading(false);
    }
  };

  const handleCheckRelocalization = async () => {
    setLoading(true);
    setError(null);
    try {
      const response = await relocalizationAPI.check();
      const locked = response.data.feedback === 1;
      setRelocalizationLocked(locked);
      if (locked) {
        setFeedback(response.data);
      } else {
        // 未锁定只是“仍在 ICP 对齐中”，不算失败；避免刷出误导性的“重定位失败”。
        setFeedback({ ...response.data, notice: 'ICP 仍在对齐中，请稍候再检查。' });
      }
      await refreshBackendStatus();
      if (!locked) {
        setSelectedTargetNode('');
      }
    } catch (err) {
      setSelectedTargetNode('');
      setError(err instanceof Error ? err.message : '重定位检查失败');
    } finally {
      setLoading(false);
    }
  };

  const handleStop = async () => {
    setLoading(true);
    setError(null);
    try {
      const response = await navigationAPI.stop();
      setFeedback(response.data);
      await refreshBackendStatus();
      setNavigationStarted(false);
      setRelocalizationLocked(false);
      setSelectedTargetNode('');
    } catch (err) {
      setError(err instanceof Error ? err.message : '停止失败');
    } finally {
      setLoading(false);
    }
  };

  const handleStopBridgeMotion = async () => {
    setLoading(true);
    setError(null);
    try {
      const response = await bridgeAPI.stop();
      setFeedback(response.data);
      await refreshBackendStatus();
    } catch (err) {
      setError(err instanceof Error ? err.message : '停止速度失败');
    } finally {
      setLoading(false);
    }
  };

  const handleRunBridgeMotion = async () => {
    setLoading(true);
    setError(null);
    try {
      const response = await bridgeAPI.run();
      setFeedback(response.data);
      await refreshBackendStatus();
    } catch (err) {
      setError(err instanceof Error ? err.message : '恢复速度失败');
    } finally {
      setLoading(false);
    }
  };

  const handleNavigateSelectedNode = async () => {
    if (!selectedTargetNode) {
      setError('请先选择一个目标拓扑点');
      return;
    }
    if (!canSendGoals) {
      setError('请先启动拓扑导航，并完成重定位锁定，再发送目标');
      return;
    }
    setLoading(true);
    setError(null);
    try {
      const response = await navigationAPI.single({ node_name: selectedTargetNode });
      setFeedback(response.data);
      await refreshBackendStatus();
    } catch (err) {
      setError(err instanceof Error ? err.message : '发送目标失败');
    } finally {
      setLoading(false);
    }
  };

  const canSendGoals = navigationStarted && relocalizationLocked;

  const handleSelectTargetNode = (nodeName: string) => {
    if (!canSelectTargetNode) {
      setError('请先完成重定位初始化并检查锁定，再选择目标拓扑点');
      return;
    }
    setSelectedTargetNode(nodeName);
  };

  return (
    <Box>
      <Stack direction="row" justifyContent="space-between" alignItems="center" sx={{ mb: 2 }}>
        <Typography
          variant="h5"
          sx={{ fontWeight: 600, letterSpacing: 0, borderBottom: '2px solid #2196f3', pb: 1 }}
        >
          拓扑导航与重定位
        </Typography>
        <Stack direction="row" spacing={1}>
          <Tooltip title="刷新地图">
            <IconButton onClick={loadMaps} disabled={loading}>
              {loading ? <CircularProgress size={20} /> : <RefreshIcon />}
            </IconButton>
          </Tooltip>
          <Button variant="contained" startIcon={<PlayArrowIcon />} onClick={handleStartNavigation} disabled={loading || !selectedMap}>
            启动拓扑导航
          </Button>
          <Button
            variant="outlined"
            color="success"
            startIcon={<PlayCircleIcon />}
            onClick={handleRunBridgeMotion}
            disabled={loading || bridgeMotionEnabled !== false}
          >
            恢复速度
          </Button>
          <Button
            variant="contained"
            color="error"
            startIcon={<StopCircleIcon />}
            onClick={handleStopBridgeMotion}
            disabled={loading || bridgeMotionEnabled !== true}
          >
            停止速度
          </Button>
          <Button variant="outlined" color="warning" startIcon={<StopIcon />} onClick={handleStop} disabled={loading}>
            停止
          </Button>
        </Stack>
      </Stack>

      <Stack direction={{ xs: 'column', sm: 'row' }} spacing={2} sx={{ mb: 2 }}>
        <ToggleButtonGroup
          exclusive
          size="small"
          value={localizerMode}
          onChange={(_event, value: 'managed' | 'external' | null) => {
            if (value) { setLocalizerMode(value); }
          }}
          disabled={loading || navigationStarted}
        >
          <ToggleButton value="managed">Web 启动定位</ToggleButton>
          <ToggleButton value="external">连接终端定位</ToggleButton>
        </ToggleButtonGroup>
        <FormControl size="small" sx={{ minWidth: 160 }}>
          <InputLabel>机器人 Profile</InputLabel>
          <Select
            label="机器人 Profile"
            value={robotProfile}
            onChange={(event) => setRobotProfile(event.target.value)}
            disabled={loading || navigationStarted}
          >
            {ROBOT_PROFILES.map((profile) => (
              <MenuItem key={profile.value} value={profile.value}>
                {profile.label}
              </MenuItem>
            ))}
          </Select>
        </FormControl>
      </Stack>

      {error && <Alert severity="error" sx={{ mb: 2 }}>{error}</Alert>}
      {bridgeMotionEnabled !== null && (
        <Alert severity={bridgeMotionEnabled ? 'info' : 'warning'} sx={{ mb: 2 }}>
          速度桥输出：{bridgeMotionEnabled ? '已恢复' : '已停止'}
        </Alert>
      )}
      {feedback && (
        <Alert
          severity={feedback.feedback === 1 ? 'success' : feedbackDetails?.valid === false ? 'info' : 'warning'}
          sx={{ mb: 2 }}
        >
          {feedback.notice}
        </Alert>
      )}
      {navigationStatus && navigationStatus.state !== 'idle' && (
        <Alert severity={navigationStatus.active ? 'info' : 'success'} sx={{ mb: 2 }}>
          <Stack direction="row" spacing={1} useFlexGap flexWrap="wrap" alignItems="center">
            <Chip size="small" label={navigationStatus.state} />
            {navigationStatus.current_node && <Chip size="small" variant="outlined" label={`当前 ${navigationStatus.current_node}`} />}
            {navigationStatus.target_node && <Chip size="small" variant="outlined" label={`目标 ${navigationStatus.target_node}`} />}
            {typeof navigationStatus.distance_remaining === 'number' && (
              <Chip size="small" variant="outlined" label={`剩余 ${navigationStatus.distance_remaining.toFixed(2)}m`} />
            )}
            {typeof navigationStatus.obstacle_wait_count === 'number' && navigationStatus.obstacle_wait_count > 0 && (
              <Chip size="small" color="warning" label={`停障 ${navigationStatus.obstacle_wait_count}`} />
            )}
          </Stack>
        </Alert>
      )}
      {navigationSafety && (
        <Alert severity={safetySeverity(navigationSafety.state)} sx={{ mb: 2 }}>
          <Stack spacing={1}>
            <Stack direction="row" spacing={1} useFlexGap flexWrap="wrap" alignItems="center">
              <Chip size="small" label={`安全状态 ${navigationSafety.state}`} />
              <Chip size="small" variant="outlined" label={`phase ${navigationSafety.phase}`} />
              <Chip size="small" variant="outlined" label={`route ${navigationSafety.route_id}`} />
              <Chip size="small" variant="outlined" label={`segment ${navigationSafety.segment_index}`} />
              {navigationSafety.fault_code && (
                <Chip size="small" color="error" label={navigationSafety.fault_code} />
              )}
            </Stack>
            <Stack direction="row" spacing={0.75} useFlexGap flexWrap="wrap">
              {(['Q', 'C', 'G', 'P', 'O', 'H'] as const).map((key) => (
                <Chip key={key} size="small" variant="outlined" label={`${key} ${navigationSafety.evidence[key]}`} />
              ))}
            </Stack>
            {(navigationSafety.reason || latestSafetyEvent) && (
              <Typography variant="caption" color="text.secondary">
                {navigationSafety.reason || '无 safety reason'}
                {latestSafetyEvent ? ` event=${latestSafetyEvent.event_id}` : ''}
              </Typography>
            )}
          </Stack>
        </Alert>
      )}
      {navigationVisualSession && (
        <Alert severity={navigationVisualSession.active ? 'info' : 'success'} sx={{ mb: 2 }}>
          导航实时可视化：{navigationVisualSession.active
            ? `会话 ${navigationVisualSession.active_id}，仅显示本次任务后的实时轨迹与点云`
            : '当前无任务，实时轨迹与点云已清空'}
        </Alert>
      )}

      <Box
        sx={{
          display: 'grid',
          gridTemplateColumns: { xs: '1fr', lg: '320px minmax(0, 1fr) 320px' },
          gap: 2,
        }}
      >
        <Stack spacing={1.5}>
          {maps.map((map) => (
            <Card
              key={map.name}
              variant={map.name === selectedMapName ? 'elevation' : 'outlined'}
              sx={{ borderColor: map.name === selectedMapName ? 'primary.main' : undefined }}
            >
              <CardActionArea onClick={() => handleSelectMap(map)}>
                <CardContent>
                  <Stack direction="row" justifyContent="space-between" alignItems="center" spacing={1}>
                    <Typography variant="subtitle1" noWrap>{map.name}</Typography>
                    <Chip size="small" label={formatBytes(map.size_bytes)} />
                  </Stack>
                  <Stack direction="row" spacing={0.75} useFlexGap flexWrap="wrap" sx={{ mt: 1 }}>
                    <Chip size="small" color={map.has_pcd ? 'success' : 'default'} label="PCD" />
                    <Chip size="small" color={map.has_topology ? 'success' : 'default'} label="拓扑" />
                  </Stack>
                </CardContent>
              </CardActionArea>
            </Card>
          ))}
          {!loading && maps.length === 0 && (
            <Card>
              <CardContent>
                <Typography color="text.secondary">暂无地图</Typography>
              </CardContent>
            </Card>
          )}
        </Stack>

        <Box sx={{ minHeight: 660, backgroundColor: '#101418', overflow: 'hidden', position: 'relative' }}>
          <PointCloud3DView
            mapPreview
            odometry={navigationVisualSessionId !== null ? liveView.odometry : null}
            trajectory={navigationVisualSessionId !== null ? liveView.trajectory : null}
            worldCloud={navigationVisualSessionId !== null ? liveView.clouds?.world ?? null : null}
            bodyCloud={navigationVisualSessionId !== null ? liveView.clouds?.body ?? null : null}
            pcdMap={previewCloud}
            cloudResetKey={`${selectedMapName}-${navigationVisualSessionId ?? 'idle'}-${liveView.resetKey}`}
            requiredDisplayFrame="map"
            topologyNodes={topologyNodes}
            topologyEdges={topologyEdges}
            selectedTopologyNodeNames={canSelectTargetNode && selectedTargetNode ? [selectedTargetNode] : []}
            onTopologyNodeClick={handleSelectTargetNode}
            relocalizationMode={relocalizationMode}
            relocalizationPose={selectedPose}
            onRelocalizationPoseChange={setSelectedPose}
          />
          {previewLoading && (
            <Box
              sx={{
                position: 'absolute',
                inset: 0,
                display: 'grid',
                placeItems: 'center',
                backgroundColor: 'rgba(16, 20, 24, 0.55)',
              }}
            >
              <CircularProgress />
            </Box>
          )}
          {selectedMap && (
            <Box
              sx={{
                position: 'absolute',
                left: 12,
                bottom: 12,
                px: 1.25,
                py: 0.75,
                borderRadius: 1,
                bgcolor: 'rgba(6, 10, 14, 0.78)',
                fontFamily: 'monospace',
                fontSize: 12,
                maxWidth: 'calc(100% - 24px)',
                overflowWrap: 'anywhere',
              }}
            >
              <Box>{selectedMap.name}</Box>
              <Box>{previewCloud ? `${previewCloud.count.toLocaleString()} 点` : selectedMap.pcd_path}</Box>
              {bodyPoseReady && liveView.odometry ? (
                <Box sx={{ color: '#8ab4f8', mt: 0.5, fontSize: 11 }}>
                  <Box>
                    body x {liveView.odometry.pose.pose.position.x.toFixed(3)} /
                    y {liveView.odometry.pose.pose.position.y.toFixed(3)}
                  </Box>
                  <Box>
                    z {liveView.odometry.pose.pose.position.z.toFixed(3)} /
                    yaw {(bodyYaw(liveView.odometry) * 180 / Math.PI).toFixed(1)}°
                  </Box>
                </Box>
              ) : (
                <Box sx={{ color: '#9aa4ad', mt: 0.5, fontSize: 11 }}>
                  body 位姿等待 map TF
                </Box>
              )}
            </Box>
          )}
        </Box>

        <Stack spacing={1.5}>
          <Card>
            <CardContent>
              <Typography variant="h6" gutterBottom>定位</Typography>
              <Stack spacing={1.25}>
                <Button
                  variant={relocalizationMode ? 'contained' : 'outlined'}
                  color={relocalizationMode ? 'secondary' : 'primary'}
                  startIcon={<MyLocationIcon />}
                  onClick={() => setRelocalizationMode((value) => !value)}
                  disabled={!selectedMap || !previewCloud}
                >
                  {relocalizationMode ? '退出选点' : '选取初始位姿'}
                </Button>
                <Box
                  sx={{
                    display: 'grid',
                    gridTemplateColumns: '1fr 1fr',
                    gap: 1,
                  }}
                >
                  <TextField
                    label="X"
                    size="small"
                    type="number"
                    value={selectedPose?.x ?? ''}
                    onChange={(event) => updateRelocalizationPose('x', event.target.value)}
                    disabled={!selectedMap}
                    inputProps={{ step: 0.01 }}
                  />
                  <TextField
                    label="Y"
                    size="small"
                    type="number"
                    value={selectedPose?.y ?? ''}
                    onChange={(event) => updateRelocalizationPose('y', event.target.value)}
                    disabled={!selectedMap}
                    inputProps={{ step: 0.01 }}
                  />
                  <TextField
                    label="Z（可选）"
                    size="small"
                    type="number"
                    value={selectedPose?.z ?? ''}
                    onChange={(event) => updateRelocalizationPose('z', event.target.value)}
                    disabled={!selectedMap}
                    inputProps={{ step: 0.01 }}
                    helperText="留空沿用实时高度"
                  />
                  <TextField
                    label="Yaw"
                    size="small"
                    type="number"
                    value={selectedPose?.yaw ?? ''}
                    onChange={(event) => updateRelocalizationPose('yaw', event.target.value)}
                    disabled={!selectedMap}
                    inputProps={{ step: 0.01 }}
                  />
                </Box>
                <Button
                  variant="contained"
                  onClick={handleSendRelocalization}
                  disabled={loading || !navigationStarted || !selectedPose}
                >
                  发送重定位
                </Button>
                <Button variant="outlined" onClick={handleCheckRelocalization} disabled={loading || !navigationStarted}>
                  检查锁定
                </Button>
                <Chip
                  icon={relocalizationLocked ? <CheckCircleIcon /> : undefined}
                  color={relocalizationLocked ? 'success' : navigationStarted ? 'warning' : 'default'}
                  label={relocalizationLocked ? '定位已锁定' : navigationStarted ? '等待定位' : '未启动拓扑导航'}
                />
              </Stack>
            </CardContent>
          </Card>

          <Card>
            <CardContent>
              <Typography variant="h6" gutterBottom>目标节点调试</Typography>
              <Stack spacing={1.25}>
                <Stack direction="row" spacing={0.75} useFlexGap flexWrap="wrap">
                  <Chip size="small" label={`${topologyNodes.length} 个拓扑点`} />
                  <Chip size="small" label={`${topologyEdges.length} 条边`} variant="outlined" />
                </Stack>

                {topologyNodes.length === 0 ? (
                  <Alert severity="info">
                    当前地图还没有拓扑点。请先到“拓扑编辑”页面遥控到位后打点并连边。
                  </Alert>
                ) : (
                  <FormControl size="small" fullWidth>
                    <InputLabel>目标拓扑点</InputLabel>
                    <Select
                      label="目标拓扑点"
                      value={selectedTargetNode}
                      onChange={(event) => handleSelectTargetNode(event.target.value)}
                      disabled={!canSelectTargetNode}
                    >
                      {topologyNodes.map((node) => (
                        <MenuItem key={node.name} value={node.name}>
                          {node.name}
                        </MenuItem>
                      ))}
                    </Select>
                  </FormControl>
                )}

                {!navigationStarted && (
                  <Alert severity="warning">请先启动拓扑导航。</Alert>
                )}
                {navigationStarted && !relocalizationLocked && (
                  <Alert severity="warning">请先发送初始位姿，并检查重定位锁定。</Alert>
                )}

                <Button
                  variant="contained"
                  color="success"
                  startIcon={<PlayArrowIcon />}
                  onClick={handleNavigateSelectedNode}
                  disabled={loading || !selectedTargetNode || !canSendGoals}
                >
                  发送到目标节点
                </Button>
                <Typography variant="caption" color="text.secondary">
                  本按钮仅用于调试单点导航；正式任务序列由上层业务层调用后端接口。
                </Typography>
              </Stack>
            </CardContent>
          </Card>

          {feedbackDetails?.log_path && (
            <Alert severity="info">
              {feedbackDetails.map_name || ''} topo={feedbackDetails.log_path}
              {feedbackDetails.localizer_log_path ? ` localizer=${feedbackDetails.localizer_log_path}` : ''}
              {feedbackDetails.topology_path ? ` topology=${feedbackDetails.topology_path}` : ''}
            </Alert>
          )}
        </Stack>
      </Box>
    </Box>
  );
}
