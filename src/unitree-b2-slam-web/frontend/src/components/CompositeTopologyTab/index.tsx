import { useCallback, useEffect, useMemo, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Chip,
  FormControl,
  IconButton,
  InputLabel,
  LinearProgress,
  MenuItem,
  Paper,
  Select,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import DeleteOutline from '@mui/icons-material/DeleteOutline';
import DeviceHub from '@mui/icons-material/DeviceHub';
import PlayArrow from '@mui/icons-material/PlayArrow';
import PlayCircle from '@mui/icons-material/PlayCircle';
import Refresh from '@mui/icons-material/Refresh';
import Save from '@mui/icons-material/Save';
import StopCircle from '@mui/icons-material/StopCircle';
import { bridgeAPI, compositeTopologyAPI, mapsAPI, statusAPI, topologyAPI } from '../../services/api';
import type {
  CompositePose,
  CompositeTopology,
  CompositeTopologySummary,
  MapInfo,
  SystemStatus,
  TopologyMap,
  VizCloud,
} from '../../types';
import { useLiveRosView } from '../../hooks/useLiveRosView';
import PointCloud3DView, { type PointCloudLayer } from '../VisualizationTab/PointCloud3DView';


interface CompositeTopologyTabProps {
  active?: boolean;
}

function getErrorMessage(error: unknown): string {
  if (typeof error === 'object' && error !== null && 'response' in error) {
    const response = (error as { response?: { data?: { detail?: string } } }).response;
    if (response?.data?.detail) { return response.data.detail; }
  }
  return error instanceof Error ? error.message : '请求失败';
}

function rotatePoint(point: { x: number; y: number; z: number }, pose: CompositePose) {
  const cr = Math.cos(pose.roll); const sr = Math.sin(pose.roll);
  const cp = Math.cos(pose.pitch); const sp = Math.sin(pose.pitch);
  const cy = Math.cos(pose.yaw); const sy = Math.sin(pose.yaw);
  return {
    x: (cy * cp) * point.x + (cy * sp * sr - sy * cr) * point.y + (cy * sp * cr + sy * sr) * point.z + pose.x,
    y: (sy * cp) * point.x + (sy * sp * sr + cy * cr) * point.y + (sy * sp * cr - cy * sr) * point.z + pose.y,
    z: (-sp) * point.x + (cp * sr) * point.y + (cp * cr) * point.z + pose.z,
  };
}

function transformCloud(cloud: VizCloud, pose: CompositePose): VizCloud {
  const points = cloud.points.map((point) => rotatePoint(point, pose));
  return { ...cloud, points, count: points.length, display_frame: 'composite_map', map_coordinate_ready: true };
}

export default function CompositeTopologyTab({ active = true }: CompositeTopologyTabProps) {
  const [maps, setMaps] = useState<MapInfo[]>([]);
  const [summaries, setSummaries] = useState<CompositeTopologySummary[]>([]);
  const [map1Name, setMap1Name] = useState('');
  const [map2Name, setMap2Name] = useState('');
  const [map1Topology, setMap1Topology] = useState<TopologyMap | null>(null);
  const [map2Topology, setMap2Topology] = useState<TopologyMap | null>(null);
  const [map1Anchor, setMap1Anchor] = useState('');
  const [map2Anchor, setMap2Anchor] = useState('');
  const [compositeName, setCompositeName] = useState('');
  const [selectedCompositeName, setSelectedCompositeName] = useState('');
  const [composite, setComposite] = useState<CompositeTopology | null>(null);
  const [map1Cloud, setMap1Cloud] = useState<VizCloud | null>(null);
  const [map2Cloud, setMap2Cloud] = useState<VizCloud | null>(null);
  const [targetNode, setTargetNode] = useState('');
  const [status, setStatus] = useState<SystemStatus | null>(null);
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState('');
  const [notice, setNotice] = useState('');

  const selectedSummary = summaries.find((item) => item.name === selectedCompositeName) ?? null;
  const bridgeMotionEnabled = status?.bridge_motion_enabled ?? null;
  const compositeNavigation = status?.composite_navigation ?? null;
  const navigationVisualSession = status?.navigation_visual_session;
  const navigationVisualSessionId = navigationVisualSession?.active
    ? navigationVisualSession.active_id ?? null
    : null;
  const currentLiveMapName = compositeNavigation?.name === selectedCompositeName
    ? compositeNavigation.current_map_name ?? null
    : null;
  const currentLiveMap = composite?.maps.find((entry) => entry.map_name === currentLiveMapName) ?? null;
  const liveUpdatesPaused = Boolean(
    compositeNavigation?.active
    && compositeNavigation.status !== 'NAVIGATING_TO_SWITCH'
    && compositeNavigation.status !== 'NAVIGATING_TO_TARGET'
  );
  const liveView = useLiveRosView(
    active
      && compositeNavigation?.active === true
      && navigationVisualSessionId !== null
      && currentLiveMap !== null
      && !liveUpdatesPaused,
    700,
    navigationVisualSessionId,
  );
  const liveDataMatchesSession = navigationVisualSessionId !== null
    && liveView.sourceSessionId === navigationVisualSessionId;

  const loadCatalogs = useCallback(async () => {
    const [mapResponse, compositeResponse] = await Promise.all([
      mapsAPI.list(),
      compositeTopologyAPI.list(),
    ]);
    setMaps(mapResponse.data.filter((map) => map.has_topology));
    setSummaries(compositeResponse.data);
  }, []);

  useEffect(() => {
    if (!active) { return; }
    loadCatalogs().catch((err) => setError(getErrorMessage(err)));
  }, [active, loadCatalogs]);

  useEffect(() => {
    if (!active) { return; }
    let cancelled = false;
    const refresh = async () => {
      try {
        const response = await statusAPI.getStatus();
        if (!cancelled) { setStatus(response.data); }
      } catch {
        // 保留最近一次成功状态，避免临时 API 失败清空跨图实时历史。
      }
    };
    refresh();
    const interval = window.setInterval(refresh, 1000);
    return () => { cancelled = true; window.clearInterval(interval); };
  }, [active]);

  useEffect(() => {
    if (!map1Name) { setMap1Topology(null); setMap1Anchor(''); return; }
    topologyAPI.getMap(map1Name).then((response) => {
      setMap1Topology(response.data);
      setMap1Anchor((current) => response.data.nodes.some((node) => node.name === current) ? current : '');
    }).catch((err) => setError(getErrorMessage(err)));
  }, [map1Name]);

  useEffect(() => {
    if (!map2Name) { setMap2Topology(null); setMap2Anchor(''); return; }
    topologyAPI.getMap(map2Name).then((response) => {
      setMap2Topology(response.data);
      setMap2Anchor((current) => response.data.nodes.some((node) => node.name === current) ? current : '');
    }).catch((err) => setError(getErrorMessage(err)));
  }, [map2Name]);

  const loadComposite = useCallback(async (name: string) => {
    if (!name) { setComposite(null); setMap1Cloud(null); setMap2Cloud(null); return; }
    setLoading(true);
    setError('');
    try {
      const response = await compositeTopologyAPI.get(name);
      const loaded = response.data;
      const [firstPreview, secondPreview] = await Promise.all([
        mapsAPI.preview(loaded.maps[0].map_name, 120000),
        mapsAPI.preview(loaded.maps[1].map_name, 120000),
      ]);
      setComposite(loaded);
      setMap1Cloud(transformCloud(firstPreview.data, loaded.maps[0].transform_to_reference));
      setMap2Cloud(transformCloud(secondPreview.data, loaded.maps[1].transform_to_reference));
      setTargetNode((current) => loaded.nodes.some((node) => node.name === current) ? current : '');
    } catch (err) {
      setComposite(null);
      setMap1Cloud(null);
      setMap2Cloud(null);
      setError(getErrorMessage(err));
    } finally {
      setLoading(false);
    }
  }, []);

  useEffect(() => { loadComposite(selectedCompositeName); }, [loadComposite, selectedCompositeName]);

  const layers = useMemo<PointCloudLayer[]>(() => {
    const result: PointCloudLayer[] = [];
    if (map1Cloud) {
      result.push({ id: 'map1', cloud: map1Cloud, color: 0x44c7f4, opacity: 0.28, pointSize: 0.055 });
    }
    if (map2Cloud) {
      result.push({ id: 'map2', cloud: map2Cloud, color: 0xff8a65, opacity: 0.28, pointSize: 0.055 });
    }
    return result;
  }, [map1Cloud, map2Cloud]);

  const handleCreate = async () => {
    if (!compositeName.trim() || !map1Name || !map2Name || !map1Anchor || !map2Anchor) {
      setError('请完整选择两张地图、两个共同点并填写复合拓扑名称。');
      return;
    }
    setLoading(true); setError(''); setNotice('');
    try {
      const response = await compositeTopologyAPI.create({
        name: compositeName.trim(),
        map1_name: map1Name,
        map1_anchor_node: map1Anchor,
        map2_name: map2Name,
        map2_anchor_node: map2Anchor,
      });
      setNotice(response.data.notice);
      await loadCatalogs();
      setSelectedCompositeName(compositeName.trim());
    } catch (err) {
      setError(getErrorMessage(err));
    } finally {
      setLoading(false);
    }
  };

  const handleDelete = async () => {
    if (!selectedCompositeName || !window.confirm(`删除复合拓扑 ${selectedCompositeName}？`)) { return; }
    setLoading(true); setError(''); setNotice('');
    try {
      const response = await compositeTopologyAPI.delete(selectedCompositeName);
      setNotice(response.data.notice);
      setSelectedCompositeName('');
      await loadCatalogs();
    } catch (err) {
      setError(getErrorMessage(err));
    } finally {
      setLoading(false);
    }
  };

  const handleNavigate = async () => {
    if (!selectedCompositeName || !targetNode) { return; }
    setLoading(true); setError(''); setNotice('');
    try {
      const response = await compositeTopologyAPI.navigate(selectedCompositeName, { target_node: targetNode });
      setNotice(response.data.notice);
    } catch (err) {
      setError(getErrorMessage(err));
    } finally {
      setLoading(false);
    }
  };

  const handleBridgeMotion = async (enabled: boolean) => {
    setLoading(true); setError(''); setNotice('');
    try {
      const response = enabled ? await bridgeAPI.run() : await bridgeAPI.stop();
      setNotice(response.data.notice);
      const statusResponse = await statusAPI.getStatus();
      setStatus(statusResponse.data);
    } catch (err) {
      setError(getErrorMessage(err));
    } finally {
      setLoading(false);
    }
  };

  return (
    <Box>
      <Stack direction={{ xs: 'column', md: 'row' }} spacing={2} alignItems={{ xs: 'stretch', md: 'center' }} sx={{ mb: 2 }}>
        <Box sx={{ flexGrow: 1 }}>
          <Typography variant="h5">复合拓扑</Typography>
          <Typography variant="body2" color="text.secondary">
            通过两张地图中记录完整 xyz/rpy 的共同物理点建立相对位姿，并生成跨地图拓扑。
          </Typography>
        </Box>
        <Tooltip title="刷新地图和复合拓扑">
          <IconButton onClick={() => loadCatalogs().catch((err) => setError(getErrorMessage(err)))} disabled={loading}>
            <Refresh />
          </IconButton>
        </Tooltip>
      </Stack>

      {loading && <LinearProgress sx={{ mb: 2 }} />}
      {error && <Alert severity="error" onClose={() => setError('')} sx={{ mb: 2 }}>{error}</Alert>}
      {notice && <Alert severity="success" onClose={() => setNotice('')} sx={{ mb: 2 }}>{notice}</Alert>}

      <Box sx={{ display: 'grid', gridTemplateColumns: { xs: '1fr', lg: '360px minmax(0, 1fr)' }, gap: 2 }}>
        <Stack spacing={2}>
          <Paper variant="outlined" sx={{ p: 2 }}>
            <Stack spacing={1.5}>
              <Stack direction="row" spacing={1} alignItems="center">
                <DeviceHub color="primary" />
                <Typography variant="h6">生成复合拓扑</Typography>
              </Stack>
              <TextField size="small" label="复合拓扑名称" value={compositeName} onChange={(event) => setCompositeName(event.target.value)} />
              <FormControl size="small"><InputLabel>地图 1</InputLabel><Select label="地图 1" value={map1Name} onChange={(event) => setMap1Name(event.target.value)}>
                {maps.map((map) => <MenuItem key={map.name} value={map.name} disabled={map.name === map2Name}>{map.name}</MenuItem>)}
              </Select></FormControl>
              <FormControl size="small" disabled={!map1Topology}><InputLabel>地图 1 共同点</InputLabel><Select label="地图 1 共同点" value={map1Anchor} onChange={(event) => setMap1Anchor(event.target.value)}>
                {(map1Topology?.nodes ?? []).map((node) => <MenuItem key={node.name} value={node.name}>{node.name}</MenuItem>)}
              </Select></FormControl>
              <FormControl size="small"><InputLabel>地图 2</InputLabel><Select label="地图 2" value={map2Name} onChange={(event) => setMap2Name(event.target.value)}>
                {maps.map((map) => <MenuItem key={map.name} value={map.name} disabled={map.name === map1Name}>{map.name}</MenuItem>)}
              </Select></FormControl>
              <FormControl size="small" disabled={!map2Topology}><InputLabel>地图 2 共同点</InputLabel><Select label="地图 2 共同点" value={map2Anchor} onChange={(event) => setMap2Anchor(event.target.value)}>
                {(map2Topology?.nodes ?? []).map((node) => <MenuItem key={node.name} value={node.name}>{node.name}</MenuItem>)}
              </Select></FormControl>
              <Button variant="contained" startIcon={<Save />} onClick={handleCreate} disabled={loading}>生成并保存</Button>
            </Stack>
          </Paper>

          <Paper variant="outlined" sx={{ p: 2 }}>
            <Stack spacing={1.5}>
              <Typography variant="h6">已保存复合拓扑</Typography>
              <FormControl size="small"><InputLabel>复合拓扑</InputLabel><Select label="复合拓扑" value={selectedCompositeName} onChange={(event) => setSelectedCompositeName(event.target.value)}>
                {summaries.map((item) => <MenuItem key={item.name} value={item.name}>{item.name}{item.stale ? ' · 已过期' : ''}</MenuItem>)}
              </Select></FormControl>
              {selectedSummary && <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap>
                <Chip size="small" label={selectedSummary.map_names.join(' + ')} />
                <Chip size="small" label={`${selectedSummary.node_count} 点`} />
                <Chip size="small" label={selectedSummary.stale ? '源地图已变化' : '源地图有效'} color={selectedSummary.stale ? 'warning' : 'success'} />
              </Stack>}
              <Button color="error" variant="outlined" startIcon={<DeleteOutline />} onClick={handleDelete} disabled={!selectedCompositeName || loading}>删除</Button>
            </Stack>
          </Paper>

          <Paper variant="outlined" sx={{ p: 2 }}>
            <Stack spacing={1.5}>
              <Typography variant="h6">复合导航</Typography>
              <FormControl size="small" disabled={!composite}><InputLabel>目标节点</InputLabel><Select label="目标节点" value={targetNode} onChange={(event) => setTargetNode(event.target.value)}>
                {(composite?.nodes ?? []).map((node) => <MenuItem key={node.name} value={node.name}>{node.name}</MenuItem>)}
              </Select></FormControl>
              <Button variant="contained" startIcon={<PlayArrow />} onClick={handleNavigate} disabled={loading || !targetNode || selectedSummary?.stale === true}>发送复合目标</Button>
              <Stack direction={{ xs: 'column', sm: 'row' }} spacing={1}>
                <Button
                  fullWidth
                  variant="outlined"
                  color="success"
                  startIcon={<PlayCircle />}
                  onClick={() => handleBridgeMotion(true)}
                  disabled={loading || bridgeMotionEnabled !== false}
                >
                  恢复速度
                </Button>
                <Button
                  fullWidth
                  variant="contained"
                  color="error"
                  startIcon={<StopCircle />}
                  onClick={() => handleBridgeMotion(false)}
                  disabled={loading || bridgeMotionEnabled !== true}
                >
                  停止速度
                </Button>
              </Stack>
              <Typography variant="body2" color="text.secondary">
                当前地图：{status?.active_navigation_map_name ?? '--'} · 定位：{status?.localization_locked ? '已锁定' : '未锁定'} · 速度桥：{bridgeMotionEnabled === null ? '--' : bridgeMotionEnabled ? '已开启' : '已停止'}
              </Typography>
              {status?.composite_navigation && <Alert severity={status.composite_navigation.status === 'FAILED' ? 'error' : 'info'}>
                {status.composite_navigation.status}{status.composite_navigation.error ? `：${status.composite_navigation.error}` : ''}
              </Alert>}
            </Stack>
          </Paper>
        </Stack>

        <Paper variant="outlined" sx={{ minHeight: 680, overflow: 'hidden' }}>
          <PointCloud3DView
            odometry={liveDataMatchesSession ? liveView.odometry : null}
            trajectory={liveDataMatchesSession ? liveView.trajectory : null}
            worldCloud={liveDataMatchesSession ? liveView.clouds?.world ?? null : null}
            bodyCloud={liveDataMatchesSession ? liveView.clouds?.body ?? null : null}
            pcdMap={null}
            pcdLayers={layers}
            requiredDisplayFrame="map"
            liveTransform={currentLiveMap?.transform_to_reference}
            liveSegmentKey={currentLiveMapName}
            liveHistoryResetKey={`${selectedCompositeName}-${compositeNavigation?.session_id ?? 'idle'}`}
            liveUpdatesPaused={liveUpdatesPaused}
            preserveLiveDataWhenEmpty
            worldCloudMaxPoints={110000}
            topologyNodes={composite?.nodes ?? []}
            topologyEdges={composite?.edges ?? []}
            selectedTopologyNodeNames={targetNode ? [targetNode] : []}
            onTopologyNodeClick={setTargetNode}
            relocalizationMode={false}
            relocalizationPose={null}
            onRelocalizationPoseChange={() => undefined}
          />
        </Paper>
      </Box>
    </Box>
  );
}
