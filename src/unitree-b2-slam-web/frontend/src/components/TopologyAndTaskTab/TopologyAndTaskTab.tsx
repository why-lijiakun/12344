import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardContent,
  Chip,
  FormControl,
  InputLabel,
  LinearProgress,
  MenuItem,
  Select,
  Stack,
  Typography,
} from '@mui/material';
import Grid from '@mui/material/GridLegacy';
import {
  CenterFocusStrong,
  DeleteForever,
  Map as MapIcon,
  Refresh,
} from '@mui/icons-material';
import type { CurrentPosition, Edge, MapInfo, Node, VizCloud } from '../../types';
import { mapsAPI, positionAPI, statusAPI, topologyAPI } from '../../services/api';
import { clearCachedPreview, getCachedPreview, setCachedPreview } from '../../services/mapPreviewCache';
import { useLiveRosView } from '../../hooks/useLiveRosView';
import PointCloud3DView, {
  type PointCloud3DViewHandle,
} from '../VisualizationTab/PointCloud3DView';
import TopologyMapPanel from './TopologyMapPanel';
import PositionPanel from './PositionPanel';
import EdgePanel from './EdgePanel';

const MIN_WAYPOINT_DISTANCE = 1.0;

const getErrorMessage = (err: unknown): string => (
  err instanceof Error ? err.message : String(err)
);

const distanceBetween = (a: Node, b: Node): number => (
  Math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)
);

interface NearestNodeDistance {
  name: string;
  distance: number;
}

const nearestNodeDistance = (nodes: Node[], position: CurrentPosition | null): NearestNodeDistance | null => {
  if (!position || nodes.length === 0) {
    return null;
  }
  return nodes.reduce<NearestNodeDistance | null>((nearest, node) => {
    const distance = Math.sqrt((node.x - position.x) ** 2 + (node.y - position.y) ** 2 + (node.z - position.z) ** 2);
    if (!nearest || distance < nearest.distance) {
      return { name: node.name, distance };
    }
    return nearest;
  }, null);
};

interface TopologyAndTaskTabProps {
  active?: boolean;
}

const TopologyAndTaskTab: React.FC<TopologyAndTaskTabProps> = ({ active = true }) => {
  const viewerRef = useRef<PointCloud3DViewHandle | null>(null);
  const lastLoadedMapRef = useRef('');
  const [maps, setMaps] = useState<MapInfo[]>([]);
  const [selectedMapName, setSelectedMapName] = useState('');
  const [pcdMap, setPcdMap] = useState<VizCloud | null>(null);
  const [nodes, setNodes] = useState<Node[]>([]);
  const [edges, setEdges] = useState<Edge[]>([]);
  const [currentPosition, setCurrentPosition] = useState<CurrentPosition | null>(null);
  const [selectedNodes, setSelectedNodes] = useState<string[]>([]);
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState('');
  const [success, setSuccess] = useState('');
  const liveView = useLiveRosView(active, 800);

  const selectedMap = useMemo(
    () => maps.find((map) => map.name === selectedMapName) ?? null,
    [maps, selectedMapName],
  );
  const selectedMapModifiedAt = selectedMap?.modified_at;
  const connectFrom = selectedNodes[selectedNodes.length - 1] ?? '';
  const nearestDistance = useMemo(
    () => nearestNodeDistance(nodes, currentPosition),
    [currentPosition, nodes],
  );
  const recordDisabledReason = useMemo(() => {
    if (!selectedMapName) {
      return '请先选择地图';
    }
    if (!currentPosition) {
      return '当前没有 map->body 位姿';
    }
    if (nearestDistance && nearestDistance.distance < MIN_WAYPOINT_DISTANCE) {
      return `距离最近点 ${nearestDistance.name} 只有 ${nearestDistance.distance.toFixed(2)}m，打点间距至少 ${MIN_WAYPOINT_DISTANCE.toFixed(1)}m`;
    }
    return '';
  }, [currentPosition, nearestDistance, selectedMapName]);

  const nextNodeName = useCallback(() => {
    const existing = new Set(nodes.map((node) => node.name));
    let index = nodes.length + 1;
    while (existing.has(`p${index}`)) {
      index += 1;
    }
    return `p${index}`;
  }, [nodes]);

  const applyTopology = useCallback((topologyNodes: Node[], topologyEdges: Edge[]) => {
    setNodes(topologyNodes);
    setEdges(topologyEdges);
    setSelectedNodes((previous) => previous.filter((name) => topologyNodes.some((node) => node.name === name)));
  }, []);

  const handleToggleNodeSelection = useCallback((nodeName: string) => {
    setSelectedNodes((previous) => {
      if (previous.includes(nodeName)) {
        return previous.filter((name) => name !== nodeName);
      }
      return [...previous, nodeName];
    });
  }, []);

  const loadMaps = useCallback(async () => {
    try {
      const [mapsResponse, statusResponse] = await Promise.all([
        mapsAPI.list(),
        statusAPI.getStatus().catch(() => null),
      ]);
      const nextMaps = mapsResponse.data;
      setMaps(nextMaps);
      const backendMapName = statusResponse?.data.active_navigation_map_name
        || statusResponse?.data.selected_map_name
        || '';
      setSelectedMapName((current) => {
        if (current && nextMaps.some((map) => map.name === current)) { return current; }
        if (backendMapName && nextMaps.some((map) => map.name === backendMapName)) {
          return backendMapName;
        }
        return nextMaps[0]?.name ?? '';
      });
    } catch (err) {
      setError(`加载地图列表失败：${getErrorMessage(err)}`);
    }
  }, []);

  const loadMapContext = useCallback(async (mapName: string, modifiedAt?: number) => {
    if (!mapName) { return; }
    setLoading(true);
    setError('');
    setSuccess('');
    try {
      let preview = getCachedPreview(mapName, modifiedAt);
      const topologyResponse = await topologyAPI.getMap(mapName);
      if (!preview) {
        const previewResponse = await mapsAPI.preview(mapName, 200000);
        preview = previewResponse.data;
        setCachedPreview(mapName, preview, modifiedAt);
      }
      setPcdMap(preview);
      applyTopology(topologyResponse.data.nodes, topologyResponse.data.edges);
    } catch (err) {
      lastLoadedMapRef.current = '';
      setPcdMap(null);
      applyTopology([], []);
      setError(`加载地图拓扑失败：${getErrorMessage(err)}`);
    } finally {
      setLoading(false);
    }
  }, [applyTopology]);

  const reloadTopology = useCallback(async () => {
    if (!selectedMapName) { return; }
    try {
      const response = await topologyAPI.getMap(selectedMapName);
      applyTopology(response.data.nodes, response.data.edges);
    } catch (err) {
      setError(`刷新拓扑失败：${getErrorMessage(err)}`);
    }
  }, [applyTopology, selectedMapName]);

  const loadPosition = useCallback(async () => {
    try {
      const response = await positionAPI.getCurrent();
      setCurrentPosition(response.data);
    } catch {
      setCurrentPosition(null);
    }
  }, []);

  useEffect(() => {
    if (!active) { return; }
    loadMaps();
  }, [active, loadMaps]);

  useEffect(() => {
    if (!active || !selectedMapName || selectedMapModifiedAt === undefined) { return; }
    const mapVersion = `${selectedMapName}:${selectedMapModifiedAt}`;
    if (lastLoadedMapRef.current === mapVersion) { return; }
    lastLoadedMapRef.current = mapVersion;
    loadMapContext(selectedMapName, selectedMapModifiedAt);
  }, [active, loadMapContext, selectedMapModifiedAt, selectedMapName]);

  useEffect(() => {
    if (!active) { return; }
    loadPosition();
    const interval = window.setInterval(loadPosition, 2000);
    return () => window.clearInterval(interval);
  }, [active, loadPosition]);

  const handleClearMap = async () => {
    if (!selectedMapName) { return; }
    if (!window.confirm(`确认清空地图「${selectedMapName}」的全部拓扑点和边？`)) {
      return;
    }
    setLoading(true);
    setError('');
    setSuccess('');
    try {
      const response = await topologyAPI.clearMap(selectedMapName);
      applyTopology([], []);
      setSuccess(response.data.notice);
      await loadMaps();
    } catch (err) {
      setError(`清空拓扑失败：${getErrorMessage(err)}`);
    } finally {
      setLoading(false);
    }
  };

  const handleDeleteNode = async (name: string) => {
    setLoading(true);
    setError('');
    setSuccess('');
    try {
      const response = await topologyAPI.deleteItem(name, selectedMapName);
      await reloadTopology();
      setSuccess(response.data.notice);
      await loadMaps();
    } catch (err) {
      setError(`删除拓扑点失败：${getErrorMessage(err)}`);
    } finally {
      setLoading(false);
    }
  };

  const handleDeleteEdge = async (name: string) => {
    setLoading(true);
    setError('');
    setSuccess('');
    try {
      const response = await topologyAPI.deleteItem(name, selectedMapName);
      await reloadTopology();
      setSuccess(response.data.notice);
      await loadMaps();
    } catch (err) {
      setError(`删除拓扑边失败：${getErrorMessage(err)}`);
    } finally {
      setLoading(false);
    }
  };

  const handleRecordWaypoint = async (name: string) => {
    if (recordDisabledReason) {
      setError(recordDisabledReason);
      return;
    }
    const waypointName = name.trim() || nextNodeName();
    setLoading(true);
    setError('');
    setSuccess('');
    try {
      const response = await positionAPI.recordWaypoint(waypointName, connectFrom || null, selectedMapName);
      await reloadTopology();
      setSuccess(response.data.notice);
      await loadMaps();
    } catch (err) {
      setError(`记录当前位置失败：${getErrorMessage(err)}`);
    } finally {
      setLoading(false);
    }
  };

  const handleCreateEdge = async (edge: Edge) => {
    setLoading(true);
    setError('');
    setSuccess('');
    try {
      const response = await topologyAPI.addEdge(edge, selectedMapName);
      await reloadTopology();
      setSuccess(response.data.notice);
      await loadMaps();
    } catch (err) {
      setError(`添加拓扑边失败：${getErrorMessage(err)}`);
    } finally {
      setLoading(false);
    }
  };

  const handleConnectSelectedNodes = async () => {
    if (selectedNodes.length < 2) { return; }
    setLoading(true);
    setError('');
    setSuccess('');
    try {
      const nodeByName = new Map(nodes.map((node) => [node.name, node]));
      for (let index = 0; index < selectedNodes.length - 1; index += 1) {
        const start = nodeByName.get(selectedNodes[index]);
        const end = nodeByName.get(selectedNodes[index + 1]);
        if (!start || !end) { continue; }
        const edgeName = `${start.name}_to_${end.name}`;
        if (edges.some((edge) => edge.name === edgeName)) { continue; }
        const length = distanceBetween(start, end);
        await topologyAPI.addEdge({
          name: edgeName,
          start_node: start.name,
          end_node: end.name,
          length,
          weight: length,
          speed: 0.5,
          avoid_method: 0,
          obstacle_policy: 'stop_wait',
          bidirectional: true,
        }, selectedMapName);
      }
      await reloadTopology();
      setSuccess('已按选中顺序生成拓扑边。');
      await loadMaps();
    } catch (err) {
      setError(`生成拓扑边失败：${getErrorMessage(err)}`);
    } finally {
      setLoading(false);
    }
  };

  return (
    <Box>
      <Stack direction={{ xs: 'column', md: 'row' }} spacing={2} alignItems={{ xs: 'stretch', md: 'center' }} sx={{ mb: 2 }}>
        <Box sx={{ flexGrow: 1 }}>
          <Typography variant="h5">拓扑编辑</Typography>
          <Typography variant="body2" color="text.secondary">
            遥控器移动到位后直接记录当前 map-&gt;body 位姿；本页只维护拓扑点和边，任务由上层业务层下发。
          </Typography>
        </Box>

        <FormControl size="small" sx={{ minWidth: 260 }}>
          <InputLabel>地图</InputLabel>
          <Select
            label="地图"
            value={selectedMapName}
            onChange={(event) => setSelectedMapName(event.target.value)}
            disabled={loading || maps.length === 0}
          >
            {maps.map((map) => (
              <MenuItem key={map.name} value={map.name}>
                {map.name} {map.has_topology ? '· 已有拓扑' : '· 未建拓扑'}
              </MenuItem>
            ))}
          </Select>
        </FormControl>

        <Button
          variant="outlined"
          startIcon={<Refresh />}
          onClick={() => {
            if (!selectedMap) { return; }
            clearCachedPreview(selectedMap.name);
            lastLoadedMapRef.current = `${selectedMap.name}:${selectedMap.modified_at}`;
            loadMapContext(selectedMap.name, selectedMap.modified_at);
          }}
          disabled={loading || !selectedMapName}
        >
          刷新
        </Button>
      </Stack>

      {loading && <LinearProgress sx={{ mb: 2 }} />}

      {error && (
        <Alert severity="error" onClose={() => setError('')} sx={{ mb: 2 }}>
          {error}
        </Alert>
      )}

      {success && (
        <Alert severity="success" onClose={() => setSuccess('')} sx={{ mb: 2 }}>
          {success}
        </Alert>
      )}

      {maps.length === 0 && (
        <Alert severity="warning" sx={{ mb: 2 }}>
          当前没有可用地图。请先在“建图/地图”页面生成或放入包含 pgo_global_map.pcd 的地图文件夹。
        </Alert>
      )}

      <Grid container spacing={2}>
        <Grid item xs={12} lg={3}>
          <Stack spacing={2}>
            <TopologyMapPanel
              map={selectedMap}
              nodes={nodes}
              edges={edges}
              selectedNodes={selectedNodes}
              onSelectedNodesChange={setSelectedNodes}
              onConnectSelectedNodes={handleConnectSelectedNodes}
              onClearMap={handleClearMap}
              onDeleteNode={handleDeleteNode}
              loading={loading}
            />

            <PositionPanel
              currentPosition={currentPosition}
              selectedMapName={selectedMapName}
              selectedConnectFrom={connectFrom}
              onRecordWaypoint={handleRecordWaypoint}
              loading={loading}
              recordDisabledReason={recordDisabledReason}
              defaultWaypointName={nextNodeName()}
            />
          </Stack>
        </Grid>

        <Grid item xs={12} lg={6}>
          <Card>
            <CardContent>
              <Stack direction={{ xs: 'column', md: 'row' }} spacing={1} alignItems={{ xs: 'stretch', md: 'center' }} sx={{ mb: 1.5 }}>
                <Stack direction="row" spacing={1} alignItems="center" sx={{ flexGrow: 1 }}>
                  <MapIcon color="primary" />
                  <Typography variant="h6">地图预览与拓扑</Typography>
                  {selectedMap && (
                    <Chip
                      size="small"
                      label={`${nodes.length} 点 / ${edges.length} 边`}
                      variant="outlined"
                    />
                  )}
                </Stack>

                <Button
                  size="small"
                  variant="outlined"
                  startIcon={<CenterFocusStrong />}
                  onClick={() => viewerRef.current?.resetView()}
                  disabled={!pcdMap}
                >
                  适配视角
                </Button>
              </Stack>

              <Box sx={{ height: { xs: 480, lg: 640 }, borderRadius: 1, overflow: 'hidden' }}>
                <PointCloud3DView
                  ref={viewerRef}
                  odometry={liveView.odometry}
                  trajectory={liveView.trajectory}
                  worldCloud={liveView.clouds?.world ?? null}
                  bodyCloud={liveView.clouds?.body ?? null}
                  pcdMap={pcdMap}
                  cloudResetKey={`${selectedMapName}-${liveView.resetKey}`}
                  topologyNodes={nodes}
                  topologyEdges={edges}
                  selectedTopologyNodeNames={selectedNodes}
                  onTopologyNodeClick={handleToggleNodeSelection}
                  relocalizationMode={false}
                  relocalizationPose={null}
                  onRelocalizationPoseChange={() => undefined}
                />
              </Box>
            </CardContent>
          </Card>
        </Grid>

        <Grid item xs={12} lg={3}>
          <Stack spacing={2}>
            <EdgePanel
              nodes={nodes}
              edges={edges}
              selectedNodes={selectedNodes}
              onCreateEdge={handleCreateEdge}
              onDeleteEdge={handleDeleteEdge}
              loading={loading}
            />

            <Button
              fullWidth
              color="error"
              variant="outlined"
              startIcon={<DeleteForever />}
              onClick={handleClearMap}
              disabled={loading || !selectedMapName || (nodes.length === 0 && edges.length === 0)}
            >
              清空当前地图拓扑
            </Button>
          </Stack>
        </Grid>
      </Grid>
    </Box>
  );
};

export default TopologyAndTaskTab;
