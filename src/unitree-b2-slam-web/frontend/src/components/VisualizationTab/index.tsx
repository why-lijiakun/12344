import { useCallback, useEffect, useMemo, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Chip,
  Divider,
  IconButton,
  List,
  ListItem,
  ListItemText,
  Paper,
  Stack,
  Tooltip,
  Typography,
} from '@mui/material';
import Grid from '@mui/material/GridLegacy';
import {
  CheckCircle,
  CloudQueue,
  ErrorOutline,
  Memory,
  MyLocation,
  Pause,
  PlayArrow,
  Refresh,
  Route,
  Sensors,
  Timeline,
  WarningAmber,
} from '@mui/icons-material';
import { positionAPI, relocalizationAPI, rosAPI, statusAPI } from '../../services/api';
import type {
  CurrentPosition,
  Feedback,
  Odometry,
  SystemStatus,
  Trajectory,
  VizCloudBundle,
} from '../../types';
import { SystemState, SystemStateNames } from '../../types';

type DiagnosticLevel = 'success' | 'warning' | 'error' | 'default';

const formatNumber = (value: number | undefined | null, digits = 3): string => (
  typeof value === 'number' && Number.isFinite(value) ? value.toFixed(digits) : '--'
);

const formatTime = (value: string | number | undefined | null): string => {
  if (!value) { return '--'; }
  if (typeof value === 'number') {
    return value > 0 ? value.toString() : '--';
  }
  const parsed = new Date(value);
  return Number.isNaN(parsed.getTime()) ? value : parsed.toLocaleTimeString();
};

const getYaw = (odometry: Odometry | null): number | null => {
  if (!odometry) { return null; }
  const q = odometry.pose.pose.orientation;
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
};

const statusLevel = (ok: boolean, warning = false): DiagnosticLevel => {
  if (ok) { return 'success'; }
  return warning ? 'warning' : 'error';
};

interface DiagnosticsTabProps {
  active?: boolean;
}

export default function DiagnosticsTab({ active = true }: DiagnosticsTabProps) {
  const [autoRefresh, setAutoRefresh] = useState(true);
  const [status, setStatus] = useState<SystemStatus | null>(null);
  const [feedback, setFeedback] = useState<Feedback[]>([]);
  const [currentPosition, setCurrentPosition] = useState<CurrentPosition | null>(null);
  const [positionError, setPositionError] = useState<string>('');
  const [relocalizationFeedback, setRelocalizationFeedback] = useState<Feedback | null>(null);
  const [relocalizationError, setRelocalizationError] = useState<string>('');
  const [odometry, setOdometry] = useState<Odometry | null>(null);
  const [trajectory, setTrajectory] = useState<Trajectory | null>(null);
  const [vizClouds, setVizClouds] = useState<VizCloudBundle | null>(null);
  const [rosError, setRosError] = useState<string>('');
  const [lastUpdated, setLastUpdated] = useState<Date | null>(null);

  const localizerPoseAvailable = Boolean(currentPosition);
  const relocalizationLocked = (
    relocalizationFeedback?.feedback === 1
    || status?.state === SystemState.LOCALIZATION_COMPLETE
  );
  const yaw = useMemo(() => getYaw(odometry), [odometry]);

  const loadDiagnostics = useCallback(async () => {
    const [statusResult, feedbackResult, positionResult, odomResult, trajectoryResult, cloudResult] = await Promise.allSettled([
      statusAPI.getStatus(),
      statusAPI.getFeedback(8),
      positionAPI.getCurrent(),
      rosAPI.getOdom(),
      rosAPI.getTrajectory(),
      rosAPI.getVizCloud(),
    ]);

    if (statusResult.status === 'fulfilled') {
      setStatus(statusResult.value.data);
    }
    if (feedbackResult.status === 'fulfilled') {
      setFeedback(feedbackResult.value.data);
    }

    if (positionResult.status === 'fulfilled') {
      setCurrentPosition(positionResult.value.data);
      setPositionError('');
    } else {
      setCurrentPosition(null);
      setPositionError('未获取到 map -> body 位姿。确认 localizer 已启动且重定位成功。');
    }

    const rosErrors: string[] = [];
    if (odomResult.status === 'fulfilled') {
      setOdometry(odomResult.value.data);
    } else {
      setOdometry(null);
      rosErrors.push('Odometry');
    }
    if (trajectoryResult.status === 'fulfilled') {
      setTrajectory(trajectoryResult.value.data);
    } else {
      setTrajectory(null);
      rosErrors.push('Path');
    }
    if (cloudResult.status === 'fulfilled') {
      setVizClouds(cloudResult.value.data);
    } else {
      setVizClouds(null);
      rosErrors.push('Viz cloud');
    }
    setRosError(rosErrors.length > 0 ? `${rosErrors.join(', ')} 数据不可用` : '');
    setLastUpdated(new Date());
  }, []);

  useEffect(() => {
    if (!active || !autoRefresh) { return; }
    loadDiagnostics();
    const interval = window.setInterval(loadDiagnostics, 1500);
    return () => window.clearInterval(interval);
  }, [active, autoRefresh, loadDiagnostics]);

  const handleCheckRelocalization = async () => {
    setRelocalizationError('');
    try {
      const response = await relocalizationAPI.check();
      setRelocalizationFeedback(response.data);
      await loadDiagnostics();
    } catch (err) {
      setRelocalizationFeedback(null);
      setRelocalizationError(err instanceof Error ? err.message : '重定位检查失败');
    }
  };

  const systemStateName = status
    ? (SystemStateNames[status.state] ?? status.state_name)
    : '--';

  return (
    <Box>
      <Stack direction={{ xs: 'column', md: 'row' }} spacing={2} alignItems={{ xs: 'stretch', md: 'center' }} sx={{ mb: 2 }}>
        <Box sx={{ flexGrow: 1 }}>
          <Typography variant="h5">诊断</Typography>
          <Typography variant="body2" color="text.secondary">
            查看 ROS 数据、localizer 位姿、重定位锁定状态和最近后端反馈。
          </Typography>
        </Box>

        <Stack direction="row" spacing={1} alignItems="center">
          <Chip
            color={localizerPoseAvailable ? 'success' : 'warning'}
            icon={localizerPoseAvailable ? <CheckCircle /> : <WarningAmber />}
            label={localizerPoseAvailable ? 'localizer 位姿可用' : '等待 localizer 位姿'}
          />
          <Tooltip title={autoRefresh ? '暂停刷新' : '继续刷新'}>
            <IconButton size="small" onClick={() => setAutoRefresh((value) => !value)}>
              {autoRefresh ? <Pause fontSize="small" /> : <PlayArrow fontSize="small" />}
            </IconButton>
          </Tooltip>
          <Tooltip title="立即刷新">
            <IconButton size="small" onClick={loadDiagnostics}>
              <Refresh fontSize="small" />
            </IconButton>
          </Tooltip>
        </Stack>
      </Stack>

      {(positionError || relocalizationError || rosError) && (
        <Stack spacing={1} sx={{ mb: 2 }}>
          {positionError && <Alert severity="warning">{positionError}</Alert>}
          {relocalizationError && <Alert severity="error">{relocalizationError}</Alert>}
          {rosError && <Alert severity="warning">{rosError}</Alert>}
        </Stack>
      )}

      <Grid container spacing={2}>
        <Grid item xs={12} lg={4}>
          <Paper sx={{ p: 2, height: '100%' }}>
            <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 1.5 }}>
              <MyLocation color="primary" />
              <Typography variant="h6">localizer 地图位姿</Typography>
            </Stack>

            <Stack direction="row" spacing={1} sx={{ mb: 2 }} flexWrap="wrap" useFlexGap>
              <Chip
                color={statusLevel(localizerPoseAvailable, true)}
                label={localizerPoseAvailable ? 'TF map -> body 已发布' : 'TF 不可用'}
              />
              <Chip
                color={relocalizationLocked ? 'success' : 'default'}
                label={relocalizationLocked ? '重定位已锁定' : '未确认锁定'}
              />
            </Stack>

            {currentPosition ? (
              <Box sx={{ fontFamily: 'monospace', fontSize: '0.95rem' }}>
                <Box>X: {formatNumber(currentPosition.x)} m</Box>
                <Box>Y: {formatNumber(currentPosition.y)} m</Box>
                <Box>Z: {formatNumber(currentPosition.z)} m</Box>
                <Box>Yaw: {formatNumber(currentPosition.yaw)} rad</Box>
                <Box sx={{ mt: 1, color: 'text.secondary' }}>
                  更新时间: {formatTime(currentPosition.timestamp)}
                </Box>
                <Box sx={{ color: 'text.secondary' }}>
                  来源: localizer / TF map -&gt; body
                </Box>
              </Box>
            ) : (
              <Typography variant="body2" color="text.secondary">
                重定位成功后，这里会显示 localizer 提供的地图坐标位姿。
              </Typography>
            )}

            <Divider sx={{ my: 2 }} />

            <Button
              variant="outlined"
              startIcon={<Sensors />}
              onClick={handleCheckRelocalization}
              fullWidth
            >
              检查重定位锁定
            </Button>

            {relocalizationFeedback && (
              <Alert
                sx={{ mt: 1.5 }}
                severity={relocalizationFeedback.feedback === 1 ? 'success' : 'warning'}
              >
                {relocalizationFeedback.notice}
              </Alert>
            )}
          </Paper>
        </Grid>

        <Grid item xs={12} lg={4}>
          <Paper sx={{ p: 2, height: '100%' }}>
            <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 1.5 }}>
              <Memory color="primary" />
              <Typography variant="h6">系统状态</Typography>
            </Stack>

            <Stack spacing={1.25}>
              <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap>
                <Chip label={`状态：${systemStateName}`} color={status?.state === SystemState.ERROR ? 'error' : 'primary'} />
                <Chip label={`节点：${status?.node_count ?? 0}`} variant="outlined" />
                <Chip label={`边：${status?.edge_count ?? 0}`} variant="outlined" />
              </Stack>

              <Box sx={{ fontFamily: 'monospace', fontSize: '0.875rem' }}>
                <Box>选中地图: {status?.selected_map_name ?? '--'}</Box>
                <Box>地图路径: {status?.selected_map_path ?? '--'}</Box>
                <Box>最近地图: {status?.last_map_name ?? '--'}</Box>
                <Box>刷新时间: {lastUpdated ? lastUpdated.toLocaleTimeString() : '--'}</Box>
              </Box>

              <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap>
                <Chip
                  size="small"
                  color={status?.mapping_running ? 'success' : 'default'}
                  label={status?.mapping_running ? '建图进程运行' : '建图未运行'}
                />
                <Chip
                  size="small"
                  color={status?.navigation_running ? 'success' : 'default'}
                  label={status?.navigation_running ? '导航进程运行' : '导航未运行'}
                />
                <Chip
                  size="small"
                  color={status?.relocalization_running ? 'success' : 'default'}
                  label={status?.relocalization_running ? '重定位进程运行' : '重定位未运行'}
                />
              </Stack>

              {status?.notice && (
                <Alert severity={status.feedback === 1 ? 'success' : 'warning'}>
                  {status.notice}
                </Alert>
              )}
            </Stack>
          </Paper>
        </Grid>

        <Grid item xs={12} lg={4}>
          <Paper sx={{ p: 2, height: '100%' }}>
            <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 1.5 }}>
              <CloudQueue color="primary" />
              <Typography variant="h6">实时 ROS 数据</Typography>
            </Stack>

            <Stack spacing={1.5}>
              <Box>
                <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 0.5 }}>
                  <Sensors fontSize="small" />
                  <Typography variant="subtitle2">FAST-LIO Odometry</Typography>
                  <Chip size="small" color={odometry ? 'success' : 'warning'} label={odometry ? '有数据' : '等待'} />
                </Stack>
                <Box sx={{ fontFamily: 'monospace', fontSize: '0.85rem' }}>
                  <Box>Frame: {odometry?.header.frame_id || '--'}</Box>
                  <Box>Child: {odometry?.child_frame_id || '--'}</Box>
                  <Box>X/Y/Yaw: {formatNumber(odometry?.pose.pose.position.x)} / {formatNumber(odometry?.pose.pose.position.y)} / {formatNumber(yaw)}</Box>
                  <Box>速度: {formatNumber(odometry?.twist.twist.linear.x, 2)} m/s, {formatNumber(odometry?.twist.twist.angular.z, 2)} rad/s</Box>
                </Box>
              </Box>

              <Divider />

              <Box>
                <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 0.5 }}>
                  <Timeline fontSize="small" />
                  <Typography variant="subtitle2">轨迹</Typography>
                  <Chip size="small" color={trajectory && trajectory.count > 0 ? 'success' : 'warning'} label={`${trajectory?.count ?? 0} 点`} />
                </Stack>
                <Box sx={{ fontFamily: 'monospace', fontSize: '0.85rem' }}>
                  <Box>轨迹点数: {trajectory?.count ?? 0}</Box>
                </Box>
              </Box>

              <Divider />

              <Box>
                <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 0.5 }}>
                  <Route fontSize="small" />
                  <Typography variant="subtitle2">前端点云 topic</Typography>
                  <Chip
                    size="small"
                    color={vizClouds && (vizClouds.world.count > 0 || vizClouds.body.count > 0) ? 'success' : 'warning'}
                    label={vizClouds ? '已连接' : '等待'}
                  />
                </Stack>
                <Box sx={{ fontFamily: 'monospace', fontSize: '0.85rem' }}>
                  <Box>World: {vizClouds?.world.topic ?? '--'}</Box>
                  <Box>World frame: {vizClouds?.world.header.frame_id ?? '--'}</Box>
                  <Box>World 点数: {vizClouds?.world.count ?? 0}</Box>
                  <Box>Body: {vizClouds?.body.topic ?? '--'}</Box>
                  <Box>Body frame: {vizClouds?.body.header.frame_id ?? '--'}</Box>
                  <Box>Body 点数: {vizClouds?.body.count ?? 0}</Box>
                  <Box>HTTP 返回上限: {vizClouds?.world.max_points ?? '--'}</Box>
                </Box>
              </Box>
            </Stack>
          </Paper>
        </Grid>

        <Grid item xs={12}>
          <Paper sx={{ p: 2 }}>
            <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 1 }}>
              <ErrorOutline color="primary" />
              <Typography variant="h6">最近后端反馈</Typography>
            </Stack>

            {feedback.length === 0 ? (
              <Typography variant="body2" color="text.secondary">暂无反馈记录</Typography>
            ) : (
              <List dense disablePadding>
                {feedback.map((item) => (
                  <ListItem
                    key={item.index}
                    sx={{
                      borderBottom: '1px solid',
                      borderColor: 'divider',
                      '&:last-child': { borderBottom: 'none' },
                    }}
                  >
                    <ListItemText
                      primary={item.notice}
                      secondary={`seq=${item.index} / feedback=${item.feedback} / state=${item.state}`}
                      primaryTypographyProps={{ fontSize: '0.9rem' }}
                      secondaryTypographyProps={{ fontFamily: 'monospace', fontSize: '0.75rem' }}
                    />
                  </ListItem>
                ))}
              </List>
            )}
          </Paper>
        </Grid>
      </Grid>
    </Box>
  );
}
