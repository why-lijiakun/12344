import { useState } from 'react';
import {
  Box,
  Card,
  CardContent,
  Typography,
  Button,
  TextField,
  Stack,
  Alert,
  CircularProgress,
  Chip,
  FormControl,
  Select,
  MenuItem,
} from '@mui/material';
import Grid from '@mui/material/GridLegacy';
import AddIcon from '@mui/icons-material/Add';
import DeleteIcon from '@mui/icons-material/Delete';
import { relocalizationAPI } from '../../services/api';
import type { Feedback, RelocalizationConfig } from '../../types';

const ROBOT_PROFILES = [
  { value: 'g1', label: 'G1' },
  { value: 'go2', label: 'Go2' },
  { value: 'a2', label: 'A2' },
];

interface RelocFeedbackDetails {
  pid?: number;
  log_path?: string;
  map_path?: string;
  x?: number;
  y?: number;
  z?: number | null;
  yaw?: number;
  valid?: boolean;
  use_localizer_rviz?: boolean;
  robot_profile?: string;
}

export default function RelocalizationTab() {
  const [loading, setLoading] = useState(false);
  const [feedback, setFeedback] = useState<Feedback | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [pose, setPose] = useState<{ x: number; y: number; z?: number; yaw: number }>({
    x: 0,
    y: 0,
    yaw: 0,
  });
  const [pcdmapIndices, setPcdmapIndices] = useState<number[]>([]);
  const [newIndex, setNewIndex] = useState<string>('');
  const [mapName, setMapName] = useState('');
  const [saveRoot, setSaveRoot] = useState('');
  const [saveDir, setSaveDir] = useState('');
  const [mapPath, setMapPath] = useState('');
  const [robotProfile, setRobotProfile] = useState<string>('g1');
  const relocDetails = feedback?.details as RelocFeedbackDetails | undefined;

  const handleAddIndex = () => {
    const value = parseInt(newIndex, 10);
    if (!isNaN(value) && value >= 0 && value <= 65535) {
      setPcdmapIndices([...pcdmapIndices, value]);
      setNewIndex('');
    }
  };

  const handleRemoveIndex = (index: number) => {
    setPcdmapIndices(pcdmapIndices.filter((_, i) => i !== index));
  };

  const handleStartReloc = async () => {
    setLoading(true);
    setError(null);
    try {
      const response = await relocalizationAPI.start({
        pcdmap_index: pcdmapIndices,
        map_name: mapName.trim() || undefined,
        save_root: saveRoot.trim() || undefined,
        save_dir: saveDir.trim() || undefined,
        map_path: mapPath.trim() || undefined,
        use_localizer_rviz: false,
        use_sim_time: false,
        robot_profile: robotProfile,
      });
      setFeedback(response.data);
    } catch (err) {
      setError(err instanceof Error ? err.message : '请求失败');
    } finally {
      setLoading(false);
    }
  };

  const handleInitPose = async () => {
    setLoading(true);
    setError(null);
    try {
      const config: RelocalizationConfig = {
        pcdmap_index: pcdmapIndices,
        map_name: mapName.trim() || undefined,
        save_root: saveRoot.trim() || undefined,
        save_dir: saveDir.trim() || undefined,
        map_path: mapPath.trim() || undefined,
        x: pose.x,
        y: pose.y,
        z: pose.z,
        yaw: pose.yaw,
      };
      const response = await relocalizationAPI.init(config);
      setFeedback(response.data);
    } catch (err) {
      setError(err instanceof Error ? err.message : '请求失败');
    } finally {
      setLoading(false);
    }
  };

  const handleCheckReloc = async () => {
    setLoading(true);
    setError(null);
    try {
      const response = await relocalizationAPI.check();
      setFeedback(response.data);
    } catch (err) {
      setError(err instanceof Error ? err.message : '请求失败');
    } finally {
      setLoading(false);
    }
  };

  const handleStopReloc = async () => {
    setLoading(true);
    setError(null);
    try {
      const response = await relocalizationAPI.stop();
      setFeedback(response.data);
    } catch (err) {
      setError(err instanceof Error ? err.message : '请求失败');
    } finally {
      setLoading(false);
    }
  };

  return (
    <Box>
      <Typography
        variant="h5"
        gutterBottom
        sx={{
          fontWeight: 600,
          letterSpacing: '0.02em',
          borderBottom: '2px solid #2196f3',
          pb: 1,
          mb: 3,
        }}
      >
        RELOCALIZATION CONTROL
      </Typography>

      <Stack spacing={3}>
        {/* PCD Map Index 配置 */}
        <Card>
          <CardContent>
            <Typography variant="h6" gutterBottom sx={{ fontWeight: 600 }}>
              点云地图索引配置
            </Typography>
            <Typography variant="body2" color="text.secondary" gutterBottom sx={{ mb: 2 }}>
              添加点云地图索引 (0-65535)，用于 qtcommand 通信协议
            </Typography>

            <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 2 }}>
              <TextField
                size="small"
                type="number"
                label="索引值"
                value={newIndex}
                onChange={(e) => setNewIndex(e.target.value)}
                onKeyPress={(e) => {
                  if (e.key === 'Enter') {
                    handleAddIndex();
                  }
                }}
                inputProps={{ min: 0, max: 65535 }}
                sx={{ width: 150 }}
              />
              <Button
                variant="outlined"
                size="small"
                startIcon={<AddIcon />}
                onClick={handleAddIndex}
                disabled={!newIndex || isNaN(parseInt(newIndex, 10))}
              >
                添加
              </Button>
            </Stack>

            {pcdmapIndices.length > 0 && (
              <Stack direction="row" spacing={1} flexWrap="wrap" useFlexGap>
                {pcdmapIndices.map((value, index) => (
                  <Chip
                    key={index}
                    label={value}
                    onDelete={() => handleRemoveIndex(index)}
                    deleteIcon={<DeleteIcon />}
                    color="primary"
                    variant="outlined"
                    sx={{ fontFamily: 'monospace' }}
                  />
                ))}
              </Stack>
            )}

            {pcdmapIndices.length === 0 && (
              <Typography variant="body2" color="text.secondary" sx={{ fontStyle: 'italic' }}>
                当前无索引（将使用默认配置）
              </Typography>
            )}
          </CardContent>
        </Card>

        {/* 地图配置 */}
        <Card>
          <CardContent>
            <Typography variant="h6" gutterBottom sx={{ fontWeight: 600 }}>
              地图配置
            </Typography>
            <Stack spacing={2}>
              <TextField
                fullWidth
                label="地图名称"
                value={mapName}
                onChange={(e) => setMapName(e.target.value)}
                placeholder="例如: lab_floor_01"
              />
              <TextField
                fullWidth
                label="保存根目录"
                value={saveRoot}
                onChange={(e) => setSaveRoot(e.target.value)}
                placeholder="默认: unitree-b2-slam-web/maps"
              />
              <TextField
                fullWidth
                label="完整保存目录"
                value={saveDir}
                onChange={(e) => setSaveDir(e.target.value)}
                placeholder="例如: /home/lsu/maps/lab_floor_01"
              />
              <TextField
                fullWidth
                label="PCD 地图完整路径"
                value={mapPath}
                onChange={(e) => setMapPath(e.target.value)}
                placeholder="例如: /home/lsu/maps/lab_floor_01/pgo_global_map.pcd"
              />
              <Typography variant="subtitle2" gutterBottom sx={{ mt: 1 }}>
                设备型号
              </Typography>
              <FormControl size="small" fullWidth>
                <Select
                  value={robotProfile}
                  onChange={(event) => setRobotProfile(event.target.value)}
                >
                  {ROBOT_PROFILES.map((profile) => (
                    <MenuItem key={profile.value} value={profile.value}>
                      {profile.label}
                    </MenuItem>
                  ))}
                </Select>
              </FormControl>
            </Stack>
          </CardContent>
        </Card>

        {/* 开始重定位 */}
        <Card>
          <CardContent>
            <Typography variant="h6" gutterBottom sx={{ fontWeight: 600 }}>
              重定位操作
            </Typography>
            <Stack direction={{ xs: 'column', sm: 'row' }} spacing={2}>
              <Button
                variant="contained"
                color="primary"
                size="large"
                onClick={handleStartReloc}
                disabled={loading}
                fullWidth
              >
                开始重定位
              </Button>
              <Button
                variant="outlined"
                color="primary"
                size="large"
                onClick={handleCheckReloc}
                disabled={loading}
                fullWidth
              >
                检查锁定
              </Button>
              <Button
                variant="outlined"
                color="warning"
                size="large"
                onClick={handleStopReloc}
                disabled={loading}
                fullWidth
              >
                停止重定位
              </Button>
            </Stack>
          </CardContent>
        </Card>

        {/* 初始化位姿 */}
        <Card>
          <CardContent>
            <Typography variant="h6" gutterBottom sx={{ fontWeight: 600 }}>
              重定位初始化
            </Typography>
            <Typography variant="body2" color="text.secondary" sx={{ mb: 2 }}>
              给定初始位姿进行重定位
            </Typography>

            <Grid container spacing={2}>
              <Grid item xs={12} sm={3}>
                <TextField
                  fullWidth
                  label="X 坐标 (m)"
                  type="number"
                  value={pose.x}
                  onChange={(e) =>
                    setPose({ ...pose, x: parseFloat(e.target.value) || 0 })
                  }
                  inputProps={{ step: 0.1 }}
                />
              </Grid>
              <Grid item xs={12} sm={3}>
                <TextField
                  fullWidth
                  label="Y 坐标 (m)"
                  type="number"
                  value={pose.y}
                  onChange={(e) =>
                    setPose({ ...pose, y: parseFloat(e.target.value) || 0 })
                  }
                  inputProps={{ step: 0.1 }}
                />
              </Grid>
              <Grid item xs={12} sm={3}>
                <TextField
                  fullWidth
                  label="Z 高度 (m，可选)"
                  type="number"
                  value={pose.z ?? ''}
                  onChange={(e) => {
                    const rawValue = e.target.value.trim();
                    setPose({
                      ...pose,
                      z: rawValue === '' ? undefined : Number(rawValue),
                    });
                  }}
                  inputProps={{ step: 0.1 }}
                  helperText="留空沿用实时高度"
                />
              </Grid>
              <Grid item xs={12} sm={3}>
                <TextField
                  fullWidth
                  label="Yaw 角 (rad)"
                  type="number"
                  value={pose.yaw}
                  onChange={(e) =>
                    setPose({ ...pose, yaw: parseFloat(e.target.value) || 0 })
                  }
                  inputProps={{ step: 0.1 }}
                />
              </Grid>
            </Grid>

            <Box sx={{ mt: 2 }}>
              <Button
                variant="contained"
                color="secondary"
                onClick={handleInitPose}
                disabled={loading}
                fullWidth
              >
                设置初始位姿
              </Button>
            </Box>
          </CardContent>
        </Card>

        {/* 反馈 */}
        {loading && (
          <Box sx={{ display: 'flex', justifyContent: 'center' }}>
            <CircularProgress />
          </Box>
        )}

        {error && (
          <Alert severity="error" onClose={() => setError(null)}>
            错误: {error}
          </Alert>
        )}

        {feedback && (
          <Card>
            <CardContent>
              <Typography variant="h6" gutterBottom sx={{ fontWeight: 600 }}>
                最新反馈
              </Typography>
              <Stack spacing={1}>
                <Typography variant="body2" sx={{ fontFamily: 'monospace' }}>
                  <strong>命令ID:</strong> {feedback.index}
                </Typography>
                <Typography variant="body2" sx={{ fontFamily: 'monospace' }}>
                  <strong>状态:</strong>{' '}
                  {feedback.feedback === 1 ? '成功' : '失败'}
                </Typography>
                <Typography variant="body2" sx={{ fontFamily: 'monospace' }}>
                  <strong>系统状态:</strong> {feedback.state}
                </Typography>
                <Typography variant="body2" sx={{ fontFamily: 'monospace' }}>
                  <strong>消息:</strong> {feedback.notice}
                </Typography>
                {relocDetails?.map_path && (
                  <Typography variant="body2" sx={{ fontFamily: 'monospace' }}>
                    <strong>PCD 地图:</strong> {relocDetails.map_path}
                  </Typography>
                )}
                {relocDetails?.pid && (
                  <Typography variant="body2" sx={{ fontFamily: 'monospace' }}>
                    <strong>重定位 PID:</strong> {relocDetails.pid}
                  </Typography>
                )}
                {relocDetails?.log_path && (
                  <Typography variant="body2" sx={{ fontFamily: 'monospace' }}>
                    <strong>日志:</strong> {relocDetails.log_path}
                  </Typography>
                )}
                {relocDetails?.valid !== undefined && (
                  <Typography variant="body2" sx={{ fontFamily: 'monospace' }}>
                    <strong>锁定:</strong> {relocDetails.valid ? '是' : '否'}
                  </Typography>
                )}
              </Stack>
            </CardContent>
          </Card>
        )}
      </Stack>
    </Box>
  );
}
