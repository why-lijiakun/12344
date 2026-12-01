import React, { useState } from 'react';
import {
  Paper,
  Typography,
  Box,
  Button,
  TextField,
  Divider,
  Stack,
  Chip,
} from '@mui/material';
import Grid from '@mui/material/GridLegacy';
import { MyLocation, AddLocation } from '@mui/icons-material';
import type { CurrentPosition } from '../../types';

interface PositionPanelProps {
  currentPosition: CurrentPosition | null;
  selectedMapName: string;
  selectedConnectFrom?: string;
  onRecordWaypoint: (name: string) => void;
  loading: boolean;
  recordDisabledReason?: string;
  defaultWaypointName?: string;
}

const PositionPanel: React.FC<PositionPanelProps> = ({
  currentPosition,
  selectedMapName,
  selectedConnectFrom = '',
  onRecordWaypoint,
  loading,
  recordDisabledReason = '',
  defaultWaypointName = '',
}) => {
  const [waypointName, setWaypointName] = useState('');

  const handleRecordWaypoint = () => {
    if (!recordDisabledReason && (waypointName.trim() || defaultWaypointName)) {
      onRecordWaypoint(waypointName.trim() || defaultWaypointName);
      setWaypointName('');
    }
  };

  const formatTimestamp = (timestamp: string) => {
    try {
      const date = new Date(timestamp);
      return date.toLocaleTimeString();
    } catch {
      return timestamp;
    }
  };

  return (
    <Paper sx={{ p: 2, height: '100%', display: 'flex', flexDirection: 'column' }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, mb: 2 }}>
        <MyLocation color="primary" />
        <Typography variant="h6">
          当前定位
        </Typography>
      </Box>

      {currentPosition ? (
        <>
          <Grid container spacing={2} sx={{ mb: 2 }}>
            <Grid item xs={6} md={4}>
              <Box>
                <Typography variant="caption" color="text.secondary">
                  X 坐标 (m)
                </Typography>
                <Typography variant="h6" fontFamily="monospace">
                  {currentPosition.x.toFixed(3)}
                </Typography>
              </Box>
            </Grid>

            <Grid item xs={6} md={4}>
              <Box>
                <Typography variant="caption" color="text.secondary">
                  Y 坐标 (m)
                </Typography>
                <Typography variant="h6" fontFamily="monospace">
                  {currentPosition.y.toFixed(3)}
                </Typography>
              </Box>
            </Grid>

            <Grid item xs={6} md={4}>
              <Box>
                <Typography variant="caption" color="text.secondary">
                  Z 坐标 (m)
                </Typography>
                <Typography variant="h6" fontFamily="monospace">
                  {currentPosition.z.toFixed(3)}
                </Typography>
              </Box>
            </Grid>

            <Grid item xs={6} md={4}>
              <Box>
                <Typography variant="caption" color="text.secondary">
                  Roll (rad)
                </Typography>
                <Typography variant="h6" fontFamily="monospace">
                  {(currentPosition.roll ?? 0).toFixed(3)}
                </Typography>
              </Box>
            </Grid>

            <Grid item xs={6} md={4}>
              <Box>
                <Typography variant="caption" color="text.secondary">
                  Pitch (rad)
                </Typography>
                <Typography variant="h6" fontFamily="monospace">
                  {(currentPosition.pitch ?? 0).toFixed(3)}
                </Typography>
              </Box>
            </Grid>

            <Grid item xs={6} md={4}>
              <Box>
                <Typography variant="caption" color="text.secondary">
                  Yaw (rad)
                </Typography>
                <Typography variant="h6" fontFamily="monospace">
                  {currentPosition.yaw.toFixed(3)}
                </Typography>
              </Box>
            </Grid>
          </Grid>

          <Box sx={{ mb: 2 }}>
            <Chip
              label={`更新时间：${formatTimestamp(currentPosition.timestamp)}`}
              size="small"
              variant="outlined"
              color="success"
            />
          </Box>

          <Divider sx={{ mb: 2 }} />

          <Typography variant="subtitle2" gutterBottom>
            由当前定位生成拓扑点
          </Typography>
          <Chip
            size="small"
            variant="outlined"
            label={selectedConnectFrom ? `连边起点：${selectedConnectFrom}` : '未指定连边起点'}
            sx={{ alignSelf: 'flex-start', mb: 1 }}
          />
          {recordDisabledReason && (
            <Chip
              size="small"
              color="warning"
              variant="outlined"
              label={recordDisabledReason}
              sx={{ alignSelf: 'flex-start', mb: 1, maxWidth: '100%' }}
            />
          )}

          <Stack spacing={2}>
            <TextField
              label="拓扑点名称"
              size="small"
              fullWidth
              value={waypointName}
              onChange={(e) => setWaypointName(e.target.value)}
              placeholder={defaultWaypointName || '例如：door_1'}
              disabled={loading || !selectedMapName || Boolean(recordDisabledReason)}
              onKeyDown={(e) => {
                if (e.key === 'Enter' && (waypointName.trim() || defaultWaypointName)) {
                  handleRecordWaypoint();
                }
              }}
            />

            <Button
              variant="contained"
              startIcon={<AddLocation />}
              onClick={handleRecordWaypoint}
              disabled={loading || !selectedMapName || Boolean(recordDisabledReason) || (!waypointName.trim() && !defaultWaypointName)}
              fullWidth
            >
              记录当前位置
            </Button>
          </Stack>
        </>
      ) : (
        <Box sx={{ textAlign: 'center', color: 'text.secondary', py: 4 }}>
          <Typography variant="body2">
            暂无实时定位数据
          </Typography>
          <Typography variant="caption">
            需要导航/重定位链路提供 map 到 body 的 TF
          </Typography>
        </Box>
      )}
    </Paper>
  );
};

export default PositionPanel;
