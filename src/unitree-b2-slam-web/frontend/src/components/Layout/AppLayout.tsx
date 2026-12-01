import { useState } from 'react';
import {
  AppBar,
  Box,
  Toolbar,
  Typography,
  Tabs,
  Tab,
  Container,
  Paper,
  Divider,
} from '@mui/material';
import MappingTab from '../MappingTab';
import NavigationTab from '../NavigationTab';
import TopologyAndTaskTab from '../TopologyAndTaskTab';
import VisualizationTab from '../VisualizationTab';
import CompositeTopologyTab from '../CompositeTopologyTab';
import GlobalStatusIndicator from '../GlobalStatusIndicator';

export default function AppLayout() {
  const [tabValue, setTabValue] = useState(0);
  const [mountedTabs, setMountedTabs] = useState<Set<number>>(() => new Set([0]));

  const handleTabChange = (_event: React.SyntheticEvent, newValue: number) => {
    setTabValue(newValue);
    setMountedTabs((current) => {
      const next = new Set(current);
      next.add(newValue);
      return next;
    });
  };

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', minHeight: '100vh' }}>
      {/* Header */}
      <AppBar
        position="static"
        sx={{
          backgroundColor: '#1a2332',
          borderBottom: '1px solid rgba(255, 255, 255, 0.1)',
          boxShadow: '0 2px 8px rgba(0, 0, 0, 0.4)',
        }}
      >
        <Toolbar>
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 2, flexGrow: 1 }}>
            <Typography
              variant="h6"
              sx={{
                fontWeight: 700,
                letterSpacing: '0.05em',
                color: '#2196f3',
              }}
            >
              linsu labs
            </Typography>
            <Divider orientation="vertical" flexItem sx={{ borderColor: 'rgba(255, 255, 255, 0.2)' }} />
            <Typography
              variant="subtitle1"
              sx={{
                color: 'text.secondary',
                fontWeight: 400,
                letterSpacing: '0.02em',
              }}
            >
              SLAM 导航控制系统
            </Typography>
          </Box>
          <GlobalStatusIndicator />
        </Toolbar>
      </AppBar>

      {/* Tabs Navigation */}
      <Paper
        sx={{
          backgroundColor: '#0f1821',
          borderBottom: '1px solid rgba(255, 255, 255, 0.08)',
        }}
        elevation={0}
      >
        <Container maxWidth="xl">
          <Tabs
            value={tabValue}
            onChange={handleTabChange}
            variant="scrollable"
            scrollButtons="auto"
            sx={{
              '& .MuiTab-root': {
                minHeight: 56,
                textTransform: 'none',
                fontWeight: 500,
                fontSize: '0.9rem',
                color: 'text.secondary',
                letterSpacing: '0.02em',
                '&.Mui-selected': {
                  color: '#2196f3',
                  fontWeight: 600,
                },
              },
              '& .MuiTabs-indicator': {
                height: 3,
                backgroundColor: '#2196f3',
              },
            }}
          >
            <Tab label="建图/地图" />
            <Tab label="导航与重定位" />
            <Tab label="拓扑编辑" />
            <Tab label="复合拓扑" />
            <Tab label="诊断" />
          </Tabs>
        </Container>
      </Paper>

      {/* Main Content */}
      <Container
        maxWidth="xl"
        sx={{
          flex: 1,
          py: 4,
        }}
      >
        <Box role="tabpanel" hidden={tabValue !== 0}>
          {mountedTabs.has(0) && <MappingTab active={tabValue === 0} />}
        </Box>
        <Box role="tabpanel" hidden={tabValue !== 1}>
          {mountedTabs.has(1) && <NavigationTab active={tabValue === 1} />}
        </Box>
        <Box role="tabpanel" hidden={tabValue !== 2}>
          {mountedTabs.has(2) && <TopologyAndTaskTab active={tabValue === 2} />}
        </Box>
        <Box role="tabpanel" hidden={tabValue !== 3}>
          {mountedTabs.has(3) && <CompositeTopologyTab active={tabValue === 3} />}
        </Box>
        <Box role="tabpanel" hidden={tabValue !== 4}>
          {mountedTabs.has(4) && <VisualizationTab active={tabValue === 4} />}
        </Box>
      </Container>

      {/* Footer */}
      <Box
        component="footer"
        sx={{
          py: 2,
          px: 2,
          backgroundColor: '#0f1821',
          borderTop: '1px solid rgba(255, 255, 255, 0.08)',
        }}
      >
        <Container maxWidth="xl">
          <Typography
            variant="body2"
            align="center"
            sx={{
              color: 'text.secondary',
              fontFamily: 'monospace',
              fontSize: '0.75rem',
            }}
          >
            后端: http://localhost:8000 | 前端: http://localhost:5173 | 真实 ROS 模式
          </Typography>
        </Container>
      </Box>
    </Box>
  );
}
