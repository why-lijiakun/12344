import React from 'react';
import {
  Box,
  Button,
  Checkbox,
  Chip,
  Divider,
  IconButton,
  List,
  ListItem,
  ListItemButton,
  ListItemText,
  Paper,
  Stack,
  Tooltip,
  Typography,
} from '@mui/material';
import {
  AccountTree,
  Delete,
  Route,
} from '@mui/icons-material';
import type { Edge, MapInfo, Node } from '../../types';

interface TopologyMapPanelProps {
  map: MapInfo | null;
  nodes: Node[];
  edges: Edge[];
  selectedNodes: string[];
  onSelectedNodesChange: (nodes: string[]) => void;
  onConnectSelectedNodes: () => void;
  onClearMap: () => void;
  onDeleteNode: (name: string) => void;
  loading: boolean;
}

const TopologyMapPanel: React.FC<TopologyMapPanelProps> = ({
  map,
  nodes,
  edges,
  selectedNodes,
  onSelectedNodesChange,
  onConnectSelectedNodes,
  onClearMap,
  onDeleteNode,
  loading,
}) => {
  const handleToggleNode = (nodeName: string) => {
    if (selectedNodes.includes(nodeName)) {
      onSelectedNodesChange(selectedNodes.filter((name) => name !== nodeName));
      return;
    }
    onSelectedNodesChange([...selectedNodes, nodeName]);
  };

  const handleSelectAll = () => {
    if (selectedNodes.length === nodes.length) {
      onSelectedNodesChange([]);
      return;
    }
    onSelectedNodesChange(nodes.map((node) => node.name));
  };

  return (
    <Paper sx={{ p: 2 }}>
      <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 1.5 }}>
        <AccountTree color="primary" />
        <Typography variant="h6">拓扑点</Typography>
        <Chip size="small" label={`${nodes.length} 点`} />
        <Chip size="small" label={`${edges.length} 边`} variant="outlined" />
      </Stack>

      <Box sx={{ mb: 1.5 }}>
        <Typography variant="body2" color="text.secondary">
          当前地图
        </Typography>
        <Typography variant="subtitle2" fontFamily="monospace">
          {map?.name ?? '未选择'}
        </Typography>
        <Typography variant="caption" color="text.secondary">
          {map?.has_topology ? '已绑定 topology.json' : '尚未生成拓扑文件'}
        </Typography>
      </Box>

      <Stack direction="row" spacing={1} sx={{ mb: 1.5 }}>
        <Button
          size="small"
          variant="outlined"
          onClick={handleSelectAll}
          disabled={loading || nodes.length === 0}
        >
          {selectedNodes.length === nodes.length && nodes.length > 0 ? '取消全选' : '全选'}
        </Button>
        <Button
          size="small"
          variant="outlined"
          startIcon={<Route />}
          onClick={onConnectSelectedNodes}
          disabled={loading || selectedNodes.length < 2}
        >
          顺序连边
        </Button>
      </Stack>

      <Divider sx={{ mb: 1.5 }} />

      <Box sx={{ maxHeight: 390, overflow: 'auto', border: '1px solid', borderColor: 'divider', borderRadius: 1 }}>
        {nodes.length === 0 ? (
          <Box sx={{ p: 2, textAlign: 'center', color: 'text.secondary' }}>
            <Typography variant="body2">当前地图还没有拓扑点</Typography>
          </Box>
        ) : (
          <List dense disablePadding>
            {nodes.map((node) => {
              const selected = selectedNodes.includes(node.name);
              return (
                <ListItem
                  key={node.name}
                  secondaryAction={
                    <Stack direction="row" spacing={0.5} alignItems="center">
                      <Button
                        size="small"
                        variant={selected ? 'contained' : 'outlined'}
                        onClick={(event) => {
                          event.stopPropagation();
                          handleToggleNode(node.name);
                        }}
                        disabled={loading}
                        sx={{ minWidth: 56 }}
                      >
                        {selected ? '已选' : '选择'}
                      </Button>
                      <Tooltip title="删除拓扑点">
                        <IconButton
                          edge="end"
                          size="small"
                          onClick={() => onDeleteNode(node.name)}
                          disabled={loading}
                        >
                          <Delete fontSize="small" />
                        </IconButton>
                      </Tooltip>
                    </Stack>
                  }
                  disablePadding
                >
                  <ListItemButton onClick={() => handleToggleNode(node.name)} dense>
                    <Checkbox
                      edge="start"
                      checked={selected}
                      tabIndex={-1}
                      disableRipple
                      size="small"
                    />
                    <ListItemText
                      primary={node.name}
                      secondary={`x ${node.x.toFixed(2)} / y ${node.y.toFixed(2)} / z ${node.z.toFixed(2)} / r ${(node.roll ?? 0).toFixed(2)} / p ${(node.pitch ?? 0).toFixed(2)} / yaw ${node.yaw.toFixed(2)}`}
                      primaryTypographyProps={{ fontFamily: 'monospace', fontSize: '0.875rem' }}
                      secondaryTypographyProps={{ fontFamily: 'monospace', fontSize: '0.75rem', sx: { pr: 11 } }}
                    />
                  </ListItemButton>
                </ListItem>
              );
            })}
          </List>
        )}
      </Box>

      <Stack direction="row" spacing={1} alignItems="center" justifyContent="space-between" sx={{ mt: 1.5 }}>
        <Typography variant="caption" color="text.secondary">
          已选 {selectedNodes.length} 个点
        </Typography>
        <Button
          size="small"
          color="error"
          onClick={onClearMap}
          disabled={loading || (nodes.length === 0 && edges.length === 0)}
        >
          清空
        </Button>
      </Stack>
    </Paper>
  );
};

export default TopologyMapPanel;
