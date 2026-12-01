import React, { useEffect, useMemo, useState } from 'react';
import {
  Box,
  Button,
  Chip,
  Divider,
  FormControl,
  IconButton,
  InputLabel,
  List,
  ListItem,
  ListItemText,
  MenuItem,
  Paper,
  Select,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import { Add, Delete, Route } from '@mui/icons-material';
import type { Edge, Node } from '../../types';

interface EdgePanelProps {
  nodes: Node[];
  edges: Edge[];
  selectedNodes: string[];
  onCreateEdge: (edge: Edge) => void;
  onDeleteEdge: (name: string) => void;
  loading: boolean;
}

const distanceBetween = (a: Node, b: Node): number => (
  Math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)
);

const uniqueEdgeName = (start: string, end: string, edges: Edge[]): string => {
  const existing = new Set(edges.map((edge) => edge.name));
  let name = `${start}_to_${end}`;
  let suffix = 2;
  while (existing.has(name)) {
    name = `${start}_to_${end}_${suffix}`;
    suffix += 1;
  }
  return name;
};

const EdgePanel: React.FC<EdgePanelProps> = ({
  nodes,
  edges,
  selectedNodes,
  onCreateEdge,
  onDeleteEdge,
  loading,
}) => {
  const [startNode, setStartNode] = useState('');
  const [endNode, setEndNode] = useState('');
  const [speed, setSpeed] = useState(0.5);
  const [avoidMethod, setAvoidMethod] = useState(0);

  const nodeByName = useMemo(() => new Map(nodes.map((node) => [node.name, node])), [nodes]);
  const canCreate = Boolean(startNode && endNode && startNode !== endNode && nodeByName.has(startNode) && nodeByName.has(endNode));

  useEffect(() => {
    if (selectedNodes.length >= 2) {
      setStartNode(selectedNodes[selectedNodes.length - 2]);
      setEndNode(selectedNodes[selectedNodes.length - 1]);
      return;
    }
    if (!startNode && nodes[0]) {
      setStartNode(nodes[0].name);
    }
    if (!endNode && nodes[1]) {
      setEndNode(nodes[1].name);
    }
  }, [endNode, nodes, selectedNodes, startNode]);

  const handleCreateEdge = () => {
    const start = nodeByName.get(startNode);
    const end = nodeByName.get(endNode);
    if (!start || !end || start.name === end.name) {
      return;
    }

    const length = distanceBetween(start, end);
    onCreateEdge({
      name: uniqueEdgeName(start.name, end.name, edges),
      start_node: start.name,
      end_node: end.name,
      length,
      weight: length,
      speed,
      avoid_method: avoidMethod,
      obstacle_policy: 'stop_wait',
      bidirectional: true,
    });
  };

  return (
    <Paper sx={{ p: 2 }}>
      <Stack direction="row" spacing={1} alignItems="center" sx={{ mb: 2 }}>
        <Route color="primary" />
        <Typography variant="h6">拓扑边</Typography>
        <Chip size="small" label={`${edges.length} 条`} />
      </Stack>

      <Stack spacing={1.5}>
        <FormControl size="small" fullWidth>
          <InputLabel>起点</InputLabel>
          <Select
            label="起点"
            value={startNode}
            onChange={(event) => setStartNode(event.target.value)}
            disabled={loading || nodes.length === 0}
          >
            {nodes.map((node) => (
              <MenuItem key={node.name} value={node.name}>{node.name}</MenuItem>
            ))}
          </Select>
        </FormControl>

        <FormControl size="small" fullWidth>
          <InputLabel>终点</InputLabel>
          <Select
            label="终点"
            value={endNode}
            onChange={(event) => setEndNode(event.target.value)}
            disabled={loading || nodes.length === 0}
          >
            {nodes.map((node) => (
              <MenuItem key={node.name} value={node.name}>{node.name}</MenuItem>
            ))}
          </Select>
        </FormControl>

        <Stack direction="row" spacing={1}>
          <TextField
            label="速度"
            size="small"
            type="number"
            value={speed}
            onChange={(event) => setSpeed(Math.max(0, Math.min(1, Number(event.target.value) || 0)))}
            inputProps={{ step: 0.05, min: 0, max: 1 }}
            disabled={loading}
            fullWidth
          />
          <FormControl size="small" fullWidth>
            <InputLabel>避障策略</InputLabel>
            <Select
              label="避障策略"
              value={avoidMethod}
              onChange={(event) => setAvoidMethod(Number(event.target.value))}
              disabled={loading}
            >
              <MenuItem value={0}>停障等待</MenuItem>
              <MenuItem value={1}>预留避障</MenuItem>
              <MenuItem value={3}>预留重规划</MenuItem>
            </Select>
          </FormControl>
        </Stack>

        <Button
          variant="contained"
          startIcon={<Add />}
          onClick={handleCreateEdge}
          disabled={loading || !canCreate}
          fullWidth
        >
          添加边
        </Button>
      </Stack>

      <Divider sx={{ my: 1.5 }} />

      <Box sx={{ maxHeight: 440, overflow: 'auto', border: '1px solid', borderColor: 'divider', borderRadius: 1 }}>
        {edges.length === 0 ? (
          <Box sx={{ p: 2, textAlign: 'center', color: 'text.secondary' }}>
            <Typography variant="body2">当前地图还没有拓扑边</Typography>
          </Box>
        ) : (
          <List dense disablePadding>
            {edges.map((edge) => (
              <ListItem
                key={edge.name}
                secondaryAction={
                  <Tooltip title="删除边">
                    <IconButton
                      edge="end"
                      size="small"
                      color="error"
                      onClick={() => onDeleteEdge(edge.name)}
                      disabled={loading}
                    >
                      <Delete fontSize="small" />
                    </IconButton>
                  </Tooltip>
                }
              >
                <ListItemText
                  primary={edge.name}
                  secondary={`${edge.start_node} -> ${edge.end_node} / ${edge.length.toFixed(2)}m / v ${edge.speed.toFixed(2)}`}
                  primaryTypographyProps={{ fontFamily: 'monospace', fontSize: '0.875rem' }}
                  secondaryTypographyProps={{ fontFamily: 'monospace', fontSize: '0.75rem' }}
                />
              </ListItem>
            ))}
          </List>
        )}
      </Box>
    </Paper>
  );
};

export default EdgePanel;
