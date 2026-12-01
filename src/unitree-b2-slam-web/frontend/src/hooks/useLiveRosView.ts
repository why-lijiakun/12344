import { useCallback, useEffect, useRef, useState } from 'react';
import { rosAPI } from '../services/api';
import type { Odometry, Trajectory, VizCloudBundle } from '../types';

export interface LiveRosViewState {
  odometry: Odometry | null;
  trajectory: Trajectory | null;
  clouds: VizCloudBundle | null;
  sourceSessionId: number | null;
  error: string | null;
  resetKey: number;
  reset: () => void;
}

export function useLiveRosView(
  enabled: boolean,
  intervalMs = 700,
  navigationVisualSessionId?: number | null,
): LiveRosViewState {
  const [odometry, setOdometry] = useState<Odometry | null>(null);
  const [trajectory, setTrajectory] = useState<Trajectory | null>(null);
  const [clouds, setClouds] = useState<VizCloudBundle | null>(null);
  const [sourceSessionId, setSourceSessionId] = useState<number | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [resetKey, setResetKey] = useState(0);
  const requestGenerationRef = useRef(0);

  const reset = useCallback(() => {
    requestGenerationRef.current += 1;
    setOdometry(null);
    setTrajectory(null);
    setClouds(null);
    setSourceSessionId(null);
    setError(null);
    setResetKey((value) => value + 1);
  }, []);

  const load = useCallback(async () => {
    const requestGeneration = requestGenerationRef.current;
    const [odomResult, trajectoryResult, cloudResult] = await Promise.allSettled([
      rosAPI.getOdom(navigationVisualSessionId),
      rosAPI.getTrajectory(navigationVisualSessionId),
      rosAPI.getVizCloud(navigationVisualSessionId),
    ]);

    // 切换地图或结束导航后，旧轮询响应不得把已清空的画面重新写回。
    if (requestGeneration !== requestGenerationRef.current) { return; }

    const failed: string[] = [];
    if (odomResult.status === 'fulfilled') {
      setOdometry(odomResult.value.data);
    } else {
      failed.push('odom');
    }

    if (trajectoryResult.status === 'fulfilled') {
      setTrajectory(trajectoryResult.value.data);
    } else {
      failed.push('path');
    }

    if (cloudResult.status === 'fulfilled') {
      setClouds(cloudResult.value.data);
    } else {
      failed.push('viz cloud');
    }

    setSourceSessionId(navigationVisualSessionId ?? null);

    setError(failed.length > 0 ? `实时点云数据不可用：${failed.join(', ')}` : null);
  }, [navigationVisualSessionId]);

  useEffect(() => {
    reset();
    if (!enabled) { return undefined; }
    load();
    const interval = window.setInterval(load, intervalMs);
    return () => window.clearInterval(interval);
  }, [enabled, intervalMs, load, reset]);

  return { odometry, trajectory, clouds, sourceSessionId, error, resetKey, reset };
}
