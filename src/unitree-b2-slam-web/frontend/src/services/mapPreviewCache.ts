import type { VizCloud } from '../types';

interface CachedMapPreview {
  cloud: VizCloud;
  modifiedAt?: number;
}

// 导航页与拓扑编辑页共享静态 PCD；地图版本变化时自动失效。
const cache = new Map<string, CachedMapPreview>();

export function getCachedPreview(mapName: string, modifiedAt?: number): VizCloud | null {
  const entry = cache.get(mapName);
  if (!entry) { return null; }
  if (modifiedAt !== undefined && entry.modifiedAt !== modifiedAt) {
    cache.delete(mapName);
    return null;
  }
  return entry.cloud;
}

export function setCachedPreview(mapName: string, cloud: VizCloud, modifiedAt?: number): void {
  cache.set(mapName, { cloud, modifiedAt });
}

export function clearCachedPreview(mapName: string): void {
  cache.delete(mapName);
}

export function clearAllCachedPreviews(): void {
  cache.clear();
}
