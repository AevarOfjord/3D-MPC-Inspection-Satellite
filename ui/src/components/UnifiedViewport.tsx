import { lazy, useRef, useCallback, Suspense, useState, useEffect, useMemo } from 'react';
import { Canvas } from '@react-three/fiber';
import { TrackballControls, Stars, GizmoHelper, GizmoViewport } from '@react-three/drei';
import type { TrackballControls as TrackballControlsImpl } from 'three-stdlib';

import { CameraManager } from './CameraManager';
import { CanvasRegistrar } from './CanvasRegistrar';
import { useCameraStore } from '../store/cameraStore';
import { useTelemetryStore } from '../store/telemetryStore';
import { ORBIT_SCALE, EARTH_RADIUS_M } from '../data/orbitSnapshot';
import { ModelBoundary } from './ModelBoundary';
import { LiveObstaclesRender } from './viewport/LiveObstacles';
import { OrbitObjectsLayer, OrbitRingsLayer, EarthLayer } from './viewport/OrbitLayers';

const SatelliteModel = lazy(() =>
  import('./SatelliteModel').then((m) => ({ default: m.SatelliteModel }))
);
const Trajectory = lazy(() => import('./Trajectory').then((m) => ({ default: m.Trajectory })));
const PlannedPath = lazy(() => import('./PlannedPath').then((m) => ({ default: m.PlannedPath })));

// --- Main Unified Viewport ---

interface UnifiedViewportProps {
  viewMode: 'free' | 'chase' | 'top';
}

export function UnifiedViewport({ viewMode }: UnifiedViewportProps) {
  const controlsRef = useRef<TrackballControlsImpl | null>(null);
  const setControls = useCameraStore(s => s.setControls);
  const requestFocus = useCameraStore(s => s.requestFocus);
  const latestTelemetry = useTelemetryStore(s => s.latest);
  const [viewerOrigin, setViewerOrigin] = useState<[number, number, number]>([0, 0, 0]);

  useEffect(() => {
    const frameOrigin = latestTelemetry?.frame_origin;
    const scanPos = latestTelemetry?.scan_object?.position;
    const nextOrigin = (frameOrigin && frameOrigin.length === 3)
      ? frameOrigin
      : (scanPos && scanPos.length === 3 ? scanPos : null);
    if (nextOrigin) {
      setViewerOrigin([nextOrigin[0], nextOrigin[1], nextOrigin[2]]);
    }
  }, [
    latestTelemetry?.frame_origin?.[0],
    latestTelemetry?.frame_origin?.[1],
    latestTelemetry?.frame_origin?.[2],
    latestTelemetry?.scan_object?.position?.[0],
    latestTelemetry?.scan_object?.position?.[1],
    latestTelemetry?.scan_object?.position?.[2],
  ]);
  const initialCameraPosition = [
    EARTH_RADIUS_M * 2.5 * ORBIT_SCALE,
    EARTH_RADIUS_M * 0.9 * ORBIT_SCALE,
    EARTH_RADIUS_M * 0.6 * ORBIT_SCALE,
  ] as [number, number, number];
  const homeFocus = useMemo(() => {
    const viewerTarget = latestTelemetry?.reference_position ?? latestTelemetry?.scan_object?.position;
    if (viewerTarget && viewerTarget.length === 3) {
      return {
        target: [viewerTarget[0], viewerTarget[1], viewerTarget[2]] as [number, number, number],
        distance: Math.max(8 * ORBIT_SCALE, 4),
      };
    }

    return null;
  }, [
    latestTelemetry?.reference_position,
    latestTelemetry?.scan_object?.position,
  ]);

  const handleControlsRef = useCallback((node: TrackballControlsImpl | null) => {
    controlsRef.current = node;
    if (node) {
      setControls(node as any);
    }
  }, [setControls]);

  return (
    <div className="w-full h-full bg-slate-950 relative">
      <Canvas
        shadows
        gl={{ logarithmicDepthBuffer: true }}
        camera={{ position: initialCameraPosition, fov: 45, near: 0.1, far: 2_000_000_000_000 }}
      >
        <CanvasRegistrar />
        <CameraManager mode={viewMode} origin={viewerOrigin} />

        <TrackballControls
          ref={handleControlsRef}
          makeDefault
          enabled
          rotateSpeed={4.0}
        />

        {/* Environment */}
        <color attach="background" args={['#1a2233']} />
        <Stars radius={EARTH_RADIUS_M * 50} depth={EARTH_RADIUS_M * 50} count={5000} factor={4.5} saturation={0} fade speed={1} />
        <ambientLight intensity={1.15} />
        <directionalLight position={[10, 10, 5]} intensity={1.8} castShadow shadow-normalBias={0.02} />
        <hemisphereLight args={['#c4d2ff', '#1b2333', 0.5]} />

        <group position={[
          -viewerOrigin[0] * ORBIT_SCALE,
          -viewerOrigin[1] * ORBIT_SCALE,
          -viewerOrigin[2] * ORBIT_SCALE,
        ]}>
          <EarthLayer />
          <OrbitRingsLayer />
          <OrbitObjectsLayer />
          <LiveObstaclesRender />
          <ModelBoundary>
            <SatelliteModel />
          </ModelBoundary>
        </group>
        {/* Trajectory and PlannedPath rendered with floating origin subtraction to prevent jitter */}
        <Suspense fallback={null}>
          <Trajectory origin={viewerOrigin} />
          <PlannedPath origin={viewerOrigin} />
        </Suspense>

        <GizmoHelper alignment="top-right" margin={[80, 80]}>
          <GizmoViewport axisColors={['red', '#39ff14', '#00f0ff']} labelColor="white" />
        </GizmoHelper>
      </Canvas>

      <button
        type="button"
        className="absolute top-6 right-28 z-20 rounded-md border border-cyan-500/50 bg-slate-900/85 px-3 py-1 text-xs font-semibold uppercase tracking-wide text-cyan-200 transition hover:border-cyan-300 hover:text-white disabled:cursor-not-allowed disabled:opacity-45"
        onClick={() => {
          if (!homeFocus) return;
          requestFocus(homeFocus.target, homeFocus.distance);
        }}
        disabled={!homeFocus}
        title="Home: zoom back to selected object"
      >
        Home
      </button>
    </div>
  );
}
