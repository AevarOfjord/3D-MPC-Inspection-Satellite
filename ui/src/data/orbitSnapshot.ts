/**
 * Static orbital scene used by the Viewer and Studio.
 *
 * Target ids and origins must match `_CANONICAL_ORBIT_TARGET_ORIGINS` in
 * `controller/shared/python/mission/runtime_loader.py`, and spans must match
 * `_real_span_for_obj` in `controller/shared/python/mission/mesh_scan.py`.
 * Otherwise playback and scan paths no longer line up with the rendered target.
 */

type Vec3 = [number, number, number];

export interface OrbitSnapshotObject {
  id: string;
  name: string;
  type: 'iss' | 'starlink';
  /** Position in Earth-centred scene coordinates [m]. */
  position_m: Vec3;
  /** Euler XYZ orientation [rad]. */
  orientation?: Vec3;
  /** Rotate `base_axis` toward Earth instead of using `orientation` directly. */
  align_to_earth?: boolean;
  base_axis?: Vec3;
  /** Largest physical dimension of the model [m]. */
  real_span_m?: number;
  visual_scale_boost?: number;
  pivot?: 'center' | 'minY' | 'maxY' | 'centroid' | 'origin';
}

/** Scene units per metre. Telemetry is rendered in metres, so this must be 1. */
export const ORBIT_SCALE = 1;

/** Earth mean radius [m], as in `physics/orbital_config.py`. */
export const EARTH_RADIUS_M = 6_371_000;

export const orbitSnapshot: { objects: OrbitSnapshotObject[] } = {
  objects: [
    {
      id: 'ISS',
      name: 'ISS',
      type: 'iss',
      position_m: [6_799_250, 0, 0],
      real_span_m: 109,
    },
    {
      id: 'STARLINK-1008',
      name: 'Starlink-1008',
      type: 'starlink',
      position_m: [0, 6_854_420, 0],
      real_span_m: 11,
      // Same pivot as the Studio preview, so scan paths align with the model.
      pivot: 'origin',
    },
  ],
};
