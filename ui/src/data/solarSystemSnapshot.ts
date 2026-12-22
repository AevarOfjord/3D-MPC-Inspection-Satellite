/**
 * Static solar system backdrop for the Viewer.
 *
 * Earth is at the scene origin (see `orbitSnapshot.ts`) and the Sun lies on -X.
 * Bodies are lined up along X at their mean orbital distance; this is scenery,
 * not an ephemeris.
 */

import { API_BASE_URL } from '../config/endpoints';
import { EARTH_RADIUS_M, ORBIT_SCALE } from './orbitSnapshot';

export interface SolarSystemBody {
  id: string;
  name: string;
  type: 'sun' | 'planet' | 'moon';
  /** Mean radius [m]. */
  radius_m: number;
  /** Mean orbital distance from the parent (default: the Sun) [AU]. */
  orbit_au: number;
  parentId?: string;
  glb?: string;
}

/** Scene units per metre; shares the orbital scene's scale. */
export const SOLAR_SCALE = ORBIT_SCALE;

/** Astronomical unit [m]. */
export const AU_M = 149_597_870_700;

const modelUrl = (path: string) =>
  `${API_BASE_URL}/api/models/serve?path=${encodeURIComponent(`assets/model_files/${path}`)}`;

const planet = (name: string, radius_m: number, orbit_au: number): SolarSystemBody => ({
  id: name.toUpperCase(),
  name,
  type: 'planet',
  radius_m,
  orbit_au,
  glb: modelUrl(`Planets/${name}.glb`),
});

export const solarSystemBodies: SolarSystemBody[] = [
  { id: 'SUN', name: 'Sun', type: 'sun', radius_m: 695_700_000, orbit_au: 0 },
  planet('Mercury', 2_439_700, 0.387),
  planet('Venus', 6_051_800, 0.723),
  // Earth itself is drawn by EarthLayer, so it has no model here.
  { id: 'EARTH', name: 'Earth', type: 'planet', radius_m: EARTH_RADIUS_M, orbit_au: 1 },
  {
    id: 'MOON',
    name: 'Moon',
    type: 'moon',
    radius_m: 1_737_400,
    orbit_au: 384_400_000 / AU_M,
    parentId: 'EARTH',
    glb: modelUrl('Moon/Moon.glb'),
  },
  planet('Mars', 3_389_500, 1.524),
  planet('Jupiter', 69_911_000, 5.203),
  planet('Saturn', 58_232_000, 9.537),
  planet('Uranus', 25_362_000, 19.191),
  planet('Neptune', 24_622_000, 30.069),
];

export function getSolarBodyPosition(body: SolarSystemBody): [number, number, number] {
  const parent = solarSystemBodies.find((candidate) => candidate.id === body.parentId);
  const originX = parent ? getSolarBodyPosition(parent)[0] : -AU_M * SOLAR_SCALE;
  return [originX + body.orbit_au * AU_M * SOLAR_SCALE, 0, 0];
}
