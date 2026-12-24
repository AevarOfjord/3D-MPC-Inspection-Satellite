import { Suspense } from 'react';
import { Text } from '@react-three/drei';
// Text downloads its font from a CDN unless it gets one, and suspends until it
// has it. Shipping the font keeps the labels, and the scene, working offline.
import labelFontUrl from '@fontsource/inter/files/inter-latin-500-normal.woff?url';

type Vec3 = [number, number, number];

const FACES: { label: string; position: Vec3; rotation: Vec3 }[] = [
  { label: '+X', position: [0.155, 0, 0], rotation: [0, Math.PI / 2, 0] },
  { label: '-X', position: [-0.155, 0, 0], rotation: [0, -Math.PI / 2, 0] },
  { label: '+Y', position: [0, 0.155, 0], rotation: [-Math.PI / 2, 0, 0] },
  { label: '-Y', position: [0, -0.155, 0], rotation: [Math.PI / 2, 0, 0] },
  { label: '+Z', position: [0, 0, 0.155], rotation: [0, 0, 0] },
  { label: '-Z', position: [0, 0, -0.155], rotation: [0, Math.PI, 0] },
];

/** Axis names on the six faces of the 0.3 m satellite cube. */
export function AxisFaceLabels() {
  return (
    <Suspense fallback={null}>
      {FACES.map(({ label, position, rotation }) => (
        <Text
          key={label}
          font={labelFontUrl}
          position={position}
          rotation={rotation}
          fontSize={0.055}
          color="#ffffff"
          anchorX="center"
          anchorY="middle"
        >
          {label}
        </Text>
      ))}
    </Suspense>
  );
}
