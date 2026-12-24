import { describe, expect, it } from 'vitest';

import { isErrorLine, isWarningLine } from '../../src/utils/runnerLog';

describe('runner console lines', () => {
  it.each([
    'Final Pos Error:   0.001 m (tolerance: <0.100m)',
    'Final Ang Error:   0.01\u00b0 (tolerance: <2.0\u00b0)',
    'Final Position Error: 0.0010 m',
    'POS ERR: 0.000m     | Vec: [x:0, y:0, z:0]mm',
    'Final position error (magnitude): 0.0010 m',
  ])('does not count a reported result as an error: %s', (line) => {
    expect(isErrorLine(line)).toBe(false);
  });

  it.each([
    'Traceback (most recent call last):',
    'ValueError: bad mission',
    '>>> Error starting simulation: boom',
    '2026-12-24 21:29:35 ERROR solver stopped',
    'Configuration validation failed: x',
  ])('counts a failure as an error: %s', (line) => {
    expect(isErrorLine(line)).toBe(true);
  });

  it('spots warnings', () => {
    expect(isWarningLine('Warning: duration is too short')).toBe(true);
    expect(isWarningLine('Simulation closed.')).toBe(false);
  });
});
