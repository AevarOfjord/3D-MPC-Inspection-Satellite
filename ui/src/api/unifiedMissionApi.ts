import { API_BASE_URL } from '../config/endpoints';
import type { UnifiedMission } from './unifiedMission';

export interface ValidationIssueV2 {
  code: string;
  severity: 'error' | 'warning' | 'info';
  path: string;
  message: string;
  suggestion?: string | null;
}

export interface ValidationReportV2 {
  valid: boolean;
  issues: ValidationIssueV2[];
  summary: {
    errors: number;
    warnings: number;
    info: number;
  };
}

export interface SaveMissionV2Response {
  mission_id: string;
  version: number;
  saved_at: string;
  filename: string;
}

export const unifiedMissionApi = {
  saveMission: async (
    name: string,
    config: UnifiedMission
  ): Promise<SaveMissionV2Response> => {
    const response = await fetch(`${API_BASE_URL}/api/v2/missions`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ name, mission: config }),
    });

    if (!response.ok) {
      const err = await response.json().catch(() => ({ detail: 'Save failed' }));
      throw new Error(err.detail || 'Save failed');
    }
    return response.json();
  },

  validateMission: async (config: UnifiedMission): Promise<ValidationReportV2> => {
    const response = await fetch(`${API_BASE_URL}/api/v2/missions/validate`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(config),
    });
    if (!response.ok) {
      const err = await response.json().catch(() => ({ detail: 'Validation failed' }));
      throw new Error(err.detail || 'Validation failed');
    }
    return response.json();
  },
};
