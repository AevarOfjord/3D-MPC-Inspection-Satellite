import { API_BASE_URL } from '../config/endpoints';

interface UploadResponse {
    status: string;
    path: string;
    filename: string;
}

export const trajectoryApi = {
  uploadObject: async (file: File): Promise<UploadResponse> => {
    const formData = new FormData();
    formData.append('file', file);
    formData.append('filename', file.name);

    const response = await fetch(`${API_BASE_URL}/upload_object`, {
      method: 'POST',
      body: formData,
    });

    if (!response.ok) {
      const err = await response.json().catch(() => ({ detail: 'Upload failed' }));
      throw new Error(err.detail || 'Upload failed');
    }
    return response.json();
  },
};
