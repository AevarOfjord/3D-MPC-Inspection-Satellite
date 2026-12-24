import { Overlay } from '../Overlay';
import { TelemetryCharts } from '../TelemetryCharts';
import { UnifiedViewport } from '../UnifiedViewport';

interface ViewerModeViewProps {
  viewMode: 'free' | 'chase' | 'top';
}

export function ViewerModeView({ viewMode }: ViewerModeViewProps) {
  return (
    <div className="flex-1 relative">
      <UnifiedViewport viewMode={viewMode} />
      <Overlay />
      <TelemetryCharts />
    </div>
  );
}
