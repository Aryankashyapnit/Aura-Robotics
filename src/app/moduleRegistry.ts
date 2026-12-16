import {
  Activity,
  Bot,
  Box,
  Brain,
  Camera,
  Compass,
  FlaskConical,
  Layers,
  Play,
  Settings,
} from 'lucide-react';
import type { ComponentType } from 'react';
import type { ModuleId } from '@/types/robotics';

export const WORKSTATION_MODULES: {
  id: ModuleId;
  label: string;
  shortLabel: string;
  icon: ComponentType<{ className?: string }>;
}[] = [
  { id: 'overview', label: 'Overview', shortLabel: 'Overview', icon: Compass },
  { id: 'studio', label: 'Robot Studio', shortLabel: 'Studio', icon: Bot },
  { id: 'anatomy', label: 'Anatomy Lab', shortLabel: 'Anatomy', icon: Layers },
  { id: 'motion', label: 'Motion Lab', shortLabel: 'Motion', icon: Play },
  { id: 'physics', label: 'Physics Lab', shortLabel: 'Physics', icon: Box },
  { id: 'vision', label: 'Vision Lab', shortLabel: 'Vision', icon: Camera },
  { id: 'mission-control', label: 'AI Mission Control', shortLabel: 'Mission', icon: Brain },
  { id: 'training', label: 'Training Lab', shortLabel: 'Training', icon: FlaskConical },
  { id: 'telemetry', label: 'Telemetry', shortLabel: 'Telemetry', icon: Activity },
  { id: 'settings', label: 'Settings', shortLabel: 'Settings', icon: Settings },
];
