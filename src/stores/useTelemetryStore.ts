import { create } from 'zustand';
import type { ConsoleEvent, TelemetrySample } from '@/types/robotics';

const MAX_TELEMETRY_SAMPLES = 360;
const MAX_CONSOLE_EVENTS = 150;

interface TelemetryState {
  samples: TelemetrySample[];
  latest: TelemetrySample | null;
  paused: boolean;
  sessionRecording: boolean;
  recordedSamples: TelemetrySample[];
  events: ConsoleEvent[];

  pushSample: (sample: TelemetrySample) => void;
  setPaused: (paused: boolean) => void;
  clearHistory: () => void;
  toggleSessionRecording: () => void;
  logEvent: (level: ConsoleEvent['level'], source: string, message: string) => void;
  clearEvents: () => void;
}

export const useTelemetryStore = create<TelemetryState>((set, get) => ({
  samples: [],
  latest: null,
  paused: false,
  sessionRecording: false,
  recordedSamples: [],
  events: [
    {
      id: 'evt_boot',
      timestamp: new Date().toLocaleTimeString(),
      level: 'info',
      source: 'SYSTEM',
      message: 'AURA Robotics Workstation initialized (AURA MK-02 conceptual model, 35 DOF).',
    },
  ],

  pushSample: (sample) => {
    if (get().paused) return;
    set((state) => {
      const next =
        state.samples.length >= MAX_TELEMETRY_SAMPLES
          ? [...state.samples.slice(state.samples.length - MAX_TELEMETRY_SAMPLES + 1), sample]
          : [...state.samples, sample];
      return {
        samples: next,
        latest: sample,
        recordedSamples: state.sessionRecording
          ? [...state.recordedSamples.slice(-1999), sample]
          : state.recordedSamples,
      };
    });
  },

  setPaused: (paused) => set({ paused }),

  clearHistory: () => set({ samples: [], latest: null, recordedSamples: [] }),

  toggleSessionRecording: () =>
    set((s) => ({
      sessionRecording: !s.sessionRecording,
      recordedSamples: !s.sessionRecording ? [] : s.recordedSamples,
    })),

  logEvent: (level, source, message) => {
    const evt: ConsoleEvent = {
      id: `evt_${Date.now()}_${Math.random().toString(36).slice(2, 6)}`,
      timestamp: new Date().toLocaleTimeString(),
      level,
      source,
      message,
    };
    set((s) => ({
      events: [evt, ...s.events].slice(0, MAX_CONSOLE_EVENTS),
    }));
  },

  clearEvents: () => set({ events: [] }),
}));
