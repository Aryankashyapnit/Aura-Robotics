import type { PoseMap } from '@/types/robotics';

export type BackendConnectionState = 'disconnected' | 'connecting' | 'connected' | 'error';

export interface BackendStateMessage {
  type: 'joint_state';
  simTime: number;
  physicsHz: number;
  engine: 'mujoco' | 'python_kinematic';
  jointCount?: number;
  angles: PoseMap;
  velocities?: PoseMap;
  torques?: PoseMap;
  footContacts?: { left: boolean; right: boolean };
  footForcesN?: { left: number; right: number };
  comWorld?: [number, number, number];
  rootPosition?: [number, number, number];
  rootQuaternion?: [number, number, number, number];
  cubePosition?: [number, number, number];
  fallDetected?: boolean;
  operatingMode?: 'kinematic' | 'dynamic' | 'policy_execution';
}

export type BridgeListener = (msg: BackendStateMessage) => void;
export type StatusListener = (status: BackendConnectionState, detail?: string) => void;

/**
 * Optional WebSocket client connecting to the optional Python FastAPI / MuJoCo backend.
 * The browser workstation remains 100% functional without this backend.
 */
class OptionalSimulationBridge {
  private ws: WebSocket | null = null;
  private status: BackendConnectionState = 'disconnected';
  private listeners = new Set<BridgeListener>();
  private statusListeners = new Set<StatusListener>();

  getStatus(): BackendConnectionState {
    return this.status;
  }

  private setStatus(status: BackendConnectionState, detail?: string) {
    this.status = status;
    for (const cb of this.statusListeners) cb(status, detail);
  }

  subscribeState(cb: BridgeListener): () => void {
    this.listeners.add(cb);
    return () => this.listeners.delete(cb);
  }

  subscribeStatus(cb: StatusListener): () => void {
    this.statusListeners.add(cb);
    return () => this.statusListeners.delete(cb);
  }

  connect(url = 'ws://localhost:8765/ws/sim'): void {
    this.disconnect();
    try {
      this.setStatus('connecting', url);
      const socket = new WebSocket(url);
      this.ws = socket;

      socket.onopen = () => {
        this.setStatus('connected', url);
      };

      socket.onmessage = (evt) => {
        try {
          const parsed = JSON.parse(String(evt.data)) as BackendStateMessage;
          if (parsed.type === 'joint_state' && parsed.angles) {
            for (const cb of this.listeners) cb(parsed);
          }
        } catch {
          // Ignore malformed frames cleanly
        }
      };

      socket.onerror = () => {
        this.setStatus('error', 'Backend WebSocket unreachable. Browser mode remains active.');
      };

      socket.onclose = () => {
        if (this.ws === socket) {
          this.ws = null;
          this.setStatus('disconnected');
        }
      };
    } catch (err) {
      this.setStatus('error', err instanceof Error ? err.message : 'Failed to open WebSocket');
    }
  }

  sendControlTargets(angles: PoseMap): boolean {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return false;
    this.ws.send(JSON.stringify({ type: 'set_targets', angles }));
    return true;
  }

  sendReset(): boolean {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return false;
    this.ws.send(JSON.stringify({ type: 'reset' }));
    return true;
  }

  disconnect(): void {
    if (this.ws) {
      this.ws.close();
      this.ws = null;
    }
    this.setStatus('disconnected');
  }
}

export const backendBridge = new OptionalSimulationBridge();
