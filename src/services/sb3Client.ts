export type Sb3TaskId =
  | 'standing_balance'
  | 'controlled_stepping'
  | 'arm_reaching'
  | 'target_tracking'
  | 'object_grasping';

export interface Sb3RewardPoint {
  episode: number;
  timesteps: number;
  reward: number;
  length: number;
}

export interface Sb3TrainingStatus {
  status: 'idle' | 'training' | 'paused' | 'completed' | 'stopped' | 'error';
  task: Sb3TaskId;
  episodeCount: number;
  timesteps: number;
  targetTimesteps: number;
  meanReward: number;
  meanEpLen: number;
  fallCount: number;
  evalSuccessRate: number | null;
  evalMeanReward: number | null;
  evalMeanEeErrorM: number | null;
  checkpointPath: string | null;
  deployedTask: Sb3TaskId | null;
  error: string | null;
  cpuPercent: number;
  ramMb: number;
  rewardHistory: Sb3RewardPoint[];
}

export interface Sb3EvalResult {
  ok: boolean;
  task?: Sb3TaskId;
  checkpoint?: string;
  episodes?: number;
  evalMeanReward?: number;
  evalSuccessRate?: number;
  evalFallCount?: number;
  evalMeanEeErrorM?: number;
  error?: string;
}

const DEFAULT_BASE_URL = 'http://127.0.0.1:8765';

async function postJson<T>(path: string, body: unknown = {}): Promise<T> {
  const res = await fetch(`${DEFAULT_BASE_URL}${path}`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  });
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  return (await res.json()) as T;
}

export async function fetchSb3Status(): Promise<Sb3TrainingStatus> {
  const res = await fetch(`${DEFAULT_BASE_URL}/api/rl/train/status`);
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  return (await res.json()) as Sb3TrainingStatus;
}

export async function startSb3Training(params: {
  task: Sb3TaskId;
  total_timesteps: number;
  learning_rate: number;
  batch_size: number;
  seed: number;
  max_steps: number;
  resume_checkpoint?: string;
}): Promise<Sb3TrainingStatus> {
  return postJson<Sb3TrainingStatus>('/api/rl/train/start', params);
}

export async function pauseSb3Training(): Promise<Sb3TrainingStatus> {
  return postJson<Sb3TrainingStatus>('/api/rl/train/pause');
}

export async function resumeSb3Training(): Promise<Sb3TrainingStatus> {
  return postJson<Sb3TrainingStatus>('/api/rl/train/resume');
}

export async function stopSb3Training(): Promise<Sb3TrainingStatus> {
  return postJson<Sb3TrainingStatus>('/api/rl/train/stop');
}

export async function evaluateSb3Policy(params: {
  task?: Sb3TaskId;
  checkpoint_path?: string;
  n_episodes?: number;
}): Promise<Sb3EvalResult> {
  return postJson<Sb3EvalResult>('/api/rl/evaluate', params);
}

export async function deploySb3Policy(params: {
  task?: Sb3TaskId;
  checkpoint_path?: string;
}): Promise<{ ok: boolean; operating_mode?: string; error?: string }> {
  return postJson('/api/rl/deploy', params);
}

export async function setBackendOperatingMode(
  mode: 'kinematic' | 'dynamic' | 'policy_execution',
): Promise<{ operating_mode: string }> {
  return postJson('/api/sim/mode', { mode });
}
