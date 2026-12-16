/**
 * Safe Vite Dev Server Manager for AURA Robotics
 * - Reuses an already-healthy server on 127.0.0.1:5173 when not restarting.
 * - Safely terminates ONLY stale Node/Vite processes on port 5173 (never Python/MuJoCo).
 * - Cleans up child Vite process on exit to prevent orphaned locks.
 */

import { execSync, spawn } from 'node:child_process';
import process from 'node:process';

const HOST = '127.0.0.1';
const PORT = 5173;
const URL = `http://${HOST}:${PORT}`;
const restartRequested = process.argv.includes('--restart');

async function probeOnce() {
  try {
    const res = await fetch(`${URL}/`, { signal: AbortSignal.timeout(2500) });
    if (!res.ok) return false;
    const body = await res.text();
    return body.includes('AURA') || body.includes('/@vite/client');
  } catch (err) {
    console.error('[dev-server] probe error:', err?.message ?? err);
    return false;
  }
}

async function isServerHealthy() {
  for (let i = 0; i < 3; i++) {
    if (await probeOnce()) return true;
    await new Promise((r) => setTimeout(r, 300));
  }
  return false;
}

function getPortPidsWindows(port) {
  try {
    const out = execSync(
      `powershell.exe -NoProfile -Command "Get-NetTCPConnection -LocalPort ${port} -ErrorAction SilentlyContinue | Select-Object -ExpandProperty OwningProcess -Unique"`,
      { encoding: 'utf8', stdio: ['ignore', 'pipe', 'ignore'] },
    );
    return out
      .split(/\r?\n/)
      .map((s) => Number.parseInt(s.trim(), 10))
      .filter((n) => Number.isInteger(n) && n > 0);
  } catch {
    return [];
  }
}

function isNodeProcessWindows(pid) {
  try {
    const out = execSync(
      `powershell.exe -NoProfile -Command "(Get-Process -Id ${pid} -ErrorAction SilentlyContinue).ProcessName"`,
      { encoding: 'utf8', stdio: ['ignore', 'pipe', 'ignore'] },
    ).trim();
    return out.toLowerCase() === 'node';
  } catch {
    return false;
  }
}

function killNodePid(pid) {
  if (process.platform === 'win32') {
    if (!isNodeProcessWindows(pid)) {
      console.warn(`[dev-server] Skipping PID ${pid}: not a node/Vite process (Python/MuJoCo preserved).`);
      return;
    }
    execSync(`powershell.exe -NoProfile -Command "Stop-Process -Id ${pid} -Force -ErrorAction SilentlyContinue"`, {
      stdio: 'ignore',
    });
  } else {
    try {
      process.kill(pid, 'SIGTERM');
    } catch {
      // ignore
    }
  }
}

async function main() {
  const healthy = await isServerHealthy();

  if (healthy && !restartRequested) {
    console.log(`[dev-server] Healthy AURA Vite dev server already running at ${URL} — reusing.`);
    return;
  }

  if (process.platform === 'win32') {
    const pids = getPortPidsWindows(PORT);
    for (const pid of pids) {
      console.log(`[dev-server] Stopping existing Vite/node PID ${pid} on port ${PORT}...`);
      killNodePid(pid);
    }
    if (pids.length > 0) {
      await new Promise((r) => setTimeout(r, 400));
    }
  }

  console.log(`[dev-server] Starting Vite dev server at ${URL}...`);
  const viteEntry = 'node_modules/vite/bin/vite.js';
  const child = spawn(process.execPath, [viteEntry, '--host', HOST, '--port', String(PORT), '--strictPort'], {
    stdio: 'inherit',
  });

  const shutdown = () => {
    if (!child.killed) {
      child.kill('SIGTERM');
    }
  };
  process.on('SIGINT', shutdown);
  process.on('SIGTERM', shutdown);

  child.on('exit', (code) => {
    process.exit(code ?? 0);
  });
}

main().catch((err) => {
  console.error('[dev-server] Error:', err);
  process.exit(1);
});
