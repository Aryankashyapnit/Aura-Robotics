import { defineConfig, devices } from '@playwright/test';

export default defineConfig({
  testDir: './tests/e2e',
  fullyParallel: false,
  retries: 0,
  timeout: 90_000,
  expect: {
    timeout: 30_000,
  },
  use: {
    baseURL: 'http://127.0.0.1:4174',
    trace: 'on-first-retry',
    channel: 'chrome',
    launchOptions: {
      args:
        process.env.CI || process.platform === 'linux'
          ? [
              '--use-gl=angle',
              '--use-angle=swiftshader',
              '--enable-webgl',
              '--enable-unsafe-swiftshader',
              '--disable-gpu-sandbox',
              '--ignore-gpu-blocklist',
            ]
          : ['--enable-webgl', '--ignore-gpu-blocklist'],
    },
  },
  projects: [
    {
      name: 'desktop-chrome',
      use: { ...devices['Desktop Chrome'], viewport: { width: 1440, height: 900 } },
    },
  ],
  webServer: {
    command: 'pnpm exec vite preview --port 4174 --host 127.0.0.1 --strictPort',
    url: 'http://127.0.0.1:4174',
    reuseExistingServer: !process.env.CI,
    timeout: 30_000,
  },
});
