import { expect, test, type Page } from '@playwright/test';

function attachErrorGuards(page: Page) {
  const pageErrors: string[] = [];
  const consoleErrors: string[] = [];
  const failedRequests: string[] = [];
  page.on('pageerror', (err) => pageErrors.push(err.message));
  page.on('console', (msg) => {
    if (msg.type() === 'error') consoleErrors.push(msg.text());
  });
  page.on('response', (res) => {
    if (res.status() >= 400) failedRequests.push(`${res.status()} ${res.url()}`);
  });
  return { pageErrors, consoleErrors, failedRequests };
}

test.describe('AURA Robotics Workstation E2E Workflows', () => {
  test('Studio articulation, Anatomy exploded view, and Motion IK/playback work error-free', async ({
    page,
  }) => {
    const { pageErrors, consoleErrors, failedRequests } = attachErrorGuards(page);
    await page.goto('/');

    await expect(page.getByText('AURA ROBOTICS')).toBeVisible();
    await expect(page.getByTestId('robot-viewport')).toBeVisible();
    await expect(page.locator('canvas').first()).toBeVisible();

    // Robot Studio & Joint Slider Interaction
    await page.getByTestId('nav-studio').click();
    const shoulderInput = page.getByTestId('joint-slider-j_r_shoulder_pitch-number');
    await expect(shoulderInput).toBeVisible();
    await shoulderInput.fill('-85');
    await shoulderInput.blur();

    // Anatomy Lab Exploded View & Exact 0% Restoration
    await page.getByTestId('nav-anatomy').click();
    const explodeNumber = page.getByTestId('anatomy-explode-slider-number');
    await explodeNumber.fill('75');
    await explodeNumber.blur();
    await expect(explodeNumber).toHaveValue('75');
    await page.getByTestId('anatomy-assemble-btn').click();
    await expect(explodeNumber).toHaveValue('0');

    // Motion Lab IK Solve & Playback
    await page.getByTestId('nav-motion').click();
    await page.getByTestId('ik-solve-btn').click();
    await expect(page.getByText(/Target Error/i)).toBeVisible();
    await page.getByTestId('motion-play-btn').click();
    await page.waitForTimeout(250);
    await page.getByTestId('motion-play-btn').click();

    expect(failedRequests).toEqual([]);
    expect(pageErrors).toEqual([]);
    expect(consoleErrors).toEqual([]);
  });

  test('Physics playground and Vision head camera feed work cleanly', async ({ page }) => {
    const { pageErrors, consoleErrors, failedRequests } = attachErrorGuards(page);
    await page.goto('/');

    // Physics Lab Spawn, Dynamic Mode Switch & Safe Reset
    await page.getByTestId('nav-physics').click();
    await page.getByTestId('spawn-cube').click();
    await page.getByTestId('mode-dynamic').click();
    await page.waitForTimeout(300);
    await page.getByTestId('physics-reset-btn').click();
    await page.getByTestId('mode-kinematic').click();

    // Vision Lab Head Camera Feed & Frame Capture
    await page.getByTestId('nav-vision').click();
    await expect(page.getByTestId('vision-feed-canvas')).toBeVisible();
    await page.getByTestId('vision-capture-btn').click();
    await expect(page.getByTestId('vision-captured-frame')).toBeVisible();

    expect(failedRequests).toEqual([]);
    expect(pageErrors).toEqual([]);
    expect(consoleErrors).toEqual([]);
  });

  test('AI Mission Control, Training Lab sweep, Telemetry CSV & Project Persistence', async ({
    page,
  }) => {
    const { pageErrors, consoleErrors, failedRequests } = attachErrorGuards(page);
    await page.goto('/');

    // AI Mission Control Supported & Unsupported Commands
    await page.getByTestId('nav-mission-control').click();
    const cmdInput = page.getByTestId('mission-command-input');
    await cmdInput.fill('Reach toward the red cube');
    await page.getByTestId('mission-command-submit').click();
    await expect(page.getByTestId('mission-latest-report')).toContainText('EXECUTED');

    await cmdInput.fill('Walk across the warehouse autonomously');
    await page.getByTestId('mission-command-submit').click();
    await expect(page.getByTestId('mission-latest-report')).toContainText('UNSUPPORTED');

    // Training Lab Real Parameter Sweep
    await page.getByTestId('nav-training').click();
    await page.getByTestId('training-run-sweep').click();
    await expect(page.getByText('12 / 12')).toBeVisible();

    // Telemetry CSV Export
    await page.getByTestId('nav-telemetry').click();
    await expect(page.getByTestId('telemetry-export-csv')).toBeVisible();
    const csvDownload = page.waitForEvent('download');
    await page.getByTestId('telemetry-export-csv').click();
    const csvFile = await csvDownload;
    expect(csvFile.suggestedFilename()).toContain('.csv');

    // Project Persistence Save & JSON Export
    await page.getByTestId('topbar-save-project').click();
    await expect(page.getByText('Saved')).toBeVisible();

    await page.getByTestId('nav-settings').click();
    const projDownload = page.waitForEvent('download');
    await page.getByTestId('project-export-btn').click();
    const projFile = await projDownload;
    expect(projFile.suggestedFilename()).toContain('.aura-project.json');

    expect(failedRequests).toEqual([]);
    expect(pageErrors).toEqual([]);
    expect(consoleErrors).toEqual([]);
  });

  test('renders responsive mobile layout cleanly without horizontal overflow', async ({ page }) => {
    await page.setViewportSize({ width: 390, height: 844 });
    await page.goto('/');
    await expect(page.getByText('AURA ROBOTICS')).toBeVisible();
    await expect(page.getByTestId('robot-viewport')).toBeVisible();
    const hasOverflow = await page.evaluate(
      () => document.documentElement.scrollWidth > window.innerWidth + 2,
    );
    expect(hasOverflow).toBe(false);
  });

  test('displays graceful fallback UI when WebGL is unavailable', async ({ page }) => {
    await page.addInitScript(() => {
      const origGetContext = HTMLCanvasElement.prototype.getContext;
      HTMLCanvasElement.prototype.getContext = function (type: string, ...args: unknown[]) {
        if (type === 'webgl' || type === 'webgl2' || type === 'experimental-webgl') {
          return null;
        }
        return origGetContext.apply(this, [type, ...args] as Parameters<typeof origGetContext>);
      };
    });
    await page.goto('/');
    await expect(page.getByTestId('webgl-fallback')).toBeVisible();
    await expect(
      page.getByText('WebGL 2 Context Unavailable — Safe Engineering Fallback Active'),
    ).toBeVisible();
  });
});
