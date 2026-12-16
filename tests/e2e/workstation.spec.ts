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
  test('Studio articulation, Grounded Squat, Anatomy exploded view, Motion IK/playback, and Showcase Mode work error-free', async ({
    page,
  }) => {
    test.setTimeout(180_000);
    const { pageErrors, consoleErrors, failedRequests } = attachErrorGuards(page);
    await page.goto('/');
    await expect(page.getByTestId('viewport-loading')).toBeHidden({ timeout: 35_000 });

    await expect(page.getByText('AURA ROBOTICS')).toBeVisible();
    await expect(page.getByTestId('robot-viewport')).toBeVisible();
    await expect(page.locator('canvas').first()).toBeVisible();

    // Robot Studio, Joint Slider Interaction & Grounded Athletic Squat
    await page.getByTestId('nav-studio').click();
    const shoulderInput = page.getByTestId('joint-slider-j_r_shoulder_pitch-number');
    await expect(shoulderInput).toBeVisible();
    await shoulderInput.fill('-85');
    await shoulderInput.blur();

    await page.getByRole('button', { name: /Athletic Squat/i }).click();
    await page.waitForTimeout(1600);
    await expect(page.getByText('L-FOOT: CONTACT')).toBeVisible();
    await expect(page.getByText('R-FOOT: CONTACT')).toBeVisible();
    await page.getByRole('button', { name: /Neutral \/ Ready/i }).click();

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
    const ikSolveBtn = page.getByTestId('ik-solve-btn');
    await expect(ikSolveBtn).toBeVisible();
    await ikSolveBtn.click();
    await expect(page.getByText(/Target Error/i)).toBeVisible();
    const motionPlayBtn = page.getByTestId('motion-play-btn');
    await motionPlayBtn.scrollIntoViewIfNeeded();
    await motionPlayBtn.click();
    await page.waitForTimeout(250);
    await motionPlayBtn.click();

    // Fullscreen Cinematic Showcase Mode & Instant Clean Exit
    await page.getByTestId('topbar-showcase-btn').click();
    await expect(page.getByTestId('showcase-overlay')).toBeVisible();
    await expect(page.getByTestId('nav-studio')).toBeHidden();
    await page.waitForTimeout(500);
    await page.getByTestId('showcase-exit-btn').click();
    await expect(page.getByTestId('showcase-overlay')).toBeHidden();
    await expect(page.getByTestId('nav-studio')).toBeVisible();

    expect(failedRequests).toEqual([]);
    expect(pageErrors).toEqual([]);
    expect(consoleErrors).toEqual([]);
  });

  test('Pick-and-Place and Physics playground work cleanly', async ({
    page,
  }) => {
    test.setTimeout(180_000);
    const { pageErrors, consoleErrors, failedRequests } = attachErrorGuards(page);
    await page.goto('/');
    await expect(page.getByTestId('viewport-loading')).toBeHidden({ timeout: 35_000 });

    // Motion Lab Collision-Aware Pick-and-Place into Hollow Container
    await page.getByTestId('nav-motion').click();
    await page.getByTestId('manipulation-start-btn').click();
    await expect(page.getByText('SUCCEEDED')).toBeVisible({ timeout: 75_000 });
    await expect(page.getByText(/Verified:.*Target Tote Container/i)).toBeVisible();

    // Physics Lab Spawn, Dynamic Mode Switch & Safe Reset
    await page.getByTestId('nav-physics').click();
    await page.getByTestId('spawn-cube').click();
    await page.getByTestId('mode-dynamic').click();
    await page.waitForTimeout(400);
    await page.getByTestId('physics-reset-btn').click();
    await page.getByTestId('mode-kinematic').click();

    expect(failedRequests).toEqual([]);
    expect(pageErrors).toEqual([]);
    expect(consoleErrors).toEqual([]);
  });

  test('Vision HUD, Mission Control, Training RL sweep, Telemetry CSV & Project Persistence work cleanly', async ({
    page,
  }) => {
    test.setTimeout(180_000);
    const { pageErrors, consoleErrors, failedRequests } = attachErrorGuards(page);
    await page.goto('/');
    await expect(page.getByTestId('viewport-loading')).toBeHidden({ timeout: 35_000 });

    // Vision Lab Head Camera Feed, Image Pixel CV & Frame Capture
    await page.getByTestId('nav-vision').click();
    await expect(page.getByTestId('vision-feed-canvas')).toBeVisible();
    await expect(page.getByText(/Image Pixel CV Detections/i)).toBeVisible();
    await page.getByTestId('vision-capture-btn').click();
    await expect(page.getByTestId('vision-captured-frame')).toBeVisible();

    // AI Mission Control Supported, Stepping, Voice & Autonomous Mission Controls
    await page.getByTestId('nav-mission-control').click();
    await expect(page.getByTestId('voice-mic-btn')).toBeVisible();
    await expect(page.getByTestId('autonomous-mission-btn')).toBeVisible();
    const cmdInput = page.getByTestId('mission-command-input');
    await cmdInput.fill('Go to workstation two');
    await page.getByTestId('mission-command-submit').click();
    await expect(page.getByTestId('mission-latest-report')).toContainText('EXECUTED');
    await page.getByTestId('mission-stop-btn').click();
    await page.getByRole('button', { name: /Release/i }).first().click().catch(() => {});

    await cmdInput.fill('Walk across the warehouse autonomously');
    await page.getByTestId('mission-command-submit').click();
    await expect(page.getByTestId('mission-latest-report')).toContainText('UNSUPPORTED');

    // Training Lab Episode, RL Policy Rollouts & Parameter Sweep
    await page.getByTestId('nav-training').click();
    await page.getByTestId('training-run-episode').click();
    await page.getByTestId('training-run-rl').click();
    await expect(page.getByText(/RL Policy Rollouts/i)).toBeVisible();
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
