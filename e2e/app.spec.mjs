import fs from "node:fs";
import path from "node:path";
import { execFileSync } from "node:child_process";
import { fileURLToPath } from "node:url";
import { expect, test } from "@playwright/test";
import { PlaywrightAgent } from "@midscene/web/playwright";

const HERE = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(HERE, "..");
const DOCS = path.join(ROOT, "docs");
const ENGINE = path.join(DOCS, "engine", "moonskel.js");
const CACHE_DIR = path.join(HERE, "cache");
const ORIGIN = "http://moonstack.local";

const MIME = {
  ".html": "text/html; charset=utf-8",
  ".js": "text/javascript; charset=utf-8",
  ".mjs": "text/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".svg": "image/svg+xml",
  ".json": "application/json; charset=utf-8",
  ".txt": "text/plain; charset=utf-8",
  ".wasm": "application/wasm",
  ".png": "image/png",
  ".jpg": "image/jpeg",
  ".jpeg": "image/jpeg",
};

function ensureEngine() {
  if (fs.existsSync(ENGINE) && fs.statSync(ENGINE).size > 0) return;
  execFileSync("moon", ["build", "--target", "js", "--release", "src/examples/browser"], {
    cwd: ROOT,
    stdio: "inherit",
  });
  fs.mkdirSync(path.dirname(ENGINE), { recursive: true });
  fs.copyFileSync(
    path.join(ROOT, "_build", "js", "release", "build", "examples", "browser", "browser.js"),
    ENGINE
  );
}

async function mountStaticDocs(page) {
  await page.route("https://fonts.googleapis.com/**", (route) =>
    route.fulfill({ status: 200, contentType: "text/css; charset=utf-8", body: "" })
  );
  await page.route("https://fonts.gstatic.com/**", (route) =>
    route.fulfill({ status: 200, contentType: "text/css; charset=utf-8", body: "" })
  );
  await page.route(`${ORIGIN}/**`, async (route) => {
    const u = new URL(route.request().url());
    let rel = decodeURIComponent(u.pathname);
    if (rel === "/") rel = "/index.html";
    const full = path.resolve(DOCS, "." + rel);
    if (!full.startsWith(DOCS) || !fs.existsSync(full) || fs.statSync(full).isDirectory()) {
      await route.fulfill({ status: 404, body: "Not found" });
      return;
    }
    const ext = path.extname(full).toLowerCase();
    await route.fulfill({
      status: 200,
      contentType: MIME[ext] || "application/octet-stream",
      body: fs.readFileSync(full),
    });
  });
}

test("black-box user poses marionette and sun, inspects spreads, easter-egg mark, and lab", async ({ page }) => {
  ensureEngine();
  fs.mkdirSync(CACHE_DIR, { recursive: true });
  await mountStaticDocs(page);

  const errors = [];
  page.on("pageerror", (e) => errors.push(`pageerror: ${e.message}`));
  page.on("console", (m) => {
    if (m.type() === "error") errors.push(`console.error: ${m.text()}`);
  });

  // 1. Homepage + 5% chain logo easter egg
  await page.goto(`${ORIGIN}/index.html?mark=chain`);
  await page.waitForLoadState("networkidle");
  await expect(page.locator("body")).toHaveAttribute("data-mark", "chain");
  const logoSrc = await page.locator("header img.brand-mark").getAttribute("src");
  expect(logoSrc).toContain("logo-chain.svg");

  const hasKey = Boolean(process.env.MIDSCENE_MODEL_API_KEY);
  const agent = new PlaywrightAgent(page, {
    cache: {
      id: "moonskel-site",
      cacheDir: CACHE_DIR,
      strategy: hasKey ? "read-write" : "read-only",
    },
    generateReport: false,
    autoPrintReportMsg: false,
  });

  if (hasKey) {
    await agent.aiAssert(
      "The papercraft pop-up book homepage displays Mira the paper dancer inside a blue arched stage with brass brads on her joints and a layered golden paper sun"
    );
  }

  // Drag the paper sun to drive right-arm IK, then reset
  const sunBox = await page.locator("#hero-sun").boundingBox();
  expect(sunBox).not.toBeNull();
  await page.mouse.move(sunBox.x + sunBox.width / 2, sunBox.y + sunBox.height / 2);
  await page.mouse.down();
  await page.mouse.move(sunBox.x + sunBox.width / 2 + 28, sunBox.y + sunBox.height / 2 + 30, { steps: 6 });
  await page.mouse.up();
  await expect(page.locator("#joint-readout")).toContainText("Paper Sun");
  await page.locator("#pose-reset").click();
  await expect(page.locator("#joint-readout")).toContainText("drag a brass brad");

  // Switch to dark mode and inspect Spread I (ROOT legibility) and Spread IV (d2 reach circle clipped)
  await page.locator('[aria-controls="settings"]').click();
  await page.locator('[data-theme-btn="dark"]').click();
  await page.locator(".spread-view").scrollIntoViewIfNeeded();
  await page.waitForTimeout(300);
  if (hasKey) {
    await agent.aiAssert(
      "In dark mode the Spread I spec book page displays a blue arch with a 4-joint white paper bone chain whose ROOT label beneath the arch and BONE 01, BONE 02, TIP labels are clearly legible against the dark espresso paper"
    );
  }

  await agent.aiAct('Click the "IV · d2" spread tab');
  await page.waitForTimeout(250);
  if (hasKey) {
    await agent.aiAssert(
      "Spread IV shows a framed graph-paper card with the two-bone brown arm and the dashed reach arc clipped cleanly inside the graph paper rectangle without spilling outside onto the book spine or caption"
    );
  }

  // 2. Navigate to Lab and test Reach preset framing + live DQS skinning readout
  await page.evaluate(() => window.scrollTo(0, 0));
  await agent.aiAct('Click the "Lab" navigation link');
  await page.waitForURL("**/demo.html");
  await page.waitForLoadState("networkidle");
  await page.locator(".blend-card").scrollIntoViewIfNeeded();
  await page.waitForTimeout(250);
  await page.getByRole("button", { name: "Reach" }).click();
  await page.waitForTimeout(250);
  await expect(page.locator("#blend-val")).toContainText("1.00");
  await expect(page.locator("#dqs-x")).not.toHaveText("—");
  if (hasKey) {
    await agent.aiAssert(
      "The Blend tree card shows the paper arm bent at the elbow reaching upward inside a framed cream cardstock plate with its star tip cleanly visible inside the top border without clipping, and the Reach preset button is highlighted as active"
    );
  }

  // Mobile 390px horizontal overflow check on both pages
  await page.setViewportSize({ width: 390, height: 844 });
  for (const p of ["index.html", "demo.html"]) {
    await page.goto(`${ORIGIN}/${p}`);
    await page.waitForLoadState("networkidle");
    const overflow = await page.evaluate(() => document.documentElement.scrollWidth > window.innerWidth + 1);
    expect(overflow, `${p} overflows horizontally at 390px`).toBe(false);
  }

  expect(errors).toEqual([]);
});
