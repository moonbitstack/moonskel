/* moonskel site controls: theme, timezone, language, scrollbars, brand easter egg. */
(() => {
  const html = document.documentElement;
  const body = document.body;
  const THEME_KEY = "ms-theme";
  const TZ_KEY = "ms-tz";
  const LOCALE_KEY = "ms-locale";

  const store = {
    get(key) {
      try { return sessionStorage.getItem(key); } catch (err) { return null; }
    },
    set(key, value) {
      try { sessionStorage.setItem(key, value); } catch (err) { /* private mode */ }
    },
  };

  /* ---------- language (first visit: browser preference, zh* or en*) ---------- */
  const I18N = {
    en: {
      "nav.home": "Home", "nav.guide": "Guide", "nav.api": "API", "nav.lab": "Lab",
      "tools.label": "Page settings",
      "set.title": "Paper & ink",
      "set.sub": "Saved for this visit only.",
      "set.theme": "Theme",
      "theme.system": "System", "theme.light": "Light", "theme.dark": "Dark", "theme.scheduled": "Scheduled",
      "set.tz": "Time zone",
      "set.lang": "Language",
      "gh.label": "moonskel on GitHub",
      "settings.close": "Close settings",
    },
    zh: {
      "nav.home": "首页", "nav.guide": "指南", "nav.api": "API", "nav.lab": "演示",
      "tools.label": "页面设置",
      "set.title": "纸与墨",
      "set.sub": "仅在本次访问内保存。",
      "set.theme": "主题",
      "theme.system": "跟随系统", "theme.light": "浅色", "theme.dark": "深色", "theme.scheduled": "定时",
      "set.tz": "时区",
      "set.lang": "语言",
      "gh.label": "GitHub 上的 moonskel",
      "settings.close": "关闭设置",
    },
  };

  function detectLocale() {
    const saved = store.get(LOCALE_KEY);
    if (saved === "zh" || saved === "en") return saved;
    const query = new URLSearchParams(location.search).get("lang");
    if (query === "zh" || query === "en") return query;
    const langs = navigator.languages && navigator.languages.length ? navigator.languages : [navigator.language || "en"];
    const first = String(langs[0] || "en").toLowerCase();
    return first.startsWith("zh") ? "zh" : "en";
  }

  function applyLocale(locale) {
    const dict = I18N[locale] || I18N.en;
    html.lang = locale === "zh" ? "zh-Hans" : "en";
    html.dataset.locale = locale;
    document.querySelectorAll("[data-i18n]").forEach((el) => {
      const key = el.getAttribute("data-i18n");
      if (dict[key]) el.textContent = dict[key];
    });
    document.querySelectorAll("[data-i18n-aria]").forEach((el) => {
      const key = el.getAttribute("data-i18n-aria");
      if (dict[key]) el.setAttribute("aria-label", dict[key]);
    });
    document.querySelectorAll("[data-locale-btn]").forEach((btn) => {
      btn.setAttribute("aria-pressed", btn.getAttribute("data-locale-btn") === locale ? "true" : "false");
    });
  }

  /* ---------- four-state theme with an IANA timezone ---------- */
  const media = window.matchMedia ? window.matchMedia("(prefers-color-scheme: dark)") : { matches: false, addEventListener() {} };

  function browserTz() {
    try { return Intl.DateTimeFormat().resolvedOptions().timeZone || "UTC"; } catch (err) { return "UTC"; }
  }

  function isDark(pref, tz) {
    if (pref === "dark") return true;
    if (pref === "light") return false;
    if (pref === "scheduled") {
      try {
        const hour = Number(new Intl.DateTimeFormat("en-GB", { timeZone: tz, hour: "2-digit", hour12: false }).format(new Date()));
        return hour < 7 || hour >= 19;
      } catch (err) {
        const h = new Date().getHours();
        return h < 7 || h >= 19;
      }
    }
    return !!media.matches;
  }

  function currentPref() {
    const v = store.get(THEME_KEY);
    if (v === "light" || v === "dark" || v === "scheduled") return v;
    const q = new URLSearchParams(location.search).get("theme");
    return q === "light" || q === "dark" || q === "scheduled" ? q : "system";
  }

  function currentTz() {
    const v = store.get(TZ_KEY);
    return v || browserTz();
  }

  function applyTheme() {
    const pref = currentPref();
    const tz = currentTz();
    const dark = isDark(pref, tz);
    html.dataset.theme = dark ? "dark" : "light";
    html.dataset.themePref = pref;
    document.querySelectorAll("[data-theme-btn]").forEach((btn) => {
      btn.setAttribute("aria-pressed", btn.getAttribute("data-theme-btn") === pref ? "true" : "false");
    });
  }

  function fillTimezones() {
    const sel = document.getElementById("tz-select");
    if (!sel) return;
    let zones = [];
    try {
      if (typeof Intl.supportedValuesOf === "function") zones = Intl.supportedValuesOf("timeZone");
    } catch (err) { zones = []; }
    if (!zones.length) {
      zones = ["UTC", "America/Los_Angeles", "America/New_York", "Europe/London", "Europe/Berlin", "Asia/Shanghai", "Asia/Tokyo", "Australia/Sydney"];
    }
    const cur = currentTz();
    if (cur && !zones.includes(cur)) zones = [cur, ...zones];
    sel.textContent = "";
    zones.forEach((zone) => {
      const opt = document.createElement("option");
      opt.value = zone;
      opt.textContent = zone.replaceAll("_", " ");
      sel.appendChild(opt);
    });
    sel.value = cur;
  }

  function initSettings() {
    const btn = document.getElementById("settings-btn");
    const panel = document.getElementById("settings");
    if (!btn || !panel) return;

    fillTimezones();
    applyTheme();

    btn.addEventListener("click", () => {
      const open = panel.hidden;
      panel.hidden = !open;
      btn.setAttribute("aria-expanded", open ? "true" : "false");
      if (open) {
        const first = panel.querySelector("button, select");
        if (first) first.focus();
      }
    });

    document.addEventListener("pointerdown", (e) => {
      if (panel.hidden) return;
      const t = e.target;
      if (t && t.closest && (t.closest("#settings") || t.closest("#settings-btn"))) return;
      panel.hidden = true;
      btn.setAttribute("aria-expanded", "false");
    });

    document.addEventListener("keydown", (e) => {
      if (e.key === "Escape" && !panel.hidden) {
        panel.hidden = true;
        btn.setAttribute("aria-expanded", "false");
        btn.focus();
      }
    });

    panel.querySelectorAll("[data-theme-btn]").forEach((b) => {
      b.addEventListener("click", () => {
        store.set(THEME_KEY, b.getAttribute("data-theme-btn"));
        applyTheme();
      });
    });

    const tzSel = document.getElementById("tz-select");
    if (tzSel) {
      tzSel.addEventListener("change", () => {
        store.set(TZ_KEY, tzSel.value);
        applyTheme();
      });
    }

    panel.querySelectorAll("[data-locale-btn]").forEach((b) => {
      b.addEventListener("click", () => {
        const loc = b.getAttribute("data-locale-btn");
        store.set(LOCALE_KEY, loc);
        applyLocale(loc);
      });
    });

    if (typeof media.addEventListener === "function") media.addEventListener("change", applyTheme);
    window.setInterval(applyTheme, 20000);
  }

  /* ---------- scrollbar mark: hide the thumb while the sheet is at the top ---------- */
  function markAtTop() {
    html.classList.toggle("at-top", window.scrollY === 0);
  }
  window.addEventListener("scroll", markAtTop, { passive: true });
  markAtTop();

  /* ---------- selection & dragging guards ---------- */
  const isField = (el) => !!el && (el.tagName === "INPUT" || el.tagName === "TEXTAREA" || el.isContentEditable);

  document.addEventListener("dragstart", (e) => {
    const t = e.target;
    if (t && t.closest && t.closest("img, svg, canvas, a")) e.preventDefault();
  });

  document.addEventListener("keydown", (e) => {
    if (!((e.ctrlKey || e.metaKey) && !e.altKey && String(e.key).toLowerCase() === "a")) return;
    const t = e.target;
    if (isField(t)) return;
    const sel = window.getSelection && window.getSelection();
    let pre = t && t.closest ? t.closest("pre") : null;
    if (!pre && sel && sel.anchorNode) {
      const node = sel.anchorNode.nodeType === 1 ? sel.anchorNode : sel.anchorNode.parentElement;
      pre = node && node.closest ? node.closest("pre") : null;
    }
    if (pre) {
      e.preventDefault();
      const range = document.createRange();
      range.selectNodeContents(pre);
      if (sel) {
        sel.removeAllRanges();
        sel.addRange(range);
      }
    } else {
      e.preventDefault();
    }
  });

  /* ---------- copy buttons on code plates ---------- */
  document.querySelectorAll("[data-copy]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const target = document.getElementById(btn.getAttribute("data-copy"));
      if (!target) return;
      const text = target.textContent || "";
      const done = (label) => {
        const old = btn.textContent;
        btn.textContent = label;
        window.setTimeout(() => { btn.textContent = old; }, 1300);
      };
      try {
        await navigator.clipboard.writeText(text);
        done("Copied");
      } catch (err) {
        const range = document.createRange();
        range.selectNodeContents(target);
        const sel = window.getSelection();
        if (sel) {
          sel.removeAllRanges();
          sel.addRange(range);
        }
        done("Selected");
      }
    });
  });

  /* ---------- brand mark: hub by default, four-node chain on one load in twenty ---------- */
  function initMark() {
    const q = new URLSearchParams(location.search);
    const forced = q.get("mark");
    const chain = forced === "chain" || (forced !== "hub" && Math.random() < 0.05);
    body.dataset.mark = chain ? "chain" : "hub";
    document.querySelectorAll("img.brand-mark").forEach((img) => {
      const next = img.getAttribute(chain ? "data-src-chain" : "data-src-hub") || img.getAttribute("src");
      if (next) img.src = next;
      const holder = img.closest("a") || img.parentElement;
      if (holder) holder.title = chain ? "Four-Node Chain — you cut the rare 5% mark" : "moonskel";
    });
  }

  /* ---------- boot ---------- */
  const start = () => {
    applyLocale(detectLocale());
    initSettings();
    initMark();
  };
  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", start);
  else start();
})();
