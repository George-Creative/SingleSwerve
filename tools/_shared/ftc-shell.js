/* ==========================================================================
   FTC Engineering Toolbox — shadcn/ui Navigation Shell, Theme & Sonner Toast
   Classic script (non-module) for 100% file:// compatibility
   ========================================================================== */
(function () {
  const THEME_KEY = "ftc_suite_theme_v1";
  const FX_KEY = "ftc_suite_fx_v1";

  const TOOLS = [
    { id: "home",          label: "總覽",         path: "index.html" },
    { id: "pidf",          label: "飛輪 PIDF",     path: "pidf-autotuner/index.html" },
    { id: "swerve",        label: "Swerve 自動",   path: "swerve-pidf-autotuner/index.html" },
    { id: "swerve-manual", label: "Swerve 手動",   path: "swerve-pidf-manual/index.html" },
    { id: "shooter",       label: "射球查表",      path: "shooter-lookup-tuner/index.html" },
    { id: "telemetry",     label: "遙測錄製",      path: "telemetry-recorder/index.html" }
  ];

  const TOOL_COLORS = {
    home:          { hex: "#38bdf8", rgb: "56, 189, 248",  lightRgb: "2, 132, 199" },
    pidf:          { hex: "#22c55e", rgb: "34, 197, 94",   lightRgb: "22, 163, 74" },
    swerve:        { hex: "#a78bfa", rgb: "167, 139, 250", lightRgb: "124, 58, 237" },
    "swerve-manual": { hex: "#f472b6", rgb: "244, 114, 182", lightRgb: "219, 39, 119" },
    shooter:       { hex: "#f59e0b", rgb: "245, 158, 11",  lightRgb: "217, 119, 6" },
    telemetry:     { hex: "#38bdf8", rgb: "56, 189, 248",  lightRgb: "2, 132, 199" }
  };

  function applyTheme(theme) {
    if (theme === "light") {
      document.documentElement.setAttribute("data-theme", "light");
    } else {
      document.documentElement.removeAttribute("data-theme");
    }
    try { localStorage.setItem(THEME_KEY, theme); } catch {}
    const btn = document.getElementById("ftcThemeBtn");
    if (btn) btn.textContent = theme === "light" ? "☾ Dark" : "☀ Light";
    window.dispatchEvent(new CustomEvent("ftc-theme-change", { detail: { theme } }));
  }

  let savedTheme = "dark";
  try { savedTheme = localStorage.getItem(THEME_KEY) || "dark"; } catch {}
  if (savedTheme === "light") document.documentElement.setAttribute("data-theme", "light");

  let fxEnabled = true;
  try {
    const savedFx = localStorage.getItem(FX_KEY);
    if (savedFx === "off") fxEnabled = false;
  } catch {}
  document.documentElement.setAttribute("data-fx", fxEnabled ? "on" : "off");

  function updateFxButton() {
    const btn = document.getElementById("ftcFxBtn");
    if (!btn) return;
    btn.classList.toggle("fx-on", fxEnabled);
    btn.innerHTML = `<span class="fx-dot"></span><span>${fxEnabled ? "FX 開" : "FX 關"}</span>`;
    btn.title = fxEnabled ? "點擊關閉動態背景與互動特效" : "點擊開啟動態背景與互動特效";
  }

  function setFxEnabled(next, notify = false) {
    fxEnabled = !!next;
    document.documentElement.setAttribute("data-fx", fxEnabled ? "on" : "off");
    try { localStorage.setItem(FX_KEY, fxEnabled ? "on" : "off"); } catch {}
    updateFxButton();
    if (window.FTCFX && window.FTCFX._syncLoop) window.FTCFX._syncLoop();
    if (notify && window.FTCToast) {
      window.FTCToast.show(fxEnabled ? "已開啟視覺特效" : "已關閉視覺特效（省電模式）", "ok");
    }
  }

  function ensureToastStack() {
    let stack = document.getElementById("toastStack");
    if (!stack) {
      stack = document.createElement("div");
      stack.id = "toastStack";
      stack.className = "toast-stack";
      document.body.appendChild(stack);
    }
    return stack;
  }

  window.FTCToast = {
    show(msg, type = "ok") {
      const stack = ensureToastStack();
      const el = document.createElement("div");
      el.className = `toast ${type}`;
      const icon = type === "err" ? "✕" : (type === "warn" ? "!" : "✓");
      const iconColor = type === "err" ? "var(--red)" : (type === "warn" ? "var(--amber)" : "var(--green)");
      el.innerHTML = `<span style="color:${iconColor}; font-weight:700">${icon}</span><span></span>`;
      el.lastChild.textContent = msg;
      stack.appendChild(el);
      setTimeout(() => {
        el.style.opacity = "0";
        el.style.transition = "opacity 0.2s";
        setTimeout(() => el.remove(), 220);
      }, 2600);
    }
  };

  window.FTCClipboard = {
    async copy(text, okMsg = "已複製到剪貼簿！") {
      try {
        await navigator.clipboard.writeText(text);
        window.FTCToast.show(okMsg, "ok");
      } catch {
        const ta = document.createElement("textarea");
        ta.value = text;
        ta.style.position = "fixed";
        ta.style.opacity = "0";
        document.body.appendChild(ta);
        ta.select();
        document.execCommand("copy");
        ta.remove();
        window.FTCToast.show(okMsg, "ok");
      }
    }
  };

  function mountSuiteNav() {
    const body = document.body;
    if (!body || document.getElementById("ftcSuiteNav")) return;

    const currentTool = body.getAttribute("data-tool") || "home";
    const root = body.getAttribute("data-root") || "./";
    const toolColor = TOOL_COLORS[currentTool] || TOOL_COLORS.home;
    document.documentElement.style.setProperty("--tool-accent", toolColor.hex);
    document.documentElement.style.setProperty("--tool-accent-rgb", toolColor.rgb);

    const nav = document.createElement("nav");
    nav.id = "ftcSuiteNav";
    nav.className = "ftc-suite-nav";

    const linksHtml = TOOLS.map(t => {
      const isActive = t.id === currentTool;
      return `<a class="ftc-nav-link${isActive ? " active" : ""}" href="${root}${t.path}">${t.label}</a>`;
    }).join("");

    nav.innerHTML = `
      <div class="ftc-nav-left">
        <a class="ftc-suite-logo" href="${root}index.html" title="返回 FTC 工具箱首頁">
          <span class="ftc-logo-mark">/</span>
          <span>ftc/tools</span>
        </a>
        <div class="ftc-nav-links">${linksHtml}</div>
      </div>
      <div class="ftc-nav-right">
        <a class="ftc-nav-pill" href="http://192.168.43.1:8001" target="_blank" rel="noopener" title="開啟 Control Hub 上的 Bylazar Panels">
          Panels :8001 ↗
        </a>
        <button id="ftcFxBtn" type="button" class="ftc-nav-pill${fxEnabled ? " fx-on" : ""}">
          <span class="fx-dot"></span><span>${fxEnabled ? "FX 開" : "FX 關"}</span>
        </button>
        <button id="ftcThemeBtn" type="button" class="ftc-nav-pill">
          ${savedTheme === "light" ? "☾ Dark" : "☀ Light"}
        </button>
      </div>
    `;

    body.insertBefore(nav, body.firstChild);

    document.getElementById("ftcThemeBtn").addEventListener("click", () => {
      const isLight = document.documentElement.getAttribute("data-theme") === "light";
      applyTheme(isLight ? "dark" : "light");
    });

    document.getElementById("ftcFxBtn").addEventListener("click", () => {
      setFxEnabled(!fxEnabled, true);
    });

    updateFxButton();
    initEffectsEngine(toolColor);
  }

  /* ==================== INTERACTIVE FX ENGINE ==================== */
  function initEffectsEngine(toolColor) {
    if (document.getElementById("ftcFxBg")) return;

    // 1. Inject Ambient Background (Grid + Aurora + Cursor Glow + Particle Canvas)
    const bg = document.createElement("div");
    bg.id = "ftcFxBg";
    bg.className = "ftc-fx-bg";
    bg.innerHTML = `<div class="ftc-fx-grid"></div><div class="ftc-fx-aurora"></div>`;

    const cursorGlow = document.createElement("div");
    cursorGlow.className = "ftc-fx-cursor-glow";

    const canvas = document.createElement("canvas");
    canvas.id = "ftcFxCanvas";

    document.body.prepend(canvas);
    document.body.prepend(cursorGlow);
    document.body.prepend(bg);

    // 2. Staggered Entrance Reveal
    const revealTargets = document.querySelectorAll(".hero, .section-head, .tool-card, .hud-box, main.workspace .card");
    revealTargets.forEach((el, idx) => {
      el.classList.add("ftc-reveal");
      el.style.setProperty("--reveal-delay", `${Math.min(idx * 25, 200)}ms`);
    });

    // 3. Cursor Tracking (Global Glow + Card Spotlight + Subtle 3D Tilt on .tool-card)
    const mouse = { x: -9999, y: -9999, active: false };
    let activeTiltCard = null;

    window.addEventListener("pointermove", (e) => {
      mouse.x = e.clientX;
      mouse.y = e.clientY;
      mouse.active = true;
      if (!fxEnabled) return;

      document.documentElement.style.setProperty("--mx", `${e.clientX}px`);
      document.documentElement.style.setProperty("--my", `${e.clientY}px`);

      const card = e.target && e.target.closest ? e.target.closest(".tool-card, .card, .hud-box") : null;
      if (card) {
        const rect = card.getBoundingClientRect();
        const cx = e.clientX - rect.left;
        const cy = e.clientY - rect.top;
        card.style.setProperty("--card-x", `${cx}px`);
        card.style.setProperty("--card-y", `${cy}px`);

        if (card.classList.contains("tool-card")) {
          const rx = ((cy / rect.height) - 0.5) * -5.5;
          const ry = ((cx / rect.width) - 0.5) * 5.5;
          card.style.transform = `perspective(900px) rotateX(${rx.toFixed(2)}deg) rotateY(${ry.toFixed(2)}deg) translateY(-3px)`;
          activeTiltCard = card;
        } else if (activeTiltCard) {
          activeTiltCard.style.transform = "";
          activeTiltCard = null;
        }
      } else if (activeTiltCard) {
        activeTiltCard.style.transform = "";
        activeTiltCard = null;
      }
    }, { passive: true });

    window.addEventListener("pointerleave", () => {
      mouse.active = false;
      if (activeTiltCard) {
        activeTiltCard.style.transform = "";
        activeTiltCard = null;
      }
    });

    // 4. Tactile Click Ripple on Buttons & Links + Particle Spark Burst
    document.addEventListener("pointerdown", (e) => {
      if (!fxEnabled) return;
      const btn = e.target && e.target.closest ? e.target.closest("button, .btn-link") : null;
      if (btn && !btn.disabled) {
        const rect = btn.getBoundingClientRect();
        const size = Math.max(rect.width, rect.height) * 0.9;
        const ripple = document.createElement("span");
        ripple.className = "ftc-ripple";
        ripple.style.width = ripple.style.height = `${size}px`;
        ripple.style.left = `${e.clientX - rect.left - size / 2}px`;
        ripple.style.top = `${e.clientY - rect.top - size / 2}px`;
        btn.appendChild(ripple);
        setTimeout(() => ripple.remove(), 580);
      }
      if (window.FTCFX) {
        window.FTCFX.burst(e.clientX, e.clientY, null, btn ? 10 : 5);
      }
    }, { passive: true });

    // 5. Smooth Page Transition on Internal Suite Navigation
    document.addEventListener("click", (e) => {
      if (!fxEnabled || e.metaKey || e.ctrlKey || e.shiftKey || e.altKey || e.button !== 0) return;
      const link = e.target && e.target.closest ? e.target.closest("a.ftc-nav-link, a.ftc-suite-logo, a.btn-link") : null;
      if (!link) return;
      const href = link.getAttribute("href");
      if (!href || link.hasAttribute("download") || link.target === "_blank" || /^https?:|^mailto:|^#/.test(href)) return;
      e.preventDefault();
      document.body.classList.add("ftc-fx-leaving");
      setTimeout(() => { window.location.href = href; }, 140);
    });

    // 6. Lightweight 60fps Telemetry Particle Constellation Canvas
    const ctx = canvas.getContext("2d");
    let width = 0, height = 0, dpr = 1;
    const nodes = [];
    const sparks = [];
    let rafId = null;

    function resizeCanvas() {
      dpr = Math.min(window.devicePixelRatio || 1, 2);
      width = window.innerWidth;
      height = window.innerHeight;
      canvas.width = Math.floor(width * dpr);
      canvas.height = Math.floor(height * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      const targetCount = Math.max(18, Math.min(44, Math.floor((width * height) / 36000)));
      while (nodes.length < targetCount) {
        nodes.push({
          x: Math.random() * width,
          y: Math.random() * height,
          vx: (Math.random() - 0.5) * 0.32,
          vy: (Math.random() - 0.5) * 0.32,
          r: 1.1 + Math.random() * 1.4
        });
      }
      if (nodes.length > targetCount) nodes.length = targetCount;
    }

    function spawnBurst(x, y, customRgb, count = 12) {
      if (!fxEnabled) return;
      const rgb = customRgb || toolColor.rgb;
      for (let i = 0; i < count; i++) {
        const angle = (Math.PI * 2 * i) / count + (Math.random() - 0.5) * 0.45;
        const speed = 1.2 + Math.random() * 2.8;
        sparks.push({
          x, y,
          vx: Math.cos(angle) * speed,
          vy: Math.sin(angle) * speed,
          life: 1,
          decay: 0.025 + Math.random() * 0.02,
          r: 1.4 + Math.random() * 1.8,
          rgb
        });
      }
    }

    function drawFrame() {
      rafId = null;
      if (!fxEnabled || document.hidden) return;

      ctx.clearRect(0, 0, width, height);
      const isLight = document.documentElement.getAttribute("data-theme") === "light";
      const nodeAlpha = isLight ? 0.34 : 0.36;
      const lineAlpha = isLight ? 0.14 : 0.14;
      const rgb = isLight ? (toolColor.lightRgb || toolColor.rgb) : toolColor.rgb;
      const linkDist = 135;

      for (let i = 0; i < nodes.length; i++) {
        const n = nodes[i];
        n.x += n.vx;
        n.y += n.vy;

        if (n.x < -10) n.x = width + 10;
        if (n.x > width + 10) n.x = -10;
        if (n.y < -10) n.y = height + 10;
        if (n.y > height + 10) n.y = -10;

        if (mouse.active) {
          const dx = mouse.x - n.x;
          const dy = mouse.y - n.y;
          const dist = Math.hypot(dx, dy);
          if (dist > 1 && dist < 160) {
            const alpha = (1 - dist / 160) * (isLight ? 0.24 : 0.32);
            ctx.beginPath();
            ctx.moveTo(n.x, n.y);
            ctx.lineTo(mouse.x, mouse.y);
            ctx.strokeStyle = `rgba(${rgb}, ${alpha.toFixed(3)})`;
            ctx.lineWidth = 0.85;
            ctx.stroke();
          }
        }

        for (let j = i + 1; j < nodes.length; j++) {
          const m = nodes[j];
          const dist = Math.hypot(n.x - m.x, n.y - m.y);
          if (dist < linkDist) {
            const alpha = (1 - dist / linkDist) * lineAlpha;
            ctx.beginPath();
            ctx.moveTo(n.x, n.y);
            ctx.lineTo(m.x, m.y);
            ctx.strokeStyle = `rgba(${rgb}, ${alpha.toFixed(3)})`;
            ctx.lineWidth = 0.75;
            ctx.stroke();
          }
        }

        ctx.beginPath();
        ctx.arc(n.x, n.y, n.r, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(${rgb}, ${nodeAlpha})`;
        ctx.fill();
      }

      for (let i = sparks.length - 1; i >= 0; i--) {
        const s = sparks[i];
        s.x += s.vx;
        s.y += s.vy;
        s.vx *= 0.94;
        s.vy *= 0.94;
        s.life -= s.decay;
        if (s.life <= 0) {
          sparks.splice(i, 1);
          continue;
        }
        ctx.beginPath();
        ctx.arc(s.x, s.y, s.r * s.life, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(${s.rgb}, ${(s.life * 0.75).toFixed(3)})`;
        ctx.fill();
      }

      rafId = requestAnimationFrame(drawFrame);
    }

    function syncLoop() {
      if (fxEnabled && !document.hidden) {
        if (!rafId) rafId = requestAnimationFrame(drawFrame);
      } else {
        if (rafId) {
          cancelAnimationFrame(rafId);
          rafId = null;
        }
        ctx.clearRect(0, 0, width, height);
      }
    }

    window.addEventListener("resize", resizeCanvas);
    document.addEventListener("visibilitychange", syncLoop);
    resizeCanvas();
    syncLoop();

    window.FTCFX = {
      burst: spawnBurst,
      setEnabled: setFxEnabled,
      isEnabled: () => fxEnabled,
      _syncLoop: syncLoop
    };
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", mountSuiteNav);
  } else {
    mountSuiteNav();
  }
})();
