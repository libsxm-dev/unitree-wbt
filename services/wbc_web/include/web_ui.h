#pragma once
// Single-page HTML/CSS/JS teleop console for wbc_web (no external CDN dependencies).
// Uses relative paths for APIs and streams to support both HTTP and HTTPS on the same port.

namespace wbc::web {

inline const char* kIndexHtml = R"HTML(
<!doctype html>
<html lang="zh-CN" data-theme="dark">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>WBC Teleop Console</title>
  <script>
    (function () {
      try {
        var pref = localStorage.getItem("wbc_theme") || "system";
        var resolved = pref === "system"
          ? (window.matchMedia && window.matchMedia("(prefers-color-scheme: light)").matches ? "light" : "dark")
          : pref;
        document.documentElement.setAttribute("data-theme", resolved);
      } catch (_) {}
    })();
  </script>
  <style>
    :root, [data-theme="dark"] {
      --bg-app: #0d1117;
      --bg-topbar: #131922;
      --bg-surface: #161c26;
      --bg-elevated: #1e2633;
      --bg-stage: #090d12;
      --border: #2a3444;
      --border-subtle: #202938;
      --text-primary: #e6edf3;
      --text-secondary: #8b98a8;
      --text-muted: #657282;
      --accent: #2f81f7;
      --accent-hover: #4493f8;
      --accent-soft: rgba(47, 129, 247, 0.14);
      --success: #2ea043;
      --success-soft: rgba(46, 160, 67, 0.16);
      --warning: #d29922;
      --warning-soft: rgba(210, 153, 34, 0.16);
      --danger: #f85149;
      --danger-hover: #ff6a63;
      --danger-soft: rgba(248, 81, 73, 0.16);
      --shadow-sm: 0 1px 2px rgba(0, 0, 0, 0.35);
      --radius-sm: 5px;
      --radius-md: 7px;
      --radius-lg: 9px;
      --topbar-h: 52px;
      --rail-w: 344px;
    }

    [data-theme="light"] {
      --bg-app: #eef1f5;
      --bg-topbar: #ffffff;
      --bg-surface: #ffffff;
      --bg-elevated: #f5f7fa;
      --bg-stage: #dfe4ec;
      --border: #d0d7e2;
      --border-subtle: #e4e8ef;
      --text-primary: #1b222c;
      --text-secondary: #536070;
      --text-muted: #7a8694;
      --accent: #0969da;
      --accent-hover: #0550ae;
      --accent-soft: rgba(9, 105, 218, 0.1);
      --success: #1a7f37;
      --success-soft: rgba(26, 127, 55, 0.12);
      --warning: #9a6700;
      --warning-soft: rgba(154, 103, 0, 0.12);
      --danger: #cf222e;
      --danger-hover: #b81b26;
      --danger-soft: rgba(207, 34, 46, 0.1);
      --shadow-sm: 0 1px 2px rgba(15, 23, 42, 0.08);
    }

    *, *::before, *::after { box-sizing: border-box; }

    html, body {
      margin: 0;
      padding: 0;
      height: 100%;
      width: 100%;
      overflow: hidden;
      background: var(--bg-app);
      color: var(--text-primary);
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC",
        "Microsoft YaHei", "Noto Sans CJK SC", Roboto, Helvetica, Arial, sans-serif;
      font-size: 16px;
      line-height: 1.4;
      -webkit-font-smoothing: antialiased;
    }

    /* ---- Top Status Bar ---- */
    .topbar {
      height: var(--topbar-h);
      background: var(--bg-topbar);
      border-bottom: 1px solid var(--border);
      display: flex;
      align-items: center;
      justify-content: space-between;
      padding: 0 12px;
      gap: 10px;
      user-select: none;
    }

    .brand {
      display: flex;
      align-items: center;
      gap: 8px;
      white-space: nowrap;
      flex-shrink: 0;
    }

    .brand-icon {
      width: 24px;
      height: 24px;
      border-radius: var(--radius-sm);
      background: var(--accent-soft);
      border: 1px solid rgba(47, 129, 247, 0.35);
      display: grid;
      place-items: center;
      color: var(--accent);
    }

    .brand-title {
      font-size: 13.5px;
      font-weight: 600;
      letter-spacing: 0.01em;
    }

    .telemetry {
      display: flex;
      align-items: center;
      gap: 6px;
      min-width: 0;
      overflow: hidden;
    }

    .pill {
      display: inline-flex;
      align-items: center;
      gap: 5px;
      height: 26px;
      padding: 0 8px;
      border-radius: 999px;
      background: var(--bg-elevated);
      border: 1px solid var(--border-subtle);
      color: var(--text-secondary);
      font-size: 11.5px;
      white-space: nowrap;
      font-variant-numeric: tabular-nums;
    }

    .pill strong {
      color: var(--text-primary);
      font-weight: 600;
    }

    .pill.ok { background: var(--success-soft); border-color: rgba(46, 160, 67, 0.35); color: var(--success); }
    .pill.ok strong { color: var(--success); }
    .pill.warn { background: var(--warning-soft); border-color: rgba(210, 153, 34, 0.35); color: var(--warning); }
    .pill.warn strong { color: var(--warning); }
    .pill.rec { background: var(--danger-soft); border-color: rgba(248, 81, 73, 0.45); color: var(--danger); }
    .pill.rec strong { color: var(--danger); }

    .dot {
      width: 7px;
      height: 7px;
      border-radius: 50%;
      background: var(--text-muted);
      flex-shrink: 0;
    }

    .dot.on { background: var(--success); box-shadow: 0 0 6px var(--success); }
    .dot.rec { background: var(--danger); animation: pulse 1.2s ease-in-out infinite; }
    .dot.warn { background: var(--warning); }

    @keyframes pulse {
      0%, 100% { opacity: 1; transform: scale(1); }
      50% { opacity: 0.45; transform: scale(0.85); }
    }

    .mini-bar {
      width: 44px;
      height: 5px;
      border-radius: 999px;
      background: var(--border);
      overflow: hidden;
      flex-shrink: 0;
    }

    .mini-bar > i {
      display: block;
      height: 100%;
      width: 0%;
      background: var(--accent);
      transition: width 0.25s ease, background-color 0.25s ease;
    }

    .mini-bar > i.high { background: var(--warning); }
    .mini-bar > i.crit { background: var(--danger); }

    .theme-seg {
      display: inline-flex;
      background: var(--bg-elevated);
      border: 1px solid var(--border);
      border-radius: var(--radius-sm);
      padding: 2px;
      flex-shrink: 0;
    }

    .theme-seg button {
      min-height: 36px;
      height: 36px;
      padding: 0 12px;
      border: 0;
      border-radius: 3px;
      background: transparent;
      color: var(--text-secondary);
      font-size: 14px;
      font-weight: 500;
      cursor: pointer;
    }

    .theme-seg button.active {
      background: var(--accent);
      color: #fff;
    }

    /* ---- Main Workspace ---- */
    .workspace {
      height: calc(100vh - var(--topbar-h));
      display: flex;
      min-height: 0;
    }

    /* ---- Left Control Rail ---- */
    .rail {
      width: var(--rail-w);
      flex-shrink: 0;
      background: var(--bg-surface);
      border-right: 1px solid var(--border);
      padding: 14px;
      display: flex;
      flex-direction: column;
      gap: 14px;
      height: 100%;
      overflow-y: auto;
      overflow-x: hidden;
      -webkit-overflow-scrolling: touch;
      overscroll-behavior: contain;
    }

    .rail::-webkit-scrollbar { width: 6px; }
    .rail::-webkit-scrollbar-thumb { background: var(--border); border-radius: 99px; }

    .card {
      background: var(--bg-elevated);
      border: 1px solid var(--border-subtle);
      border-radius: var(--radius-md);
      padding: 14px;
      display: flex;
      flex-direction: column;
      gap: 12px;
      box-shadow: var(--shadow-sm);
    }

    .card-hd {
      display: flex;
      align-items: center;
      justify-content: space-between;
      font-size: 14px;
      font-weight: 600;
      letter-spacing: 0.03em;
      text-transform: uppercase;
      color: var(--text-secondary);
    }

    .card-hd .tag {
      font-size: 12.5px;
      font-weight: 500;
      letter-spacing: 0;
      text-transform: none;
      color: var(--text-muted);
      font-variant-numeric: tabular-nums;
    }

    .row {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 10px;
    }

    .row-inline {
      display: flex;
      align-items: center;
      gap: 10px;
    }

    .field {
      display: flex;
      flex-direction: column;
      gap: 6px;
      min-width: 0;
    }

    .field label {
      font-size: 14px;
      color: var(--text-secondary);
      white-space: nowrap;
    }

    select, input[type="number"], input[type="text"] {
      width: 100%;
      min-height: 44px;
      height: 44px;
      padding: 0 12px;
      border-radius: var(--radius-sm);
      border: 1px solid var(--border);
      background: var(--bg-surface);
      color: var(--text-primary);
      font-size: 15px;
      outline: none;
      transition: border-color 0.15s ease;
    }

    select:focus, input:focus {
      border-color: var(--accent);
    }

    .btn {
      min-height: 44px;
      height: 44px;
      padding: 0 14px;
      border-radius: var(--radius-sm);
      border: 1px solid var(--border);
      background: var(--bg-surface);
      color: var(--text-primary);
      font-size: 15px;
      font-weight: 500;
      cursor: pointer;
      display: inline-flex;
      align-items: center;
      justify-content: center;
      gap: 6px;
      white-space: nowrap;
      transition: background-color 0.15s ease, border-color 0.15s ease, opacity 0.15s ease;
    }

    .btn:hover:not(:disabled) {
      background: var(--accent-soft);
      border-color: var(--accent);
    }

    .btn:active:not(:disabled) {
      transform: translateY(1px);
    }

    .btn:disabled {
      opacity: 0.45;
      cursor: not-allowed;
    }

    .btn-primary {
      background: var(--accent);
      border-color: var(--accent);
      color: #fff;
    }

    .btn-primary:hover:not(:disabled) {
      background: var(--accent-hover);
      border-color: var(--accent-hover);
    }

    .btn-danger {
      background: var(--danger);
      border-color: var(--danger);
      color: #fff;
    }

    .btn-danger:hover:not(:disabled) {
      background: var(--danger-hover);
      border-color: var(--danger-hover);
    }

    .btn-rec-active {
      background: var(--danger-soft);
      border-color: var(--danger);
      color: var(--danger);
      font-weight: 600;
    }

    .btn-full { width: 100%; }

    .status-msg {
      font-size: 13.5px;
      line-height: 1.4;
      color: var(--text-secondary);
      word-break: break-all;
      display: -webkit-box;
      -webkit-line-clamp: 2;
      -webkit-box-orient: vertical;
      overflow: hidden;
      min-height: 18px;
    }

    .status-msg.ok { color: var(--success); }
    .status-msg.err { color: var(--danger); }
    .status-msg.warn { color: var(--warning); }

    /* ---- Advanced Settings Drawer ---- */
    details.adv {
      background: var(--bg-elevated);
      border: 1px solid var(--border-subtle);
      border-radius: var(--radius-md);
      box-shadow: var(--shadow-sm);
    }

    details.adv > summary {
      list-style: none;
      cursor: pointer;
      min-height: 44px;
      padding: 10px 14px;
      font-size: 15px;
      font-weight: 600;
      letter-spacing: 0.02em;
      color: var(--text-secondary);
      display: flex;
      align-items: center;
      justify-content: space-between;
      user-select: none;
    }

    details.adv > summary::-webkit-details-marker { display: none; }
    details.adv > summary::after {
      content: "▸";
      font-size: 14px;
      transition: transform 0.15s ease;
    }
    details.adv[open] > summary::after { transform: rotate(90deg); }

    .adv-body {
      padding: 12px 14px 14px;
      display: flex;
      flex-direction: column;
      gap: 12px;
      border-top: 1px solid var(--border-subtle);
    }

    /* ---- Right Video Stage ---- */
    .stage {
      flex: 1;
      min-width: 0;
      min-height: 0;
      background: var(--bg-stage);
      padding: 8px;
      display: flex;
      flex-direction: column;
    }

    .video-grid {
      flex: 1;
      min-width: 0;
      min-height: 0;
      display: grid;
      gap: 8px;
    }

    .video-grid.count-0 { grid-template-columns: 1fr; grid-template-rows: 1fr; }
    .video-grid.count-1 { grid-template-columns: 1fr; grid-template-rows: 1fr; }
    .video-grid.count-2 { grid-template-columns: 1fr 1fr; grid-template-rows: 1fr; }
    .video-grid.count-3 { grid-template-columns: 1fr 1fr; grid-template-rows: 1fr 1fr; }
    .video-grid.count-3 .tile:first-child { grid-column: span 2; }
    .video-grid.count-4 { grid-template-columns: 1fr 1fr; grid-template-rows: 1fr 1fr; }
    .video-grid.count-5,
    .video-grid.count-6 { grid-template-columns: repeat(3, 1fr); grid-template-rows: 1fr 1fr; }
    .video-grid.count-7 { grid-template-columns: repeat(3, 1fr); grid-template-rows: repeat(3, 1fr); }

    .tile {
      position: relative;
      min-width: 0;
      min-height: 0;
      border-radius: var(--radius-md);
      background: #05070a;
      border: 1px solid var(--border);
      overflow: hidden;
      display: flex;
      align-items: center;
      justify-content: center;
      cursor: zoom-in;
      transition: border-color 0.15s ease;
    }

    .tile:hover {
      border-color: var(--accent);
    }

    .tile img {
      width: 100%;
      height: 100%;
      object-fit: contain;
      display: block;
      transition: transform 0.2s ease;
      user-select: none;
    }

    .tile-badge {
      position: absolute;
      top: 7px;
      left: 8px;
      padding: 2px 7px;
      border-radius: 4px;
      background: rgba(9, 13, 18, 0.72);
      border: 1px solid rgba(255, 255, 255, 0.14);
      color: #f0f6fc;
      font-size: 11px;
      font-weight: 500;
      pointer-events: none;
      backdrop-filter: blur(4px);
    }

    .tile-hint {
      position: absolute;
      top: 7px;
      right: 8px;
      padding: 2px 6px;
      border-radius: 4px;
      background: rgba(9, 13, 18, 0.65);
      color: #b7c2d0;
      font-size: 10.5px;
      opacity: 0;
      transition: opacity 0.15s ease;
      pointer-events: none;
    }

    .tile:hover .tile-hint { opacity: 1; }

    .empty-stage {
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      gap: 6px;
      border: 1px dashed var(--border);
      border-radius: var(--radius-lg);
      color: var(--text-secondary);
      font-size: 13px;
    }

    /* ---- Fullscreen Lightbox ---- */
    .lightbox {
      position: fixed;
      inset: 0;
      z-index: 1000;
      background: rgba(5, 8, 12, 0.94);
      display: flex;
      align-items: center;
      justify-content: center;
      padding: 18px;
      cursor: zoom-out;
    }

    .lightbox[hidden] { display: none; }

    .lightbox img {
      max-width: 100%;
      max-height: 100%;
      object-fit: contain;
      border-radius: var(--radius-sm);
      box-shadow: 0 10px 40px rgba(0, 0, 0, 0.65);
    }

    .lightbox-bar {
      position: fixed;
      top: 12px;
      left: 16px;
      right: 16px;
      display: flex;
      align-items: center;
      justify-content: space-between;
      pointer-events: none;
    }

    .lightbox-title {
      padding: 4px 10px;
      border-radius: var(--radius-sm);
      background: rgba(20, 26, 36, 0.85);
      border: 1px solid rgba(255, 255, 255, 0.15);
      color: #f0f6fc;
      font-size: 12.5px;
      font-weight: 500;
    }

    .lightbox-close {
      pointer-events: auto;
      height: 28px;
      padding: 0 10px;
      border-radius: var(--radius-sm);
      border: 1px solid rgba(255, 255, 255, 0.25);
      background: rgba(20, 26, 36, 0.85);
      color: #f0f6fc;
      font-size: 12px;
      cursor: pointer;
    }

    .lightbox-close:hover { background: var(--accent); border-color: var(--accent); }

    /* ---- Toast ---- */
    .toast-wrap {
      position: fixed;
      bottom: 14px;
      right: 14px;
      z-index: 1200;
      display: flex;
      flex-direction: column;
      gap: 6px;
      pointer-events: none;
    }

    .toast {
      max-width: 380px;
      padding: 8px 12px;
      border-radius: var(--radius-md);
      background: var(--bg-topbar);
      border: 1px solid var(--border);
      color: var(--text-primary);
      font-size: 12px;
      box-shadow: 0 6px 20px rgba(0, 0, 0, 0.35);
      word-break: break-word;
    }

    .toast.err { border-color: var(--danger); color: var(--danger); }
    .toast.ok { border-color: var(--success); }

    @media (max-width: 1024px) {
      :root { --rail-w: 320px; }
      .telemetry .hide-sm { display: none; }
    }
  </style>
</head>
<body>
  <header class="topbar">
    <div class="brand">
      <div class="brand-icon" aria-hidden="true">
        <svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
          <rect x="3" y="4" width="18" height="12" rx="2"></rect>
          <path d="M8 20h8M12 16v4"></path>
          <circle cx="9" cy="10" r="1.2"></circle>
          <circle cx="15" cy="10" r="1.2"></circle>
        </svg>
      </div>
      <span class="brand-title">WBC Teleop Console</span>
    </div>

    <div class="telemetry" aria-live="polite">
      <div class="pill" id="pillService"><span class="dot" id="dotService"></span><span id="txtService">未启动</span></div>
      <div class="pill" id="pillFsm">运控 <strong id="fsmStatus">--</strong></div>
      <div class="pill" id="pillRec"><span class="dot" id="dotRec"></span><strong id="recordStatus">未录制</strong></div>
      <div class="pill hide-sm">带宽 <strong id="bandwidthValue">--</strong><span class="mini-bar"><i id="bandwidthFill"></i></span></div>
      <div class="pill hide-sm">磁盘 <strong id="diskValue">--</strong><span class="mini-bar"><i id="diskFill"></i></span></div>
    </div>

    <div class="theme-seg" role="group" aria-label="主题切换">
      <button type="button" data-theme-pref="light">浅色</button>
      <button type="button" data-theme-pref="dark">深色</button>
      <button type="button" data-theme-pref="system">系统</button>
    </div>
  </header>

  <div class="workspace">
    <aside class="rail">
      <!-- 服务管理 -->
      <section class="card">
        <div class="card-hd">
          <span>服务管理</span>
          <span class="tag" id="servicePidTag">PID --</span>
        </div>
        <div class="field">
          <label for="eefSelect">末端执行器</label>
          <select id="eefSelect">
            <option value="none">无（none）</option>
            <option value="dex1">DEX1 夹爪（外走线）</option>
            <option value="dex1_internal">DEX1 夹爪（内走线）</option>
            <option value="dex3">DEX3 灵巧手</option>
            <option value="brainco" selected>强脑 Revo2 灵巧手</option>
            <option value="inspire_ftp">因时 FTP 灵巧手</option>
            <option value="inspire_dfx">因时 DFX 灵巧手</option>
            <option value="inspire_h1">因时 H1 灵巧手</option>
          </select>
        </div>
        <button type="button" class="btn btn-primary btn-full" id="serviceButton">启动遥操作</button>
        <div class="status-msg" id="serviceMessage" aria-live="polite"></div>
      </section>

      <!-- 遥操作控制 -->
      <section class="card">
        <div class="card-hd">
          <span>遥操作控制</span>
          <span class="tag" id="fsmTag">FSM --</span>
        </div>
        <div class="row">
          <button type="button" class="btn" id="squatStandButton" disabled>下蹲 / 起身</button>
          <button type="button" class="btn" id="pauseButton" disabled>暂停 / 恢复</button>
        </div>
        <div class="row-inline">
          <input type="number" id="fsmIdInput" placeholder="目标 FSM ID (如 801)" step="1">
          <button type="button" class="btn" id="fsmIdConfirmButton" disabled>切换</button>
        </div>
      </section>

      <!-- 数据采集 -->
      <section class="card">
        <div class="card-hd">
          <span>数据采集</span>
          <span class="tag" id="recTimer">00:00</span>
        </div>
        <button type="button" class="btn btn-full" id="recordButton" disabled>开始采集</button>
      </section>

      <!-- 相机配置 -->
      <section class="card">
        <div class="card-hd">
          <span>相机配置</span>
          <span class="tag" id="cameraTag">--</span>
        </div>
        <div class="row">
          <div class="field">
            <label for="headTypeSelect">头部</label>
            <select id="headTypeSelect">
              <option value="stereo">RGB双目</option>
              <option value="d435i">D435i深度</option>
              <option value="none">无</option>
            </select>
          </div>
          <div class="field">
            <label for="wristTypeSelect">腕部</label>
            <select id="wristTypeSelect">
              <option value="rgb">RGB单目</option>
              <option value="d405">D405深度</option>
              <option value="none">无</option>
            </select>
          </div>
        </div>
        <div class="row">
          <button type="button" class="btn" id="cameraApplyButton">应用组合</button>
          <button type="button" class="btn" id="cameraSwapButton">交换左右腕</button>
        </div>
        <div class="status-msg" id="cameraStatus" aria-live="polite"></div>
      </section>

      <!-- 高级设置（低频折叠，仅保留旋转配置） -->
      <details class="adv" id="advDrawer">
        <summary>高级设置（旋转配置）</summary>
        <div class="adv-body">
          <div class="field">
            <label for="rotationModeSelect">旋转模式</label>
            <select id="rotationModeSelect">
              <option value="service">service（服务端旋转，推荐）</option>
              <option value="preview">preview（前端预览旋转）</option>
            </select>
          </div>
          <div class="row">
            <div class="field">
              <label for="rotHeadLeft">头左 / 单目</label>
              <select id="rotHeadLeft"><option value="0">0°</option><option value="90">90°</option><option value="180">180°</option><option value="270">270°</option></select>
            </div>
            <div class="field">
              <label for="rotHeadRight">头右</label>
              <select id="rotHeadRight"><option value="0">0°</option><option value="90">90°</option><option value="180">180°</option><option value="270">270°</option></select>
            </div>
          </div>
          <div class="row">
            <div class="field">
              <label for="rotWristLeft">左腕</label>
              <select id="rotWristLeft"><option value="0">0°</option><option value="90">90°</option><option value="180">180°</option><option value="270">270°</option></select>
            </div>
            <div class="field">
              <label for="rotWristRight">右腕</label>
              <select id="rotWristRight"><option value="0">0°</option><option value="90">90°</option><option value="180">180°</option><option value="270">270°</option></select>
            </div>
          </div>
          <button type="button" class="btn btn-full" id="rotationApplyButton">应用旋转配置</button>
        </div>
      </details>
    </aside>

    <main class="stage">
      <div class="video-grid count-0" id="videoGrid" aria-live="polite"></div>
    </main>
  </div>

  <!-- 双击放大视图 -->
  <div class="lightbox" id="lightbox" hidden>
    <div class="lightbox-bar">
      <span class="lightbox-title" id="lightboxTitle">预览</span>
      <button type="button" class="lightbox-close" id="lightboxClose">关闭 (ESC)</button>
    </div>
    <img id="lightboxImg" alt="zoom preview">
  </div>

  <div class="toast-wrap" id="toastWrap"></div>

  <script>
    const WBC_API_BASE = "/api/wbc/";
    const FSM_LABELS = {
      0: "零力矩 (0)",
      1: "阻尼 (1)",
      501: "常规 (501)",
      505: "遥操 (505)",
      706: "蹲起 (706)",
      801: "走跑 (801)",
      802: "走跑 (802)"
    };

    const el = (id) => document.getElementById(id);
    const pillService = el("pillService");
    const dotService = el("dotService");
    const txtService = el("txtService");
    const servicePidTag = el("servicePidTag");
    const pillFsm = el("pillFsm");
    const fsmStatus = el("fsmStatus");
    const fsmTag = el("fsmTag");
    const pillRec = el("pillRec");
    const dotRec = el("dotRec");
    const recordStatus = el("recordStatus");
    const recTimer = el("recTimer");
    const bandwidthValue = el("bandwidthValue");
    const bandwidthFill = el("bandwidthFill");
    const diskValue = el("diskValue");
    const diskFill = el("diskFill");
    const eefSelect = el("eefSelect");
    const serviceButton = el("serviceButton");
    const serviceMessage = el("serviceMessage");
    const squatStandButton = el("squatStandButton");
    const pauseButton = el("pauseButton");
    const recordButton = el("recordButton");
    const fsmIdInput = el("fsmIdInput");
    const fsmIdConfirmButton = el("fsmIdConfirmButton");
    const headTypeSelect = el("headTypeSelect");
    const wristTypeSelect = el("wristTypeSelect");
    const cameraApplyButton = el("cameraApplyButton");
    const cameraSwapButton = el("cameraSwapButton");
    const cameraStatus = el("cameraStatus");
    const cameraTag = el("cameraTag");
    const rotationModeSelect = el("rotationModeSelect");
    const rotHeadLeft = el("rotHeadLeft");
    const rotHeadRight = el("rotHeadRight");
    const rotWristLeft = el("rotWristLeft");
    const rotWristRight = el("rotWristRight");
    const rotationApplyButton = el("rotationApplyButton");
    const videoGrid = el("videoGrid");
    const lightbox = el("lightbox");
    const lightboxImg = el("lightboxImg");
    const lightboxTitle = el("lightboxTitle");
    const lightboxClose = el("lightboxClose");
    const toastWrap = el("toastWrap");

    const actionButtons = [squatStandButton, pauseButton, recordButton, fsmIdConfirmButton];
    let serviceRunning = false;
    let serviceBusy = false;
    let isRecording = false;
    let recStartMs = 0;
    let currentLayoutKey = "";
    let currentCamera = { reachable: false, head_type: "stereo", wrist_type: "rgb" };
    let currentRotation = { head_left: 0, head_right: 0, wrist_left: 0, wrist_right: 0 };
    let currentRotationMode = "service";
    let streamEpoch = Date.now();
    let lightboxChannel = null;

    // ---- Local Preferences ----
    function readPref(key, fallback) {
      try { return localStorage.getItem(key) ?? fallback; } catch (_) { return fallback; }
    }
    function writePref(key, value) {
      try { localStorage.setItem(key, value); } catch (_) {}
    }

    // ---- Theme Switcher ----
    const themeButtons = Array.from(document.querySelectorAll("[data-theme-pref]"));
    const mediaLight = window.matchMedia ? window.matchMedia("(prefers-color-scheme: light)") : null;
    function applyTheme(pref) {
      const resolved = pref === "system"
        ? (mediaLight && mediaLight.matches ? "light" : "dark")
        : pref;
      document.documentElement.setAttribute("data-theme", resolved);
      themeButtons.forEach((b) => b.classList.toggle("active", b.dataset.themePref === pref));
    }
    applyTheme(readPref("wbc_theme", "system"));
    themeButtons.forEach((b) => {
      b.addEventListener("click", () => {
        const pref = b.dataset.themePref;
        writePref("wbc_theme", pref);
        applyTheme(pref);
      });
    });
    if (mediaLight && mediaLight.addEventListener) {
      mediaLight.addEventListener("change", () => {
        if (readPref("wbc_theme", "system") === "system") applyTheme("system");
      });
    }

    // Restore last selected end effector
    const savedEef = readPref("wbc_eef", "");
    if (savedEef && Array.from(eefSelect.options).some((o) => o.value === savedEef)) {
      eefSelect.value = savedEef;
    }
    eefSelect.addEventListener("change", () => writePref("wbc_eef", eefSelect.value));

    function toast(msg, kind = "") {
      const node = document.createElement("div");
      node.className = "toast" + (kind ? " " + kind : "");
      node.textContent = msg;
      toastWrap.appendChild(node);
      setTimeout(() => { node.remove(); }, kind === "err" ? 5000 : 2800);
    }

    function setMsg(node, text, kind = "") {
      if (!node) return;
      node.textContent = text || "";
      node.title = text || "";
      node.className = "status-msg" + (kind ? " " + kind : "");
    }

    async function fetchJson(url, options = {}) {
      const response = await fetch(url, { cache: "no-store", ...options });
      const text = await response.text();
      let data = {};
      if (text) {
        try { data = JSON.parse(text); } catch (_) { data = { message: text }; }
      }
      if (!response.ok) {
        throw new Error(data.message || data.error || `HTTP ${response.status}`);
      }
      return data;
    }

    async function postWbc(endpoint, body = null) {
      const options = { method: "POST" };
      if (body !== null) {
        options.headers = { "Content-Type": "application/json" };
        options.body = JSON.stringify(body);
      }
      return fetchJson(WBC_API_BASE + endpoint, options);
    }

    function setActionButtonsEnabled(enabled) {
      actionButtons.forEach((b) => { b.disabled = !enabled; });
    }

    function applyServiceState(running, pid = -1, imgRunning = false) {
      serviceRunning = running;
      dotService.className = "dot" + (running ? " on" : "");
      pillService.className = "pill" + (running ? " ok" : "");
      txtService.textContent = running ? (imgRunning ? "运行中" : "运行中(无图)") : "未启动";
      servicePidTag.textContent = pid > 0 ? `PID ${pid}` : "PID --";
      serviceButton.textContent = running ? "关闭遥操作" : "启动遥操作";
      serviceButton.className = "btn btn-full " + (running ? "btn-danger" : "btn-primary");
      setActionButtonsEnabled(running && !serviceBusy);
    }

    function formatDuration(ms) {
      const s = Math.max(0, Math.floor(ms / 1000));
      const m = Math.floor(s / 60);
      return `${String(m).padStart(2, "0")}:${String(s % 60).padStart(2, "0")}`;
    }

    function updateRecTimer() {
      if (isRecording && recStartMs > 0) {
        recTimer.textContent = formatDuration(Date.now() - recStartMs);
      }
    }
    setInterval(updateRecTimer, 500);

    // ---- Dynamic Video Grid ----
    function activeStreams() {
      const list = [];
      const h = currentCamera.reachable ? currentCamera.head_type : "stereo";
      const w = currentCamera.reachable ? currentCamera.wrist_type : "rgb";

      if (h === "stereo") {
        list.push({ id: "head_left", label: "头部左目", src: "/stream/head_left", rotKey: "head_left" });
        list.push({ id: "head_right", label: "头部右目", src: "/stream/head_right", rotKey: "head_right" });
      } else if (h === "d435i") {
        list.push({ id: "head_left", label: "头部 D435i", src: "/stream/head_left", rotKey: "head_left" });
      }

      if (w === "rgb") {
        list.push({ id: "wrist_left", label: "左腕 RGB", src: "/stream/wrist_left", rotKey: "wrist_left" });
        list.push({ id: "wrist_right", label: "右腕 RGB", src: "/stream/wrist_right", rotKey: "wrist_right" });
      } else if (w === "d405") {
        list.push({ id: "wrist_left", label: "左腕 D405", src: "/stream/wrist_left", rotKey: "wrist_left" });
        list.push({ id: "wrist_right", label: "右腕 D405", src: "/stream/wrist_right", rotKey: "wrist_right" });
      }
      return list;
    }

    function applyPreviewRotationStyles() {
      // Rotate client-side only in "preview" mode; "service" mode already rotates server-side.
      const imgs = videoGrid.querySelectorAll("img[data-rot-key]");
      imgs.forEach((img) => {
        const angle = Number(currentRotation[img.dataset.rotKey] || 0);
        const cssDeg = currentRotationMode === "preview" ? angle : 0;
        img.style.transform = cssDeg ? `rotate(${cssDeg}deg)` : "";
        const badge = img.parentElement ? img.parentElement.querySelector(".tile-badge") : null;
        if (badge && badge.dataset.baseLabel) {
          badge.textContent = angle ? `${badge.dataset.baseLabel} · ${angle}°` : badge.dataset.baseLabel;
        }
      });
      if (!lightbox.hidden && lightboxChannel) {
        const angle = Number(currentRotation[lightboxChannel.rotKey] || 0);
        const cssDeg = currentRotationMode === "preview" ? angle : 0;
        lightboxImg.style.transform = cssDeg ? `rotate(${cssDeg}deg)` : "";
        lightboxTitle.textContent = angle ? `${lightboxChannel.label} · ${angle}°` : lightboxChannel.label;
      }
    }

    function openLightbox(stream) {
      lightboxChannel = stream;
      lightboxTitle.textContent = stream.label;
      lightboxImg.src = `${stream.src}?t=${streamEpoch}`;
      lightbox.hidden = false;
      applyPreviewRotationStyles();
    }

    function closeLightbox() {
      lightbox.hidden = true;
      lightboxImg.src = "";
      lightboxChannel = null;
    }

    lightboxClose.addEventListener("click", closeLightbox);
    lightbox.addEventListener("click", (e) => { if (e.target === lightbox) closeLightbox(); });
    document.addEventListener("keydown", (e) => { if (e.key === "Escape" && !lightbox.hidden) closeLightbox(); });

    function clearVideoGrid() {
      const imgs = videoGrid.querySelectorAll("img");
      imgs.forEach((img) => { img.src = ""; });
      videoGrid.innerHTML = "";
    }

    function renderVideoGrid(forceReload = false) {
      const streams = activeStreams();
      const key = streams.map((s) => s.id).join(",");
      if (!forceReload && key === currentLayoutKey) {
        // Update labels and rotation styles only; do not rebuild DOM or reassign img.src.
        streams.forEach((s) => {
          const tile = videoGrid.querySelector(`.tile[data-stream-id="${s.id}"]`);
          if (!tile) return;
          const badge = tile.querySelector(".tile-badge");
          if (badge) badge.dataset.baseLabel = s.label;
        });
        applyPreviewRotationStyles();
        return;
      }
      currentLayoutKey = key;
      if (forceReload) {
        streamEpoch = Date.now();
        videoGrid.className = `video-grid count-${Math.min(streams.length, 7)}`;
        clearVideoGrid();
      } else {
        videoGrid.className = `video-grid count-${Math.min(streams.length, 7)}`;
        const wanted = new Set(streams.map((s) => s.id));
        const emptyNode = videoGrid.querySelector(".empty-stage");
        if (emptyNode) emptyNode.remove();
        Array.from(videoGrid.querySelectorAll(".tile[data-stream-id]")).forEach((tile) => {
          if (!wanted.has(tile.dataset.streamId)) {
            const img = tile.querySelector("img");
            if (img) img.src = "";
            tile.remove();
          }
        });
      }

      if (streams.length === 0) {
        const empty = document.createElement("div");
        empty.className = "empty-stage";
        empty.textContent = "当前未启用任何相机通道";
        videoGrid.appendChild(empty);
        return;
      }

      streams.forEach((s) => {
        const existing = !forceReload
          ? videoGrid.querySelector(`.tile[data-stream-id="${s.id}"]`)
          : null;
        if (existing) {
          const badge = existing.querySelector(".tile-badge");
          if (badge) badge.dataset.baseLabel = s.label;
          videoGrid.appendChild(existing);
          return;
        }
        const tile = document.createElement("div");
        tile.className = "tile";
        tile.dataset.streamId = s.id;
        const img = document.createElement("img");
        img.src = `${s.src}?t=${streamEpoch}`;
        img.alt = s.label;
        img.dataset.rotKey = s.rotKey;
        const badge = document.createElement("span");
        badge.className = "tile-badge";
        badge.dataset.baseLabel = s.label;
        badge.textContent = s.label;
        const hint = document.createElement("span");
        hint.className = "tile-hint";
        hint.textContent = "双击放大";
        tile.appendChild(img);
        tile.appendChild(badge);
        tile.appendChild(hint);
        tile.addEventListener("dblclick", () => openLightbox(s));
        videoGrid.appendChild(tile);
      });
      applyPreviewRotationStyles();
    }

    let svcInFlight = false;
    let robotInFlight = false;
    let bwInFlight = false;
    let diskInFlight = false;
    let camInFlight = false;

    window.addEventListener("pagehide", () => {
      closeLightbox();
      clearVideoGrid();
    });

    // ---- Status Polling ----
    async function updateServiceStatus() {
      if (serviceBusy || svcInFlight) return;
      svcInFlight = true;
      try {
        const d = await fetchJson("/api/service/status");
        applyServiceState(d.running === true, d.pico_pid || -1, d.image_server_running === true);
        if (d.last_error) {
          setMsg(serviceMessage, d.last_error, d.running ? "warn" : "err");
        } else {
          setMsg(serviceMessage, "");
        }
      } catch (e) {
        applyServiceState(false, -1, false);
        setMsg(serviceMessage, `状态查询失败: ${e.message}`, "err");
      } finally {
        svcInFlight = false;
      }
    }

    async function setService(starting) {
      const eef = eefSelect.value;
      serviceBusy = true;
      serviceButton.disabled = true;
      setActionButtonsEnabled(false);
      serviceButton.textContent = starting ? "启动中..." : "停止中...";
      setMsg(serviceMessage, starting ? `正在启动（eef=${eef}）...` : "正在停止...");
      if (!starting) {
        closeLightbox();
        clearVideoGrid();
        currentLayoutKey = "";
      }
      try {
        const req = starting
          ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ eef }) }
          : { method: "POST" };
        const d = await fetchJson(starting ? "/api/service/start" : "/api/service/stop", req);
        applyServiceState(d.running === true, d.pico_pid || -1, d.image_server_running === true);
        const msg = d.message || (d.running ? "已启动" : "已停止");
        setMsg(serviceMessage, msg, d.last_error ? "warn" : "ok");
        toast(msg, d.last_error ? "" : "ok");
        if (starting) { streamEpoch = Date.now(); renderVideoGrid(true); }
      } catch (e) {
        const text = (starting ? "启动失败：" : "停止失败：") + (e.message || "未知错误");
        setMsg(serviceMessage, text, "err");
        toast(text, "err");
      } finally {
        serviceBusy = false;
        serviceButton.disabled = false;
        await updateServiceStatus();
        if (serviceRunning) await updateRobotStatus();
      }
    }

    serviceButton.addEventListener("click", () => setService(!serviceRunning));

    async function runAction(btn, label, fn) {
      btn.disabled = true;
      try {
        await fn();
        toast(`${label}已执行`, "ok");
        await updateRobotStatus();
      } catch (e) {
        toast(`${label}失败：${e.message || "未知错误"}`, "err");
      } finally {
        btn.disabled = !serviceRunning;
      }
    }

    squatStandButton.addEventListener("click", (e) => runAction(e.currentTarget, "下蹲/起身", () => postWbc("switch_fsm", { fsm: 706 })));
    pauseButton.addEventListener("click", (e) => runAction(e.currentTarget, "暂停/恢复", () => postWbc("pause")));
    recordButton.addEventListener("click", (e) => runAction(e.currentTarget, "采集切换", () => postWbc("record")));
    fsmIdConfirmButton.addEventListener("click", () => {
      const fsm = Number(fsmIdInput.value);
      if (!Number.isInteger(fsm)) {
        toast("请输入有效的整数 FSM ID", "err");
        return;
      }
      runAction(fsmIdConfirmButton, `切换 FSM ${fsm}`, () => postWbc("switch_fsm", { fsm }));
    });

    async function updateBandwidth() {
      if (bwInFlight) return;
      bwInFlight = true;
      try {
        const d = await fetchJson("/api/bandwidth");
        const pct = Math.max(0, Math.min(100, Number(d.percent) || 0));
        const usedText = d.used_text || "0 bps";
        const totalText = d.total_text || "--";
        bandwidthValue.textContent = `${usedText} / ${totalText} (${pct.toFixed(0)}%)`;
        bandwidthFill.style.width = `${pct.toFixed(0)}%`;
        bandwidthFill.className = pct >= 85 ? "crit" : (pct >= 65 ? "high" : "");
      } catch (_) {} finally {
        bwInFlight = false;
      }
    }

    async function updateDisk() {
      if (diskInFlight) return;
      diskInFlight = true;
      try {
        const d = await fetchJson("/api/disk");
        if (d.ok === false) {
          diskValue.textContent = "-- / --";
          diskFill.style.width = "0%";
          return;
        }
        const pct = Math.max(0, Math.min(100, Number(d.percent) || 0));
        const usedText = d.used_text || "--";
        const totalText = d.total_text || "--";
        diskValue.textContent = `${usedText} / ${totalText} (${pct.toFixed(0)}%)`;
        diskFill.style.width = `${pct.toFixed(0)}%`;
        diskFill.className = pct >= 90 ? "crit" : (pct >= 75 ? "high" : "");
      } catch (_) {} finally {
        diskInFlight = false;
      }
    }

    async function updateRobotStatus() {
      if (robotInFlight) return;
      if (!serviceRunning) {
        fsmStatus.textContent = "--";
        fsmTag.textContent = "FSM --";
        pillFsm.className = "pill";
        recordStatus.textContent = "未录制";
        pillRec.className = "pill";
        dotRec.className = "dot";
        isRecording = false;
        recStartMs = 0;
        recTimer.textContent = "00:00";
        recordButton.textContent = "开始采集";
        recordButton.className = "btn btn-full";
        return;
      }
      robotInFlight = true;
      try {
        try {
          const f = await fetchJson(WBC_API_BASE + "get_fsm");
          const id = Number(f.fsm);
          fsmStatus.textContent = Number.isInteger(id) ? (FSM_LABELS[id] || String(id)) : "--";
          fsmTag.textContent = Number.isInteger(id) ? `FSM ${id}` : "FSM --";
          pillFsm.className = id === 505 ? "pill ok" : (id === 801 || id === 802 ? "pill warn" : "pill");
        } catch (_) {
          fsmStatus.textContent = "--";
        }
        try {
          const r = await fetchJson(WBC_API_BASE + "get_record_state");
          const rec = r.recording === true || r.state === true;
          if (rec && !isRecording) recStartMs = Date.now();
          if (!rec) { recStartMs = 0; recTimer.textContent = "00:00"; }
          isRecording = rec;
          recordStatus.textContent = rec ? "录制中" : "未录制";
          pillRec.className = "pill" + (rec ? " rec" : "");
          dotRec.className = "dot" + (rec ? " rec" : "");
          recordButton.textContent = rec ? "停止并保存" : "开始采集";
          recordButton.className = "btn btn-full" + (rec ? " btn-rec-active" : "");
        } catch (_) {}
      } finally {
        robotInFlight = false;
      }
    }

    function setSelectIfUnfocused(sel, value) {
      if (document.activeElement !== sel) {
        sel.value = String(value);
      }
    }

    function syncRotationInputs() {
      setSelectIfUnfocused(rotHeadLeft, Number(currentRotation.head_left ?? 0));
      setSelectIfUnfocused(rotHeadRight, Number(currentRotation.head_right ?? 0));
      setSelectIfUnfocused(rotWristLeft, Number(currentRotation.wrist_left ?? 0));
      setSelectIfUnfocused(rotWristRight, Number(currentRotation.wrist_right ?? 0));
      setSelectIfUnfocused(rotationModeSelect, currentRotationMode);
    }

    async function updateCameraStatus() {
      if (camInFlight) return;
      camInFlight = true;
      try {
        const d = await fetchJson("/api/camera/status");
        const head = d.head_type || "stereo";
        const wrist = d.wrist_type || "rgb";
        currentCamera = { reachable: true, head_type: head, wrist_type: wrist };
        setSelectIfUnfocused(headTypeSelect, head);
        setSelectIfUnfocused(wristTypeSelect, wrist);
        cameraTag.textContent = `${head} + ${wrist}`;
        let rot = d.rotation;
        let mode = d.rotation_mode || d.preview_rotation_mode;
        if (!rot) {
          try {
            const rd = await fetchJson("/api/camera/rotation");
            if (rd.rotation) rot = rd.rotation;
            if (!mode) mode = rd.rotation_mode || rd.preview_rotation_mode;
          } catch (_) {}
        }
        if (rot) {
          currentRotation = {
            head_left: Number(rot.head_left ?? 0),
            head_right: Number(rot.head_right ?? 0),
            wrist_left: Number(rot.wrist_left ?? 0),
            wrist_right: Number(rot.wrist_right ?? 0)
          };
        }
        if (mode === "preview" || mode === "service") {
          currentRotationMode = mode;
        }
        syncRotationInputs();
        // Update layout incrementally only when camera mode changes; never reconnect streams on poll/rotation.
        renderVideoGrid(false);
        setMsg(cameraStatus, "");
      } catch (_) {
        cameraTag.textContent = "离线";
        setMsg(cameraStatus, "image_server 未响应（默认预览布局）", "warn");
        renderVideoGrid(false);
      } finally {
        camInFlight = false;
      }
    }

    cameraApplyButton.addEventListener("click", async () => {
      cameraApplyButton.disabled = true;
      setMsg(cameraStatus, "正在切换相机组合...");
      try {
        await fetchJson("/api/camera/mode", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ head_type: headTypeSelect.value, wrist_type: wristTypeSelect.value })
        });
        toast("相机组合已切换", "ok");
        await updateCameraStatus();
        renderVideoGrid(true);
      } catch (e) {
        setMsg(cameraStatus, `切换失败：${e.message}`, "err");
        toast(`切换相机失败：${e.message}`, "err");
      } finally {
        cameraApplyButton.disabled = false;
      }
    });

    cameraSwapButton.addEventListener("click", async () => {
      cameraSwapButton.disabled = true;
      setMsg(cameraStatus, "正在交换左右腕...");
      try {
        await fetchJson("/api/camera/swap", { method: "POST" });
        toast("左右腕已交换", "ok");
        await updateCameraStatus();
        renderVideoGrid(true);
      } catch (e) {
        setMsg(cameraStatus, `交换失败：${e.message}`, "err");
        toast(`交换左右腕失败：${e.message}`, "err");
      } finally {
        cameraSwapButton.disabled = false;
      }
    });

    rotationApplyButton.addEventListener("click", async () => {
      const mode = rotationModeSelect.value;
      const desired = {
        head_left: Number(rotHeadLeft.value),
        head_right: Number(rotHeadRight.value),
        wrist_left: Number(rotWristLeft.value),
        wrist_right: Number(rotWristRight.value)
      };
      const modeChanged = mode !== currentRotationMode;
      const rotationPatch = {};
      for (const k of ["head_left", "head_right", "wrist_left", "wrist_right"]) {
        if (desired[k] !== Number(currentRotation[k] ?? 0)) {
          rotationPatch[k] = desired[k];
        }
      }
      const rotChanged = Object.keys(rotationPatch).length > 0;
      if (!modeChanged && !rotChanged) {
        toast("旋转配置未变化，无需重复应用");
        return;
      }

      rotationApplyButton.disabled = true;
      try {
        if (modeChanged) {
          const mr = await fetchJson("/api/camera/rotation_mode", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ mode })
          });
          currentRotationMode = mr.rotation_mode || mode;
        }
        if (rotChanged) {
          const r = await fetchJson("/api/camera/rotation", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(rotationPatch)
          });
          if (r.rotation_mode) currentRotationMode = r.rotation_mode;
          if (r.rotation) currentRotation = { ...currentRotation, ...r.rotation };
        }
        // Refresh rotation styles and labels without reconnecting streams or rebuilding DOM.
        applyPreviewRotationStyles();
        toast("旋转配置已保存并生效", "ok");
      } catch (e) {
        toast(`旋转配置失败：${e.message}`, "err");
      } finally {
        rotationApplyButton.disabled = false;
      }
    });

    // Initial load and polling
    renderVideoGrid(true);
    updateBandwidth();
    updateServiceStatus();
    updateRobotStatus();
    updateDisk();
    updateCameraStatus();
    setInterval(updateBandwidth, 1500);
    setInterval(updateServiceStatus, 2000);
    setInterval(updateRobotStatus, 1000);
    setInterval(updateDisk, 4000);
    setInterval(updateCameraStatus, 4000);
  </script>
</body>
</html>
)HTML";

}  // namespace wbc::web
