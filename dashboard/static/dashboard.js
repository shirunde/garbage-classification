(() => {
  "use strict";
  const bootstrap = JSON.parse(document.getElementById("initial-data").textContent);
  const { config } = bootstrap;
  const classes = Object.keys(config.classes);
  const $ = (id) => document.getElementById(id);
  const escape = (value) => String(value ?? "").replace(/[&<>"']/g, (c) => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"
  })[c]);
  let data = bootstrap.data;
  let page = 1;
  let busy = false;
  let timer;
  let lastSuccess = null;
  let failures = 0;
  let paused = false;
  let stopped = false;
  let activeController = null;
  try { paused = sessionStorage.getItem("sorting-paused") === "true"; } catch (_) {}
  const filterIds = ["class-filter", "result-filter", "reason-filter", "time-filter", "event-search", "page-size"];

  function eventMillis(value) {
    const number = Number(value);
    if (!Number.isFinite(number) || number < 946684800) return null;
    const millis = number < 100000000000 ? number * 1000 : number;
    return Number.isNaN(new Date(millis).valueOf()) ? null : millis;
  }

  function formatTime(value) {
    const number = Number(value);
    if (!Number.isFinite(number)) return String(value ?? "—");
    // 演示使用 1000、1200 等时标，不能将它们误显示为 1970 年的日期。
    if (number < 946684800) return "时标 " + number;
    const date = new Date(number < 100000000000 ? number * 1000 : number);
    return Number.isNaN(date.valueOf()) ? String(value) : date.toLocaleString("zh-CN", {
      month: "2-digit", day: "2-digit", hour: "2-digit", minute: "2-digit", second: "2-digit", hour12: false
    });
  }

  function eventRow(event) {
    const index = classes.indexOf(event.cls);
    const label = config.classes[event.cls] || event.cls || "无目标";
    const badge = event.ok ? "success" : ["command_complete", "timeout_no_target"].includes(event.reason) ? "neutral" : "failure";
    const result = event.reason === "command_complete" ? "待核验" : event.ok ? "成功" : badge === "neutral" ? "无目标" : "未成功";
    return '<tr><td class="event-id">#' + escape(event.event_id) + '</td><td class="time-cell">' + escape(formatTime(event.ts)) +
      '</td><td><span class="class-label"><i class="class-dot class-' + (index < 0 ? 4 : index) + '"></i>' + escape(label) +
      '</span></td><td>' + escape(binLabel(event)) + '</td><td><span class="badge ' + badge + '">' +
      result + '</span></td><td class="numeric">' + escape(event.cost_ms) + '<span class="unit"> ms</span></td><td class="reason-cell">' +
      escape(config.reasons[event.reason] || event.reason) + '</td></tr>';
  }

  function filteredEvents() {
    let events = data.events.slice().reverse();
    if (!$('filters')) return events;
    const cls = $('class-filter').value;
    const result = $('result-filter').value;
    const reason = $('reason-filter').value;
    const range = $('time-filter').value;
    const now = Date.now();
    const midnight = new Date(now);
    midnight.setHours(0, 0, 0, 0);
    const since = range === "today" ? midnight.valueOf() : now - (range === "7d" ? 7 : 1) * 86400000;
    const query = $('event-search').value.trim().toLocaleLowerCase();
    return events.filter((event) => {
      if (cls && (cls === "__none" ? !!event.cls : event.cls !== cls)) return false;
      if (result === "success" && !event.ok) return false;
      if (result === "failed" && (event.ok || event.reason === "command_complete")) return false;
      if (result === "unverified" && event.reason !== "command_complete") return false;
      if (reason && event.reason !== reason) return false;
      if (range) {
        const time = eventMillis(event.ts);
        if (time === null || time < since || time > now) return false;
      }
      const text = [event.event_id, event.cls, config.classes[event.cls], event.reason, config.reasons[event.reason]].join(" ").toLocaleLowerCase();
      return !query || text.includes(query);
    });
  }

  function renderEvents() {
    if (!$('event-rows')) return;
    const events = filteredEvents();
    const pageSize = $('page-size') ? Number($('page-size').value) : 5;
    const pages = Math.max(1, Math.ceil(events.length / pageSize));
    page = Math.min(page, pages);
    const current = events.slice((page - 1) * pageSize, page * pageSize);
    if ($('export-events')) $('export-events').disabled = !events.length;
    if ($('event-notice')) {
      const successes = events.filter((event) => event.ok);
      const costs = successes.map((event) => Number(event.cost_ms)).filter((n) => Number.isFinite(n) && n >= 0);
      $('event-notice').textContent = events.length ? "匹配 " + events.length + " 条 · 成功 " + successes.length +
        " 条 · 成功记录平均耗时 " + (costs.length ? Math.round(costs.reduce((a, b) => a + b, 0) / costs.length) + " ms" : "—") :
        "当前没有匹配记录，调整筛选条件后可导出。";
    }
    $('event-rows').innerHTML = current.length ? current.map(eventRow).join("") :
      '<tr><td colspan="7"><div class="empty-state"><strong>' +
      (data.events.length ? "没有符合条件的事件" : "暂无事件") + '</strong><span>' +
      (data.events.length ? "尝试调整筛选条件，或点击重置。" : "收到分拣记录后，会显示在这里。") + '</span></div></td></tr>';
    if ($('result-count')) {
      const from = events.length ? (page - 1) * pageSize + 1 : 0;
      const to = Math.min(page * pageSize, events.length);
      $('result-count').textContent = "共 " + events.length + " 条匹配 · 显示 " + from + "–" + to + " 条";
      $('page-label').textContent = page + " / " + pages;
      $('previous-page').disabled = page <= 1;
      $('next-page').disabled = page >= pages;
    }
  }

  function binLabel(event) {
    if (!event.bin_id) return "—";
    return event.bin_id + " 号箱" + (config.bin_colors?.[event.bin_id] ? " · " + config.bin_colors[event.bin_id] : "");
  }

  function exportEvents() {
    const events = filteredEvents();
    if (!events.length) return;
    const cell = (value) => {
      let text = String(value ?? "");
      // Prevent spreadsheet software from treating external strings as formulas.
      if (/^[\s]*[=+@-]/.test(text)) text = "'" + text;
      return '"' + text.replace(/"/g, '""') + '"';
    };
    const rows = [["事件编号", "原始时间戳", "时间 / 时标", "类别", "投放箱", "结果", "耗时(ms)", "原因"]];
    events.forEach((event) => rows.push([
      event.event_id, event.ts, formatTime(event.ts),
      config.classes[event.cls] || event.cls || "无目标", binLabel(event),
      event.reason === "command_complete" ? "待核验" : event.ok ? "成功" : event.reason === "timeout_no_target" ? "无目标" : "未成功",
      event.cost_ms, config.reasons[event.reason] || event.reason,
    ]));
    const content = "\ufeff" + rows.map((row) => row.map(cell).join(",")).join("\r\n");
    const url = URL.createObjectURL(new Blob([content], { type: "text/csv;charset=utf-8" }));
    const link = document.createElement("a");
    link.href = url;
    link.download = "sorting-events-" + new Date().toISOString().slice(0, 10) + ".csv";
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  function renderCategories() {
    if ($('category-bars')) {
      const total = Object.values(data.by_class).reduce((sum, count) => sum + count, 0);
      $('category-bars').innerHTML = classes.map((name, index) => {
        const count = data.by_class[name] || 0;
        const share = total ? (count / total * 100).toFixed(1) : "0.0";
        return '<div class="category-row"><div class="category-line"><span class="class-label"><i class="class-dot class-' + index + '"></i>' +
          escape(config.classes[name]) + '</span><span><b>' + count + '</b><small> 条 · ' + share + '%</small></span></div><div class="bar-track">' +
          '<span class="class-bg-' + index + '" style="width:' + share + '%"></span></div></div>';
      }).join("");
    }
    document.querySelectorAll('[data-class-count]').forEach((node) => {
      node.textContent = data.by_class[node.dataset.classCount] || 0;
    });
    document.querySelectorAll('[data-class-success]').forEach((node) => {
      node.textContent = data.events.filter((event) => event.cls === node.dataset.classSuccess && event.ok).length;
    });
  }

  function renderPending() {
    const pending = data.pending_cls;
    const label = config.classes[pending] || pending;
    const banner = $('pending-banner');
    banner.hidden = !pending;
    banner.textContent = pending ? "待确认目标：" + label + "。等待表情确认，超时后将跳过。" : "";
    const node = $('pending-content');
    if (node) {
      const symbol = pending ? '<path d="M12 7v6m0 4h.01"/><path d="M10 3 2 20h20L14 3Z"/>' : '<path d="m5 12 4 4L19 6"/>';
      node.innerHTML = '<div class="pending-visual' + (pending ? " waiting" : "") + '"><svg width="28" height="28" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">' + symbol +
        '</svg></div><p class="eyebrow">' + (pending ? "等待表情确认" : "待确认类别") + '</p><h3>' +
        (pending ? escape(label) : "当前无待确认目标") + '</h3><p class="muted">' +
        (pending ? "请在规定时间内确认当前目标，超时后将跳过。" : "需要确认时，目标类别会显示在这里。") + '</p>';
    }
  }

  function render(next) {
    data = next;
    const confirmed = data.summary.total - (data.summary.unverified || 0);
    const values = { ...data.summary, rate: confirmed ? Math.round(100 * data.summary.success / confirmed) + "%" : "—" };
    document.querySelectorAll('[data-metric]').forEach((node) => { node.textContent = values[node.dataset.metric]; });
    renderEvents();
    renderCategories();
    renderPending();
    document.querySelectorAll('[data-reason-count]').forEach((node) => { node.textContent = data.fallback[node.dataset.reasonCount] || 0; });
    if ($('latest-alert')) {
      const last = data.events[data.events.length - 1];
      $('latest-alert').textContent = last && last.reason === "comm_error" ?
        "最近一条事件报告通信异常，请检查设备连接；恢复运动需由控制端确认。" :
        "异常计数是历史累计值，当前状态请以设备实际情况为准。";
    }
  }

  function setConnection(ok) {
    const state = $('connection-state');
    state.className = "connection " + (ok ? "connected" : "disconnected");
    state.innerHTML = '<i></i>' + (ok ? "数据同步正常" : "数据更新失败");
    $('connection-error').hidden = ok;
    $('connection-error').textContent = paused ?
      "数据更新失败，保留上次记录。自动更新已暂停，可点击“更新”重试。" :
      "数据更新失败，保留上次记录。" + Math.round(retryDelay() / 1000) + "秒后自动重试，也可点击“更新”。";
    if ($('device-api-state')) $('device-api-state').textContent = ok ? "连接正常" : "更新失败";
  }

  function retryDelay() {
    return failures ? Math.min(15000, 1000 * 2 ** (Math.min(failures, 5) - 1)) : 500;
  }

  function showPolling() {
    $('pause-refresh').textContent = paused ? "恢复自动更新" : "暂停自动更新";
    $('pause-refresh').setAttribute("aria-pressed", String(paused));
    if ($('polling-state')) $('polling-state').textContent = paused ? "已暂停，可手动更新" :
      failures ? Math.round(retryDelay() / 1000) + "秒后重试" : "每0.5秒";
    if (!$('connection-error').hidden) {
      $('connection-error').textContent = paused ?
        "数据更新失败，保留上次记录。自动更新已暂停，可点击“更新”重试。" :
        "数据更新失败，保留上次记录。" + Math.round(retryDelay() / 1000) + "秒后自动重试，也可点击“更新”。";
    }
  }

  function updateTimestamp() {
    if (!lastSuccess) return;
    const age = Math.floor((Date.now() - lastSuccess) / 1000);
    $('last-updated').textContent = "最后同步 " + new Date(lastSuccess).toLocaleTimeString("zh-CN", { hour12: false }) +
      (age > 5 ? " · " + age + " 秒前" : "");
  }

  async function refresh(manual = false) {
    if (busy || stopped || (paused && !manual)) return;
    clearTimeout(timer);
    busy = true;
    $('refresh-button').disabled = true;
    const controller = new AbortController();
    activeController = controller;
    const timeout = setTimeout(() => controller.abort(), 5000);
    try {
      const response = await fetch("/api/events", { cache: "no-store", signal: controller.signal });
      if (!response.ok) throw new Error("HTTP " + response.status);
      const next = await response.json();
      if (!Array.isArray(next.events) || !next.summary || !next.by_class || !next.fallback) throw new Error("Invalid response");
      if (stopped || (paused && !manual)) return;
      render(next);
      failures = 0;
      lastSuccess = Date.now();
      updateTimestamp();
      setConnection(true);
    } catch (_) {
      if (!stopped && (!paused || manual)) {
        failures += 1;
        setConnection(false);
      }
    } finally {
      clearTimeout(timeout);
      busy = false;
      activeController = null;
      $('refresh-button').disabled = false;
      showPolling();
      if (!paused && !stopped) timer = setTimeout(() => refresh(), retryDelay());
    }
  }

  function saveFilters() {
    try {
      const values = Object.fromEntries(filterIds.map((id) => [id, $(id).value]));
      sessionStorage.setItem("sorting-filters-v1", JSON.stringify(values));
    } catch (_) { /* 禁用存储时筛选仍可在当前页面工作。 */ }
  }

  if ($('filters')) {
    try {
      const values = JSON.parse(sessionStorage.getItem("sorting-filters-v1") || "{}");
      filterIds.forEach((id) => {
        const node = $(id);
        if (typeof values[id] !== "string") return;
        if (node.tagName === "SELECT" && !Array.from(node.options).some((option) => option.value === values[id])) return;
        node.value = values[id];
      });
    } catch (_) { /* 保留默认筛选值。 */ }
    $('filters').addEventListener("submit", (event) => event.preventDefault());
    filterIds.forEach((id) => $(id).addEventListener(id === "event-search" ? "input" : "change", () => {
      page = 1; saveFilters(); renderEvents();
    }));
    $('filters').addEventListener("reset", (event) => {
      event.preventDefault();
      filterIds.forEach((id) => { $(id).value = id === "page-size" ? "10" : ""; });
      page = 1; saveFilters(); renderEvents();
    });
    $('previous-page').addEventListener("click", () => { page -= 1; renderEvents(); });
    $('next-page').addEventListener("click", () => { page += 1; renderEvents(); });
    $('export-events').addEventListener("click", exportEvents);
  }
  $('refresh-button').addEventListener("click", () => refresh(true));
  $('pause-refresh').addEventListener("click", () => {
    paused = !paused;
    try { sessionStorage.setItem("sorting-paused", String(paused)); } catch (_) {}
    clearTimeout(timer);
    if (paused) activeController?.abort();
    showPolling();
    if (!paused) refresh();
  });
  window.addEventListener("pagehide", () => {
    stopped = true;
    clearTimeout(timer);
    activeController?.abort();
  });
  window.addEventListener("pageshow", () => {
    if (stopped) { stopped = false; refresh(); }
  });
  render(data);
  const sortButtons = [$('qst-sort-start'), $('fixed-sort-start')];
  if (sortButtons.every(Boolean)) {
    const voice = $("voice-sort");
    const hint = $("voice-status");
    let voiceBusy = false, manualBusy = true, voiceTimer, voicePending = false;
    const disableSort = disabled => {
      manualBusy = disabled;
      sortButtons.forEach(button => { button.disabled = disabled || voiceBusy; });
    };
    async function checkVoice(action) {
      if (voicePending) {
        if (action) {
          voice.disabled = true;
          setTimeout(() => checkVoice(action), 150);
        }
        return;
      }
      voicePending = true;
      clearTimeout(voiceTimer);
      if (action) voice.disabled = true;
      try {
        const response = await fetch("/api/voice", {
          cache:"no-store", signal: AbortSignal.timeout(7500),
          ...(action ? {method:"POST", headers:{"Content-Type":"application/json"},
                       body: JSON.stringify(action)} : {})
        });
        if (!response.ok) return;
        const state = await response.json();
        voice.hidden = hint.hidden = false;
        voiceBusy = ["sorting","busy","cooldown"].includes(state.mode);
        disableSort(manualBusy);
        const paused = ["paused","off"].includes(state.mode);
        voice.dataset.action = paused ? "resume" : "pause";
        voice.textContent = paused ? "恢复主板监听" : "暂停主板监听";
        voice.disabled = state.mode === "unknown";
        hint.textContent = state.message;
        voice.title = "只控制新口令，正在执行的分拣不会中断";
      } catch (_) {
        hint.textContent = "监听状态未知，关闭看板不会停止主板监听";
      } finally {
        voicePending = false;
        voiceTimer = setTimeout(() => checkVoice(), action ? 500 : 2500);
      }
    }
    voice.addEventListener("click", () => checkVoice(voice.dataset.action));
    checkVoice();
    const sortStatus = $('fixed-sort-status');
    let sendingSort = false;
    let sortTimer;

    function showSort(state) {
      disableSort(sendingSort || state.status === "running");
      sortStatus.textContent = state.mode && state.status !== "running" ? state.mode + " · " + state.message : state.message;
    }

    async function refreshSort() {
      clearTimeout(sortTimer);
      if (stopped || sendingSort) return;
      try {
        const response = await fetch("/api/fixed-sort", {cache: "no-store", signal: AbortSignal.timeout(3000)});
        if (!response.ok) throw new Error("Sort status unavailable");
        showSort(await response.json());
      } catch (_) {
        disableSort(true);
        sortStatus.textContent = "分拣状态暂不可用";
      } finally {
        if (!stopped && !sendingSort) sortTimer = setTimeout(refreshSort, 800);
      }
    }

    sortButtons.forEach(button => button.addEventListener("click", async () => {
      if (sendingSort) return;
      clearTimeout(sortTimer);
      sendingSort = true;
      disableSort(true);
      sortStatus.textContent = "正在提交分拣";
      try {
        const response = await fetch(button.id === "qst-sort-start" ? "/api/qst-sort" : "/api/fixed-sort", {
          method: "POST", headers: {"Content-Type": "application/json"}, body: "{}",
          signal: AbortSignal.timeout(3000),
        });
        if (response.ok || response.status === 409) showSort(await response.json());
      } catch (_) {
        sortStatus.textContent = "提交状态未知，正在重新查询";
      } finally {
        sendingSort = false;
        refreshSort();
      }
    }));
    window.addEventListener("pagehide", () => clearTimeout(sortTimer));
    window.addEventListener("pageshow", refreshSort);
    refreshSort();
  }
  const cameraFrame = $('camera-frame');
  if (cameraFrame) {
    const cameraStatus = $('camera-status');
    let cameraImageUrl;
    let cameraTimer;
    let cameraController;
    async function refreshCamera() {
      if (document.hidden || stopped || cameraController) return;
      const controller = new AbortController();
      cameraController = controller;
      const deadline = setTimeout(() => controller.abort(), 2600);
      let nextImageUrl;
      let delay = 125;
      try {
        const response = await fetch("/api/camera/frame.jpg", {cache: "no-store", signal: controller.signal});
        if (!response.ok) throw new Error("Camera unavailable");
        nextImageUrl = URL.createObjectURL(await response.blob());
        const image = new Image();
        image.src = nextImageUrl;
        await image.decode();
        if (controller.signal.aborted) return;
        cameraFrame.src = nextImageUrl;
        cameraFrame.hidden = false;
        if (cameraImageUrl) URL.revokeObjectURL(cameraImageUrl);
        cameraImageUrl = nextImageUrl;
        nextImageUrl = undefined;
        cameraStatus.textContent = "直播中";
        cameraStatus.className = "connection online";
      } catch (_) {
        delay = 900;
        cameraStatus.textContent = cameraImageUrl ? "画面中断，显示最后一帧" : "相机暂不可用，正在重连";
        cameraStatus.className = "connection checking";
      } finally {
        if (nextImageUrl) URL.revokeObjectURL(nextImageUrl);
        clearTimeout(deadline);
        cameraController = undefined;
        if (!document.hidden && !stopped) cameraTimer = setTimeout(refreshCamera, delay);
      }
    }
    function stopCamera() {
      clearTimeout(cameraTimer);
      cameraController?.abort();
    }
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) stopCamera();
      else refreshCamera();
    });
    window.addEventListener("pagehide", stopCamera);
    window.addEventListener("pageshow", refreshCamera);
    refreshCamera();
  }
  showPolling();
  refresh();
  setInterval(updateTimestamp, 1000);
})();
