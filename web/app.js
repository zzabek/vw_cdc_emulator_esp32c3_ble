'use strict';

// ============================================================================
//  app.js — VW CDC EMULATOR Sidebar Dashboard Logic
// ============================================================================

const HID_PRESETS = [
  ['0x0000', 'Disabled (0x0000)'],
  ['0x00CD', 'Media: Play / Pause (0x00CD)'],
  ['0x00B5', 'Media: Next Track (0x00B5)'],
  ['0x00B6', 'Media: Prev Track (0x00B6)'],
  ['0x00B7', 'Media: Stop (0x00B7)'],
  ['0x00B3', 'Media: Fast Forward (0x00B3)'],
  ['0x00B4', 'Media: Rewind (0x00B4)'],
  ['0x00E9', 'Media: Volume Up (0x00E9)'],
  ['0x00EA', 'Media: Volume Down (0x00EA)'],
  ['0x00E2', 'Media: Mute (0x00E2)'],
  ['0xF001', 'Key: F1 (0xF001)'],
  ['0xF002', 'Key: F2 (0xF002)'],
  ['0xF003', 'Key: F3 (0xF003)'],
  ['0xF004', 'Key: F4 (0xF004)'],
  ['0xF005', 'Key: F5 (0xF005)'],
  ['0xF006', 'Key: F6 (0xF006)'],
  ['0xF007', 'Key: F7 (0xF007)'],
  ['0xF008', 'Key: F8 (0xF008)'],
  ['0xF009', 'Key: F9 (0xF009)'],
  ['0xF00A', 'Key: F10 (0xF00A)'],
  ['0xF00B', 'Key: F11 (0xF00B)'],
  ['0xF00C', 'Key: F12 (0xF00C)'],
  ['0xF00D', 'Key: F13 (0xF00D)'],
  ['0xF00E', 'Key: F14 (0xF00E)'],
  ['0xF00F', 'Key: F15 (0xF00F)'],
  ['0xF010', 'Key: F16 (0xF010)'],
  ['0xF011', 'Key: F17 (0xF011)'],
  ['0xF012', 'Key: F18 (0xF012)'],
  ['0xF013', 'Key: F19 (0xF013)'],
  ['0xF014', 'Key: F20 (0xF014)'],
  ['0xF015', 'Key: F21 (0xF015)'],
  ['0xF016', 'Key: F22 (0xF016)'],
  ['0xF017', 'Key: F23 (0xF017)'],
  ['0xF018', 'Key: F24 (0xF018)'],
];

const RADIO_ACTIONS = [
  [0, 'None (BLE only)'],
  [1, 'Track +1 (Next)'],
  [2, 'Track -1 (Prev)'],
  [3, 'Sticky Disc (stays on disc)'],
  [4, 'Momentary Disc (flash 250ms & return)'],
  [5, 'Toggle SCAN'],
  [6, 'Toggle MIX'],
  [7, 'SCAN ON'],
  [8, 'PLAY normal (SCAN & MIX off)'],
];

const EXTRA_ACTIONS = [
  [0, 'None'],
  [1, 'Track +1 (Next)'],
  [2, 'Track -1 (Prev)'],
  [5, 'Toggle SCAN'],
  [7, 'SCAN ON'],
  [8, 'PLAY normal (SCAN & MIX off)'],
  [6, 'Toggle MIX'],
];

const EXTRA_BADGE_LABELS = {
  1: '+Track',
  2: '-Track',
  5: '+SCAN',
  6: '+MIX',
  7: '+SCAN ON',
  8: '+PLAY',
};

const BLE_EVENT_NAMES = {
  1: 'CONNECT',
  2: 'DISCONNECT',
  3: 'MAP_READ',
  5: 'SUB_MEDIA',
  6: 'SUB_KEYS',
  7: 'UNSUB_MEDIA',
  8: 'UNSUB_KEYS',
};

const KNOWN_VW_HINTS = {
  '0x0C': 'Likely: DISC 1 (RCD300)',
  '0x08': 'Likely: PLAY NORMAL (exit SCAN/MIX) / CD1 on RNS',
  '0x8C': 'Likely: DISC 2',
  '0x4C': 'Likely: DISC 3',
  '0xCC': 'Likely: DISC 4',
  '0x2C': 'Likely: DISC 5',
  '0xAC': 'Likely: DISC 6',
  '0xF8': 'Likely: NEXT TRACK',
  '0x78': 'Likely: PREV TRACK',
  '0xA0': 'Likely: SCAN',
  '0xE0': 'Likely: MIX / RANDOM',
  '0xD8': 'Likely: SEEK FWD',
  '0x58': 'Likely: SEEK REV',
};

const TAB_TITLES = {
  overview: 'Overview & Logs',
  discs: 'Discs CD 1–6',
  other: 'Other Buttons',
  bluetooth: 'Bluetooth & Keepalive',
  config: 'Config JSON & OTA',
};

// Single-flight request queue so AsyncTCP on ESP32-C3 handles 1 request at a time
let qBusy = false;
const qQueue = [];

function enqueueReq(url, opts, onOk, onErr) {
  qQueue.push({ url, opts: opts || {}, onOk, onErr, retried: false });
  pumpQueue();
}

function pumpQueue() {
  if (qBusy || qQueue.length === 0) return;
  qBusy = true;
  const job = qQueue.shift();

  fetch(job.url, Object.assign({ cache: 'no-store' }, job.opts))
    .then(async (res) => {
      const text = await res.text();
      if (!res.ok) {
        if (job.onErr) job.onErr(text || ('HTTP ' + res.status));
        return;
      }
      if (job.onOk) job.onOk(text);
    })
    .catch((err) => {
      if (!job.retried && (!job.opts.method || job.opts.method === 'GET')) {
        job.retried = true;
        qQueue.unshift(job);
      } else if (job.onErr) {
        job.onErr(err ? String(err) : 'Network error');
      }
    })
    .finally(() => {
      qBusy = false;
      setTimeout(pumpQueue, 30);
    });
}

function postForm(url, params, onOk, onErr) {
  const body = new URLSearchParams(params).toString();
  enqueueReq(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
    body,
  }, onOk, onErr || ((msg) => showToast(msg, true)));
}

let toastTimer = null;
function showToast(msg, isError) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.className = 'show ' + (isError ? 'toast-err' : 'toast-ok');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { el.className = ''; }, 3600);
}

function normalizeHex16(raw) {
  const clean = String(raw || '').trim().replace(/^0x/i, '');
  if (!/^[0-9a-fA-F]{1,4}$/.test(clean)) return null;
  const val = parseInt(clean, 16);
  return '0x' + val.toString(16).toUpperCase().padStart(4, '0');
}

function normalizeHex8(raw) {
  const clean = String(raw || '').trim().replace(/^0x/i, '');
  if (!/^[0-9a-fA-F]{1,2}$/.test(clean)) return null;
  const val = parseInt(clean, 16);
  return '0x' + val.toString(16).toUpperCase().padStart(2, '0');
}

function buildPresetSelectHtml(selectedHex, customAllowed) {
  const norm = normalizeHex16(selectedHex) || '0x0000';
  let found = false;
  let html = '';
  for (const [val, label] of HID_PRESETS) {
    const sel = (val === norm) ? ' selected' : '';
    if (sel) found = true;
    html += `<option value="${val}"${sel}>${label}</option>`;
  }
  if (customAllowed) {
    html += `<option value="__CUSTOM__"${found ? '' : ' selected'}>Custom Hex</option>`;
  }
  return html;
}

function populateStaticSelect(selectId, defaultHex) {
  const el = document.getElementById(selectId);
  if (!el) return;
  el.innerHTML = buildPresetSelectHtml(defaultHex, true);
}

function syncPresetToInput(selectId, inputId) {
  const sel = document.getElementById(selectId);
  const inp = document.getElementById(inputId);
  if (!sel || !inp) return;
  if (sel.value !== '__CUSTOM__') {
    inp.value = sel.value;
  }
}

function syncInputToPreset(inputId, selectId) {
  const sel = document.getElementById(selectId);
  const inp = document.getElementById(inputId);
  if (!sel || !inp) return;
  const norm = normalizeHex16(inp.value);
  const match = norm && HID_PRESETS.some(([val]) => val === norm);
  sel.value = match ? norm : '__CUSTOM__';
}

function escapeHtml(str) {
  return String(str || '')
    .replace(/&/g, '&amp;')
    .replace(/"/g, '&quot;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;');
}

// ============================================================================
//  NAVIGATION & TABS
// ============================================================================
function toggleMobileNav(open) {
  document.getElementById('sidebar').classList.toggle('open', open);
  document.getElementById('sideBackdrop').classList.toggle('open', open);
}

function switchTab(tabName) {
  document.querySelectorAll('.nav-btn').forEach((btn) => {
    btn.classList.toggle('active', btn.getAttribute('data-nav') === tabName);
  });
  document.querySelectorAll('.view').forEach((sec) => {
    sec.classList.toggle('active', sec.getAttribute('data-view') === tabName);
  });
  const label = TAB_TITLES[tabName] || 'Overview';
  document.getElementById('crumbText').textContent = 'VW CDC EMULATOR / ' + label;
  document.getElementById('viewTitle').textContent = label;
  toggleMobileNav(false);

  if (tabName === 'config') {
    loadOtaInfo();
    syncJsonPreview();
  }
}

// ============================================================================
//  STATE & MAPPING (CD 1..6 + AUTO-LEARN)
// ============================================================================
let localRows = [];
let tableDirty = false;
let keepaliveLoaded = false;
let namesLoaded = false;
let lastHighlightCode = '';
let lastState = null;

function setDirty(dirty) {
  tableDirty = dirty;
  document.getElementById('dirtyBadge').classList.toggle('hidden', !dirty);
}

function isDiscRow(row) {
  return (row.act === 3 || row.act === 4) && row.param >= 1 && row.param <= 6;
}

function actionBadgeHtml(act) {
  if (act === 3) return '<span class="pill pill-sticky">Sticky</span>';
  if (act === 4) return '<span class="pill pill-momentary">Momentary</span>';
  if (act === 5 || act === 7) return '<span class="pill pill-info">SCAN</span>';
  if (act === 6) return '<span class="pill pill-info">MIX</span>';
  if (act === 8) return '<span class="pill pill-ok">PLAY</span>';
  return '';
}

function extraActionBadgeHtml(xact) {
  const lbl = EXTRA_BADGE_LABELS[xact];
  return lbl ? `<span class="pill pill-info">${escapeHtml(lbl)}</span>` : '';
}

function buildExtraSelectHtml(selectedVal) {
  const cur = parseInt(selectedVal, 10) || 0;
  let html = '';
  for (const [val, label] of EXTRA_ACTIONS) {
    html += `<option value="${val}"${cur === val ? ' selected' : ''}>${escapeHtml(label)}</option>`;
  }
  return html;
}

function renderDiscGrid() {
  const grid = document.getElementById('discGrid');
  const warnEl = document.getElementById('noStickyWarn');

  const discItems = localRows
    .map((row, idx) => ({ row, idx }))
    .filter(({ row }) => isDiscRow(row))
    .sort((a, b) => a.row.param - b.row.param);

  document.getElementById('navDiscCount').textContent = String(discItems.length);

  if (discItems.length === 0) {
    warnEl.classList.add('hidden');
    grid.innerHTML = '<div class="muted">No disc buttons defined. Click "Reset defaults" to restore CD 1&ndash;6.</div>';
    return;
  }

  const anySticky = discItems.some(({ row }) => row.act === 3);
  warnEl.classList.toggle('hidden', anySticky);

  let stickyCnt = 0;
  let momCnt = 0;
  let html = '';
  for (const { row, idx } of discItems) {
    const isChecked = (row.act === 3);
    if (!anySticky || isChecked) stickyCnt++; else momCnt++;
    const isActive = (lastHighlightCode && row.code === lastHighlightCode);

    let modeClass = '';
    let pillHtml = '';
    if (!anySticky) {
      modeClass = 'disc-sticky';
      pillHtml = '<span class="pill pill-sticky">Sticky (auto)</span>';
    } else if (isChecked) {
      modeClass = 'disc-sticky';
      pillHtml = '<span class="pill pill-sticky">Sticky</span>';
    } else {
      modeClass = 'disc-momentary';
      pillHtml = '<span class="pill pill-momentary">Momentary</span>';
    }

    html += `<div class="disc-tile ${modeClass}${isActive ? ' row-active' : ''}" data-code="${escapeHtml(row.code)}">
      <div class="disc-tile-head">
        <div class="disc-tile-title">
          <span>CD ${row.param}</span>
          ${pillHtml}
          ${extraActionBadgeHtml(row.xact)}
        </div>
        <label class="switch-wrap">
          <input type="checkbox" class="switch" ${isChecked ? 'checked' : ''} onchange="onDiscStickyToggle(${idx}, this.checked)">
        </label>
      </div>
      <div class="disc-tile-row">
        <select id="hp_${idx}" class="disc-select-hid" onchange="onRowPreset(${idx}, this.value)">
          ${buildPresetSelectHtml(row.hid, true)}
        </select>
      </div>
      <div class="disc-tile-row">
        <span class="disc-tile-label">Extra action</span>
        <select class="disc-select-hid" onchange="onRowExtra(${idx}, this.value)">
          ${buildExtraSelectHtml(row.xact)}
        </select>
      </div>
      <div class="disc-tile-row">
        <input class="input-hex-sm" title="Packet hex" value="${escapeHtml(row.code)}" oninput="onDiscCode(${idx}, this.value)">
        <input id="hi_${idx}" class="input-hex" value="${escapeHtml(row.hid)}" oninput="onRowHex(${idx}, this.value)">
        <button type="button" class="btn-sm" onclick="testRowHid(${idx})">Test</button>
      </div>
    </div>`;
  }

  grid.innerHTML = html;
  document.getElementById('cfgSummary').textContent = `${stickyCnt} Sticky · ${momCnt} Momentary`;
}

function renderLearnedTable() {
  const tbody = document.getElementById('cmdBody');
  const learnedItems = localRows
    .map((row, idx) => ({ row, idx }))
    .filter(({ row }) => !isDiscRow(row));

  document.getElementById('navOtherCount').textContent = String(learnedItems.length);

  if (!learnedItems.length) {
    tbody.innerHTML = '<tr><td colspan="5" class="muted">No other radio buttons learned yet. Press Next, Prev, Scan, or Mix on the radio to capture them automatically.</td></tr>';
    return;
  }

  let html = '';
  for (const { row, idx } of learnedItems) {
    const isActive = (lastHighlightCode && row.code === lastHighlightCode);
    const isDiscAct = (row.act === 3 || row.act === 4);
    const hint = KNOWN_VW_HINTS[row.code] || '';

    let actOpts = '';
    for (const [val, label] of RADIO_ACTIONS) {
      actOpts += `<option value="${val}"${row.act === val ? ' selected' : ''}>${label}</option>`;
    }

    let discOpts = '';
    for (let d = 1; d <= 6; d++) {
      discOpts += `<option value="${d}"${row.param === d ? ' selected' : ''}>CD ${d}</option>`;
    }

    html += `<tr class="${isActive ? 'row-active' : ''}" data-code="${escapeHtml(row.code)}">
      <td>
        <span class="pkt-badge">${escapeHtml(row.code)}</span>
        ${hint ? `<div class="pkt-hint">${escapeHtml(hint)}</div>` : ''}
      </td>
      <td><input class="input-name" maxlength="15" value="${escapeHtml(row.name)}" oninput="onRowName(${idx}, this.value)"></td>
      <td>
        <div class="cell-stack">
          <select id="hp_${idx}" onchange="onRowPreset(${idx}, this.value)">
            ${buildPresetSelectHtml(row.hid, true)}
          </select>
          <input id="hi_${idx}" class="input-hex" value="${escapeHtml(row.hid)}" oninput="onRowHex(${idx}, this.value)">
        </div>
      </td>
      <td>
        <div class="cell-stack">
          <select onchange="onRowAction(${idx}, this.value)">${actOpts}</select>
          <select class="select-disc ${isDiscAct ? '' : 'hidden'}" onchange="onRowParam(${idx}, this.value)">${discOpts}</select>
          <span id="ab_${idx}">${actionBadgeHtml(row.act)}</span>
        </div>
      </td>
      <td>
        <div class="cell-stack">
          <button type="button" class="btn-sm" onclick="testRowHid(${idx})">Test</button>
          <button type="button" class="btn-sm btn-danger" onclick="deleteRow('${escapeHtml(row.code)}')">Delete</button>
        </div>
      </td>
    </tr>`;
  }

  tbody.innerHTML = html;
}

function renderAllMappings() {
  renderDiscGrid();
  renderLearnedTable();
}

function onDiscStickyToggle(idx, checked) {
  localRows[idx].act = checked ? 3 : 4;
  setDirty(true);
  renderDiscGrid();
}

function onDiscCode(idx, val) {
  localRows[idx].code = val;
  setDirty(true);
}

function onRowName(idx, val) {
  localRows[idx].name = val.replace(/[\t\r\n]/g, ' ').slice(0, 15);
  setDirty(true);
}

function onRowPreset(idx, val) {
  if (val !== '__CUSTOM__') {
    localRows[idx].hid = val;
    document.getElementById('hi_' + idx).value = val;
    setDirty(true);
  }
}

function onRowHex(idx, val) {
  localRows[idx].hid = val;
  const norm = normalizeHex16(val);
  const sel = document.getElementById('hp_' + idx);
  if (sel) {
    const match = norm && HID_PRESETS.some(([preset]) => preset === norm);
    sel.value = match ? norm : '__CUSTOM__';
  }
  setDirty(true);
}

function onRowAction(idx, val) {
  const act = parseInt(val, 10) || 0;
  localRows[idx].act = act;
  if (act === 3 || act === 4) {
    if (localRows[idx].param < 1 || localRows[idx].param > 6) {
      localRows[idx].param = 1;
    }
  } else {
    localRows[idx].param = 0;
    localRows[idx].xact = 0;
  }
  setDirty(true);
  renderAllMappings();
}

function onRowParam(idx, val) {
  localRows[idx].param = parseInt(val, 10) || 1;
  setDirty(true);
}

function onRowExtra(idx, val) {
  localRows[idx].xact = parseInt(val, 10) || 0;
  setDirty(true);
  renderDiscGrid();
}

function testRowHid(idx) {
  const hex = normalizeHex16(localRows[idx].hid);
  if (!hex || hex === '0x0000') {
    showToast('Row has no HID code assigned (0x0000)', true);
    return;
  }
  postForm('/api/cmd', { c: hex }, (txt) => showToast(txt, false));
}

function deleteRow(code) {
  postForm('/api/btn/delete', { code }, (txt) => {
    setDirty(false);
    showToast(txt, false);
    fetchStateNow();
  });
}

function buildRowsPayload(rows) {
  const lines = [];
  for (const row of rows) {
    const code = normalizeHex8(row.code);
    const hid  = normalizeHex16(row.hid);
    if (!code) return { err: 'Invalid packet code: ' + row.code };
    if (!hid)  return { err: 'Invalid HID hex in ' + row.name + ': ' + row.hid };
    const cleanName = (row.name || ('CMD_' + code)).replace(/[\t\r\n]/g, ' ').trim();
    const isDisc = (row.act === 3 || row.act === 4);
    const param  = isDisc ? (row.param || 1) : 0;
    const xact   = isDisc ? (parseInt(row.xact, 10) || 0) : 0;
    lines.push(`${code}\t${cleanName}\t${hid}\t${row.act}\t${param}\t${xact}`);
  }
  return { payload: lines.join('\n') };
}

function saveAllButtons() {
  const built = buildRowsPayload(localRows);
  if (built.err) {
    showToast(built.err, true);
    return;
  }
  postForm('/api/btns/save', { rows: built.payload }, (txt) => {
    setDirty(false);
    showToast(txt, false);
    fetchStateNow();
  });
}

function resetDiscDefaults() {
  if (!confirm('Restore default CD 1-6 mapping (CD 1-3 Sticky, CD 4-6 Momentary, F1-F6)?')) return;
  postForm('/api/btn/reset', { mode: 'defaults' }, (txt) => {
    setDirty(false);
    showToast(txt, false);
    fetchStateNow();
  });
}

function clearLearnedButtons() {
  if (!confirm('Remove all extra learned buttons (keeps CD 1-6)?')) return;
  postForm('/api/btn/reset', { mode: 'learned' }, (txt) => {
    setDirty(false);
    showToast(txt, false);
    fetchStateNow();
  });
}

function toggleAddManual() {
  document.getElementById('manualAddBox').classList.toggle('hidden');
}

function addManualEntry() {
  const code = normalizeHex8(document.getElementById('addCode').value);
  const hid  = normalizeHex16(document.getElementById('addHid').value);
  const name = (document.getElementById('addName').value || '').replace(/[\t\r\n]/g, ' ').trim();
  if (!code) { showToast('Enter a valid 1-byte packet hex (e.g. 0xF8)', true); return; }
  if (!hid)  { showToast('Enter a valid 16-bit HID code (e.g. 0x00CD)', true); return; }

  const existing = localRows.find((r) => r.code === code);
  if (existing) {
    existing.name = name || existing.name;
    existing.hid  = hid;
  } else {
    localRows.push({
      code,
      name: (name || ('CMD_' + code)).slice(0, 15),
      hid,
      act: 0,
      param: 0,
      xact: 0,
    });
  }
  setDirty(true);
  renderAllMappings();
  document.getElementById('addCode').value = '';
  document.getElementById('addName').value = '';
  showToast('Added ' + code + ' — click Save in bottom bar to persist', false);
}

// ============================================================================
//  DEVICE NAMES, BLUETOOTH & KEEPALIVE
// ============================================================================
function saveDeviceNames() {
  const ble  = document.getElementById('devBleName').value.trim();
  const wifi = document.getElementById('devWifiSsid').value.trim();
  if (!ble || ble.length > 24) {
    showToast('Bluetooth name must be 1–24 ASCII characters', true);
    return;
  }
  if (!wifi || wifi.length > 32) {
    showToast('Wi-Fi SSID must be 1–32 ASCII characters', true);
    return;
  }
  if (!confirm(`Save BLE "${ble}" & Wi-Fi "${wifi}" and reboot ESP32-C3?\n\nReconnect to Wi-Fi "${wifi}" after ~15s. Re-pair phone if BLE name changed.`)) {
    return;
  }
  postForm('/api/device/names', { ble, wifi, reboot: '1' }, (txt) => {
    namesLoaded = false;
    showToast(txt, false);
  });
}

function saveKeepalive() {
  const en = document.getElementById('kaEnabled').checked ? '1' : '0';
  const ms = parseInt(document.getElementById('kaInterval').value, 10) || 5000;
  const hid = normalizeHex16(document.getElementById('kaCode').value);
  if (!hid) {
    showToast('Invalid keepalive HID hex code', true);
    return;
  }
  postForm('/api/keepalive', { en, ms: String(ms), hid }, (txt) => {
    keepaliveLoaded = false;
    showToast(txt, false);
  });
}

function sendManualTest() {
  const hid = normalizeHex16(document.getElementById('testHex').value);
  if (!hid || hid === '0x0000') {
    showToast('Enter a valid HID code (0x0001..0x03FF or 0xF001..0xF018)', true);
    return;
  }
  postForm('/api/cmd', { c: hid }, (txt) => showToast(txt, false));
}

function toggleAdv() {
  postForm('/api/tadv', {}, (txt) => { showToast(txt, false); fetchStateNow(); });
}

function togglePrefix() {
  postForm('/api/prefix', {}, (txt) => { showToast(txt, false); fetchStateNow(); });
}

function deleteBonds() {
  const bleName = (lastState && lastState.names && lastState.names.ble) || 'device';
  const msg = `Delete all BLE pairings and reboot?\n\nAfter reboot on your phone:\n1. Bluetooth settings -> ${bleName} -> Forget device\n2. Re-pair cleanly so Android refreshes the HID descriptor.`;
  if (!confirm(msg)) return;
  postForm('/api/delbonds', {}, (txt) => {
    showToast(txt, false);
    setTimeout(() => location.reload(), 18000);
  });
}

// ============================================================================
//  LIVE CDC & BLE BUS CONSOLE (ACTIVE ONLY WHILE PAGE IS OPEN)
// ============================================================================
let liveFeedEnabled = true;
let lastLogSeq = 0;
let logFilter = 'all';
let autoScrollLogs = true;
const logEntries = [];

function formatMsTime(ms) {
  const totalSec = Math.floor(ms / 1000);
  const hh = String(Math.floor(totalSec / 3600) % 24).padStart(2, '0');
  const mm = String(Math.floor((totalSec % 3600) / 60)).padStart(2, '0');
  const ss = String(totalSec % 60).padStart(2, '0');
  const mmm = String(ms % 1000).padStart(3, '0');
  return `${hh}:${mm}:${ss}.${mmm}`;
}

function renderConsole() {
  const box = document.getElementById('consoleBox');
  const filtered = logEntries.filter((e) => logFilter === 'all' || String(e.cat) === logFilter);

  if (!filtered.length) {
    box.innerHTML = `<div class="muted">${liveFeedEnabled ? 'Waiting for radio / BLE bus packets...' : 'Live Bus Feed paused.'}</div>`;
    return;
  }

  let html = '';
  for (const e of filtered) {
    let tagCls = 'tag-sys';
    let tagTxt = '[SYS]';
    if (e.cat === 1) { tagCls = 'tag-cdc'; tagTxt = '[CDC RX]'; }
    else if (e.cat === 2) { tagCls = 'tag-ble'; tagTxt = '[BLE HID]'; }

    html += `<div class="log-line"><span class="log-ts">[${formatMsTime(e.ms)}]</span><span class="log-tag ${tagCls}">${tagTxt}</span><span>${escapeHtml(e.text)}</span></div>`;
  }
  box.innerHTML = html;
  if (autoScrollLogs) {
    box.scrollTop = box.scrollHeight;
  }
}

function toggleLiveFeed(on) {
  liveFeedEnabled = !!on;
  postForm('/api/logs/feed', { on: liveFeedEnabled ? '1' : '0' }, (txt) => {
    showToast(txt, false);
    renderConsole();
  });
}

function setLogFilter(filter) {
  logFilter = filter;
  document.querySelectorAll('.filter-btn').forEach((b) => {
    b.classList.toggle('active', b.getAttribute('data-filter') === filter);
  });
  renderConsole();
}

function toggleAutoScroll() {
  autoScrollLogs = !autoScrollLogs;
  document.getElementById('autoScrollBtn').textContent = 'Auto-Scroll: ' + (autoScrollLogs ? 'ON' : 'OFF');
}

function clearConsoleLogs() {
  logEntries.length = 0;
  renderConsole();
  postForm('/api/logs/clear', {}, () => {});
}

// ============================================================================
//  CONFIG JSON BACKUP & RESTORE
// ============================================================================
function buildConfigObject() {
  const ble = document.getElementById('devBleName').value.trim() || (lastState && lastState.names && lastState.names.ble) || '';
  const wifi = document.getElementById('devWifiSsid').value.trim() || (lastState && lastState.names && lastState.names.wifi) || '';
  return {
    device: 'VW CDC EMULATOR',
    firmware: (lastState && lastState.fw) || '',
    names: { ble, wifi },
    keepalive: {
      enabled: document.getElementById('kaEnabled').checked,
      intervalMs: parseInt(document.getElementById('kaInterval').value, 10) || 5000,
      hidCode: normalizeHex16(document.getElementById('kaCode').value) || '0xF008',
    },
    buttons: localRows,
  };
}

function syncJsonPreview() {
  document.getElementById('jsonPreview').value = JSON.stringify(buildConfigObject(), null, 2);
}

function exportConfigJson() {
  const blob = new Blob([JSON.stringify(buildConfigObject(), null, 2)], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = 'vw-cdc-config.json';
  a.click();
  URL.revokeObjectURL(url);
}

function importConfigFile(input) {
  const file = input.files && input.files[0];
  if (!file) return;
  const reader = new FileReader();
  reader.onload = () => {
    document.getElementById('jsonPreview').value = String(reader.result || '');
    switchTab('config');
    applyRawJson();
  };
  reader.readAsText(file);
  input.value = '';
}

function applyRawJson() {
  let obj;
  try {
    obj = JSON.parse(document.getElementById('jsonPreview').value);
  } catch (e) {
    showToast('Invalid JSON syntax', true);
    return;
  }
  if (!obj || !Array.isArray(obj.buttons)) {
    showToast('JSON must contain a "buttons" array', true);
    return;
  }
  const built = buildRowsPayload(obj.buttons);
  if (built.err) {
    showToast(built.err, true);
    return;
  }

  postForm('/api/btns/save', { rows: built.payload }, (txt) => {
    setDirty(false);
    if (obj.keepalive) {
      postForm('/api/keepalive', {
        en: obj.keepalive.enabled ? '1' : '0',
        ms: String(obj.keepalive.intervalMs || 5000),
        hid: obj.keepalive.hidCode || '0xF008',
      }, () => { keepaliveLoaded = false; });
    }
    if (obj.names && obj.names.ble && obj.names.wifi) {
      postForm('/api/device/names', {
        ble: obj.names.ble,
        wifi: obj.names.wifi,
        reboot: '0',
      }, () => { namesLoaded = false; });
    }
    showToast(txt + ' (JSON applied)', false);
    fetchStateNow();
  });
}

// ============================================================================
//  IN-PAGE OTA FIRMWARE UPDATE + MD5 CHECK
// ============================================================================
let maxFirmwareBytes = 1966080;

function md5Hex(bytes) {
  const K = new Uint32Array(64);
  for (let i = 0; i < 64; i++) {
    K[i] = (Math.floor(Math.abs(Math.sin(i + 1)) * 4294967296)) >>> 0;
  }
  const S = [
    7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22,
    5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20,
    4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23,
    6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21
  ];
  const origLen = bytes.length;
  const paddedLen = (((origLen + 8) >> 6) + 1) << 6;
  const buf = new Uint8Array(paddedLen);
  buf.set(bytes);
  buf[origLen] = 0x80;
  const dv = new DataView(buf.buffer);
  dv.setUint32(paddedLen - 8, (origLen * 8) >>> 0, true);
  dv.setUint32(paddedLen - 4, (origLen >>> 29) >>> 0, true);

  let a0 = 0x67452301, b0 = 0xefcdab89, c0 = 0x98badcfe, d0 = 0x10325476;
  const M = new Uint32Array(16);
  for (let offset = 0; offset < paddedLen; offset += 64) {
    for (let j = 0; j < 16; j++) M[j] = dv.getUint32(offset + j * 4, true);
    let A = a0, B = b0, C = c0, D = d0;
    for (let i = 0; i < 64; i++) {
      let F, g;
      if (i < 16) { F = (B & C) | (~B & D); g = i; }
      else if (i < 32) { F = (D & B) | (~D & C); g = (5 * i + 1) & 15; }
      else if (i < 48) { F = B ^ C ^ D; g = (3 * i + 5) & 15; }
      else { F = C ^ (B | ~D); g = (7 * i) & 15; }
      const tmp = D;
      D = C; C = B;
      const sum = (A + F + K[i] + M[g]) >>> 0;
      const s = S[i];
      B = (B + ((sum << s) | (sum >>> (32 - s)))) >>> 0;
      A = tmp;
    }
    a0 = (a0 + A) >>> 0; b0 = (b0 + B) >>> 0;
    c0 = (c0 + C) >>> 0; d0 = (d0 + D) >>> 0;
  }
  const out = new Uint8Array(16);
  const outDv = new DataView(out.buffer);
  outDv.setUint32(0, a0, true); outDv.setUint32(4, b0, true);
  outDv.setUint32(8, c0, true); outDv.setUint32(12, d0, true);
  return Array.from(out, (b) => b.toString(16).padStart(2, '0')).join('');
}

function loadOtaInfo() {
  enqueueReq('/api/ota/info', { method: 'GET' }, (txt) => {
    try {
      const d = JSON.parse(txt);
      if (d.maxSize) maxFirmwareBytes = d.maxSize;
      document.getElementById('otaPartInfo').textContent =
        `Slot: ${d.part || '?'} · Max ${(maxFirmwareBytes / 1048576).toFixed(2)} MB`;
      const vp = document.getElementById('otaVerifyPill');
      vp.textContent = d.pendingVerify ? 'Pending Verify' : 'Confirmed Valid';
      vp.className = 'pill ' + (d.pendingVerify ? 'pill-warn' : 'pill-ok');
      document.getElementById('rollbackBtn').disabled = !d.canRollback;
    } catch (e) {}
  });
}

function onOtaFilePicked() {
  const f = document.getElementById('fwFile').files[0];
  document.getElementById('otaFileInfo').textContent = f
    ? `${f.name} (${f.size.toLocaleString()} B)`
    : 'ESP32-C3 header (0xE9) & MD5 verified automatically';
}

async function uploadFirmware() {
  const fileInput = document.getElementById('fwFile');
  const statusEl = document.getElementById('otaStatus');
  const fillEl = document.getElementById('progressFill');
  const btn = document.getElementById('uploadBtn');

  if (!fileInput.files.length) {
    statusEl.textContent = 'Select a .bin firmware file first.';
    return;
  }
  const file = fileInput.files[0];
  if (!file.name.toLowerCase().endsWith('.bin')) {
    statusEl.textContent = 'Rejected: file must end with .bin';
    return;
  }
  if (file.size < 65536 || file.size > maxFirmwareBytes) {
    statusEl.textContent = `Rejected: size ${file.size} B outside 65536..${maxFirmwareBytes} B`;
    return;
  }

  btn.disabled = true;
  fillEl.style.width = '0%';
  statusEl.textContent = 'Validating 0xE9 header & computing MD5...';

  let md5 = '';
  try {
    const bytes = new Uint8Array(await file.arrayBuffer());
    if (bytes[0] !== 0xE9) {
      btn.disabled = false;
      statusEl.textContent = `Rejected: bad magic byte 0x${bytes[0].toString(16).toUpperCase()} (expected 0xE9)`;
      return;
    }
    md5 = md5Hex(bytes);
  } catch (e) {
    btn.disabled = false;
    statusEl.textContent = 'Read error: ' + e;
    return;
  }

  document.getElementById('otaFileInfo').textContent = `${file.name} · MD5: ${md5}`;
  statusEl.textContent = `Uploading (${md5})...`;

  const fd = new FormData();
  fd.append('update', file, file.name);
  const xhr = new XMLHttpRequest();
  xhr.open('POST', `/update?size=${encodeURIComponent(file.size)}&md5=${encodeURIComponent(md5)}`);
  xhr.upload.onprogress = (e) => {
    if (e.lengthComputable) {
      const pct = Math.round((e.loaded * 100) / e.total);
      fillEl.style.width = pct + '%';
      statusEl.textContent = `Uploading: ${pct}% (${e.loaded.toLocaleString()} / ${e.total.toLocaleString()} B)\nMD5: ${md5}`;
    }
  };
  xhr.onload = () => {
    btn.disabled = false;
    statusEl.textContent = (xhr.responseText || ('HTTP ' + xhr.status)) + `\nMD5: ${md5}`;
    if (xhr.status === 200) {
      fillEl.style.width = '100%';
      statusEl.textContent += '\nRebooting ESP32-C3... Reloading in 18s.';
      setTimeout(() => location.reload(), 18000);
    }
  };
  xhr.onerror = () => {
    btn.disabled = false;
    statusEl.textContent = 'Connection lost during upload. Previous firmware remains intact.';
  };
  xhr.send(fd);
}

function triggerRollback() {
  if (!confirm('Roll back to the previous OTA firmware slot and reboot ESP32-C3?')) return;
  postForm('/api/ota/rollback', {}, (txt) => {
    document.getElementById('otaStatus').textContent = txt + '\nReloading in 18s.';
    setTimeout(() => location.reload(), 18000);
  });
}

// Drag & Drop wiring for JSON & OTA
function bindDropzone(elId, onFile) {
  const el = document.getElementById(elId);
  if (!el) return;
  el.addEventListener('dragover', (e) => { e.preventDefault(); el.classList.add('dragover'); });
  el.addEventListener('dragleave', () => el.classList.remove('dragover'));
  el.addEventListener('drop', (e) => {
    e.preventDefault();
    el.classList.remove('dragover');
    if (e.dataTransfer && e.dataTransfer.files.length) onFile(e.dataTransfer.files[0]);
  });
}

bindDropzone('jsonDrop', (file) => {
  const dt = new DataTransfer();
  dt.items.add(file);
  const input = document.getElementById('jsonFileIn');
  input.files = dt.files;
  importConfigFile(input);
});

bindDropzone('otaDrop', (file) => {
  const dt = new DataTransfer();
  dt.items.add(file);
  document.getElementById('fwFile').files = dt.files;
  onOtaFilePicked();
});

// ============================================================================
//  DIAGNOSTICS & POLLING
// ============================================================================
function loadDump() {
  enqueueReq('/api/dump', { method: 'GET' }, (txt) => {
    const el = document.getElementById('dumpBox');
    el.value = txt;
    el.focus();
    el.select();
  });
}

function copyDump() {
  const el = document.getElementById('dumpBox');
  if (!el.value) { loadDump(); return; }
  if (navigator.clipboard) {
    navigator.clipboard.writeText(el.value).then(() => showToast('Diagnostic dump copied', false));
  } else {
    el.select();
    document.execCommand('copy');
    showToast('Diagnostic dump copied', false);
  }
}

function updateActiveHighlights() {
  document.querySelectorAll('[data-code]').forEach((el) => {
    const code = el.getAttribute('data-code');
    el.classList.toggle('row-active', !!(lastHighlightCode && code === lastHighlightCode));
  });
}

function applyState(d) {
  lastState = d;
  if (d.fw) document.getElementById('fwBadge').textContent = d.fw;

  const badge = document.getElementById('bleBadge');
  badge.textContent = d.con ? 'BLE Connected' : 'BLE Disconnected';
  badge.className = 'pill ' + (d.con ? 'pill-ok' : 'pill-err');

  document.getElementById('bleDot').className = 'dot ' + (d.con ? 'dot-ok' : 'dot-err');
  document.getElementById('bleText').textContent = d.con ? 'Connected' : 'Disconnected';
  document.getElementById('advText').textContent = d.adv ? 'Active' : 'Inactive';

  if (d.names && !namesLoaded) {
    namesLoaded = true;
    document.getElementById('devBleName').value = d.names.ble || '';
    document.getElementById('devWifiSsid').value = d.names.wifi || '';
  }

  if (d.ka && !keepaliveLoaded) {
    keepaliveLoaded = true;
    document.getElementById('kaEnabled').checked = !!d.ka.en;
    document.getElementById('kaInterval').value = d.ka.ms;
    document.getElementById('kaCode').value = d.ka.hid;
    syncInputToPreset('kaCode', 'kaPreset');
  }
  if (d.ka) {
    document.getElementById('kaSummary').textContent = d.ka.en
      ? `Keepalive: ${d.ka.ms}ms (${d.ka.hid})`
      : 'Keepalive: Disabled';
  }

  if (d.lastRx && d.lastRx.valid) {
    const hint = KNOWN_VW_HINTS[d.lastRx.code] || '';
    const ageStr = `${(d.lastRx.ageMs / 1000).toFixed(1)}s ago`;
    document.getElementById('lastRxCode').textContent = d.lastRx.code;
    document.getElementById('lastRxName').textContent = d.lastRx.name;
    document.getElementById('lastRxHint').textContent = hint ? ` · ${hint}` : '';
    document.getElementById('lastRxAge').textContent = ageStr;

    document.getElementById('otherLastCode').textContent = d.lastRx.code;
    document.getElementById('otherLastName').textContent = d.lastRx.name;
    document.getElementById('otherLastHint').textContent = hint ? ` (${hint})` : '';
    document.getElementById('otherLastAge').textContent = ageStr;

    document.getElementById('sideLastRx').textContent = `${d.lastRx.code} ${d.lastRx.name} (${ageStr})`;
    lastHighlightCode = d.lastRx.code;
  }

  if (Array.isArray(d.btns)) {
    if (!tableDirty) {
      const serverJson = JSON.stringify(d.btns);
      if (serverJson !== JSON.stringify(localRows)) {
        localRows = d.btns;
        renderAllMappings();
      } else {
        updateActiveHighlights();
      }
    } else {
      let added = false;
      for (const srvRow of d.btns) {
        if (!localRows.some((r) => r.code === srvRow.code)) {
          localRows.push(srvRow);
          added = true;
        }
      }
      if (added) renderLearnedTable();
    }
  }

  if (d.logs) {
    if (typeof d.logs.seq === 'number' && d.logs.seq > lastLogSeq) {
      lastLogSeq = d.logs.seq;
    }
    if (Array.isArray(d.logs.items) && d.logs.items.length > 0) {
      for (const [seq, ms, cat, text] of d.logs.items) {
        if (!logEntries.some((x) => x.seq === seq)) {
          logEntries.push({ seq, ms, cat, text });
        }
      }
      if (logEntries.length > 120) {
        logEntries.splice(0, logEntries.length - 120);
      }
      renderConsole();
    }
  }

  if (d.dbg) {
    document.getElementById('mSubs').textContent = d.dbg.mSubs;
    document.getElementById('kSubs').textContent = d.dbg.kSubs;
    document.getElementById('sideBleMeta').textContent =
      `Adv: ${d.adv ? 'On' : 'Off'} · Subs: M${d.dbg.mSubs}/K${d.dbg.kSubs}`;
    document.getElementById('btCardMeta').textContent =
      `${d.con ? 'Connected' : 'Disconnected'} · Adv: ${d.adv ? 'Active' : 'Inactive'} · Subs: Media ${d.dbg.mSubs} / Keys ${d.dbg.kSubs}`;

    document.getElementById('diagCounters').textContent =
      `Connections: ${d.dbg.conCnt} | Disconnects: ${d.dbg.discCnt}\n` +
      `Report Map reads: ${d.dbg.mapRds}${d.dbg.mapRds === 0 ? ' (0 = phone may use cached GATT)' : ''}\n` +
      `Media subs: ${d.dbg.mSubs} | Keyboard subs: ${d.dbg.kSubs}\n` +
      `Reports sent: ${d.dbg.sends} | Rejected: ${d.dbg.rej}\n` +
      `Last report: ${d.dbg.lastCode} -> [${d.dbg.lastRpt}] @ ${d.dbg.lastMs} ms\n` +
      `Report ID prefix: ${d.dbg.pfx ? 'ON' : 'OFF'}`;

    const evts = (d.dbg.evts || []).map(([t, ms]) =>
      `${BLE_EVENT_NAMES[t] || ('?' + t)}@${ms}ms`
    ).join(' | ');
    document.getElementById('diagEvents').textContent = 'Events: ' + (evts || 'none');
  }
}

function fetchStateNow() {
  const url = `/api/state?since=${lastLogSeq}&feed=${liveFeedEnabled ? 1 : 0}`;
  enqueueReq(url, { method: 'GET' }, (txt) => {
    try { applyState(JSON.parse(txt)); } catch (e) {}
  });
}

function pollLoop() {
  fetchStateNow();
  setTimeout(pollLoop, 1500);
}

populateStaticSelect('testPreset', '0x00CD');
populateStaticSelect('addHidPreset', '0x0000');
populateStaticSelect('kaPreset', '0xF008');
pollLoop();
