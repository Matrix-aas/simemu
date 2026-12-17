// ---------- RAM watch, client-side ASAP2 .a2l browser & live hex memory peek ----------
Object.assign(T, {
  v_ram: ['ОЗУ (RAM)', 'RAM watch'],
  p_ram_list: ['Наблюдаемые переменные ОЗУ (Zero-Patch, 100 Гц)', 'Watched RAM variables (Zero-Patch, 100 Hz)'],
  p_ram_edit: ['Добавить / изменить переменную ОЗУ', 'Add / edit RAM variable'],
  p_ram_a2l: ['Браузер ASAP2 (.a2l) — MEASUREMENT', 'ASAP2 (.a2l) browser — MEASUREMENT'],
  p_ram_peek: ['Живой дамп памяти (Hex / Dec)', 'Live memory inspector (Hex / Dec)'],
  rw_preset: ['★ Пресет (проверенный)', '★ Verified preset'],
  tip_rw_preset: ['Загрузить набор проверенных внутренних переменных ОЗУ для текущей прошивки (только чтение).', 'Load verified internal RAM variables for the current ECU box code (read-only).'],
  rw_export: ['⇩ Экспорт JSON', '⇩ Export JSON'],
  rw_import: ['⇧ Импорт JSON / CSV', '⇧ Import JSON / CSV'],
  rw_rec_all: ['● Все в регистратор', '● Record all RAM'],
  rw_clear: ['Очистить', 'Clear'],
  rw_confirm_clear: ['Удалить все наблюдаемые переменные ОЗУ?', 'Remove all watched RAM variables?'],
  rw_empty: ['Список пуст. Добавьте адрес вручную ниже, загрузите пресет или откройте свой .a2l файл.', 'Watch list is empty. Add an address below, load a preset, or open your own .a2l file.'],
  rw_name: ['Имя канала', 'Channel name'], rw_target: ['Блок', 'Target'], rw_addr: ['Адрес (hex)', 'Address (hex)'],
  rw_type: ['Тип', 'Type'], rw_be: ['Big-endian', 'Big-endian'], rw_mask: ['Маска бит (hex)', 'Bit mask (hex)'],
  rw_scale: ['Множитель', 'Scale'], rw_offset: ['Смещение', 'Offset'], rw_unit: ['Ед. изм.', 'Unit'],
  rw_dec: ['Знаков', 'Decimals'], rw_desc: ['Описание', 'Description'],
  rw_save: ['+ Добавить / Обновить', '+ Add / Update'], rw_reset_form: ['Сброс формы', 'Reset form'],
  rw_rat_toggle: ['Рациональная формула (a·x + b) / (c + d·x)', 'Rational formula (a·x + b) / (c + d·x)'],
  rw_hint: ['Чтение ОЗУ выполняется хостом без изменения байтов прошивки (Zero-Patch). Каждая переменная сразу доступна как канал ram.<имя> на графиках, приборах, в 100 Гц регистраторе (CSV) и для трассировки рабочей точки на картах. Сегменты TriCore: DSPR 0xD0000000…, LMU 0x90000000 / 0xB0000000, PSPR 0xC0000000…',
    'RAM reads happen purely on the host without patching a single firmware byte (Zero-Patch). Every watched variable automatically appears as ram.<name> in Charts, Gauges, 100 Hz Recorder (CSV), and Calibration map operating-point tracing. TriCore segments: DSPR 0xD0000000…, LMU 0x90000000 / 0xB0000000, PSPR 0xC0000000…'],
  rw_a2l_pick: ['Открыть .a2l…', 'Open .a2l…'],
  rw_a2l_ph: ['Поиск по имени, адресу 0x…, единице, описанию…', 'Search by name, 0x… address, unit, description…'],
  rw_a2l_hint: ['Файл .a2l разбирается локально в браузере (подходит даже для OEM A2L на 50+ МБ): на сервер отправляются только выбранные переменные.',
    'The .a2l file is parsed locally in your browser (works smoothly even on 50+ MB OEM A2Ls); only variables you click "+ Watch" on are sent to the server.'],
  rw_a2l_none: ['Загрузите свой .a2l файл (ASAP2 MEASUREMENT + COMPU_METHOD), чтобы искать переменные по имени.', 'Open your own .a2l file (ASAP2 MEASUREMENT + COMPU_METHOD) to search variables by name.'],
  rw_peek_go: ['Прочитать', 'Peek'], rw_peek_auto: ['Автообновление', 'Auto-refresh'],
  rw_peek_watch: ['→ В форму наблюдения', '→ Fill watch form'],
  rw_peek_hint: ['Клик по байту выбирает смещение для декодирования u8/i8/u16/i16/u32/f32. Изменившиеся с прошлого чтения байты подсвечиваются голубым.',
    'Click any byte to inspect u8/i8/u16/i16/u32/f32 at that offset. Bytes that changed since the previous read flash cyan.'],
  rw_watch_btn: ['+ Следить', '+ Watch'], rw_watched_btn: ['✓ В списке', '✓ Watching'],
  rw_api_note: ['HTTP API для скриптов: GET/POST /api/ws/ram · GET /api/ws/ram/read?target=ecu&addr=0xD001249E&len=16 · POST /api/ws/ram/read',
    'HTTP API for scripts: GET/POST /api/ws/ram · GET /api/ws/ram/read?target=ecu&addr=0xD001249E&len=16 · POST /api/ws/ram/read'],
});

const RW = {
  items: [],
  boxCode: '',
  hasPreset: false,
  restored: false,
  syncBusy: false,
  a2l: [],        // parsed client-side A2L measurements
  a2lFile: '',
  a2lCompu: 0,
  peek: null,     // last RamPeekResult
  peekPrev: null, // previous bytes for live diff highlight
  peekOff: 0,
  peekAuto: false,
  peekBusy: false,
  peekTimer: 0,
};

function rwSaveLocal() {
  if (!RW.boxCode) return;
  LS.set('ram_watch_' + RW.boxCode, RW.items.map(x => ({
    name: x.name, target: x.target, address: x.address, data_type: x.data_type,
    big_endian: !!x.big_endian, bit_mask: x.bit_mask ?? null,
    scale: x.scale, offset: x.offset, formula: x.formula ?? null,
    unit: x.unit || '', description: x.description || '', decimals: x.decimals ?? null,
  })));
}

function rwApplyServer(d, save = true) {
  RW.items = d.items || [];
  RW.boxCode = d.box_code || RW.boxCode;
  RW.hasPreset = !!d.has_verified_preset;
  if (save) rwSaveLocal();
  const nb = $('nb-ram');
  if (nb) { nb.hidden = !RW.items.length; nb.textContent = RW.items.length; nb.className = 'badge info'; }
  if (CUR_VIEW === 'ram') { renderRamTable(); renderA2lList(); }
}

async function rwRefresh() {
  const d = await api('/api/ws/ram');
  rwApplyServer(d, false);
  return d;
}

function rwSanitizeName(raw) {
  let out = '';
  for (const ch of String(raw || '').trim()) {
    if (out.length >= 64) break;
    if (/[A-Za-z0-9_-]/.test(ch)) out += ch;
    else if (/[.\[\] /:]/.test(ch) && out && !out.endsWith('_')) out += '_';
  }
  return out.replace(/_+$/, '');
}

// ---------- Client-side ASAP2 (.a2l) parser (same semantics as simemu_damos::a2l) ----------
function parseA2lClient(src) {
  const n = src.length;
  let i = 0;
  function nextTok() {
    while (i < n) {
      const c = src.charCodeAt(i);
      if (c <= 32) { i++; continue; }
      if (c === 47 && i + 1 < n) {
        const c2 = src.charCodeAt(i + 1);
        if (c2 === 42) { // /* ... */
          i += 2;
          const end = src.indexOf('*/', i);
          i = end < 0 ? n : end + 2;
          continue;
        }
        if (c2 === 47) { // // ...
          i += 2;
          const end = src.indexOf('\n', i);
          i = end < 0 ? n : end + 1;
          continue;
        }
      }
      if (c === 34) { // "..."
        i++;
        let s = '';
        while (i < n) {
          const ch = src.charCodeAt(i);
          if (ch === 34) {
            if (i + 1 < n && src.charCodeAt(i + 1) === 34) { s += '"'; i += 2; continue; }
            i++; break;
          }
          if (ch === 92 && i + 1 < n) {
            const escCh = src[i + 1];
            s += escCh === 'n' ? '\n' : escCh === 't' ? '\t' : escCh === 'r' ? '\r' : escCh;
            i += 2; continue;
          }
          s += src[i++];
        }
        return { str: true, v: s };
      }
      const start = i;
      while (i < n) {
        const ch = src.charCodeAt(i);
        if (ch <= 32 || ch === 34) break;
        if (ch === 47 && i + 1 < n && (src.charCodeAt(i + 1) === 42 || src.charCodeAt(i + 1) === 47)) break;
        i++;
      }
      return { str: false, v: src.slice(start, i) };
    }
    return null;
  }
  const isWord = (tk, w) => tk && !tk.str && tk.v.toUpperCase() === w;
  function skipBlock() {
    let depth = 1;
    while (depth > 0) {
      const tk = nextTok();
      if (!tk) break;
      if (isWord(tk, '/BEGIN')) { nextTok(); depth++; }
      else if (isWord(tk, '/END')) { nextTok(); depth--; }
    }
  }
  const parseU32 = s => {
    const t = String(s || '').trim();
    const v = /^0x/i.test(t) ? parseInt(t.slice(2), 16) : /^\d+$/.test(t) ? parseInt(t, 10) : NaN;
    return Number.isInteger(v) && v >= 0 && v <= 0xFFFFFFFF ? v : null;
  };
  const parseDec = fmt => {
    const m = String(fmt || '').match(/\.(\d+)/);
    return m ? Math.min(9, parseInt(m[1], 10)) : null;
  };
  const DT_MAP = {
    UBYTE: 'u8', U8: 'u8', UINT8: 'u8', BOOLEAN: 'u8', BOOL: 'u8',
    SBYTE: 'i8', I8: 'i8', INT8: 'i8',
    UWORD: 'u16', U16: 'u16', UINT16: 'u16',
    SWORD: 'i16', I16: 'i16', INT16: 'i16',
    ULONG: 'u32', U32: 'u32', UINT32: 'u32',
    SLONG: 'i32', I32: 'i32', INT32: 'i32',
    FLOAT32_IEEE: 'f32', FLOAT32: 'f32', F32: 'f32',
  };
  const compu = new Map();
  const rawMeas = [];

  for (;;) {
    const tk = nextTok();
    if (!tk) break;
    if (!isWord(tk, '/BEGIN')) continue;
    const kind = nextTok();
    if (!kind) break;
    const ku = kind.v.toUpperCase();
    if (ku === 'COMPU_METHOD') {
      const name = nextTok(), longId = nextTok(), conv = nextTok(), fmt = nextTok(), unit = nextTok();
      if (!name || !unit) { skipBlock(); continue; }
      const convU = conv.v.toUpperCase();
      const cm = { scale: 1, offset: 0, formula: null, unit: unit.v || '', decimals: parseDec(fmt.v) };
      for (;;) {
        const t2 = nextTok();
        if (!t2) break;
        if (isWord(t2, '/BEGIN')) { nextTok(); skipBlock(); continue; }
        if (isWord(t2, '/END')) { nextTok(); break; }
        if (isWord(t2, 'COEFFS') && convU === 'RAT_FUNC') {
          const cs = [];
          for (let k = 0; k < 6; k++) { const x = nextTok(); cs.push(x ? parseFloat(x.v) : NaN); }
          if (cs.every(Number.isFinite) && cs[0] === 0 && cs[3] === 0) {
            const [, b, c, , e, f] = cs;
            if (e === 0 && b !== 0) { cm.scale = f / b; cm.offset = -c / b; cm.formula = null; }
            else if (e !== 0 && (f * (-e) - (-c) * b) !== 0) { cm.formula = { a: f, b: -c, c: b, d: -e }; }
          }
        } else if (isWord(t2, 'COEFFS_LINEAR') && convU === 'LINEAR') {
          const a = nextTok(), b = nextTok();
          const av = a ? parseFloat(a.v) : NaN, bv = b ? parseFloat(b.v) : NaN;
          if (Number.isFinite(av) && av !== 0 && Number.isFinite(bv)) { cm.scale = av; cm.offset = bv; cm.formula = null; }
        }
      }
      compu.set(name.v, cm);
    } else if (ku === 'MEASUREMENT') {
      const name = nextTok(), desc = nextTok(), dt = nextTok(), cmRef = nextTok();
      const res = nextTok(), acc = nextTok(), lo = nextTok(), hi = nextTok();
      if (!name || !hi) { skipBlock(); continue; }
      const data_type = DT_MAP[dt.v.toUpperCase()] || null;
      let address = null, big_endian = false, bit_mask = null, unitOv = null, decOv = null, array_len = 1;
      for (;;) {
        const t2 = nextTok();
        if (!t2) break;
        if (isWord(t2, '/BEGIN')) { nextTok(); skipBlock(); continue; }
        if (isWord(t2, '/END')) { nextTok(); break; }
        if (isWord(t2, 'ECU_ADDRESS')) { const v = nextTok(); if (v) address = parseU32(v.v); }
        else if (isWord(t2, 'BIT_MASK')) { const v = nextTok(); if (v) { const m = parseU32(v.v); if (m) bit_mask = m; } }
        else if (isWord(t2, 'BYTE_ORDER')) { const v = nextTok(); if (v) big_endian = /^MSB_FIRST|BIG_ENDIAN$/i.test(v.v); }
        else if (isWord(t2, 'PHYS_UNIT')) { const v = nextTok(); if (v) unitOv = v.v; }
        else if (isWord(t2, 'FORMAT')) { const v = nextTok(); if (v) decOv = parseDec(v.v); }
        else if (isWord(t2, 'ARRAY_SIZE')) { const v = nextTok(); if (v) { const n2 = parseU32(v.v); if (n2 >= 1) array_len = Math.min(4096, n2); } }
        else if (isWord(t2, 'MATRIX_DIM')) {
          let prod = 1, dims = 0;
          // Peek numbers carefully: MATRIX_DIM can have 1..3 positive integer dimensions
          for (let d = 0; d < 3; d++) {
            const saveI = i, v = nextTok();
            const n2 = v && !v.str ? parseU32(v.v) : null;
            if (n2 != null && n2 >= 1) { prod = Math.min(4096, prod * n2); dims++; }
            else { i = saveI; break; }
          }
          if (dims > 0) array_len = prod;
        }
      }
      if (data_type && address) {
        rawMeas.push({ name: name.v, description: desc.v || '', data_type, cmRef: cmRef.v, address, big_endian, bit_mask, unitOv, decOv, array_len });
      }
    }
  }

  const measurements = rawMeas.map(m => {
    const cm = m.cmRef && m.cmRef.toUpperCase() !== 'NO_COMPU_METHOD' ? compu.get(m.cmRef) : null;
    return {
      name: m.name,
      description: m.description,
      address: m.address,
      address_hex: '0x' + m.address.toString(16).toUpperCase().padStart(8, '0'),
      data_type: m.data_type,
      big_endian: m.big_endian,
      bit_mask: m.bit_mask,
      scale: cm ? cm.scale : 1,
      offset: cm ? cm.offset : 0,
      formula: cm ? cm.formula : null,
      unit: m.unitOv != null ? m.unitOv : (cm ? cm.unit : ''),
      decimals: m.decOv != null ? m.decOv : (cm ? cm.decimals : null),
      array_len: m.array_len,
    };
  });
  return { measurements, compuMethods: compu.size };
}

function rwTypeBytes(dt) {
  return dt === 'u8' || dt === 'i8' ? 1 : dt === 'u16' || dt === 'i16' ? 2 : 4;
}

function renderRamTable() {
  const metaMap = new Map();
  const liveMeta = (S && S.workstation && S.workstation.ram_meta) || [];
  for (const m of liveMeta) metaMap.set(m.name, m);

  $('rw-sub').textContent = `${RW.items.length} / 256${RW.boxCode ? ' · ' + RW.boxCode : ''}`;
  const pb = $('rw-preset');
  if (pb) {
    pb.disabled = !RW.hasPreset;
    pb.title = RW.hasPreset ? `${t('tip_rw_preset')} (${RW.boxCode})` : `${t('tip_rw_preset')} — n/a for ${RW.boxCode || '?'}`;
  }
  if (!RW.items.length) {
    $('rw-table').innerHTML = `<tr><td class="muted wrap" style="padding:10px">${esc(t('rw_empty'))}</td></tr>`;
    return;
  }
  $('rw-table').innerHTML = `<tr><th>${esc(t('rw_name'))}</th><th>${esc(t('rw_target'))}</th><th>${esc(t('rw_addr'))}</th><th>${esc(t('rw_type'))}</th>`
    + `<th class="r">Raw</th><th class="r">${esc(L(['Значение', 'Value']))}</th><th>${esc(t('rw_unit'))}</th><th class="r">min … max</th><th></th></tr>`
    + RW.items.map(it => {
      const m = metaMap.get(it.name);
      const chKey = 'ram.' + it.name;
      const val = m && isNum(m.value) ? m.value : FLAT.get(chKey);
      const rawHex = m && m.raw_hex ? m.raw_hex : (it.raw_hex || DASH);
      const rawDec = m && m.raw != null ? m.raw : it.raw;
      const err = (m && m.error) || it.error;
      const st = STATS.get(chKey);
      const typeStr = it.data_type + (it.big_endian ? ' BE' : '') + (it.bit_mask ? ` &0x${it.bit_mask.toString(16).toUpperCase()}` : '');
      const valCell = err
        ? `<span class="bad" title="${esc(err)}">ERR</span>`
        : `<b>${esc(isNum(val) ? fmtCh(chKey, val) : DASH)}</b>`;
      return `<tr><td data-ch="${esc(chKey)}" style="font-family:inherit"><b>${esc(it.name)}</b>${it.description ? `<div class="muted" style="font-size:10.5px;max-width:220px;overflow:hidden;text-overflow:ellipsis">${esc(it.description)}</div>` : ''}</td>`
        + `<td class="muted">${esc(String(it.target || 'ecu').toUpperCase())}</td>`
        + `<td>${esc(it.address_hex || ('0x' + it.address.toString(16).toUpperCase().padStart(8, '0')))}</td>`
        + `<td class="muted">${esc(typeStr)}</td>`
        + `<td class="r muted">${esc(rawHex)}${rawDec != null ? ` (${rawDec})` : ''}</td>`
        + `<td class="r">${valCell}</td>`
        + `<td class="muted">${esc(it.unit || '')}</td>`
        + `<td class="r muted">${st ? `${fmtN(st.min)} … ${fmtN(st.max)}` : DASH}</td>`
        + `<td><button data-rw-chart="${esc(it.name)}" title="${esc(L(['На график', 'Plot on Charts']))}">∿</button> `
        + `<button data-rw-rec="${esc(it.name)}" title="${esc(L(['В 100 Гц регистратор', 'Add to 100 Hz Recorder']))}">●</button> `
        + `<button data-rw-edit="${esc(it.name)}" title="${esc(L(['Редактировать', 'Edit']))}">✎</button> `
        + `<button data-rw-del="${esc(it.name)}" class="danger" title="${esc(L(['Удалить', 'Remove']))}">✕</button></td></tr>`;
    }).join('');
}

function rwFillForm(it) {
  $('rw-name').value = it.name || '';
  $('rw-target').value = it.target || 'ecu';
  $('rw-addr').value = it.address != null ? '0x' + it.address.toString(16).toUpperCase().padStart(8, '0') : '';
  $('rw-type').value = it.data_type || 'u16';
  $('rw-be').checked = !!it.big_endian;
  $('rw-mask').value = it.bit_mask ? '0x' + it.bit_mask.toString(16).toUpperCase() : '';
  $('rw-scale').value = it.scale != null ? String(it.scale) : '1';
  $('rw-offset').value = it.offset != null ? String(it.offset) : '0';
  $('rw-unit').value = it.unit || '';
  $('rw-dec').value = it.decimals != null ? String(it.decimals) : '';
  $('rw-desc').value = it.description || '';
  const hasRat = !!(it.formula && isNum(it.formula.a));
  $('rw-use-rat').checked = hasRat;
  $('rw-rat-row').hidden = !hasRat;
  if (hasRat) {
    $('rw-fa').value = String(it.formula.a);
    $('rw-fb').value = String(it.formula.b);
    $('rw-fc').value = String(it.formula.c);
    $('rw-fd').value = String(it.formula.d);
  }
}

function rwReadForm() {
  const name = rwSanitizeName($('rw-name').value);
  if (!name) throw new Error(L(['Введите имя канала (латиница, цифры, _ или -)', 'Enter a channel name (ASCII letters, digits, _ or -)']));
  const addr = $('rw-addr').value.trim();
  if (!addr) throw new Error(L(['Введите hex-адрес (напр. 0xD001249E)', 'Enter a hex address (e.g. 0xD001249E)']));
  const parseNum = (id, def, label) => {
    const s = $(id).value.trim();
    if (s === '') return def;
    const v = Number(s);
    if (!Number.isFinite(v)) throw new Error(`${label}: ${L(['ожидается число', 'expected a finite number'])}`);
    return v;
  };
  const useRat = $('rw-use-rat').checked;
  const scale = parseNum('rw-scale', 1, t('rw_scale'));
  const offset = parseNum('rw-offset', 0, t('rw_offset'));
  if (!useRat && scale === 0) throw new Error(`${t('rw_scale')}: ${L(['не может быть 0', 'must not be 0'])}`);
  const decStr = $('rw-dec').value.trim();
  const dec = decStr === '' ? null : parseInt(decStr, 10);
  if (dec !== null && (!Number.isInteger(dec) || dec < 0 || dec > 9)) {
    throw new Error(`${t('rw_dec')}: 0…9`);
  }
  const item = {
    name,
    target: $('rw-target').value || 'ecu',
    address: addr,
    data_type: $('rw-type').value || 'u16',
    big_endian: $('rw-be').checked,
    bit_mask: $('rw-mask').value.trim() || null,
    scale: useRat ? 1 : scale,
    offset: useRat ? 0 : offset,
    formula: null,
    unit: $('rw-unit').value.trim(),
    description: $('rw-desc').value.trim(),
    decimals: dec,
  };
  if (useRat) {
    const a = parseNum('rw-fa', 1, 'a'), b = parseNum('rw-fb', 0, 'b');
    const c = parseNum('rw-fc', 1, 'c'), d = parseNum('rw-fd', 0, 'd');
    if (c === 0 && d === 0) throw new Error(L(['Знаменатель (c + d·x) не может быть нулём', 'Denominator (c + d·x) cannot be zero']));
    item.formula = { a, b, c, d };
  }
  return item;
}

function renderA2lList() {
  const el = $('rw-a2l-table');
  if (!el) return;
  $('rw-a2l-sub').textContent = RW.a2l.length ? `${RW.a2lFile} · ${RW.a2l.length} meas · ${RW.a2lCompu} compu` : '';
  if (!RW.a2l.length) {
    el.innerHTML = `<tr><td class="muted wrap" style="padding:8px">${esc(t('rw_a2l_none'))}</td></tr>`;
    return;
  }
  const q = ($('rw-a2l-q').value || '').trim().toLowerCase();
  const watched = new Set(RW.items.map(x => x.name));
  const hits = [];
  for (let i = 0; i < RW.a2l.length; i++) {
    const m = RW.a2l[i];
    if (q && !m.name.toLowerCase().includes(q) && !m.address_hex.toLowerCase().includes(q)
      && !m.description.toLowerCase().includes(q) && !m.unit.toLowerCase().includes(q)) continue;
    hits.push([i, m]);
    if (hits.length >= 200) break;
  }
  $('rw-a2l-stat').textContent = `${hits.length}${hits.length >= 200 ? '+' : ''} / ${RW.a2l.length}`;
  el.innerHTML = `<tr><th>${esc(t('rw_name'))}</th><th>${esc(t('rw_addr'))}</th><th>${esc(t('rw_type'))}</th><th>${esc(t('rw_unit'))}</th><th></th></tr>`
    + hits.map(([idx, m]) => {
      const san = rwSanitizeName(m.name);
      const isOn = watched.has(san);
      const arr = m.array_len > 1 ? ` [${m.array_len}]` : '';
      return `<tr><td title="${esc(m.description)}"><b>${esc(m.name)}</b>${esc(arr)}${m.description ? `<div class="muted" style="font-size:10px;max-width:210px;overflow:hidden;text-overflow:ellipsis">${esc(m.description)}</div>` : ''}</td>`
        + `<td>${esc(m.address_hex)}</td>`
        + `<td class="muted">${esc(m.data_type)}${m.bit_mask ? ' &0x' + m.bit_mask.toString(16).toUpperCase() : ''}</td>`
        + `<td class="muted">${esc(m.unit)}</td>`
        + `<td><button data-a2l-add="${idx}" class="${isOn ? 'on' : ''}">${esc(t(isOn ? 'rw_watched_btn' : 'rw_watch_btn'))}</button>`
        + (m.array_len > 1 ? ` <button data-a2l-idx="${idx}" title="${esc(L(['Выбрать элемент массива', 'Pick array index']))}">[i]</button>` : '')
        + `</td></tr>`;
    }).join('');
}

async function rwPeekNow() {
  if (RW.peekBusy) return;
  const target = $('rw-pk-target').value || 'ecu';
  const addr = ($('rw-pk-addr').value || '').trim();
  const len = parseInt($('rw-pk-len').value, 10) || 64;
  if (!addr) return;
  RW.peekBusy = true;
  try {
    const r = await api(`/api/ws/ram/read?target=${encodeURIComponent(target)}&addr=${encodeURIComponent(addr)}&len=${len}`);
    const sameWindow = RW.peek && RW.peek.target === r.peek.target && RW.peek.address === r.peek.address && RW.peek.len === r.peek.len;
    RW.peekPrev = sameWindow ? RW.peek.bytes : null;
    RW.peek = r.peek;
    if (RW.peekOff >= RW.peek.bytes.length) RW.peekOff = 0;
    renderPeek();
  } finally {
    RW.peekBusy = false;
  }
}

function renderPeek() {
  const pk = RW.peek;
  const dumpEl = $('rw-pk-dump'), decEl = $('rw-pk-dec');
  if (!pk || !dumpEl) {
    if (dumpEl) dumpEl.innerHTML = '';
    if (decEl) decEl.innerHTML = '';
    return;
  }
  const b = pk.bytes || [], prev = RW.peekPrev;
  const rows = [];
  for (let off = 0; off < b.length; off += 16) {
    const rowAddr = '0x' + ((pk.address + off) >>> 0).toString(16).toUpperCase().padStart(8, '0');
    let hexCells = '', ascii = '';
    for (let j = 0; j < 16; j++) {
      const k = off + j;
      if (k < b.length) {
        const v = b[k], chg = prev && prev[k] !== v, sel = k === RW.peekOff;
        hexCells += `<span class="hex-cell${chg ? ' hex-changed' : ''}${sel ? ' sel' : ''}" data-pkoff="${k}">${v.toString(16).toUpperCase().padStart(2, '0')}</span>`;
        ascii += v >= 32 && v < 127 ? String.fromCharCode(v) : '.';
      } else {
        hexCells += '<span class="hex-cell muted">  </span>';
        ascii += ' ';
      }
      if (j === 7) hexCells += ' ';
    }
    rows.push(`<div><span class="muted">${rowAddr}:</span> ${hexCells}  <span class="muted">${esc(ascii)}</span></div>`);
  }
  dumpEl.innerHTML = rows.join('');

  // Decode selected offset
  const o = RW.peekOff;
  const selAddr = (pk.address + o) >>> 0;
  const selHex = '0x' + selAddr.toString(16).toUpperCase().padStart(8, '0');
  const dv2 = new DataView(new Uint8Array(b).buffer);
  const avail = b.length - o;
  const items = [
    ['addr', selHex],
    ['u8 / i8', avail >= 1 ? `${dv2.getUint8(o)} / ${dv2.getInt8(o)} (0x${b[o].toString(16).toUpperCase().padStart(2, '0')})` : DASH],
    ['u16 / i16 LE', avail >= 2 ? `${dv2.getUint16(o, true)} / ${dv2.getInt16(o, true)}` : DASH],
    ['u16 BE', avail >= 2 ? String(dv2.getUint16(o, false)) : DASH],
    ['u32 / i32 LE', avail >= 4 ? `${dv2.getUint32(o, true)} / ${dv2.getInt32(o, true)}` : DASH],
    ['f32 LE', avail >= 4 ? fmtN(dv2.getFloat32(o, true)) : DASH],
  ];
  decEl.innerHTML = items.map(([k, v]) => `<div><span>${esc(k)}</span><b>${esc(v)}</b></div>`).join('');
}

view({
  id: 'ram',
  init() {
    $('rw-use-rat').onchange = () => { $('rw-rat-row').hidden = !$('rw-use-rat').checked; };
    $('rw-reset').onclick = () => rwFillForm({ target: 'ecu', data_type: 'u16', scale: 1, offset: 0 });
    $('rw-save').onclick = e => act(e.target, async () => {
      const item = rwReadForm();
      const d = await api('/api/ws/ram', { action: 'add', item });
      rwApplyServer(d, true);
      say(`RAM + ${item.name} @ ${item.address}`);
    });
    $('rw-preset').onclick = e => act(e.target, async () => {
      const d = await api('/api/ws/ram', { action: 'load_preset', replace: false });
      rwApplyServer(d, true);
      say(`${t('rw_preset')}: +${d.imported || 0} (${d.box_code || ''})`);
    });
    $('rw-export').onclick = () => {
      const clean = RW.items.map(x => ({
        name: x.name, target: x.target, address: x.address_hex, data_type: x.data_type,
        big_endian: !!x.big_endian, bit_mask: x.bit_mask_hex || null,
        scale: x.scale, offset: x.offset, formula: x.formula || null,
        unit: x.unit || '', description: x.description || '', decimals: x.decimals ?? null,
      }));
      download(`simemu_ram_watch_${RW.boxCode || 'ecu'}_${stamp()}.json`, JSON.stringify({ box_code: RW.boxCode, items: clean }, null, 2), 'application/json');
    };
    $('rw-import-file').onchange = e => {
      const f0 = e.target.files[0];
      e.target.value = '';
      if (!f0) return;
      act(null, async () => {
        const text = await f0.text();
        let d;
        if (/\.json$/i.test(f0.name) || text.trim().startsWith('{') || text.trim().startsWith('[')) {
          const parsed = JSON.parse(text);
          const items = Array.isArray(parsed) ? parsed : (parsed.items || []);
          d = await api('/api/ws/ram', { action: 'add', items });
        } else {
          d = await api('/api/ws/ram', { action: 'import_csv', text, replace: false });
        }
        rwApplyServer(d, true);
        say(`${f0.name}: +${d.added ?? d.imported ?? 0}`);
      });
    };
    $('rw-rec-all').onclick = () => {
      if (!RW.items.length) return say(t('rw_empty'), true);
      const ks = RW.items.map(it => 'ram.' + it.name);
      if (typeof addRecorderChannels === 'function') addRecorderChannels(ks);
      go('rec');
      say(`${L(['Добавлено в регистратор', 'Added to Recorder'])}: ${ks.length}`);
    };
    $('rw-clear').onclick = e => act(e.target, async () => {
      if (!RW.items.length) return;
      if (!(await confirmBox(t('rw_confirm_clear'), t('rw_clear')))) return;
      const d = await api('/api/ws/ram', { action: 'clear' });
      rwApplyServer(d, true);
      say(t('done'));
    });
    $('rw-table').onclick = e => {
      const ch = e.target.closest('[data-rw-chart]');
      if (ch) { if (typeof addChartChannel === 'function') addChartChannel('ram.' + ch.dataset.rwChart); go('charts'); return; }
      const rc = e.target.closest('[data-rw-rec]');
      if (rc) { if (typeof addRecorderChannels === 'function') addRecorderChannels(['ram.' + rc.dataset.rwRec]); say(`● ram.${rc.dataset.rwRec}`); return; }
      const ed = e.target.closest('[data-rw-edit]');
      if (ed) { const it = RW.items.find(x => x.name === ed.dataset.rwEdit); if (it) rwFillForm(it); return; }
      const dl = e.target.closest('[data-rw-del]');
      if (dl) act(dl, async () => {
        const d = await api('/api/ws/ram', { action: 'remove', name: dl.dataset.rwDel });
        rwApplyServer(d, true);
      });
    };

    // Client-side A2L loader & browser
    $('rw-a2l-file').onchange = e => {
      const f0 = e.target.files[0];
      e.target.value = '';
      if (!f0) return;
      act(null, async () => {
        const text = await f0.text();
        const res = parseA2lClient(text);
        RW.a2l = res.measurements;
        RW.a2lFile = f0.name;
        RW.a2lCompu = res.compuMethods;
        renderA2lList();
        say(`${f0.name}: ${res.measurements.length} MEASUREMENT, ${res.compuMethods} COMPU_METHOD`);
      });
    };
    let a2lT = 0;
    $('rw-a2l-q').oninput = () => { clearTimeout(a2lT); a2lT = setTimeout(renderA2lList, 120); };
    $('rw-a2l-table').onclick = e => {
      const addB = e.target.closest('[data-a2l-add]');
      const idxB = e.target.closest('[data-a2l-idx]');
      if (!addB && !idxB) return;
      const m = RW.a2l[+(addB || idxB).dataset[addB ? 'a2lAdd' : 'a2lIdx']];
      if (!m) return;
      act(addB || idxB, async () => {
        let index = 0;
        if (idxB) {
          const sIdx = await promptBox(m.name, L([`Индекс элемента (0 … ${m.array_len - 1})`, `Array element index (0 … ${m.array_len - 1})`]), '0');
          if (sIdx == null) return;
          index = Math.max(0, Math.min(m.array_len - 1, parseInt(sIdx, 10) || 0));
        }
        const target = $('rw-a2l-target').value || 'ecu';
        const base = rwSanitizeName(m.name) || ('var_' + m.address.toString(16).toUpperCase());
        const name = index > 0 ? `${base.slice(0, 58)}_${index}` : base;
        // Clicking an already-watched entry in the A2L browser toggles it off cleanly.
        if (addB && addB.classList.contains('on')) {
          const d = await api('/api/ws/ram', { action: 'remove', name });
          rwApplyServer(d, true);
          say(`- ram.${name}`);
          return;
        }
        const rawAddr = m.address + index * rwTypeBytes(m.data_type);
        if (rawAddr > 0xFFFFFFFF) throw new Error(L(['Переполнение 32-битного адреса', '32-bit address overflow']));
        const addr = rawAddr >>> 0;
        const item = {
          name, target, address: addr, data_type: m.data_type, big_endian: m.big_endian,
          bit_mask: m.bit_mask, scale: m.scale, offset: m.offset, formula: m.formula,
          unit: m.unit, description: m.description, decimals: m.decimals,
        };
        const d = await api('/api/ws/ram', { action: 'add', item });
        rwApplyServer(d, true);
        say(`+ ram.${name} @ 0x${addr.toString(16).toUpperCase().padStart(8, '0')}`);
      });
    };

    // Live hex memory inspector
    $('rw-pk-go').onclick = e => act(e.target, rwPeekNow);
    $('rw-pk-auto').onchange = () => {
      RW.peekAuto = $('rw-pk-auto').checked;
      if (RW.peekAuto) rwPeekNow().catch(e => say(e.message, true));
    };
    $('rw-pk-dump').onclick = e => {
      const c = e.target.closest('[data-pkoff]');
      if (!c) return;
      RW.peekOff = +c.dataset.pkoff;
      renderPeek();
    };
    $('rw-pk-watch').onclick = () => {
      if (!RW.peek) return;
      const addr = (RW.peek.address + RW.peekOff) >>> 0;
      const hexA = addr.toString(16).toUpperCase().padStart(8, '0');
      rwFillForm({ name: `RAM_${hexA.slice(-4)}`, target: RW.peek.target, address: addr, data_type: 'u16', scale: 1, offset: 0 });
      $('rw-name').focus();
    };
  },
  first() {
    rwRefresh().then(async d => {
      if (!RW.restored && d.items.length === 0 && d.box_code) {
        RW.restored = true;
        const saved = LS.get('ram_watch_' + d.box_code, null);
        if (Array.isArray(saved) && saved.length) {
          const d2 = await api('/api/ws/ram', { action: 'set', items: saved });
          rwApplyServer(d2, false);
        }
      }
    }).catch(() => {});
  },
  show() {
    rwRefresh().catch(e => say(e.message, true));
    renderA2lList();
    renderPeek();
  },
  i18n() { renderRamTable(); renderA2lList(); renderPeek(); },
  render(s) {
    renderRamTable();
    if (RW.peekAuto && !RW.peekBusy && performance.now() - RW.peekTimer > 200) {
      RW.peekTimer = performance.now();
      rwPeekNow().catch(() => { RW.peekAuto = false; if ($('rw-pk-auto')) $('rw-pk-auto').checked = false; });
    }
  },
});

// Keep UI watch list live-synced when switching ECU images or when external API clients modify /api/ws/ram.
HOOKS.push((s, prev) => {
  if (RW.syncBusy) return;
  const imgChanged = !!(prev && s.image_file !== prev.image_file);
  const rm = (s.workstation && s.workstation.ram_meta) || [];
  const metaSig = rm.map(m => `${m.name}:${m.address}`).join('|');
  const localSig = RW.items.map(x => `${x.name}:${x.address}`).join('|');
  if (imgChanged || (RW.restored && metaSig !== localSig)) {
    RW.syncBusy = true;
    rwRefresh().catch(() => {}).finally(() => { RW.syncBusy = false; });
  }
});
