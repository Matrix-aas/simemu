//! Host-side Zero-Patch RAM Watch, Memory Peek & 100 Hz Logger integration.
//!
//! Reads guest ECU (TC1791) and TCU (TC1784 / TC1766) memory strictly read-only via
//! [`Simos18Board::read_mem`] (which uses side-effect-free `mmio_peek` for peripheral ranges).
//! Zero firmware bytes are patched and guest execution determinism is completely unaffected.

use serde::{Deserialize, Deserializer, Serialize};
use simemu_damos::{parse_a2l, A2lDataType, A2lMeasurement, RationalFormula};
use simemu_tc1791::Simos18Board;
use std::collections::BTreeMap;

/// Upper bound on active watched RAM variables (keeps 100 Hz recording bounded and snappy).
pub const MAX_WATCH_ITEMS: usize = 256;
/// Upper bound on a single raw memory peek via `/api/ws/ram/read`.
pub const MAX_PEEK_BYTES: usize = 4096;
/// Upper bound on items in a single batch read request.
pub const MAX_BATCH_READS: usize = 256;

/// Which emulated controller board to read memory from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RamTarget {
    #[default]
    Ecu,
    Tcu,
}

impl RamTarget {
    pub fn parse_str(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "" | "ecu" | "simos" | "simos18" | "tc1791" => Some(Self::Ecu),
            "tcu" | "dsg" | "dq200" | "dq250" | "tc1784" | "tc1766" => Some(Self::Tcu),
            _ => None,
        }
    }
}

fn default_scale() -> f64 {
    1.0
}

/// Parses a `u32` from either a JSON integer (`3489735834`) or a string (`"0xD001249A"`, `"D001249A"`, `"1234"`).
fn de_u32_hex<'de, D: Deserializer<'de>>(d: D) -> Result<u32, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Raw {
        Num(u32),
        Str(String),
    }
    match Raw::deserialize(d)? {
        Raw::Num(v) => Ok(v),
        Raw::Str(s) => parse_u32_flexible(&s).ok_or_else(|| serde::de::Error::custom(format!("invalid u32 address {s:?}"))),
    }
}

fn de_opt_u32_hex<'de, D: Deserializer<'de>>(d: D) -> Result<Option<u32>, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Raw {
        Num(u32),
        Str(String),
    }
    match Option::<Raw>::deserialize(d)? {
        None => Ok(None),
        Some(Raw::Num(0)) => Ok(None),
        Some(Raw::Num(v)) => Ok(Some(v)),
        Some(Raw::Str(s)) => {
            let t = s.trim();
            if t.is_empty() {
                return Ok(None);
            }
            let v = parse_u32_flexible(t)
                .ok_or_else(|| serde::de::Error::custom(format!("invalid bit_mask {s:?}")))?;
            Ok((v != 0).then_some(v))
        }
    }
}

fn de_data_type<'de, D: Deserializer<'de>>(d: D) -> Result<A2lDataType, D::Error> {
    let s = String::deserialize(d)?;
    A2lDataType::from_asap2(&s)
        .ok_or_else(|| serde::de::Error::custom(format!("unsupported data_type {s:?} (expected u8/i8/u16/i16/u32/i32/f32)")))
}

/// Parses hex (`0x...` or containing A-F hex digits) or decimal `u32`.
pub fn parse_u32_flexible(s: &str) -> Option<u32> {
    let t = s.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).ok()
    } else if t.bytes().any(|b| matches!(b, b'a'..=b'f' | b'A'..=b'F')) {
        u32::from_str_radix(t, 16).ok()
    } else {
        t.parse::<u32>().ok()
    }
}

/// Sanitizes an arbitrary identifier (e.g. from A2L or CSV) into a valid channel key `[A-Za-z0-9_-]{1,64}`
/// so `ram.<name>` never collides with dot/bracket path lookup in [`crate::studio::recorder::lookup`].
pub fn sanitize_watch_name(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len().min(64));
    for ch in raw.trim().chars() {
        if out.len() >= 64 {
            break;
        }
        if ch.is_ascii_alphanumeric() || ch == '_' || ch == '-' {
            out.push(ch);
        } else if matches!(ch, '.' | '[' | ']' | ' ' | '/' | ':') && !out.ends_with('_') && !out.is_empty() {
            out.push('_');
        }
    }
    while out.ends_with('_') {
        out.pop();
    }
    out
}

/// Definition of one watched guest RAM variable.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RamWatchItem {
    pub name: String,
    #[serde(default)]
    pub target: RamTarget,
    #[serde(deserialize_with = "de_u32_hex")]
    pub address: u32,
    #[serde(alias = "type", deserialize_with = "de_data_type")]
    pub data_type: A2lDataType,
    #[serde(default)]
    pub big_endian: bool,
    #[serde(default, deserialize_with = "de_opt_u32_hex")]
    pub bit_mask: Option<u32>,
    #[serde(default = "default_scale")]
    pub scale: f64,
    #[serde(default)]
    pub offset: f64,
    #[serde(default)]
    pub formula: Option<RationalFormula>,
    #[serde(default)]
    pub unit: String,
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub decimals: Option<u8>,
}

impl RamWatchItem {
    pub fn byte_len(&self) -> usize {
        self.data_type.byte_len()
    }

    /// Validates and normalizes the item before insertion.
    pub fn normalize(mut self) -> Result<Self, String> {
        let trimmed = self.name.trim();
        if trimmed.is_empty() {
            return Err("variable name must not be empty".into());
        }
        if trimmed.len() > 64 {
            return Err(format!("variable name {:?} exceeds 64 characters", trimmed));
        }
        if !trimmed.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-') {
            return Err(format!(
                "variable name {:?} may only contain ASCII letters, digits, '_' and '-'",
                trimmed
            ));
        }
        self.name = trimmed.to_string();
        if self.address.checked_add((self.byte_len() as u32).saturating_sub(1)).is_none() {
            return Err(format!("address 0x{:08X} overflows 32-bit address space", self.address));
        }
        if self.bit_mask == Some(0) {
            self.bit_mask = None;
        }
        if let Some(f) = self.formula {
            if !f.a.is_finite() || !f.b.is_finite() || !f.c.is_finite() || !f.d.is_finite() {
                return Err(format!("{}: non-finite rational formula coefficients", self.name));
            }
            if f.c == 0.0 && f.d == 0.0 {
                return Err(format!("{}: zero denominator in rational formula", self.name));
            }
        } else {
            if !self.scale.is_finite() || self.scale == 0.0 {
                return Err(format!("{}: scale must be finite and non-zero", self.name));
            }
            if !self.offset.is_finite() {
                return Err(format!("{}: offset must be finite", self.name));
            }
        }
        self.unit = self.unit.trim().chars().take(24).collect();
        self.description = self.description.trim().chars().take(200).collect();
        self.decimals = self.decimals.map(|d| d.min(9));
        Ok(self)
    }

    /// Creates a [`RamWatchItem`] from an [`A2lMeasurement`] (with optional array element index).
    pub fn from_a2l(m: &A2lMeasurement, target: RamTarget, index: usize) -> Result<Self, String> {
        let base_name = sanitize_watch_name(&m.name);
        let name = if m.array_len > 1 && index > 0 {
            let suffix = format!("_{index}");
            let mut s = base_name;
            s.truncate(64usize.saturating_sub(suffix.len()));
            format!("{s}{suffix}")
        } else if base_name.is_empty() {
            format!("var_{:08X}", m.address)
        } else {
            base_name
        };
        let byte_off = (index as u32)
            .checked_mul(m.data_type.byte_len() as u32)
            .ok_or_else(|| format!("{}: index {index} overflows offset", m.name))?;
        let address = m
            .address
            .checked_add(byte_off)
            .ok_or_else(|| format!("{}: address overflows u32", m.name))?;
        Self {
            name,
            target,
            address,
            data_type: m.data_type,
            big_endian: m.big_endian,
            bit_mask: m.bit_mask,
            scale: if m.scale.is_finite() && m.scale != 0.0 { m.scale } else { 1.0 },
            offset: if m.offset.is_finite() { m.offset } else { 0.0 },
            formula: m.formula,
            unit: m.unit.clone(),
            description: m.description.clone(),
            decimals: m.decimals,
        }
        .normalize()
    }

    /// Decodes raw guest memory bytes into `(raw_bits, physical_value)`.
    /// Returns `None` only if `bytes.len() < self.byte_len()`.
    pub fn decode_bytes(&self, bytes: &[u8]) -> Option<(u32, f64)> {
        let len = self.byte_len();
        let b = bytes.get(..len)?;
        let raw_bits: u32 = match (len, self.big_endian) {
            (1, _) => b[0] as u32,
            (2, false) => u16::from_le_bytes([b[0], b[1]]) as u32,
            (2, true) => u16::from_be_bytes([b[0], b[1]]) as u32,
            (4, false) => u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            (4, true) => u32::from_be_bytes([b[0], b[1], b[2], b[3]]),
            _ => return None,
        };

        let raw_val: f64 = if let Some(mask) = self.bit_mask.filter(|&m| m != 0) {
            let shifted = (raw_bits & mask) >> mask.trailing_zeros();
            shifted as f64
        } else {
            match self.data_type {
                A2lDataType::U8 => (raw_bits as u8) as f64,
                A2lDataType::I8 => (raw_bits as u8 as i8) as f64,
                A2lDataType::U16 => (raw_bits as u16) as f64,
                A2lDataType::I16 => (raw_bits as u16 as i16) as f64,
                A2lDataType::U32 => raw_bits as f64,
                A2lDataType::I32 => (raw_bits as i32) as f64,
                A2lDataType::F32 => f32::from_bits(raw_bits) as f64,
            }
        };

        let phys = if !raw_val.is_finite() {
            f64::NAN
        } else if let Some(f) = self.formula {
            let denom = f.c + f.d * raw_val;
            if denom.is_finite() && denom != 0.0 {
                let v = (f.a * raw_val + f.b) / denom;
                if v.is_finite() { v } else { f64::NAN }
            } else {
                f64::NAN
            }
        } else {
            let v = raw_val * self.scale + self.offset;
            if v.is_finite() { v } else { f64::NAN }
        };

        Some((raw_bits, phys))
    }
}

/// Compact metadata sent inside `/api/state` (`workstation.ram_meta`) so UI registries, charts,
/// gauges, and tooltips automatically show exact units, descriptions, and addresses for `ram.<name>`.
#[derive(Debug, Clone, Serialize)]
pub struct RamChannelMeta {
    pub name: String,
    pub target: RamTarget,
    pub address: u32,
    pub address_hex: String,
    pub data_type: A2lDataType,
    pub unit: String,
    pub description: String,
    pub decimals: Option<u8>,
    pub raw: Option<u32>,
    pub raw_hex: Option<String>,
    pub value: Option<f64>,
    pub error: Option<String>,
}

/// Full watch entry with live value returned by `GET /api/ws/ram`.
#[derive(Debug, Clone, Serialize)]
pub struct RamWatchEntryView {
    #[serde(flatten)]
    pub item: RamWatchItem,
    pub address_hex: String,
    pub bit_mask_hex: Option<String>,
    pub raw: Option<u32>,
    pub raw_hex: Option<String>,
    pub value: Option<f64>,
    pub error: Option<String>,
}

/// Response payload of `GET /api/ws/ram`.
#[derive(Debug, Clone, Serialize)]
pub struct RamWatchView {
    pub items: Vec<RamWatchEntryView>,
    pub max_items: usize,
}

/// Decoded single-address memory peek returned by `GET /api/ws/ram/read`.
#[derive(Debug, Clone, Serialize)]
pub struct RamPeekResult {
    pub target: RamTarget,
    pub address: u32,
    pub address_hex: String,
    pub len: usize,
    pub hex: String,
    pub bytes: Vec<u8>,
    pub u8_val: Option<u8>,
    pub i8_val: Option<i8>,
    pub u16_le: Option<u16>,
    pub i16_le: Option<i16>,
    pub u32_le: Option<u32>,
    pub i32_le: Option<i32>,
    pub f32_le: Option<f32>,
    pub u16_be: Option<u16>,
    pub u32_be: Option<u32>,
}

/// Result of one item in a batch `POST /api/ws/ram/read`.
#[derive(Debug, Clone, Serialize)]
pub struct RamBatchReadEntry {
    pub name: String,
    pub target: RamTarget,
    pub address: u32,
    pub address_hex: String,
    pub raw: Option<u32>,
    pub raw_hex: Option<String>,
    pub value: Option<f64>,
    pub unit: String,
    pub error: Option<String>,
}

/// Live host-side RAM watcher owned by [`crate::studio::workstation::Workstation`].
#[derive(Default)]
pub struct RamWatcher {
    pub items: Vec<RamWatchItem>,
    /// Latest decoded physical values (`ram.<name>` in `/api/state` and 100 Hz `Recorder`).
    pub values: BTreeMap<String, f64>,
    /// Latest raw guest bits (before bitmask/scaling).
    pub raw_values: BTreeMap<String, u32>,
    /// Per-item last read error (e.g. unmapped address or absent TCU).
    pub errors: BTreeMap<String, String>,
}

impl RamWatcher {
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    pub fn has_tcu_items(&self) -> bool {
        self.items.iter().any(|it| it.target == RamTarget::Tcu)
    }

    /// Compact `(address, byte_len)` probe list for TCU items (empty when none are watched).
    pub fn tcu_probe_specs(&self) -> Vec<(u32, usize)> {
        self.items
            .iter()
            .filter(|it| it.target == RamTarget::Tcu)
            .map(|it| (it.address, it.byte_len()))
            .collect()
    }

    /// Samples all ECU watch items via side-effect-free [`Simos18Board::read_mem`].
    pub fn sample_ecu(&mut self, board: &Simos18Board) {
        for it in &self.items {
            if it.target != RamTarget::Ecu {
                continue;
            }
            match board.read_mem(it.address, it.byte_len()) {
                Ok(bytes) => {
                    if let Some((raw, phys)) = it.decode_bytes(&bytes) {
                        self.raw_values.insert(it.name.clone(), raw);
                        self.values.insert(it.name.clone(), phys);
                        self.errors.remove(&it.name);
                    }
                }
                Err(e) => {
                    self.raw_values.remove(&it.name);
                    self.values.insert(it.name.clone(), f64::NAN);
                    self.errors.insert(it.name.clone(), e);
                }
            }
        }
    }

    /// Samples all TCU watch items directly when the TCU board is owned by the session.
    pub fn sample_tcu(&mut self, tcu_cpu: Option<&Simos18Board>) {
        for it in &self.items {
            if it.target != RamTarget::Tcu {
                continue;
            }
            let Some(cpu) = tcu_cpu else {
                self.raw_values.remove(&it.name);
                self.values.insert(it.name.clone(), f64::NAN);
                self.errors.insert(it.name.clone(), "TCU not present".into());
                continue;
            };
            match cpu.read_mem(it.address, it.byte_len()) {
                Ok(bytes) => {
                    if let Some((raw, phys)) = it.decode_bytes(&bytes) {
                        self.raw_values.insert(it.name.clone(), raw);
                        self.values.insert(it.name.clone(), phys);
                        self.errors.remove(&it.name);
                    }
                }
                Err(e) => {
                    self.raw_values.remove(&it.name);
                    self.values.insert(it.name.clone(), f64::NAN);
                    self.errors.insert(it.name.clone(), e);
                }
            }
        }
    }

    /// Applies TCU probe bytes collected on the `tcu-worker` thread at the end of a co-sim slice.
    pub fn apply_tcu_probes(&mut self, samples: &[Result<[u8; 4], String>]) {
        let mut idx = 0usize;
        for it in &self.items {
            if it.target != RamTarget::Tcu {
                continue;
            }
            match samples.get(idx) {
                Some(Ok(buf)) => {
                    if let Some((raw, phys)) = it.decode_bytes(&buf[..it.byte_len()]) {
                        self.raw_values.insert(it.name.clone(), raw);
                        self.values.insert(it.name.clone(), phys);
                        self.errors.remove(&it.name);
                    }
                }
                Some(Err(e)) => {
                    self.raw_values.remove(&it.name);
                    self.values.insert(it.name.clone(), f64::NAN);
                    self.errors.insert(it.name.clone(), e.clone());
                }
                None => {
                    self.raw_values.remove(&it.name);
                    self.values.insert(it.name.clone(), f64::NAN);
                    self.errors.insert(it.name.clone(), "TCU not active".into());
                }
            }
            idx += 1;
        }
    }

    pub fn upsert(&mut self, item: RamWatchItem) -> Result<(), String> {
        let item = item.normalize()?;
        if let Some(pos) = self.items.iter().position(|x| x.name == item.name) {
            self.items[pos] = item;
        } else {
            if self.items.len() >= MAX_WATCH_ITEMS {
                return Err(format!("watch list full (max {MAX_WATCH_ITEMS} variables)"));
            }
            self.items.push(item);
        }
        Ok(())
    }

    pub fn upsert_many(&mut self, items: Vec<RamWatchItem>) -> Result<usize, String> {
        let mut norm = Vec::with_capacity(items.len());
        for it in items {
            norm.push(it.normalize()?);
        }
        // Validate final capacity before mutating so partial failures never corrupt state.
        let mut projected = self.items.len();
        let mut seen_new: std::collections::HashSet<&str> = Default::default();
        for it in &norm {
            if !self.items.iter().any(|x| x.name == it.name) && seen_new.insert(it.name.as_str()) {
                projected += 1;
            }
        }
        if projected > MAX_WATCH_ITEMS {
            return Err(format!("watch list would exceed limit ({projected} > {MAX_WATCH_ITEMS})"));
        }
        let n = norm.len();
        for it in norm {
            self.upsert(it)?;
        }
        Ok(n)
    }

    pub fn remove(&mut self, name: &str) -> bool {
        let before = self.items.len();
        self.items.retain(|x| x.name != name);
        self.values.remove(name);
        self.raw_values.remove(name);
        self.errors.remove(name);
        self.items.len() != before
    }

    pub fn clear(&mut self) {
        self.items.clear();
        self.values.clear();
        self.raw_values.clear();
        self.errors.clear();
    }

    pub fn replace(&mut self, items: Vec<RamWatchItem>) -> Result<(), String> {
        if items.len() > MAX_WATCH_ITEMS {
            return Err(format!("too many watch variables ({} > {MAX_WATCH_ITEMS})", items.len()));
        }
        let mut norm = Vec::with_capacity(items.len());
        let mut names = std::collections::HashSet::new();
        for it in items {
            let it = it.normalize()?;
            if names.insert(it.name.clone()) {
                norm.push(it);
            }
        }
        self.clear();
        self.items = norm;
        Ok(())
    }

    pub fn meta_list(&self) -> Vec<RamChannelMeta> {
        self.items
            .iter()
            .map(|it| {
                let raw = self.raw_values.get(&it.name).copied();
                let val = self.values.get(&it.name).copied().filter(|v| v.is_finite());
                let width = it.byte_len() * 2;
                RamChannelMeta {
                    name: it.name.clone(),
                    target: it.target,
                    address: it.address,
                    address_hex: format!("0x{:08X}", it.address),
                    data_type: it.data_type,
                    unit: it.unit.clone(),
                    description: it.description.clone(),
                    decimals: it.decimals,
                    raw,
                    raw_hex: raw.map(|r| format!("0x{r:0width$X}")),
                    value: val,
                    error: self.errors.get(&it.name).cloned(),
                }
            })
            .collect()
    }

    pub fn view(&self) -> RamWatchView {
        let items = self
            .items
            .iter()
            .map(|it| {
                let raw = self.raw_values.get(&it.name).copied();
                let val = self.values.get(&it.name).copied().filter(|v| v.is_finite());
                let width = it.byte_len() * 2;
                RamWatchEntryView {
                    address_hex: format!("0x{:08X}", it.address),
                    bit_mask_hex: it.bit_mask.map(|m| format!("0x{m:X}")),
                    raw,
                    raw_hex: raw.map(|r| format!("0x{r:0width$X}")),
                    value: val,
                    error: self.errors.get(&it.name).cloned(),
                    item: it.clone(),
                }
            })
            .collect();
        RamWatchView {
            items,
            max_items: MAX_WATCH_ITEMS,
        }
    }
}

/// Performs a bounded, side-effect-free raw memory read for inspection / external scripts.
pub fn peek_memory(board: &Simos18Board, target: RamTarget, address: u32, len: usize) -> Result<RamPeekResult, String> {
    if len == 0 || len > MAX_PEEK_BYTES {
        return Err(format!("len must be in 1..={MAX_PEEK_BYTES}"));
    }
    if address.checked_add((len - 1) as u32).is_none() {
        return Err(format!("address 0x{address:08X} + {len} overflows 32-bit address space"));
    }
    let bytes = board.read_mem(address, len)?;
    let hex = bytes.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" ");
    let u8_val = bytes.first().copied();
    let i8_val = u8_val.map(|b| b as i8);
    let u16_le = (bytes.len() >= 2).then(|| u16::from_le_bytes([bytes[0], bytes[1]]));
    let i16_le = u16_le.map(|v| v as i16);
    let u16_be = (bytes.len() >= 2).then(|| u16::from_be_bytes([bytes[0], bytes[1]]));
    let u32_le = (bytes.len() >= 4).then(|| u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]));
    let i32_le = u32_le.map(|v| v as i32);
    let f32_le = u32_le.map(f32::from_bits).filter(|v| v.is_finite());
    let u32_be = (bytes.len() >= 4).then(|| u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]));
    Ok(RamPeekResult {
        target,
        address,
        address_hex: format!("0x{address:08X}"),
        len,
        hex,
        bytes,
        u8_val,
        i8_val,
        u16_le,
        i16_le,
        u32_le,
        i32_le,
        f32_le,
        u16_be,
        u32_be,
    })
}

/// Evaluates a one-shot batch of variable definitions without adding them to the watch list.
pub fn batch_read(
    ecu: &Simos18Board,
    tcu: Option<&Simos18Board>,
    items: Vec<RamWatchItem>,
) -> Result<Vec<RamBatchReadEntry>, String> {
    if items.len() > MAX_BATCH_READS {
        return Err(format!("batch read exceeds {MAX_BATCH_READS} items"));
    }
    let mut out = Vec::with_capacity(items.len());
    for raw_item in items {
        let it = raw_item.normalize()?;
        let board = match it.target {
            RamTarget::Ecu => Some(ecu),
            RamTarget::Tcu => tcu,
        };
        let width = it.byte_len() * 2;
        let entry = match board {
            None => RamBatchReadEntry {
                name: it.name,
                target: it.target,
                address: it.address,
                address_hex: format!("0x{:08X}", it.address),
                raw: None,
                raw_hex: None,
                value: None,
                unit: it.unit,
                error: Some("TCU not present".into()),
            },
            Some(b) => match b.read_mem(it.address, it.byte_len()) {
                Ok(bytes) => {
                    let dec = it.decode_bytes(&bytes);
                    RamBatchReadEntry {
                        name: it.name,
                        target: it.target,
                        address: it.address,
                        address_hex: format!("0x{:08X}", it.address),
                        raw: dec.map(|(r, _)| r),
                        raw_hex: dec.map(|(r, _)| format!("0x{r:0width$X}")),
                        value: dec.map(|(_, v)| v).filter(|v| v.is_finite()),
                        unit: it.unit,
                        error: None,
                    }
                }
                Err(e) => RamBatchReadEntry {
                    name: it.name,
                    target: it.target,
                    address: it.address,
                    address_hex: format!("0x{:08X}", it.address),
                    raw: None,
                    raw_hex: None,
                    value: None,
                    unit: it.unit,
                    error: Some(e),
                },
            },
        };
        out.push(entry);
    }
    Ok(out)
}

/// RFC-4180 quote-aware line splitter for a single CSV/TSV delimiter.
fn split_csv_line(line: &str, sep: char) -> Vec<String> {
    let mut cols = Vec::new();
    let mut cur = String::new();
    let mut chars = line.chars().peekable();
    let mut in_quotes = false;
    while let Some(c) = chars.next() {
        if in_quotes {
            if c == '"' {
                if chars.peek() == Some(&'"') {
                    chars.next();
                    cur.push('"');
                } else {
                    in_quotes = false;
                }
            } else {
                cur.push(c);
            }
        } else if c == '"' && cur.trim().is_empty() {
            cur.clear();
            in_quotes = true;
        } else if c == sep {
            cols.push(cur.trim().to_string());
            cur.clear();
        } else {
            cur.push(c);
        }
    }
    cols.push(cur.trim().to_string());
    cols
}

/// Parses a CSV/TSV watch list:
/// `name,address,type[,scale[,offset[,unit[,target[,bit_mask[,description]]]]]]`
/// Optional header row is auto-detected; `#` and `//` lines are skipped.
pub fn parse_csv_watch_list(text: &str) -> Result<Vec<RamWatchItem>, String> {
    let mut out = Vec::new();
    let mut delim: Option<char> = None;

    for (line_idx, raw_line) in text.lines().enumerate() {
        let line = raw_line.trim().trim_start_matches('\u{FEFF}');
        if line.is_empty() || line.starts_with('#') || line.starts_with("//") {
            continue;
        }
        let sep = *delim.get_or_insert_with(|| {
            if line.contains('\t') {
                '\t'
            } else if line.contains(';') && !line.contains(',') {
                ';'
            } else {
                ','
            }
        });
        let cols = split_csv_line(line, sep);
        if cols.len() < 3 {
            return Err(format!("line {}: expected at least 3 columns (name, address, type)", line_idx + 1));
        }
        // Skip header row
        if out.is_empty()
            && matches!(cols[0].to_ascii_lowercase().as_str(), "name" | "variable" | "channel" | "id" | "label")
            && parse_u32_flexible(&cols[1]).is_none()
        {
            continue;
        }

        let name = sanitize_watch_name(&cols[0]);
        let address = parse_u32_flexible(&cols[1])
            .ok_or_else(|| format!("line {}: invalid address {:?}", line_idx + 1, cols[1]))?;
        let data_type = A2lDataType::from_asap2(&cols[2])
            .ok_or_else(|| format!("line {}: invalid type {:?}", line_idx + 1, cols[2]))?;
        let scale = match cols.get(3).map(String::as_str).unwrap_or("") {
            "" => 1.0,
            s => s.parse::<f64>().map_err(|_| format!("line {}: invalid scale {s:?}", line_idx + 1))?,
        };
        let offset = match cols.get(4).map(String::as_str).unwrap_or("") {
            "" => 0.0,
            s => s.parse::<f64>().map_err(|_| format!("line {}: invalid offset {s:?}", line_idx + 1))?,
        };
        let unit = cols.get(5).cloned().unwrap_or_default();
        let target = match cols.get(6).map(String::as_str).unwrap_or("") {
            "" => RamTarget::Ecu,
            s => RamTarget::parse_str(s)
                .ok_or_else(|| format!("line {}: invalid target {s:?} (expected ecu or tcu)", line_idx + 1))?,
        };
        let bit_mask = match cols.get(7).map(String::as_str).unwrap_or("") {
            "" => None,
            s => {
                let m = parse_u32_flexible(s)
                    .ok_or_else(|| format!("line {}: invalid bit_mask {s:?}", line_idx + 1))?;
                (m != 0).then_some(m)
            }
        };
        let description = cols.get(8).cloned().unwrap_or_default();

        let item = RamWatchItem {
            name,
            target,
            address,
            data_type,
            big_endian: false,
            bit_mask,
            scale,
            offset,
            formula: None,
            unit,
            description,
            decimals: None,
        }
        .normalize()?;
        out.push(item);
        if out.len() > MAX_WATCH_ITEMS {
            return Err(format!("CSV exceeds maximum of {MAX_WATCH_ITEMS} variables"));
        }
    }
    Ok(out)
}

/// Parses ASAP2 `.a2l` text (optionally filtered by name list) into [`RamWatchItem`]s.
pub fn parse_a2l_watch_items(
    text: &str,
    target: RamTarget,
    only_names: Option<&[String]>,
    limit: usize,
) -> Result<(Vec<RamWatchItem>, usize, usize), String> {
    let cat = parse_a2l(text);
    let max_n = limit.min(MAX_WATCH_ITEMS);
    let mut items = Vec::new();
    for m in &cat.measurements {
        if let Some(filter) = only_names {
            if !filter.iter().any(|n| n.eq_ignore_ascii_case(&m.name)) {
                continue;
            }
        }
        if items.len() >= max_n {
            break;
        }
        if let Ok(item) = RamWatchItem::from_a2l(m, target, 0) {
            items.push(item);
        }
    }
    Ok((items, cat.measurements.len(), cat.compu_methods))
}

/// Verified example RAM watch preset for known SIMOS18.1 box codes (`SC8O40`, `SC8O30`, `SC8S50`).
/// Every `SC8O40` address & scaling is VERIFIED-S via REA (`simos18_264H.elf`,
/// `ev_bb7b049f`/`ev_11e49805`/`ev_5bf29cf9`/`ev_7dac67eb`/`ev_39d89168`) and VERIFIED-T against the
/// live idling firmware in `workstation::tests::ram_watch_routes_peek_a2l_csv_and_100hz_recording_e2e`.
pub fn verified_preset_for_box(box_code: &str) -> Vec<RamWatchItem> {
    let mk = |name: &str, addr: u32, dt: A2lDataType, scale: f64, offset: f64, unit: &str, desc: &str, dec: u8| RamWatchItem {
        name: name.into(),
        target: RamTarget::Ecu,
        address: addr,
        data_type: dt,
        big_endian: false,
        bit_mask: None,
        scale,
        offset,
        formula: None,
        unit: unit.into(),
        description: desc.into(),
        decimals: Some(dec),
    };
    const MAP_SCALE: f64 = 829_175.0 / 100_000_000.0; // exact DID 0x39C0/0x39C1 getter scaling -> kPa
    const FUP_SCALE: f64 = 435.0 / 81_920.0; // exact DID 0x2027/0x293B getter scaling -> bar
    match box_code {
        "SC8O40" => vec![
            mk("N_SAE", 0xD001_249E, A2lDataType::U16, 0.25, 0.0, "rpm", "Engine speed (OBD PID 0x0C buffer)", 1),
            mk("MAP", 0xD001_3F02, A2lDataType::U16, MAP_SCALE, 0.0, "kPa", "Intake manifold absolute pressure G71", 1),
            mk("MAP_SP", 0xD001_3F44, A2lDataType::U16, MAP_SCALE, 0.0, "kPa", "Intake manifold pressure setpoint", 1),
            mk("MAF_CYL", 0xD001_3EAE, A2lDataType::U16, 1.0 / 32.0, 0.0, "kg/h", "Cylinder air mass flow (1/32 kg/h)", 2),
            mk("FUP", 0xD001_3728, A2lDataType::U16, FUP_SCALE, 0.0, "bar", "DI fuel rail pressure G247", 1),
            mk("FUP_SP", 0xD001_36BC, A2lDataType::U16, FUP_SCALE, 0.0, "bar", "DI fuel rail pressure setpoint", 1),
            mk("LAMB_SP_SAE", 0xD001_4456, A2lDataType::U16, 1.0 / 32768.0, 0.0, "λ", "Commanded lambda setpoint (OBD PID 0x44)", 3),
            mk("TQ_ENG", 0xD001_53FE, A2lDataType::I16, 1.0 / 32.0, 0.0, "Nm", "Firmware engine torque estimate", 1),
            mk("POSN_BPA", 0xD001_1E46, A2lDataType::I16, 100.0 / 16384.0, 0.0, "%", "Wastegate flap position (0% = seated)", 1),
            mk("POSN_SP_BPA", 0xD001_1E52, A2lDataType::I16, 100.0 / 16384.0, 0.0, "%", "Wastegate flap setpoint (0% = seated)", 1),
            mk("CAM_VCP_IN", 0xD001_5756, A2lDataType::I16, 1.0 / 128.0, 0.0, "°CRK", "Intake camshaft actual phase (1/128 deg)", 2),
            mk("CAM_VCP_EX", 0xD001_5758, A2lDataType::I16, 1.0 / 128.0, 0.0, "°CRK", "Exhaust camshaft actual phase (1/128 deg)", 2),
            mk("TIA", 0xD000_C269, A2lDataType::U8, 0.75, -48.0, "°C", "Intake air temperature G42 (0.75x - 48)", 1),
        ],
        "SC8O30" => vec![
            mk("N_SAE", 0xD001_249A, A2lDataType::U16, 0.25, 0.0, "rpm", "Engine speed (OBD PID 0x0C buffer)", 1),
            mk("MAP", 0xD001_3EFC, A2lDataType::U16, MAP_SCALE, 0.0, "kPa", "Intake manifold absolute pressure G71", 1),
            mk("MAP_SP", 0xD001_3F3E, A2lDataType::U16, MAP_SCALE, 0.0, "kPa", "Intake manifold pressure setpoint", 1),
            mk("MAF_CYL", 0xD001_3EA8, A2lDataType::U16, 1.0 / 32.0, 0.0, "kg/h", "Cylinder air mass flow (1/32 kg/h)", 2),
            mk("FUP", 0xD001_3724, A2lDataType::U16, FUP_SCALE, 0.0, "bar", "DI fuel rail pressure G247", 1),
            mk("FUP_SP", 0xD001_36B8, A2lDataType::U16, FUP_SCALE, 0.0, "bar", "DI fuel rail pressure setpoint", 1),
            mk("LAMB_SP_SAE", 0xD001_4450, A2lDataType::U16, 1.0 / 32768.0, 0.0, "λ", "Commanded lambda setpoint (OBD PID 0x44)", 3),
            mk("TQ_ENG", 0xD001_53E8, A2lDataType::I16, 1.0 / 32.0, 0.0, "Nm", "Firmware engine torque estimate", 1),
            mk("POSN_BPA", 0xD001_1E44, A2lDataType::I16, 100.0 / 16384.0, 0.0, "%", "Wastegate flap position (0% = seated)", 1),
            mk("POSN_SP_BPA", 0xD001_1E50, A2lDataType::I16, 100.0 / 16384.0, 0.0, "%", "Wastegate flap setpoint (0% = seated)", 1),
            mk("CAM_VCP_IN", 0xD001_574E, A2lDataType::I16, 1.0 / 128.0, 0.0, "°CRK", "Intake camshaft actual phase (1/128 deg)", 2),
            mk("CAM_VCP_EX", 0xD001_5750, A2lDataType::I16, 1.0 / 128.0, 0.0, "°CRK", "Exhaust camshaft actual phase (1/128 deg)", 2),
            mk("TIA", 0xD000_C269, A2lDataType::U8, 0.75, -48.0, "°C", "Intake air temperature G42 (0.75x - 48)", 1),
        ],
        "SC8S50" => vec![
            mk("N_SAE", 0xD001_2408, A2lDataType::U16, 0.25, 0.0, "rpm", "Engine speed (OBD PID 0x0C buffer)", 1),
            mk("POSN_BPA", 0xD001_1D8A, A2lDataType::I16, 100.0 / 16384.0, 0.0, "%", "Wastegate flap position (0% = seated)", 1),
            mk("POSN_SP_BPA", 0xD001_1D96, A2lDataType::I16, 100.0 / 16384.0, 0.0, "%", "Wastegate flap setpoint (0% = seated)", 1),
            mk("CAM_VCP_IN", 0xD001_56B0, A2lDataType::I16, 1.0 / 128.0, 0.0, "°CRK", "Intake camshaft actual phase (1/128 deg)", 2),
            mk("CAM_SP_IN", 0xD001_569C, A2lDataType::I16, 1.0 / 128.0, 0.0, "°CRK", "Intake camshaft setpoint (1/128 deg)", 2),
            mk("CAM_VCP_EX", 0xD001_56B2, A2lDataType::I16, 1.0 / 128.0, 0.0, "°CRK", "Exhaust camshaft actual phase (1/128 deg)", 2),
            mk("VBOOST", 0xD001_9580, A2lDataType::U8, 0.5, 0.0, "V", "Injector boost capacitor voltage", 1),
            mk("IMMO_OK", 0xD001_0428, A2lDataType::U8, 1.0, 0.0, "", "WFS5 immobiliser answer accepted flag", 0),
        ],
        _ => Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_types_endianness_bitmask_and_formulas() {
        let mut it = RamWatchItem {
            name: "RPM".into(),
            target: RamTarget::Ecu,
            address: 0xD001_249A,
            data_type: A2lDataType::U16,
            big_endian: false,
            bit_mask: None,
            scale: 0.25,
            offset: 0.0,
            formula: None,
            unit: "rpm".into(),
            description: String::new(),
            decimals: Some(1),
        };
        let (raw, val) = it.decode_bytes(&[0x10, 0x0E]).unwrap(); // 0x0E10 = 3600 -> 900.0 rpm
        assert_eq!(raw, 3600);
        assert!((val - 900.0).abs() < 1e-9);

        // Big-endian signed i16
        it.data_type = A2lDataType::I16;
        it.big_endian = true;
        it.scale = 0.1;
        let (raw, val) = it.decode_bytes(&[0xFF, 0x9C]).unwrap(); // -100 * 0.1 = -10.0
        assert_eq!(raw, 0xFF9C);
        assert!((val - (-10.0)).abs() < 1e-9);

        // Bitmask shifted right by trailing_zeros
        it.data_type = A2lDataType::U16;
        it.big_endian = false;
        it.bit_mask = Some(0x00F0);
        it.scale = 1.0;
        let (raw, val) = it.decode_bytes(&[0xA5, 0x00]).unwrap(); // (0xA5 & 0xF0) >> 4 = 0xA = 10
        assert_eq!(raw, 0xA5);
        assert_eq!(val, 10.0);

        // IEEE 754 float32
        it.data_type = A2lDataType::F32;
        it.bit_mask = None;
        let bytes = 12.5f32.to_le_bytes();
        let (_, val) = it.decode_bytes(&bytes).unwrap();
        assert!((val - 12.5).abs() < 1e-6);

        // Rational formula
        it.data_type = A2lDataType::U16;
        it.formula = Some(RationalFormula { a: 5.0, b: 0.0, c: 100.0, d: -2.0 });
        let (_, val) = it.decode_bytes(&25u16.to_le_bytes()).unwrap(); // (5*25)/(100 - 50) = 2.5
        assert!((val - 2.5).abs() < 1e-9);
    }

    #[test]
    fn json_deserialization_accepts_hex_strings_and_numbers() {
        let j = r#"{"name":"N_SAE","address":"0xD001249A","type":"UWORD","scale":0.25,"bit_mask":"0xFFFF","unit":"rpm"}"#;
        let item: RamWatchItem = serde_json::from_str(j).unwrap();
        let item = item.normalize().unwrap();
        assert_eq!(item.address, 0xD001_249A);
        assert_eq!(item.data_type, A2lDataType::U16);
        assert_eq!(item.bit_mask, Some(0xFFFF));

        let j2 = r#"{"name":"T_FLAG","target":"tcu","address":3489660928,"data_type":"u8"}"#;
        let item2: RamWatchItem = serde_json::from_str(j2).unwrap();
        assert_eq!(item2.target, RamTarget::Tcu);
        assert_eq!(item2.address, 0xD000_0000);
    }

    #[test]
    fn rejects_invalid_channel_names_and_overflow() {
        let bad = RamWatchItem {
            name: "bad.name[0]".into(),
            target: RamTarget::Ecu,
            address: 0xD000_0000,
            data_type: A2lDataType::U16,
            big_endian: false,
            bit_mask: None,
            scale: 1.0,
            offset: 0.0,
            formula: None,
            unit: String::new(),
            description: String::new(),
            decimals: None,
        };
        assert!(bad.normalize().is_err());

        let wrap = RamWatchItem {
            name: "WRAP".into(),
            target: RamTarget::Ecu,
            address: 0xFFFF_FFFE,
            data_type: A2lDataType::U32,
            big_endian: false,
            bit_mask: None,
            scale: 1.0,
            offset: 0.0,
            formula: None,
            unit: String::new(),
            description: String::new(),
            decimals: None,
        };
        assert!(wrap.normalize().is_err());
    }

    #[test]
    fn parses_csv_watch_list_with_header_comments_and_delimiters() {
        let csv = "\
# Example SIMOS18 RAM list
name,address,type,scale,offset,unit,target,bit_mask,description
N_SAE,0xD001249E,u16,0.25,0,rpm,ecu,,\"Engine speed, filtered\"
TIA,0xD000C269,UBYTE,0.75,-48,°C
TCU_FLAG,0xD0001000,u16,1,0,,tcu,0x0008,Bit 3 flag
";
        let items = parse_csv_watch_list(csv).unwrap();
        assert_eq!(items.len(), 3);
        assert_eq!(items[0].name, "N_SAE");
        assert_eq!(items[0].address, 0xD001_249E);
        assert_eq!(items[0].description, "Engine speed, filtered");
        assert!((items[1].offset - (-48.0)).abs() < 1e-12);
        assert_eq!(items[2].target, RamTarget::Tcu);
        assert_eq!(items[2].bit_mask, Some(0x0008));
    }
}
