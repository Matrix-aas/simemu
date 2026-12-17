//! Pure-Rust parser for ASAM MCD-2 MC (ASAP2 / `.a2l`) `MEASUREMENT` and `COMPU_METHOD` blocks.
//!
//! Designed for live host-side ECU/TCU RAM watching without bundling proprietary OEM A2L files:
//! users supply their own `.a2l` file at runtime and SimEmu extracts variable names, addresses,
//! data types, bit masks, byte order, units, and physical scaling formulas.
//!
//! ## Conversion Semantics (ASAM MCD-2 MC)
//! - `IDENTICAL`: `phys = raw`
//! - `LINEAR` (`COEFFS_LINEAR a b`): `phys = a * raw + b`
//! - `RAT_FUNC` (`COEFFS a b c d e f`): standard ASAP2 maps `INT = f(PHYS)`:
//!   `INT = (a * PHYS^2 + b * PHYS + c) / (d * PHYS^2 + e * PHYS + f)`.
//!   For first-order conversions (`a == 0`, `d == 0`):
//!   - when `e == 0` and `b != 0`: linear `phys = (f / b) * raw + (-c / b)`;
//!   - when `e != 0`: [`RationalFormula`] `phys = (f * raw - c) / (b - e * raw)`.

use crate::types::RationalFormula;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Supported scalar storage types for RAM measurements (1, 2, or 4 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum A2lDataType {
    U8,
    I8,
    U16,
    I16,
    U32,
    I32,
    F32,
}

impl A2lDataType {
    pub fn from_asap2(tok: &str) -> Option<Self> {
        match tok.to_ascii_uppercase().as_str() {
            "UBYTE" | "U8" | "UINT8" | "BOOLEAN" | "BOOL" => Some(Self::U8),
            "SBYTE" | "I8" | "INT8" => Some(Self::I8),
            "UWORD" | "U16" | "UINT16" => Some(Self::U16),
            "SWORD" | "I16" | "INT16" => Some(Self::I16),
            "ULONG" | "U32" | "UINT32" => Some(Self::U32),
            "SLONG" | "I32" | "INT32" => Some(Self::I32),
            "FLOAT32_IEEE" | "FLOAT32" | "F32" => Some(Self::F32),
            _ => None,
        }
    }

    pub fn byte_len(self) -> usize {
        match self {
            Self::U8 | Self::I8 => 1,
            Self::U16 | Self::I16 => 2,
            Self::U32 | Self::I32 | Self::F32 => 4,
        }
    }
}

/// One parsed `MEASUREMENT` entry from an ASAP2 `.a2l` file.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct A2lMeasurement {
    pub name: String,
    #[serde(default)]
    pub description: String,
    pub address: u32,
    pub data_type: A2lDataType,
    #[serde(default)]
    pub big_endian: bool,
    #[serde(default)]
    pub bit_mask: Option<u32>,
    #[serde(default = "default_one")]
    pub scale: f64,
    #[serde(default)]
    pub offset: f64,
    #[serde(default)]
    pub formula: Option<RationalFormula>,
    #[serde(default)]
    pub unit: String,
    #[serde(default)]
    pub decimals: Option<u8>,
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
    /// Total scalar element count (`1` for scalar, `> 1` for `ARRAY_SIZE` / `MATRIX_DIM`).
    #[serde(default = "default_array_len")]
    pub array_len: usize,
}

fn default_one() -> f64 {
    1.0
}

fn default_array_len() -> usize {
    1
}

/// Result of parsing an `.a2l` file's measurement & conversion sections.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct A2lCatalog {
    pub measurements: Vec<A2lMeasurement>,
    pub compu_methods: usize,
    pub skipped: usize,
}

#[derive(Debug, Clone)]
struct CompuMethod {
    scale: f64,
    offset: f64,
    formula: Option<RationalFormula>,
    unit: String,
    decimals: Option<u8>,
}

impl Default for CompuMethod {
    fn default() -> Self {
        Self {
            scale: 1.0,
            offset: 0.0,
            formula: None,
            unit: String::new(),
            decimals: None,
        }
    }
}

#[derive(Debug, Clone)]
struct RawMeasurement {
    name: String,
    description: String,
    data_type: A2lDataType,
    compu_method: String,
    address: Option<u32>,
    big_endian: bool,
    bit_mask: Option<u32>,
    unit_override: Option<String>,
    decimals_override: Option<u8>,
    min: Option<f64>,
    max: Option<f64>,
    array_len: usize,
}

#[derive(Debug, Clone)]
enum Token {
    Word(String),
    Str(String),
}

impl Token {
    fn as_str(&self) -> &str {
        match self {
            Self::Word(s) | Self::Str(s) => s.as_str(),
        }
    }

    fn is_word(&self, expected: &str) -> bool {
        matches!(self, Self::Word(s) if s.eq_ignore_ascii_case(expected))
    }
}

/// Tokenizes ASAP2 source, stripping `/* ... */` and `// ...` comments and unescaping strings.
fn tokenize(src: &str) -> Vec<Token> {
    let b = src.as_bytes();
    let n = b.len();
    let mut i = 0usize;
    let mut out = Vec::with_capacity(n / 8);

    while i < n {
        let c = b[i];
        if c.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        // C-style block comment /* ... */
        if c == b'/' && i + 1 < n && b[i + 1] == b'*' {
            i += 2;
            while i + 1 < n && !(b[i] == b'*' && b[i + 1] == b'/') {
                i += 1;
            }
            i = (i + 2).min(n);
            continue;
        }
        // C++-style line comment // ...
        if c == b'/' && i + 1 < n && b[i + 1] == b'/' {
            i += 2;
            while i < n && b[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        // Quoted string "..." with ASAP2 "" and backslash escapes
        if c == b'"' {
            i += 1;
            let mut s = String::new();
            while i < n {
                if b[i] == b'"' {
                    if i + 1 < n && b[i + 1] == b'"' {
                        s.push('"');
                        i += 2;
                        continue;
                    }
                    i += 1;
                    break;
                }
                if b[i] == b'\\' && i + 1 < n {
                    match b[i + 1] {
                        b'"' => s.push('"'),
                        b'\\' => s.push('\\'),
                        b'n' => s.push('\n'),
                        b'r' => s.push('\r'),
                        b't' => s.push('\t'),
                        other => {
                            s.push('\\');
                            s.push(other as char);
                        }
                    }
                    i += 2;
                    continue;
                }
                // Preserve valid UTF-8 characters when present.
                let ch = src[i..].chars().next().unwrap_or('\u{FFFD}');
                s.push(ch);
                i += ch.len_utf8();
            }
            out.push(Token::Str(s));
            continue;
        }
        // Bare word token
        let start = i;
        while i < n {
            let ch = b[i];
            if ch.is_ascii_whitespace() || ch == b'"' {
                break;
            }
            if ch == b'/' && i + 1 < n && (b[i + 1] == b'*' || b[i + 1] == b'/') {
                break;
            }
            i += 1;
        }
        if i > start {
            out.push(Token::Word(src[start..i].to_string()));
        }
    }
    out
}

fn parse_u32(s: &str) -> Option<u32> {
    let t = s.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).ok()
    } else {
        t.parse::<u32>().ok()
    }
}

fn parse_f64(s: &str) -> Option<f64> {
    s.trim().parse::<f64>().ok().filter(|v| v.is_finite())
}

/// Extracts decimal precision from an ASAP2 format string like `"%6.2"` or `"%5.3f"`.
fn parse_format_decimals(fmt: &str) -> Option<u8> {
    let dot = fmt.find('.')?;
    let digits: String = fmt[dot + 1..].chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        return None;
    }
    digits.parse::<u8>().ok().map(|d| d.min(9))
}

/// Converts ASAP2 `RAT_FUNC` `COEFFS a b c d e f` (`INT = (a*P^2 + b*P + c)/(d*P^2 + e*P + f)`)
/// into `(scale, offset, formula)` mapping `raw (INT) -> phys (P)`.
fn rat_func_to_scaling(a: f64, b: f64, c: f64, d: f64, e: f64, f: f64) -> Option<(f64, f64, Option<RationalFormula>)> {
    if a != 0.0 || d != 0.0 {
        // Quadratic ASAP2 RAT_FUNC is rare and non-invertible without branch info.
        return None;
    }
    if e == 0.0 {
        if b == 0.0 || !b.is_finite() {
            return None;
        }
        let scale = f / b;
        let offset = -c / b;
        if scale.is_finite() && offset.is_finite() {
            return Some((scale, offset, None));
        }
        return None;
    }
    // PHYS = (f * INT - c) / (b - e * INT)
    let rf = RationalFormula { a: f, b: -c, c: b, d: -e };
    let det = rf.a * rf.d - rf.b * rf.c;
    if det.is_finite() && det != 0.0 {
        Some((1.0, 0.0, Some(rf)))
    } else {
        None
    }
}

/// Advances `i` past the matching `/end <block>` starting from the token right after `/begin <block>`.
fn skip_block(toks: &[Token], i: &mut usize) {
    let mut depth = 1usize;
    while *i < toks.len() && depth > 0 {
        if toks[*i].is_word("/begin") {
            depth += 1;
            *i = (*i + 2).min(toks.len());
        } else if toks[*i].is_word("/end") {
            depth -= 1;
            *i = (*i + 2).min(toks.len());
        } else {
            *i += 1;
        }
    }
}

fn parse_compu_method(toks: &[Token], i: &mut usize) -> Option<(String, CompuMethod)> {
    // Positional header after `/begin COMPU_METHOD`:
    //   Name LongIdentifier ConversionType Format Unit
    if *i + 5 > toks.len() {
        skip_block(toks, i);
        return None;
    }
    let name = toks[*i].as_str().to_string();
    let conv_type = toks[*i + 2].as_str().to_ascii_uppercase();
    let format = toks[*i + 3].as_str();
    let unit = toks[*i + 4].as_str().to_string();
    *i += 5;

    let mut cm = CompuMethod {
        unit,
        decimals: parse_format_decimals(format),
        ..Default::default()
    };

    while *i < toks.len() {
        if toks[*i].is_word("/begin") {
            *i = (*i + 2).min(toks.len());
            skip_block(toks, i);
            continue;
        }
        if toks[*i].is_word("/end") {
            *i = (*i + 2).min(toks.len());
            break;
        }
        if toks[*i].is_word("COEFFS") && *i + 6 < toks.len() {
            let coeffs: Option<[f64; 6]> = (1..=6)
                .map(|k| parse_f64(toks[*i + k].as_str()))
                .collect::<Option<Vec<f64>>>()
                .and_then(|v| v.try_into().ok());
            if conv_type == "RAT_FUNC" {
                if let Some([a, b, c, d, e, f]) = coeffs {
                    if let Some((scale, offset, formula)) = rat_func_to_scaling(a, b, c, d, e, f) {
                        cm.scale = scale;
                        cm.offset = offset;
                        cm.formula = formula;
                    }
                }
            }
            *i += 7;
            continue;
        }
        if toks[*i].is_word("COEFFS_LINEAR") && *i + 2 < toks.len() {
            if let (Some(a), Some(b)) = (parse_f64(toks[*i + 1].as_str()), parse_f64(toks[*i + 2].as_str())) {
                if conv_type == "LINEAR" {
                    cm.scale = a;
                    cm.offset = b;
                    cm.formula = None;
                }
            }
            *i += 3;
            continue;
        }
        *i += 1;
    }

    Some((name, cm))
}

fn parse_measurement(toks: &[Token], i: &mut usize) -> Option<RawMeasurement> {
    // Positional header after `/begin MEASUREMENT`:
    //   Name LongIdentifier Datatype Conversion Resolution Accuracy LowerLimit UpperLimit
    if *i + 8 > toks.len() {
        skip_block(toks, i);
        return None;
    }
    let name = toks[*i].as_str().to_string();
    let description = toks[*i + 1].as_str().to_string();
    let data_type = A2lDataType::from_asap2(toks[*i + 2].as_str());
    let compu_method = toks[*i + 3].as_str().to_string();
    let min = parse_f64(toks[*i + 6].as_str());
    let max = parse_f64(toks[*i + 7].as_str());
    *i += 8;

    let mut address = None;
    let mut big_endian = false;
    let mut bit_mask = None;
    let mut unit_override = None;
    let mut decimals_override = None;
    let mut array_len = 1usize;

    while *i < toks.len() {
        if toks[*i].is_word("/begin") {
            *i = (*i + 2).min(toks.len());
            skip_block(toks, i);
            continue;
        }
        if toks[*i].is_word("/end") {
            *i = (*i + 2).min(toks.len());
            break;
        }
        if toks[*i].is_word("ECU_ADDRESS") && *i + 1 < toks.len() {
            address = parse_u32(toks[*i + 1].as_str());
            *i += 2;
            continue;
        }
        if toks[*i].is_word("BIT_MASK") && *i + 1 < toks.len() {
            bit_mask = parse_u32(toks[*i + 1].as_str()).filter(|&m| m != 0);
            *i += 2;
            continue;
        }
        if toks[*i].is_word("BYTE_ORDER") && *i + 1 < toks.len() {
            let bo = toks[*i + 1].as_str();
            if bo.eq_ignore_ascii_case("MSB_FIRST") || bo.eq_ignore_ascii_case("BIG_ENDIAN") {
                big_endian = true;
            } else if bo.eq_ignore_ascii_case("MSB_LAST") || bo.eq_ignore_ascii_case("LITTLE_ENDIAN") {
                big_endian = false;
            }
            *i += 2;
            continue;
        }
        if toks[*i].is_word("PHYS_UNIT") && *i + 1 < toks.len() {
            unit_override = Some(toks[*i + 1].as_str().to_string());
            *i += 2;
            continue;
        }
        if toks[*i].is_word("FORMAT") && *i + 1 < toks.len() {
            decimals_override = parse_format_decimals(toks[*i + 1].as_str());
            *i += 2;
            continue;
        }
        if toks[*i].is_word("ARRAY_SIZE") && *i + 1 < toks.len() {
            if let Some(n) = parse_u32(toks[*i + 1].as_str()).filter(|&n| n >= 1) {
                array_len = (n as usize).min(4096);
            }
            *i += 2;
            continue;
        }
        if toks[*i].is_word("MATRIX_DIM") {
            *i += 1;
            let mut prod = 1usize;
            let mut dims = 0usize;
            while dims < 3 && *i < toks.len() {
                if let Some(d) = parse_u32(toks[*i].as_str()).filter(|&d| d >= 1) {
                    prod = prod.saturating_mul(d as usize).min(4096);
                    dims += 1;
                    *i += 1;
                } else {
                    break;
                }
            }
            if dims > 0 {
                array_len = prod;
            }
            continue;
        }
        *i += 1;
    }

    let data_type = data_type?;
    Some(RawMeasurement {
        name,
        description,
        data_type,
        compu_method,
        address,
        big_endian,
        bit_mask,
        unit_override,
        decimals_override,
        min,
        max,
        array_len,
    })
}

/// Parses ASAP2 `.a2l` text into an [`A2lCatalog`] of scalar/array `MEASUREMENT` entries with
/// resolved `COMPU_METHOD` conversions.
pub fn parse_a2l(src: &str) -> A2lCatalog {
    let toks = tokenize(src);
    let mut compu: HashMap<String, CompuMethod> = HashMap::new();
    let mut raw_meas: Vec<RawMeasurement> = Vec::new();
    let mut skipped = 0usize;

    let mut i = 0usize;
    while i < toks.len() {
        if toks[i].is_word("/begin") && i + 1 < toks.len() {
            let kind = toks[i + 1].as_str();
            if kind.eq_ignore_ascii_case("COMPU_METHOD") {
                i += 2;
                if let Some((name, cm)) = parse_compu_method(&toks, &mut i) {
                    compu.insert(name, cm);
                }
                continue;
            }
            if kind.eq_ignore_ascii_case("MEASUREMENT") {
                i += 2;
                if let Some(m) = parse_measurement(&toks, &mut i) {
                    raw_meas.push(m);
                } else {
                    skipped += 1;
                }
                continue;
            }
        }
        i += 1;
    }

    let mut measurements = Vec::with_capacity(raw_meas.len());
    for m in raw_meas {
        let Some(address) = m.address.filter(|&a| a != 0) else {
            skipped += 1;
            continue;
        };
        let cm = if m.compu_method.eq_ignore_ascii_case("NO_COMPU_METHOD") {
            None
        } else {
            compu.get(&m.compu_method)
        };
        let (scale, offset, formula, cm_unit, cm_dec) = match cm {
            Some(c) => (c.scale, c.offset, c.formula, c.unit.as_str(), c.decimals),
            None => (1.0, 0.0, None, "", None),
        };
        measurements.push(A2lMeasurement {
            name: m.name,
            description: m.description,
            address,
            data_type: m.data_type,
            big_endian: m.big_endian,
            bit_mask: m.bit_mask,
            scale,
            offset,
            formula,
            unit: m.unit_override.unwrap_or_else(|| cm_unit.to_string()),
            decimals: m.decimals_override.or(cm_dec),
            min: m.min,
            max: m.max,
            array_len: m.array_len,
        });
    }

    A2lCatalog {
        measurements,
        compu_methods: compu.len(),
        skipped,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_measurements_compu_methods_bitmask_and_nested_if_data() {
        let sample = r#"
        /* Continental SIMOS18 style A2L snippet */
        ASAP2_VERSION 1 61
        /begin PROJECT SIMOS18 ""
          /begin MODULE ECU ""
            /begin COMPU_METHOD CM_RPM "Engine speed" RAT_FUNC "%6.1" "rpm"
              COEFFS 0 4 0 0 0 1
            /end COMPU_METHOD

            /begin COMPU_METHOD CM_TEMP "Temp 0.75x - 48" RAT_FUNC "%5.2" "°C"
              COEFFS 0 4 192 0 0 3
            /end COMPU_METHOD

            /begin COMPU_METHOD CM_LIN "Linear" LINEAR "%4.3f" "bar"
              COEFFS_LINEAR 0.01 -1.0
            /end COMPU_METHOD

            /begin COMPU_METHOD CM_HYP "Hyperbolic" RAT_FUNC "%5.2" "ms"
              COEFFS 0 100 0 0 2 5
            /end COMPU_METHOD

            // Engine speed variable with nested IF_DATA block
            /begin MEASUREMENT N_SAE "Engine ""RPM"" speed"
              UWORD CM_RPM 0 0 0 16383.75
              ECU_ADDRESS 0xD001249A
              /begin IF_DATA XCP
                /begin DAQ_EVENT VARIABLE
                  /begin DEFAULT_EVENT_LIST EVENT 0x01 /end DEFAULT_EVENT_LIST
                /end DAQ_EVENT
              /end IF_DATA
            /end MEASUREMENT

            /begin MEASUREMENT TIA "Intake air temp"
              UBYTE CM_TEMP 0 0 -48 143.25
              ECU_ADDRESS 0xD000C269
            /end MEASUREMENT

            /begin MEASUREMENT STATUS_FLAG "Status bit"
              UWORD NO_COMPU_METHOD 0 0 0 1
              ECU_ADDRESS 0xD0001000
              BIT_MASK 0x0010
              BYTE_ORDER MSB_FIRST
            /end MEASUREMENT

            /begin MEASUREMENT CYL_KNK "Per-cyl knock"
              SWORD CM_LIN 0 0 -20 20
              ECU_ADDRESS 0xD001988E
              MATRIX_DIM 4 1 1
              PHYS_UNIT "deg"
            /end MEASUREMENT

            /begin MEASUREMENT HYP_VAR "Hyperbolic"
              UWORD CM_HYP 0 0 0 100
              ECU_ADDRESS 0xD0010004
            /end MEASUREMENT

            /begin MEASUREMENT UNLINKED "No address"
              UBYTE NO_COMPU_METHOD 0 0 0 255
              ECU_ADDRESS 0x00000000
            /end MEASUREMENT
          /end MODULE
        /end PROJECT
        "#;

        let cat = parse_a2l(sample);
        assert_eq!(cat.compu_methods, 4);
        assert_eq!(cat.measurements.len(), 5);
        assert_eq!(cat.skipped, 1);

        let n = cat.measurements.iter().find(|m| m.name == "N_SAE").unwrap();
        assert_eq!(n.address, 0xD001_249A);
        assert_eq!(n.data_type, A2lDataType::U16);
        assert_eq!(n.description, "Engine \"RPM\" speed");
        assert!((n.scale - 0.25).abs() < 1e-12);
        assert!(n.offset.abs() < 1e-12);
        assert_eq!(n.unit, "rpm");
        assert_eq!(n.decimals, Some(1));
        assert!(!n.big_endian);

        let tia = cat.measurements.iter().find(|m| m.name == "TIA").unwrap();
        assert_eq!(tia.data_type, A2lDataType::U8);
        assert!((tia.scale - 0.75).abs() < 1e-12);
        assert!((tia.offset - (-48.0)).abs() < 1e-12);
        assert_eq!(tia.unit, "°C");

        let fl = cat.measurements.iter().find(|m| m.name == "STATUS_FLAG").unwrap();
        assert_eq!(fl.bit_mask, Some(0x0010));
        assert!(fl.big_endian);

        let knk = cat.measurements.iter().find(|m| m.name == "CYL_KNK").unwrap();
        assert_eq!(knk.data_type, A2lDataType::I16);
        assert_eq!(knk.array_len, 4);
        assert_eq!(knk.unit, "deg"); // PHYS_UNIT overrides COMPU_METHOD unit
        assert!((knk.scale - 0.01).abs() < 1e-12);
        assert!((knk.offset - (-1.0)).abs() < 1e-12);

        let hyp = cat.measurements.iter().find(|m| m.name == "HYP_VAR").unwrap();
        let rf = hyp.formula.expect("hyperbolic RAT_FUNC");
        // INT = 100 * P / (2 * P + 5). If P = 5 -> INT = 500 / 15 = 33.333...
        // Check inverse: phys = (a*INT + b) / (c + d*INT) = (5*INT) / (100 - 2*INT)
        let raw = 500.0 / 15.0;
        let phys = (rf.a * raw + rf.b) / (rf.c + rf.d * raw);
        assert!((phys - 5.0).abs() < 1e-9);
    }

    #[test]
    fn malformed_or_truncated_a2l_never_panics() {
        let cat = parse_a2l("/begin MEASUREMENT BROKEN \"unterminated\n/begin COMPU_METHOD X");
        assert_eq!(cat.measurements.len(), 0);
    }
}
