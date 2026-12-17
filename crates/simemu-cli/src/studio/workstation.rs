//! Workstation back end: data recorder, test-cell interlock, dyno correction factors, DAMOS
//! browsing, host-side RAM watch/peek and the CAN trace feed. All endpoints live under `/api/ws/`.

use crate::studio::dyno_correction::{correction, CorrectionReport};
use crate::studio::ram_watch::{
    batch_read, parse_a2l_watch_items, parse_csv_watch_list, parse_u32_flexible, peek_memory,
    verified_preset_for_box, RamChannelMeta, RamTarget, RamWatchItem, RamWatcher,
};
use crate::studio::recorder::{RecRequest, RecStatus, Recorder};
use crate::studio::safety::{BenchSafety, SafetyLimits};
use crate::studio::session::StudioSession;
use crate::studio::tcu_io::TcuBoard;
use serde::Deserialize;
use serde_json::{json, Value};

#[derive(Default)]
pub struct Workstation {
    pub recorder: Recorder,
    pub safety: BenchSafety,
    pub ram: RamWatcher,
}

/// Small per-step status embedded in `/api/state`.
#[derive(serde::Serialize)]
pub struct WsStatus {
    pub recorder: RecStatus,
    pub safety: BenchSafety,
    pub correction: CorrectionReport,
    /// Metadata + latest raw values of active watched RAM variables (empty when none configured).
    pub ram_meta: Vec<RamChannelMeta>,
}

#[derive(Deserialize)]
struct SafetyRequest {
    action: String,
    limits: Option<SafetyLimits>,
}

#[derive(Deserialize)]
struct RamRequest {
    action: String,
    #[serde(default)]
    item: Option<RamWatchItem>,
    #[serde(default)]
    items: Option<Vec<RamWatchItem>>,
    #[serde(default)]
    name: Option<String>,
    #[serde(default)]
    text: Option<String>,
    #[serde(default)]
    target: Option<RamTarget>,
    #[serde(default)]
    names: Option<Vec<String>>,
    #[serde(default)]
    limit: Option<usize>,
    #[serde(default)]
    replace: bool,
}

#[derive(Deserialize)]
struct RamBatchRequest {
    items: Vec<RamWatchItem>,
}

type RouteResult = Result<Value, (&'static str, String)>;

fn bad(e: impl Into<String>) -> (&'static str, String) {
    ("400 Bad Request", e.into())
}

impl StudioSession {
    /// Bench equipment, run at the start of every 10 ms slice: the interlock (pedal lift + sweep
    /// abort while latched), host-side RAM watch sampling, and the 100 Hz recorder. Costs nothing
    /// while all three are inactive.
    pub(crate) fn workstation_tick(&mut self) {
        if !self.ws.recorder.active && !self.ws.safety.limits.enabled && self.ws.ram.is_empty() {
            return;
        }
        if !self.ws.ram.is_empty() {
            self.ws.ram.sample_ecu(&self.board);
            // TCU RAM is sampled via the worker thread when lent during `step()`, or directly when owned here.
            if self.tcu.is_some() {
                self.ws.ram.sample_tcu(self.tcu.as_ref().map(TcuBoard::cpu));
            }
        }
        if !self.ws.recorder.active && !self.ws.safety.limits.enabled {
            return;
        }
        let tel = self.plant.telemetry();
        if self.ws.safety.check(&tel) {
            self.stop_dyno();
        }
        if self.ws.recorder.active {
            let snap = if self.ws.ram.is_empty() {
                json!({ "plant": tel, "driver": &self.plant.driver })
            } else {
                json!({ "plant": tel, "driver": &self.plant.driver, "ram": &self.ws.ram.values })
            };
            self.ws.recorder.capture(tel.sim_time_s, &snap);
        }
    }

    /// Refreshes all watched ECU and TCU RAM values immediately (safe whenever TCU is not lent).
    pub(crate) fn sample_ram_now(&mut self) {
        if self.ws.ram.is_empty() {
            return;
        }
        self.ws.ram.sample_ecu(&self.board);
        self.ws.ram.sample_tcu(self.tcu.as_ref().map(TcuBoard::cpu));
    }

    pub(crate) fn ws_status(&self) -> WsStatus {
        let amb = self.plant.ambient.state();
        WsStatus {
            recorder: self.ws.recorder.status(),
            safety: self.ws.safety.clone(),
            correction: correction(amb.p_kpa, amb.p_vapour_kpa, self.plant.ambient.temp_c),
            ram_meta: self.ws.ram.meta_list(),
        }
    }
}

fn ram_view_json(s: &StudioSession) -> Value {
    let bc = s.box_code();
    let has_preset = !verified_preset_for_box(&bc).is_empty();
    let view = s.ws.ram.view();
    json!({
        "items": view.items,
        "max_items": view.max_items,
        "box_code": bc,
        "has_verified_preset": has_preset,
        "sim_time_s": s.plant.sim_time_s,
    })
}

fn damos_item(p: &simemu_damos::DamosParameter) -> Value {
    json!({
        "id": p.id, "title": p.title, "kind": p.kind, "unit": p.unit, "category": p.category,
        "rows": p.rows, "cols": p.cols, "address": format!("0x{:08X}", p.cpu_address)
    })
}

/// Dispatches `/api/ws/*`. `q` reads a query-string parameter.
pub fn route(method: &str, path: &str, q: &dyn Fn(&str) -> String, body: &[u8], s: &mut StudioSession) -> RouteResult {
    let num = |k: &str| q(k).parse::<f64>().ok().filter(|v| v.is_finite());
    match (method, path) {
        ("POST", "/api/ws/rec") => {
            let r: RecRequest = serde_json::from_slice(body).map_err(|e| bad(format!("bad JSON: {e}")))?;
            let t = s.plant.sim_time_s;
            s.ws.recorder.request(&r, t).map_err(bad)?;
            Ok(json!(s.ws.recorder.status()))
        }
        ("GET", "/api/ws/rec") => Ok(s.ws.recorder.data(num("since").map(|v| v.max(0.0) as u64))),
        ("GET", "/api/ws/ram") => {
            s.sample_ram_now();
            Ok(ram_view_json(s))
        }
        ("POST", "/api/ws/ram") => {
            let r: RamRequest = serde_json::from_slice(body).map_err(|e| bad(format!("bad JSON: {e}")))?;
            let mut extra = serde_json::Map::new();
            match r.action.as_str() {
                "add" => {
                    if let Some(items) = r.items {
                        let added = s.ws.ram.upsert_many(items).map_err(bad)?;
                        extra.insert("added".into(), json!(added));
                    } else if let Some(item) = r.item {
                        s.ws.ram.upsert(item).map_err(bad)?;
                        extra.insert("added".into(), json!(1));
                    } else {
                        return Err(bad("missing 'item' or 'items'"));
                    }
                }
                "remove" => {
                    let name = r.name.ok_or_else(|| bad("missing 'name'"))?;
                    let removed = s.ws.ram.remove(&name);
                    extra.insert("removed".into(), json!(removed));
                }
                "clear" => {
                    s.ws.ram.clear();
                }
                "set" => {
                    let items = r.items.ok_or_else(|| bad("missing 'items'"))?;
                    s.ws.ram.replace(items).map_err(bad)?;
                }
                "import_csv" => {
                    let text = r.text.ok_or_else(|| bad("missing 'text'"))?;
                    let items = parse_csv_watch_list(&text).map_err(bad)?;
                    let count = items.len();
                    if r.replace {
                        s.ws.ram.replace(items).map_err(bad)?;
                    } else {
                        s.ws.ram.upsert_many(items).map_err(bad)?;
                    }
                    extra.insert("imported".into(), json!(count));
                }
                "import_a2l" => {
                    let text = r.text.ok_or_else(|| bad("missing 'text'"))?;
                    let target = r.target.unwrap_or(RamTarget::Ecu);
                    let limit = r.limit.unwrap_or(crate::studio::ram_watch::MAX_WATCH_ITEMS);
                    let (items, total_meas, compu_methods) =
                        parse_a2l_watch_items(&text, target, r.names.as_deref(), limit).map_err(bad)?;
                    let count = items.len();
                    if r.replace {
                        s.ws.ram.replace(items).map_err(bad)?;
                    } else {
                        s.ws.ram.upsert_many(items).map_err(bad)?;
                    }
                    extra.insert("imported".into(), json!(count));
                    extra.insert("a2l_measurements".into(), json!(total_meas));
                    extra.insert("a2l_compu_methods".into(), json!(compu_methods));
                }
                "load_preset" => {
                    let bc = s.box_code();
                    let items = verified_preset_for_box(&bc);
                    if items.is_empty() {
                        return Err(bad(format!("no verified RAM preset for calibration box code {bc:?}")));
                    }
                    let count = items.len();
                    if r.replace {
                        s.ws.ram.replace(items).map_err(bad)?;
                    } else {
                        s.ws.ram.upsert_many(items).map_err(bad)?;
                    }
                    extra.insert("imported".into(), json!(count));
                }
                a => return Err(bad(format!("unknown ram action {a}"))),
            }
            s.sample_ram_now();
            let mut out = ram_view_json(s);
            if let Some(obj) = out.as_object_mut() {
                for (k, v) in extra {
                    obj.insert(k, v);
                }
            }
            Ok(out)
        }
        ("GET", "/api/ws/ram/read") => {
            let target = RamTarget::parse_str(&q("target"))
                .ok_or_else(|| bad("invalid target (expected 'ecu' or 'tcu')"))?;
            let addr_raw = q("addr");
            let address = parse_u32_flexible(&addr_raw)
                .ok_or_else(|| bad(format!("invalid or missing 'addr' parameter ({addr_raw:?})")))?;
            let len_raw = q("len");
            let len = if len_raw.is_empty() {
                16usize
            } else {
                len_raw
                    .parse::<usize>()
                    .map_err(|_| bad(format!("invalid 'len' parameter ({len_raw:?})")))?
            };
            let board = match target {
                RamTarget::Ecu => &s.board,
                RamTarget::Tcu => s
                    .tcu
                    .as_ref()
                    .map(TcuBoard::cpu)
                    .ok_or_else(|| ("404 Not Found", "TCU board not present".into()))?,
            };
            let peek = peek_memory(board, target, address, len).map_err(bad)?;
            Ok(json!({
                "sim_time_s": s.plant.sim_time_s,
                "ecu_stm_ms": s.board.hw().stm_ticks() as f64 / 90_000.0,
                "peek": peek,
            }))
        }
        ("POST", "/api/ws/ram/read") => {
            let r: RamBatchRequest = serde_json::from_slice(body).map_err(|e| bad(format!("bad JSON: {e}")))?;
            let tcu_cpu = s.tcu.as_ref().map(TcuBoard::cpu);
            let entries = batch_read(&s.board, tcu_cpu, r.items).map_err(bad)?;
            Ok(json!({
                "sim_time_s": s.plant.sim_time_s,
                "ecu_stm_ms": s.board.hw().stm_ticks() as f64 / 90_000.0,
                "entries": entries,
            }))
        }
        ("GET", "/api/ws/ram/export") => Ok(json!({
            "box_code": s.box_code(),
            "items": s.ws.ram.items,
        })),
        ("POST", "/api/ws/safety") => {
            let r: SafetyRequest = serde_json::from_slice(body).map_err(|e| bad(format!("bad JSON: {e}")))?;
            match r.action.as_str() {
                "set" => {
                    s.ws.safety.limits = r.limits.ok_or_else(|| bad("missing limits"))?;
                    if !s.ws.safety.limits.enabled {
                        s.ws.safety.trip = None; // disarming releases the latch
                    }
                }
                "reset" => s.ws.safety.trip = None,
                a => return Err(bad(format!("unknown safety action {a}"))),
            }
            Ok(json!(s.ws.safety))
        }
        ("GET", "/api/ws/damos/categories") => {
            let mut counts: std::collections::BTreeMap<&str, usize> = Default::default();
            for p in &s.damos.parameters {
                *counts.entry(if p.category.is_empty() { "—" } else { p.category.as_str() }).or_default() += 1;
            }
            let mut v: Vec<_> = counts.into_iter().collect();
            v.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(b.0)));
            Ok(json!({ "total": s.damos.parameters.len(), "categories": v.iter().map(|(n, c)| json!({"name": n, "count": c})).collect::<Vec<_>>() }))
        }
        ("GET", "/api/ws/damos/list") => {
            let (cat, kind, text) = (q("category"), q("kind").to_uppercase(), q("q").to_lowercase());
            let offset = num("offset").unwrap_or(0.0).max(0.0) as usize;
            let limit = num("limit").unwrap_or(200.0).clamp(1.0, 1000.0) as usize;
            let hits: Vec<_> = s
                .damos
                .parameters
                .iter()
                .filter(|p| cat.is_empty() || p.category.eq_ignore_ascii_case(&cat) || (cat == "—" && p.category.is_empty()))
                .filter(|p| kind.is_empty() || p.kind == kind)
                .filter(|p| text.is_empty() || p.id.to_lowercase().contains(&text) || p.title.to_lowercase().contains(&text))
                .collect();
            Ok(json!({ "total": hits.len(), "offset": offset, "items": hits.iter().skip(offset).take(limit).map(|p| damos_item(p)).collect::<Vec<_>>() }))
        }
        ("GET", "/api/ws/damos/meta") => {
            let id = q("id");
            s.damos.get_by_id(&id).map(|p| json!(p)).ok_or(("404 Not Found", format!("map '{id}' not found")))
        }
        ("GET", "/api/ws/can") => {
            let since = num("since_ms").unwrap_or(-1.0);
            let entries: Vec<_> = s.can_log.iter().filter(|e| e.t_ms > since).collect();
            Ok(json!({ "entries": entries, "ecu_tx_total": s.ecu_can_tx_total, "tcu_tx_total": s.tcu_can_tx_total, "sim_time_ms": s.plant.sim_time_s * 1e3 }))
        }
        _ => Err(("404 Not Found", "not found".into())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn non_finite_and_negative_query_params_fall_back_safely() {
        let Some(root) = crate::paths::test_workspace_root() else {
            eprintln!("SKIP: workspace images not found");
            return;
        };
        let mut s = StudioSession::new(&root).expect("session");
        let q = |k: &str| match k {
            "offset" => "-50".into(),
            "limit" => "NaN".into(),
            "since" => "inf".into(),
            "since_ms" => "-inf".into(),
            _ => String::new(),
        };
        let list = route("GET", "/api/ws/damos/list", &q, &[], &mut s).expect("damos list");
        assert_eq!(list["offset"], 0);
        assert_eq!(list["items"].as_array().unwrap().len(), 200);
        let rec = route("GET", "/api/ws/rec", &q, &[], &mut s).expect("rec");
        assert!(rec.is_object());
        let can = route("GET", "/api/ws/can", &q, &[], &mut s).expect("can");
        assert!(can["entries"].is_array());
    }

    #[test]
    fn ram_watch_routes_peek_a2l_csv_and_100hz_recording_e2e() {
        let Some(root) = crate::paths::test_workspace_root() else {
            eprintln!("SKIP: workspace images not found");
            return;
        };
        let mut s = StudioSession::new(&root).expect("session");
        s.warm_car();
        let empty_q = |_: &str| String::new();

        // 1. Initially empty, box_code = SC8O40, has verified preset
        let v0 = route("GET", "/api/ws/ram", &empty_q, &[], &mut s).expect("ram get");
        assert_eq!(v0["items"].as_array().unwrap().len(), 0);
        assert_eq!(v0["box_code"], "SC8O40");
        assert_eq!(v0["has_verified_preset"], true);

        // 2. Load verified preset + add a TCU RAM variable
        let v1 = route("POST", "/api/ws/ram", &empty_q, br#"{"action":"load_preset"}"#, &mut s).expect("preset");
        assert!(v1["items"].as_array().unwrap().len() >= 8);

        let add_tcu = br#"{"action":"add","item":{"name":"TCU_W0","target":"tcu","address":"0xD0000000","data_type":"u32"}}"#;
        let v2 = route("POST", "/api/ws/ram", &empty_q, add_tcu, &mut s).expect("add tcu");
        assert!(v2["items"].as_array().unwrap().iter().any(|x| x["name"] == "TCU_W0"));

        // 3. Raw memory peek (ECU & TCU) and bounds rejection
        let q_ecu = |k: &str| match k {
            "target" => "ecu".into(),
            "addr" => "0xD001249E".into(),
            "len" => "16".into(),
            _ => String::new(),
        };
        let pk = route("GET", "/api/ws/ram/read", &q_ecu, &[], &mut s).expect("peek ecu");
        assert_eq!(pk["peek"]["bytes"].as_array().unwrap().len(), 16);
        assert_eq!(pk["peek"]["address_hex"], "0xD001249E");

        let q_bad = |k: &str| match k {
            "addr" => "0xD0000000".into(),
            "len" => "99999".into(),
            _ => String::new(),
        };
        assert!(route("GET", "/api/ws/ram/read", &q_bad, &[], &mut s).is_err());

        // 4. Batch read POST /api/ws/ram/read
        let batch_body = br#"{"items":[{"name":"N","address":"0xD001249E","type":"u16","scale":0.25},{"name":"T","target":"tcu","address":"0xD0000000","type":"u16"}]}"#;
        let br = route("POST", "/api/ws/ram/read", &empty_q, batch_body, &mut s).expect("batch read");
        assert_eq!(br["entries"].as_array().unwrap().len(), 2);
        assert!(br["entries"][0]["value"].is_number());

        // 5. Crank & idle the engine to verify real OEM firmware RAM values + 100 Hz recording
        s.plant.driver.ignition_on = true;
        s.plant.driver.selector = simemu_physics::Selector::P;
        s.plant.driver.brake_pct = 60.0;
        s.step(1.0); // KL15 power-up & WFS5 immobiliser handshake
        s.plant.driver.start_button = true;
        for _ in 0..30 {
            s.step(0.10);
            if s.plant.telemetry().rpm > 650.0 {
                break;
            }
        }
        s.plant.driver.start_button = false;
        s.step(0.60);
        let idle_rpm = s.plant.telemetry().rpm;
        assert!(idle_rpm > 500.0, "engine should be idling (rpm={idle_rpm})");

        // Start 100 Hz recorder with both plant and ECU/TCU RAM channels
        let rec_start = br#"{"action":"start","channels":["plant.rpm","ram.N_SAE","ram.MAP","ram.MAF_CYL","ram.FUP","ram.TIA","ram.LAMB_SP_SAE","ram.TQ_ENG","ram.POSN_BPA","ram.TCU_W0"]}"#;
        route("POST", "/api/ws/rec", &empty_q, rec_start, &mut s).expect("rec start");
        s.step(0.10); // 10 slices @ 10 ms = 100 Hz
        let rec_data = route("GET", "/api/ws/rec", &empty_q, &[], &mut s).expect("rec data");
        let rows = rec_data["rows"].as_array().unwrap();
        assert_eq!(rows.len(), 10, "expected 10 rows at 100 Hz for 0.10 s");
        // Verify latest row values against physical plant telemetry (VERIFIED-T)
        let last = rows.last().unwrap().as_array().unwrap();
        let tel = s.plant.telemetry();
        let plant_rpm = last[2].as_f64().unwrap();
        let ram_rpm = last[3].as_f64().unwrap();
        let ram_map = last[4].as_f64().unwrap();
        let ram_maf = last[5].as_f64().unwrap();
        let ram_fup = last[6].as_f64().unwrap();
        let ram_tia = last[7].as_f64().unwrap();
        let ram_lam_sp = last[8].as_f64().unwrap();
        let ram_tq = last[9].as_f64().unwrap();
        let ram_wg = last[10].as_f64().unwrap();
        eprintln!(
            "SC8O40 VERIFIED-T: rpm={ram_rpm:.1}/{plant_rpm:.1} | MAP={ram_map:.1}/{:.1} kPa | MAF={ram_maf:.2}/{:.2} kg/h | FUP={ram_fup:.1}/{:.1} bar | TIA={ram_tia:.1}/{:.1} C | LAM_SP={ram_lam_sp:.3} | TQ={ram_tq:.1} Nm | WG={ram_wg:.1}%",
            tel.map_kpa,
            tel.maf_kg_h,
            tel.rail_mpa * 10.0,
            tel.iat_c,
        );
        assert!((ram_rpm - plant_rpm).abs() < 60.0, "N_SAE {ram_rpm} should track plant rpm {plant_rpm}");
        assert!((ram_map - tel.map_kpa).abs() < 10.0, "MAP {ram_map} should match plant MAP {}", tel.map_kpa);
        let fup_now = s.ws.ram.values["FUP"];
        let fup_sae_bar = s
            .board
            .read_mem(0xD001_3726, 2)
            .map(|b| u16::from_le_bytes([b[0], b[1]]) as f64 * 0.1)
            .unwrap();
        assert!(
            (fup_now - fup_sae_bar).abs() < 1.5 && ram_fup > 30.0 && ram_fup < 250.0,
            "FUP {fup_now} should match OBD PID 0x23 buffer FUP_SAE {fup_sae_bar} at the same instant"
        );
        assert!((ram_tia - tel.iat_c).abs() < 3.0, "TIA {ram_tia} should match plant IAT {}", tel.iat_c);
        assert!(ram_lam_sp > 0.6 && ram_lam_sp < 1.3, "LAMB_SP_SAE {ram_lam_sp} out of range");
        assert!(ram_maf > 1.0 && ram_maf < 80.0, "MAF_CYL {ram_maf} out of idle range");
        if s.tcu.is_some() {
            assert!(last[11].is_number(), "TCU_W0 should record finite values when TCU is present");
        }

        // Verify /api/state serializes `ram` and `workstation.ram_meta` cleanly
        let st_json = serde_json::to_value(s.state()).expect("serialize state");
        assert!(st_json["ram"]["N_SAE"].is_number());
        assert!(!st_json["workstation"]["ram_meta"].as_array().unwrap().is_empty());

        // 6. Test A2L & CSV import and clear
        let a2l_req = serde_json::json!({
            "action": "import_a2l",
            "replace": true,
            "text": r#"
                /begin COMPU_METHOD CM_N "" RAT_FUNC "%6.1" "rpm" COEFFS 0 4 0 0 0 1 /end COMPU_METHOD
                /begin MEASUREMENT N_A2L "Engine speed" UWORD CM_N 0 0 0 16000 ECU_ADDRESS 0xD001249E /end MEASUREMENT
            "#
        });
        let va = route("POST", "/api/ws/ram", &empty_q, &serde_json::to_vec(&a2l_req).unwrap(), &mut s).expect("a2l import");
        assert_eq!(va["imported"], 1);
        assert_eq!(va["items"][0]["name"], "N_A2L");
        assert!((va["items"][0]["value"].as_f64().unwrap() - plant_rpm).abs() < 80.0);

        let csv_req = serde_json::json!({
            "action": "import_csv",
            "replace": false,
            "text": "name,address,type,scale,offset,unit\nTIA_CSV,0xD000C269,u8,0.75,-48,C\n"
        });
        let vc = route("POST", "/api/ws/ram", &empty_q, &serde_json::to_vec(&csv_req).unwrap(), &mut s).expect("csv import");
        assert_eq!(vc["items"].as_array().unwrap().len(), 2);

        // 7. Unmapped address must report clean per-item error without poisoning valid siblings or /api/state
        let bad_watch = br#"{"action":"add","item":{"name":"UNMAPPED","address":"0x12345678","type":"u32"}}"#;
        let vu = route("POST", "/api/ws/ram", &empty_q, bad_watch, &mut s).expect("add unmapped watch");
        let unm = vu["items"].as_array().unwrap().iter().find(|x| x["name"] == "UNMAPPED").unwrap();
        assert!(unm["error"].is_string(), "unmapped watch should report an error string");
        assert!(unm["value"].is_null());
        let st_unm = serde_json::to_value(s.state()).expect("state serializes cleanly with NaN RAM");
        assert!(st_unm["ram"]["UNMAPPED"].is_null());
        assert!(st_unm["ram"]["N_A2L"].is_number());
        let q_unm = |k: &str| match k {
            "addr" => "0x12345678".into(),
            "len" => "4".into(),
            _ => String::new(),
        };
        assert!(route("GET", "/api/ws/ram/read", &q_unm, &[], &mut s).is_err());

        let cleared = route("POST", "/api/ws/ram", &empty_q, br#"{"action":"clear"}"#, &mut s).expect("clear");
        assert_eq!(cleared["items"].as_array().unwrap().len(), 0);
    }
}
