//! HPFP / N276 diagnostic trace runner, A/B co-simulation window experiment, and E2E regression tests.

use crate::studio::session::{StudioSession, S50_FLASH};
use simemu_physics::{BenchMode, EngineProfile, HpfpCycleRecord, Selector};
use std::io::Write;
use std::path::{Path, PathBuf};

fn root() -> Option<PathBuf> {
    crate::paths::test_workspace_root()
}

fn did_values(r: &[u8], dids: &[(u16, usize)]) -> Option<Vec<Vec<u8>>> {
    if r.first() != Some(&0x62) {
        return None;
    }
    let mut i = 1;
    let mut out = Vec::new();
    for &(d, n) in dids {
        if r.get(i..i + 2)? != d.to_be_bytes() {
            return None;
        }
        out.push(r.get(i + 2..i + 2 + n)?.to_vec());
        i += 2 + n;
    }
    Some(out)
}

#[derive(Debug, Clone)]
struct RunSummary {
    name: String,
    exchange_ms: f64,
    wall_s: f64,
    sim_s: f64,
    median_rpm_gt5s: f64,
    median_rail_bar_gt5s: f64,
    median_fup_bar_gt5s: f64,
    median_fup_sp_bar_gt5s: f64,
    median_pump_vol_gt5s: f64,
    median_lambda_cyl_gt5s: f64,
    median_lambda_exh_gt5s: f64,
    max_fup_err_bar_settled: f64,
    total_hpfp_mg: f64,
    total_inj_mg: f64,
    total_leak_mg: f64,
    total_prv_mg: f64,
    total_lp_feed_mg: f64,
    max_cycle_mass_balance_err_mg: f64,
    phantom_closures_zero_current: usize,
    cycles_total: usize,
}

fn median(mut v: Vec<f64>) -> f64 {
    v.retain(|x| x.is_finite());
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    let m = v.len() / 2;
    if v.len() % 2 == 1 {
        v[m]
    } else {
        0.5 * (v[m - 1] + v[m])
    }
}

fn errm_failed_s50(s: &StudioSession) -> Vec<String> {
    const ERRM_STATUS: u32 = 0xD001_25E4;
    let mut cls: Vec<(u32, &str)> = s
        .damos
        .parameters
        .iter()
        .filter(|p| p.id.starts_with("c_err_clas_"))
        .map(|p| (p.cpu_address, &p.id[11..]))
        .collect();
    cls.sort();
    if cls.is_empty() {
        return Vec::new();
    }
    let n = cls.windows(2).position(|w| w[1].0 != w[0].0 + 1).map_or(cls.len(), |k| k + 1);
    let st = s.board.read_mem(ERRM_STATUS, 2 * n).unwrap_or_default();
    (0..n)
        .filter(|&i| st.get(2 * i + 1).is_some_and(|b| b & 0x08 != 0))
        .map(|i| cls[i].1.to_uppercase())
        .collect()
}

#[allow(clippy::too_many_arguments)]
fn run_hpfp_case(
    root: &Path,
    name: &str,
    image: &str,
    engine_slug: &str,
    turbo_slug: &str,
    temp_c: f64,
    soak_s: f64,
    bench: BenchMode,
    no_tcu: bool,
    exchange_s: f64,
    secs: f64,
    out_dir: Option<&Path>,
) -> RunSummary {
    let mut s = StudioSession::new(root).expect("session");
    if no_tcu {
        s.tcu = None;
        s.cell_tcu = None;
        s.cell_tcu_unavailable = true;
    }
    s.plant.engine_profile = EngineProfile::from_slug(engine_slug).expect("engine slug");
    s.plant.engine_profile.turbo = EngineProfile::turbo_from_slug(turbo_slug).expect("turbo slug");
    s.plant.ambient.temp_c = temp_c;
    s.plant.reset();
    s.plant.soak(temp_c);
    s.plant.bench = bench;
    s.eot_clock_s = soak_s;
    s.exchange_s = exchange_s;
    s.load_image(image).expect("load image");
    if no_tcu {
        s.tcu = None;
        s.cell_tcu = None;
        s.cell_tcu_unavailable = true;
    }
    s.plant.driver.ignition_on = true;
    s.plant.driver.selector = Selector::P;
    s.plant.engine.hpfp_trace_enabled = true;

    let mut ts_rows = Vec::new();
    let (mut fup_bar, mut fup_sp_bar, mut pump_vol_pct, mut lamb_sp) = (f64::NAN, f64::NAN, f64::NAN, f64::NAN);
    let (mut raw_2027, mut raw_293b, mut raw_209a, mut raw_f444) = (String::new(), String::new(), String::new(), String::new());

    let mut rpms_gt5 = Vec::new();
    let mut rails_gt5 = Vec::new();
    let mut fups_gt5 = Vec::new();
    let mut fup_sps_gt5 = Vec::new();
    let mut pvols_gt5 = Vec::new();
    let mut lcyl_gt5 = Vec::new();
    let mut lexh_gt5 = Vec::new();
    let mut fup_errs_settled = Vec::new();

    let uds_grp_a: [(u16, usize); 3] = [(0x2027, 2), (0x293B, 2), (0x209A, 2)];
    let uds_grp_b: [(u16, usize); 1] = [(0xF444, 2)];

    let wall0 = std::time::Instant::now();
    let n_slices = (secs / 0.01).round() as usize;
    for i in 0..n_slices {
        let t = (i + 1) as f64 * 0.01;
        s.plant.driver.brake_pct = if t >= 0.5 { 60.0 } else { 0.0 };
        s.plant.driver.start_button = (1.0..3.0).contains(&t);
        s.plant.engine.hpfp_trace_fw = (fup_bar, fup_sp_bar, pump_vol_pct);
        s.step(0.01);

        // Poll UDS every 50 ms (alternating group A [2027, 293B, 209A] and group B [F444])
        if i % 5 == 4 {
            let r: Vec<u8> = s.uds_ecu.status.response_hex.split(' ').filter_map(|x| u8::from_str_radix(x, 16).ok()).collect();
            if let Some(v) = did_values(&r, &uds_grp_a) {
                let w = |b: &[u8]| u16::from_be_bytes([b[0], b[1]]) as f64;
                fup_bar = w(&v[0]) * 0.1;
                fup_sp_bar = w(&v[1]) * 0.1;
                pump_vol_pct = w(&v[2]) * 0.01;
                raw_2027 = format!("62 20 27 {:02X} {:02X}", v[0][0], v[0][1]);
                raw_293b = format!("62 29 3B {:02X} {:02X}", v[1][0], v[1][1]);
                raw_209a = format!("62 20 9A {:02X} {:02X}", v[2][0], v[2][1]);
            } else if let Some(v) = did_values(&r, &uds_grp_b) {
                lamb_sp = u16::from_be_bytes([v[0][0], v[0][1]]) as f64 / 32768.0;
                raw_f444 = format!("62 F4 44 {:02X} {:02X}", v[0][0], v[0][1]);
            }
            let req = if (i / 5) % 4 != 3 {
                vec![0x22, 0x20, 0x27, 0x29, 0x3B, 0x20, 0x9A]
            } else {
                vec![0x22, 0xF4, 0x44]
            };
            let f = s.uds_ecu.request("ReadDataByIdentifier", &req);
            s.board.inject_can_rx(&f);
        }

        let tel = s.plant.telemetry();
        let lam_cyl_mean = tel.lambda_cyl.iter().copied().sum::<f64>() / 4.0;
        if i % 5 == 4 {
            ts_rows.push(format!(
                "{t:.3},{:.1},{:.2},{:.2},{:.2},{:.2},{:.4},{:.4},{:.4},{:.2},{:.2},{},{},{},{}",
                tel.rpm,
                tel.rail_mpa * 10.0,
                fup_bar,
                fup_sp_bar,
                pump_vol_pct,
                lamb_sp,
                lam_cyl_mean,
                tel.lambda_sensor,
                tel.coolant_c,
                tel.battery_v,
                raw_2027,
                raw_293b,
                raw_209a,
                raw_f444,
            ));
        }
        if t > 5.0 && tel.rpm > 750.0 {
            rpms_gt5.push(tel.rpm);
            rails_gt5.push(tel.rail_mpa * 10.0);
            if fup_bar.is_finite() {
                fups_gt5.push(fup_bar);
            }
            if fup_sp_bar.is_finite() {
                fup_sps_gt5.push(fup_sp_bar);
            }
            if pump_vol_pct.is_finite() {
                pvols_gt5.push(pump_vol_pct);
            }
            lcyl_gt5.push(lam_cyl_mean);
            lexh_gt5.push(tel.lambda_sensor);
            if t > 6.5 && fup_bar.is_finite() && fup_sp_bar.is_finite() {
                fup_errs_settled.push((fup_bar - fup_sp_bar).abs());
            }
        }
    }
    let wall_s = wall0.elapsed().as_secs_f64();

    assert!(s.ecu_error.is_none(), "ECU error in {name}: {:?}", s.ecu_error);
    if image.contains("264K") || image.contains("259J") {
        let tel_end = s.plant.telemetry();
        eprintln!(
            "[{name}] end state={} rpm={:.1} thr={:.1}% dyno_nm={:.1} lp_bar={:.2} ERRM={:?}",
            tel_end.engine_state,
            tel_end.rpm,
            tel_end.throttle_pct,
            tel_end.dyno_absorber_nm,
            tel_end.lp_fuel_bar,
            errm_failed_s50(&s)
        );
    }

    let trace: &[HpfpCycleRecord] = &s.plant.engine.hpfp_trace;
    let mut total_hpfp_mg = 0.0;
    let mut total_inj_mg = 0.0;
    let mut total_leak_mg = 0.0;
    let mut total_prv_mg = 0.0;
    let mut total_lp_feed_mg = 0.0;
    let mut max_mb_err = 0.0f64;
    let mut phantom_closures = 0usize;

    for r in trace {
        total_hpfp_mg += r.m_hpfp_to_rail_mg;
        total_inj_mg += r.m_inj_consumed_mg;
        total_leak_mg += r.m_leak_mg;
        total_prv_mg += r.m_prv_relief_mg;
        total_lp_feed_mg += r.m_lp_feed_mg;
        let net_in = r.m_hpfp_to_rail_mg + r.m_lp_feed_mg - r.m_inj_consumed_mg - r.m_leak_mg - r.m_prv_relief_mg;
        let err = (r.rail_mass_delta_mg - net_in).abs();
        max_mb_err = max_mb_err.max(err);
        if r.valve_closed_ever && r.solenoid_current_at_close_a == 0.0 {
            phantom_closures += 1;
        }
    }

    if let Some(dir) = out_dir {
        let _ = std::fs::create_dir_all(dir);
        let mut f_ts = std::fs::File::create(dir.join(format!("{name}_timeseries.csv"))).expect("create ts csv");
        writeln!(
            f_ts,
            "t_s,rpm,plant_rail_bar,fup_bar,fup_sp_bar,pump_vol_pct,lamb_sp,lambda_cyl_mean,lambda_exh,coolant_c,battery_v,uds_2027,uds_293b,uds_209a,uds_f444"
        )
        .unwrap();
        for row in &ts_rows {
            writeln!(f_ts, "{row}").unwrap();
        }

        let mut f_cy = std::fs::File::create(dir.join(format!("{name}_hpfp_cycles.csv"))).expect("create cycles csv");
        writeln!(
            f_cy,
            "cycle_idx,cosim_slice_idx,t_start_s,t_tdc_s,crank_tdc_deg,crank_total_tdc_deg,cam_ex_tdc_deg,plunger_close_mm,plunger_close_speed_m_s,plunger_peak_speed_m_s,n276_cmd_active,n276_cmd_on_deg,n276_cmd_off_deg,n276_cmd_width_ms,ecu_edge_on_s,ecu_edge_off_s,plant_edge_on_s,plant_edge_off_s,solenoid_on_ms,solenoid_peak_current_a,solenoid_current_at_close_a,armature_peak_frac,valve_retracted_ever,valve_closed_ever,valve_close_crank_deg,valve_open_crank_deg,hydraulic_self_locked,effective_stroke_mm,m_hpfp_to_rail_mg,m_inj_consumed_mg,m_leak_mg,m_prv_relief_mg,m_lp_feed_mg,rail_start_mpa,rail_end_mpa,rail_mass_delta_mg,fup_bar,fup_sp_bar,pump_vol_pct"
        )
        .unwrap();
        for r in trace {
            writeln!(
                f_cy,
                "{},{},{:.6},{:.6},{:.2},{:.2},{:.2},{:.4},{:.4},{:.4},{},{:.2},{:.2},{:.4},{:.6},{:.6},{:.6},{:.6},{:.4},{:.3},{:.3},{:.4},{},{},{:.2},{:.2},{},{:.4},{:.4},{:.4},{:.5},{:.4},{:.4},{:.4},{:.4},{:.4},{:.2},{:.2},{:.2}",
                r.cycle_idx,
                r.cosim_slice_idx,
                r.t_start_s,
                r.t_tdc_s,
                r.crank_tdc_deg,
                r.crank_total_tdc_deg,
                r.cam_ex_tdc_deg,
                r.plunger_close_mm,
                r.plunger_close_speed_m_s,
                r.plunger_peak_speed_m_s,
                r.n276_cmd_active as u8,
                r.n276_cmd_on_deg,
                r.n276_cmd_off_deg,
                r.n276_cmd_width_ms,
                r.ecu_edge_on_s,
                r.ecu_edge_off_s,
                r.plant_edge_on_s,
                r.plant_edge_off_s,
                r.solenoid_on_ms,
                r.solenoid_peak_current_a,
                r.solenoid_current_at_close_a,
                r.armature_peak_frac,
                r.valve_retracted_ever as u8,
                r.valve_closed_ever as u8,
                r.valve_close_crank_deg,
                r.valve_open_crank_deg,
                r.hydraulic_self_locked as u8,
                r.effective_stroke_mm,
                r.m_hpfp_to_rail_mg,
                r.m_inj_consumed_mg,
                r.m_leak_mg,
                r.m_prv_relief_mg,
                r.m_lp_feed_mg,
                r.rail_start_mpa,
                r.rail_end_mpa,
                r.rail_mass_delta_mg,
                r.fup_bar,
                r.fup_sp_bar,
                r.pump_vol_pct,
            )
            .unwrap();
        }
    }

    let summary = RunSummary {
        name: name.to_string(),
        exchange_ms: exchange_s * 1e3,
        wall_s,
        sim_s: secs,
        median_rpm_gt5s: median(rpms_gt5),
        median_rail_bar_gt5s: median(rails_gt5),
        median_fup_bar_gt5s: median(fups_gt5),
        median_fup_sp_bar_gt5s: median(fup_sps_gt5),
        median_pump_vol_gt5s: median(pvols_gt5),
        median_lambda_cyl_gt5s: median(lcyl_gt5),
        median_lambda_exh_gt5s: median(lexh_gt5),
        max_fup_err_bar_settled: fup_errs_settled.into_iter().fold(0.0, f64::max),
        total_hpfp_mg,
        total_inj_mg,
        total_leak_mg,
        total_prv_mg,
        total_lp_feed_mg,
        max_cycle_mass_balance_err_mg: max_mb_err,
        phantom_closures_zero_current: phantom_closures,
        cycles_total: trace.len(),
    };
    eprintln!(
        "[{}] ex={:.2}ms sim={:.1}s wall={:.2}s (RTF {:.2}x) | med(>5s,RPM>750): RPM={:.1} plant_rail={:.2}bar FUP={:.2}bar FUP_SP={:.2}bar max_err={:.2}bar PUMP_VOL={:.2}% lam_cyl={:.3} lam_exh={:.3} | cycles={} phantom_0A_closures={} | mass(mg): hpfp={:.1} lp_feed={:.1} inj={:.1} leak={:.2} prv={:.1} max_mb_err={:.2e}",
        summary.name,
        summary.exchange_ms,
        summary.sim_s,
        summary.wall_s,
        summary.sim_s / summary.wall_s.max(1e-6),
        summary.median_rpm_gt5s,
        summary.median_rail_bar_gt5s,
        summary.median_fup_bar_gt5s,
        summary.median_fup_sp_bar_gt5s,
        summary.max_fup_err_bar_settled,
        summary.median_pump_vol_gt5s,
        summary.median_lambda_cyl_gt5s,
        summary.median_lambda_exh_gt5s,
        summary.cycles_total,
        summary.phantom_closures_zero_current,
        summary.total_hpfp_mg,
        summary.total_lp_feed_mg,
        summary.total_inj_mg,
        summary.total_leak_mg,
        summary.total_prv_mg,
        summary.max_cycle_mass_balance_err_mg,
    );
    summary
}

#[test]
#[ignore]
fn hpfp_diagnostic_sweep_and_ab_window() {
    let Some(root) = root() else {
        eprintln!("SKIP: {S50_FLASH} not found");
        return;
    };
    let img = "FL_8V0906264K__0003.frf";
    if !crate::paths::has_firmware(&root, img) {
        eprintln!("SKIP: {img} not found");
        return;
    }
    let tag = std::env::var("SIMEMU_HPFP_TAG").unwrap_or_else(|_| "run".to_string());
    let eng = std::env::var("SIMEMU_HPFP_ENG").unwrap_or_else(|_| "cjha".to_string());
    let out_dir = std::env::var("SIMEMU_HPFP_OUT").ok().map(PathBuf::from);
    let out = out_dir.as_deref();

    // 1. Repro cases (Road, P, no TCU)
    let _c5 = run_hpfp_case(&root, &format!("{tag}_cold5"), img, &eng, "is12", 5.0, 12.0 * 3600.0, BenchMode::Road, true, 0.001, 20.0, out);
    let _c20 = run_hpfp_case(&root, &format!("{tag}_cold20"), img, &eng, "is12", 20.0, 12.0 * 3600.0, BenchMode::Road, true, 0.001, 20.0, out);
    let _w90 = run_hpfp_case(&root, &format!("{tag}_warm90"), img, &eng, "is12", 90.0, 300.0, BenchMode::Road, true, 0.001, 20.0, out);
    let _d5 = run_hpfp_case(&root, &format!("{tag}_dyno5"), img, &eng, "is12", 5.0, 12.0 * 3600.0, BenchMode::EngineDyno { target_rpm: 850.0 }, true, 0.001, 20.0, out);

    // 2. Controlled A/B co-simulation window experiment: 1.0 ms -> 0.5 ms -> 0.1 ms (+20 °C, 12.0 s)
    for &ex_s in &[0.001, 0.0005, 0.0001] {
        let label = format!("{tag}_ab_{:.1}ms", ex_s * 1e3);
        let s = run_hpfp_case(&root, &label, img, &eng, "is12", 20.0, 12.0 * 3600.0, BenchMode::Road, true, ex_s, 12.0, out);
        assert!(
            s.max_cycle_mass_balance_err_mg < 1e-6,
            "Rail mass balance violated in {label}: max err {} mg",
            s.max_cycle_mass_balance_err_mg
        );
    }
}

/// Fast default E2E regression guard (runs in standard `cargo test --release`, skips cleanly if `vault/` is absent):
/// Boots unmodified OEM `FL_8V0906264K__0003.frf` (`SC8S50` on `CJHA`), starts at +90 °C, settles at idle, and
/// verifies `FUP` tracks `FUP_SP` (~40 bar), zero PRV opening, zero phantom N276 closures, and exact rail mass balance.
#[test]
fn hpfp_e2e_sc8s50_264k_quick_guard() {
    let Some(root) = root() else {
        eprintln!("SKIP: {S50_FLASH} not found");
        return;
    };
    let img = "FL_8V0906264K__0003.frf";
    if !crate::paths::has_firmware(&root, img) {
        eprintln!("SKIP: {img} not found");
        return;
    }
    let s = run_hpfp_case(&root, "guard_264k_warm90", img, "cjha", "is12", 90.0, 300.0, BenchMode::Road, true, 0.001, 8.0, None);
    assert!(s.median_rpm_gt5s > 850.0 && s.median_rpm_gt5s < 1150.0, "idle RPM: {}", s.median_rpm_gt5s);
    assert!(
        (s.median_fup_bar_gt5s - s.median_fup_sp_bar_gt5s).abs() <= 2.5 && s.max_fup_err_bar_settled <= 5.0,
        "FUP {:.2} bar must track FUP_SP {:.2} bar (max settled err {:.2} bar)",
        s.median_fup_bar_gt5s,
        s.median_fup_sp_bar_gt5s,
        s.max_fup_err_bar_settled
    );
    assert!(s.median_fup_bar_gt5s < 60.0, "must not sit near 230 bar PRV: {:.2} bar", s.median_fup_bar_gt5s);
    assert_eq!(s.total_prv_mg, 0.0, "zero mechanical PRV relief at idle");
    assert_eq!(s.phantom_closures_zero_current, 0, "zero phantom 0 A N276 closures");
    assert!(s.max_cycle_mass_balance_err_mg < 1e-6, "rail mass balance error: {:e}", s.max_cycle_mass_balance_err_mg);
}

/// Complete 8-scenario E2E regression matrix on unmodified OEM `FL_8V0906264K__0003.frf` (`SC8S50` on `CJHA`):
/// 1) Cold start +5 °C; 2) Cold start +20 °C; 3) Warm start +90 °C; 4) Steady idle;
/// 5) Free rev; 6) Tip-out / zero-delivery overrun; 7) Step load change; 8) Repeat key-off & restart.
#[test]
#[ignore]
fn hpfp_e2e_sc8s50_264k_full_matrix() {
    let Some(root) = root() else {
        eprintln!("SKIP: {S50_FLASH} not found");
        return;
    };
    let img = "FL_8V0906264K__0003.frf";
    if !crate::paths::has_firmware(&root, img) {
        eprintln!("SKIP: {img} not found");
        return;
    }

    // Scenarios 1, 2, 3 & 4: Cold +5 °C, Cold +20 °C, Warm +90 °C & steady idle
    for (label, temp_c, soak_s) in [
        ("e2e_264k_cold5", 5.0, 12.0 * 3600.0),
        ("e2e_264k_cold20", 20.0, 12.0 * 3600.0),
        ("e2e_264k_warm90_idle", 90.0, 300.0),
    ] {
        let s = run_hpfp_case(&root, label, img, "cjha", "is12", temp_c, soak_s, BenchMode::Road, true, 0.001, 16.0, None);
        assert!(s.median_rpm_gt5s > 850.0 && s.median_rpm_gt5s < 1200.0, "{label} RPM {}", s.median_rpm_gt5s);
        assert!(
            (s.median_fup_bar_gt5s - s.median_fup_sp_bar_gt5s).abs() <= 2.5 && s.max_fup_err_bar_settled <= 6.0,
            "{label} FUP {:.2} vs FUP_SP {:.2} (max err {:.2})",
            s.median_fup_bar_gt5s,
            s.median_fup_sp_bar_gt5s,
            s.max_fup_err_bar_settled
        );
        assert_eq!(s.total_prv_mg, 0.0, "{label} PRV vented {} mg", s.total_prv_mg);
        assert_eq!(s.phantom_closures_zero_current, 0, "{label} phantom closures");
        assert!(s.max_cycle_mass_balance_err_mg < 1e-6);
        if temp_c >= 80.0 {
            assert!((s.median_lambda_exh_gt5s - 1.0).abs() <= 0.05, "warm exhaust lambda: {}", s.median_lambda_exh_gt5s);
        }
    }

    // Scenarios 5, 6 & 8 in one continuous warm session:
    // - Start & steady idle (0..6.5 s)
    // - Free rev (pedal 0 -> 35 % at 6.5..8.2 s)
    // - Tip-out / overrun (pedal 35 -> 0 % at 8.2..12.0 s: verifies PUMP_VOL drops to 0 % and zero spurious delivery occurs)
    // - Key-off shutdown (12.0..14.0 s) & repeat restart (14.0..20.0 s)
    {
        let mut s = StudioSession::new(&root).expect("session");
        s.tcu = None;
        s.cell_tcu = None;
        s.cell_tcu_unavailable = true;
        s.plant.engine_profile = EngineProfile::from_slug("cjha").unwrap();
        s.plant.engine_profile.turbo = EngineProfile::turbo_from_slug("is12").unwrap();
        s.plant.ambient.temp_c = 90.0;
        s.plant.reset();
        s.plant.soak(90.0);
        s.plant.bench = BenchMode::Road;
        s.eot_clock_s = 300.0;
        s.load_image(img).expect("load 264K");
        s.tcu = None;
        s.cell_tcu = None;
        s.cell_tcu_unavailable = true;
        s.plant.driver.selector = Selector::P;
        s.plant.engine.hpfp_trace_enabled = true;

        let uds_grp: [(u16, usize); 3] = [(0x2027, 2), (0x293B, 2), (0x209A, 2)];
        let (mut fup, mut fup_sp, mut pvol) = (f64::NAN, f64::NAN, f64::NAN);
        let (mut max_rev_rpm, mut max_rev_fup_sp, mut max_rev_fup) = (0.0f64, 0.0f64, 0.0f64);
        let (mut saw_zero_pvol_tipout, mut min_rpm_keyoff) = (false, f64::MAX);
        let mut restart_settled_errs = Vec::new();

        for i in 0..2000 {
            let t = (i + 1) as f64 * 0.01;
            s.plant.driver.ignition_on = !(12.0..14.0).contains(&t);
            s.plant.driver.brake_pct = if (0.5..4.0).contains(&t) || (14.2..17.5).contains(&t) { 60.0 } else { 0.0 };
            s.plant.driver.start_button = (1.0..2.8).contains(&t) || (14.6..16.4).contains(&t);
            s.plant.driver.pedal_pct = if (6.5..8.2).contains(&t) { 35.0 } else { 0.0 };
            s.plant.engine.hpfp_trace_fw = (fup, fup_sp, pvol);
            s.step(0.01);

            if i % 5 == 4 && s.plant.driver.ignition_on {
                let r: Vec<u8> = s.uds_ecu.status.response_hex.split(' ').filter_map(|x| u8::from_str_radix(x, 16).ok()).collect();
                if let Some(v) = did_values(&r, &uds_grp) {
                    let w = |b: &[u8]| u16::from_be_bytes([b[0], b[1]]) as f64;
                    fup = w(&v[0]) * 0.1;
                    fup_sp = w(&v[1]) * 0.1;
                    pvol = w(&v[2]) * 0.01;
                }
                let f = s.uds_ecu.request("ReadDataByIdentifier", &[0x22, 0x20, 0x27, 0x29, 0x3B, 0x20, 0x9A]);
                s.board.inject_can_rx(&f);
            }

            let tel = s.plant.telemetry();
            if (6.5..8.8).contains(&t) {
                max_rev_rpm = max_rev_rpm.max(tel.rpm);
                if fup_sp.is_finite() {
                    max_rev_fup_sp = max_rev_fup_sp.max(fup_sp);
                }
                if fup.is_finite() {
                    max_rev_fup = max_rev_fup.max(fup);
                }
            }
            if (8.2..11.5).contains(&t) && pvol == 0.0 {
                saw_zero_pvol_tipout = true;
            }
            if (13.2..14.0).contains(&t) {
                min_rpm_keyoff = min_rpm_keyoff.min(tel.rpm.abs());
            }
            if t >= 18.0 && tel.rpm > 800.0 && fup.is_finite() && fup_sp.is_finite() {
                restart_settled_errs.push((fup - fup_sp).abs());
            }
        }
        assert!(s.ecu_error.is_none());
        let prv_total: f64 = s.plant.engine.hpfp_trace.iter().map(|r| r.m_prv_relief_mg).sum();
        let zero_pvol_spurious: usize = s
            .plant
            .engine
            .hpfp_trace
            .iter()
            .filter(|r| (8.5..11.8).contains(&r.t_tdc_s) && r.pump_vol_pct == 0.0 && r.n276_cmd_width_ms < 1.1 && r.m_hpfp_to_rail_mg > 0.0)
            .count();
        eprintln!(
            "[e2e_264k_rev_tipout_restart] max_rev_rpm={max_rev_rpm:.0} max_fup_sp={max_rev_fup_sp:.1}bar max_fup={max_rev_fup:.1}bar saw_0pct_tipout={saw_zero_pvol_tipout} spurious_at_0pct={zero_pvol_spurious} keyoff_min_rpm={min_rpm_keyoff:.1} restart_samples={} prv={prv_total:.1}mg",
            restart_settled_errs.len()
        );
        assert!(max_rev_rpm > 2500.0, "free rev must exceed 2500 rpm: {max_rev_rpm:.0}");
        assert!(max_rev_fup_sp > 80.0 && max_rev_fup > 75.0, "rail pressure must rise with rev demand: FUP={max_rev_fup:.1} FUP_SP={max_rev_fup_sp:.1}");
        assert!(saw_zero_pvol_tipout, "tip-out must trigger zero pump request while draining high rail pressure");
        assert_eq!(zero_pvol_spurious, 0, "zero spurious HPFP delivery during tip-out diagnostic pulses");
        assert!(min_rpm_keyoff < 15.0, "engine must come to rest on key-off: {min_rpm_keyoff:.1}");
        assert!(
            restart_settled_errs.len() >= 15 && restart_settled_errs.iter().copied().fold(0.0, f64::max) <= 5.0,
            "repeat warm restart must re-establish rail tracking: {restart_settled_errs:?}"
        );
        assert_eq!(prv_total, 0.0, "PRV must never open during rev / tip-out / restart");
    }

    // Scenario 7: Step load change on eddy-current engine dyno at 1800 rpm (idle -> 45 % pedal load step -> idle)
    {
        let mut s = StudioSession::new(&root).expect("session");
        s.tcu = None;
        s.cell_tcu = None;
        s.cell_tcu_unavailable = true;
        s.plant.engine_profile = EngineProfile::from_slug("cjha").unwrap();
        s.plant.engine_profile.turbo = EngineProfile::turbo_from_slug("is12").unwrap();
        s.plant.ambient.temp_c = 90.0;
        s.plant.reset();
        s.plant.soak(90.0);
        s.plant.bench = BenchMode::EngineDyno { target_rpm: 1800.0 };
        s.eot_clock_s = 300.0;
        s.load_image(img).expect("load 264K");
        s.tcu = None;
        s.cell_tcu = None;
        s.cell_tcu_unavailable = true;
        s.plant.driver.ignition_on = true;
        s.plant.driver.selector = Selector::P;
        s.plant.engine.hpfp_trace_enabled = true;

        let uds_grp: [(u16, usize); 3] = [(0x2027, 2), (0x293B, 2), (0x209A, 2)];
        let (mut fup, mut fup_sp, mut pvol) = (f64::NAN, f64::NAN, f64::NAN);
        let (mut max_load_nm, mut max_load_fup, mut max_load_fup_sp) = (0.0f64, 0.0f64, 0.0f64);
        let mut steady_load_errs = Vec::new();
        let mut post_step_errs = Vec::new();

        for i in 0..1550 {
            let t = (i + 1) as f64 * 0.01;
            s.plant.driver.brake_pct = if (0.5..3.5).contains(&t) { 60.0 } else { 0.0 };
            s.plant.driver.start_button = (1.0..2.8).contains(&t);
            s.plant.driver.pedal_pct = if (4.5..9.5).contains(&t) { 45.0 } else { 0.0 };
            s.plant.engine.hpfp_trace_fw = (fup, fup_sp, pvol);
            s.step(0.01);

            if i % 5 == 4 {
                let r: Vec<u8> = s.uds_ecu.status.response_hex.split(' ').filter_map(|x| u8::from_str_radix(x, 16).ok()).collect();
                if let Some(v) = did_values(&r, &uds_grp) {
                    let w = |b: &[u8]| u16::from_be_bytes([b[0], b[1]]) as f64;
                    fup = w(&v[0]) * 0.1;
                    fup_sp = w(&v[1]) * 0.1;
                    pvol = w(&v[2]) * 0.01;
                }
                let f = s.uds_ecu.request("ReadDataByIdentifier", &[0x22, 0x20, 0x27, 0x29, 0x3B, 0x20, 0x9A]);
                s.board.inject_can_rx(&f);
            }

            let tel = s.plant.telemetry();
            if (6.5..9.3).contains(&t) {
                max_load_nm = max_load_nm.max(tel.torque_brake_nm);
                if fup.is_finite() && fup_sp.is_finite() {
                    max_load_fup = max_load_fup.max(fup);
                    max_load_fup_sp = max_load_fup_sp.max(fup_sp);
                    steady_load_errs.push((fup - fup_sp).abs());
                }
            }
            // After 200 -> 40 bar passive rail drain (~4.2 s via DFCO + idle DI consumption of 500 mg expansion mass)
            if t >= 14.0 && fup.is_finite() && fup_sp.is_finite() {
                post_step_errs.push((fup - fup_sp).abs());
            }
        }
        let prv_total: f64 = s.plant.engine.hpfp_trace.iter().map(|r| r.m_prv_relief_mg).sum();
        let max_steady_err = steady_load_errs.iter().copied().fold(0.0, f64::max);
        let max_post_err = post_step_errs.iter().copied().fold(0.0, f64::max);
        eprintln!(
            "[e2e_264k_step_load] max_brake={max_load_nm:.1}Nm max_fup={max_load_fup:.1}bar max_fup_sp={max_load_fup_sp:.1}bar max_steady_err={max_steady_err:.2}bar max_post_err={max_post_err:.2}bar prv={prv_total:.1}mg"
        );
        assert!(max_load_nm > 80.0, "step load must generate > 80 Nm brake torque: {max_load_nm:.1}");
        assert!(max_load_fup_sp > 100.0 && max_steady_err <= 10.0, "high-load rail tracking error: {max_steady_err:.2} bar");
        assert!(max_post_err <= 6.0, "post-load step-down rail tracking error: {max_post_err:.2} bar");
        assert_eq!(prv_total, 0.0, "zero PRV opening under step load");
    }
}

/// Multi-firmware E2E verification (§9): confirms the physical N276 armature & `hpfp_tdc_deg` fix works across
/// all other OEM SIMOS18.1 firmware families available in `vault/` (`SC8O40` 264H & 264J on `CJSA`, `SC8H83` 264F
/// on `CJHA`, and `SC8S50` 259J on `CJXC`), and explicitly logs any unavailable OEM image without treating it as passed.
#[test]
#[ignore]
fn hpfp_e2e_other_oem_firmwares() {
    let Some(root) = root() else {
        eprintln!("SKIP: {S50_FLASH} not found");
        return;
    };
    let cases = [
        ("e2e_264h_sc8o40_cjsa_cold20", "FL_8V0906264H__0005.frf", "cjsa", "is12", 20.0, 12.0 * 3600.0),
        ("e2e_264h_sc8o40_cjsa_warm90", "FL_8V0906264H__0005.frf", "cjsa", "is12", 90.0, 300.0),
        ("e2e_264j_sc8o40_cjsa_cold20", "FL_8V0906264J__0003.frf", "cjsa", "is12", 20.0, 12.0 * 3600.0),
        ("e2e_264f_sc8h83_cjha_warm90", "FL_8V0906264F__0003.frf", "cjha", "is12", 90.0, 300.0),
        ("e2e_259j_sc8s50_cjxc_cold20", S50_FLASH, "cjxc", "is38", 20.0, 12.0 * 3600.0),
        // Explicitly check whether a 2.0 TSI CHHB (Golf 7 GTI IS20) OEM FRF exists in vault:
        ("e2e_chhb_gti_oem", "FL_5G0906259__0001.frf", "chhb", "is20", 20.0, 12.0 * 3600.0),
    ];
    let mut executed = 0usize;
    for (label, img, eng, turbo, temp_c, soak_s) in cases {
        if !crate::paths::has_firmware(&root, img) {
            eprintln!("SKIP (unavailable OEM image — NOT counted as pass): {label} ({img})");
            continue;
        }
        executed += 1;
        let s = run_hpfp_case(&root, label, img, eng, turbo, temp_c, soak_s, BenchMode::Road, true, 0.001, 14.0, None);
        assert!(s.median_rpm_gt5s > 680.0 && s.median_rpm_gt5s < 1350.0, "{label} idle RPM {}", s.median_rpm_gt5s);
        // Dual-injection images (264H/264J/259J) regulate DI actively at +20 °C (~120–150 bar cat-heating / ~40–60 bar)
        // and switch DI -> MPI at +90 °C (moving FUP_SP onto trapped rail pressure ~165 bar, well below 230 bar PRV),
        // while DI-only 264F regulates DI continuously around ~40 bar. All must track FUP_SP with zero PRV relief.
        assert!(
            (s.median_fup_bar_gt5s - s.median_fup_sp_bar_gt5s).abs() <= 5.0 && s.max_fup_err_bar_settled <= 10.0,
            "{label}: FUP {:.2} bar vs FUP_SP {:.2} bar (max settled err {:.2} bar)",
            s.median_fup_bar_gt5s,
            s.median_fup_sp_bar_gt5s,
            s.max_fup_err_bar_settled
        );
        assert!(s.median_fup_bar_gt5s < 215.0, "{label}: rail near PRV {:.2} bar", s.median_fup_bar_gt5s);
        assert_eq!(s.total_prv_mg, 0.0, "{label}: PRV vented {} mg", s.total_prv_mg);
        assert_eq!(s.phantom_closures_zero_current, 0, "{label}: phantom 0 A closures");
        assert!(s.max_cycle_mass_balance_err_mg < 1e-6, "{label}: mass balance error");
    }
    assert!(executed >= 5, "expected at least 5 non-264K OEM runs in vault, executed {executed}");
}
