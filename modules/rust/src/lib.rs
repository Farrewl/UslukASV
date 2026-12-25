//! asv-core — C-ABI compatible Rust implementation of core control & math.
#![allow(unsafe_code)]
#![allow(non_snake_case)]
#![allow(unsafe_op_in_unsafe_fn)]

use std::f64::consts::PI;

pub const NAV_EARTH_RADIUS_M: f64 = 6371000.0;

#[no_mangle]
pub unsafe extern "C" fn nav_normalize_angle(angle_rad: f64) -> f64 {
    if !angle_rad.is_finite() { return 0.0; }
    let two_pi = 2.0 * std::f64::consts::PI;
    let mut a = angle_rad.rem_euclid(two_pi);
    if a > std::f64::consts::PI { a -= two_pi; }
    a
}

#[no_mangle]
pub unsafe extern "C" fn nav_distance_bearing(
    lat1: f64, lon1: f64, lat2: f64, lon2: f64,
    bearing_out: *mut f64,
) -> f64 {
    if !bearing_out.is_null() { *bearing_out = 0.0; }
    if lat1.is_nan() || lon1.is_nan() || lat2.is_nan() || lon2.is_nan() { return f64::INFINITY; }
    let phi1 = lat1 * (PI / 180.0);
    let phi2 = lat2 * (PI / 180.0);
    let d_phi = (lat2 - lat1) * (PI / 180.0);
    let d_lambda = (lon2 - lon1) * (PI / 180.0);
    let mut a = (d_phi / 2.0).sin().powi(2) + phi1.cos() * phi2.cos() * (d_lambda / 2.0).sin().powi(2);
    if a < 0.0 { a = 0.0; } if a > 1.0 { a = 1.0; }
    let c = 2.0 * a.sqrt().atan2((1.0 - a).sqrt());
    let distance = NAV_EARTH_RADIUS_M * c;
    let y = d_lambda.sin() * phi2.cos();
    let x = phi1.cos() * phi2.sin() - phi1.sin() * phi2.cos() * d_lambda.cos();
    if !bearing_out.is_null() { *bearing_out = y.atan2(x); }
    distance
}

#[no_mangle]
pub unsafe extern "C" fn nav_destination(
    lat: f64, lon: f64, distance_m: f64, bearing_rad: f64,
    lat_out: *mut f64, lon_out: *mut f64,
) {
    let lat1 = lat * (PI / 180.0);
    let lon1 = lon * (PI / 180.0);
    let angular = distance_m / NAV_EARTH_RADIUS_M;
    let lat2 = (lat1.sin() * angular.cos() + lat1.cos() * angular.sin() * bearing_rad.cos()).asin();
    let lon2 = lon1 + (bearing_rad.sin() * angular.sin() * lat1.cos()).atan2(angular.cos() - lat1.sin() * lat2.sin());
    if !lat_out.is_null() { *lat_out = lat2 * (180.0 / PI); }
    if !lon_out.is_null() { *lon_out = lon2 * (180.0 / PI); }
}

#[no_mangle]
pub unsafe extern "C" fn nav_cross_track_distance(
    lat_p: f64, lon_p: f64, lat_wp1: f64, lon_wp1: f64, lat_wp2: f64, lon_wp2: f64,
) -> f64 {
    let mut brg_1p: f64 = 0.0; let mut brg_12: f64 = 0.0;
    let dist_1p = nav_distance_bearing(lat_wp1, lon_wp1, lat_p, lon_p, &mut brg_1p);
    nav_distance_bearing(lat_wp1, lon_wp1, lat_wp2, lon_wp2, &mut brg_12);
    if dist_1p.is_infinite() || dist_1p == 0.0 { return 0.0; }
    let term = (dist_1p / NAV_EARTH_RADIUS_M).clamp(-PI, PI);
    let mut sin_term = term.sin() * (brg_1p - brg_12).sin();
    sin_term = sin_term.clamp(-1.0, 1.0);
    sin_term.asin() * NAV_EARTH_RADIUS_M
}

#[repr(C)]
pub struct cf_pid_t {
    pub kp: f64, pub ki: f64, pub kd: f64,
    pub deadband: f64, pub output_limit: f64, pub integral_limit: f64,
    pub integral: f64, pub last_error: f64,
}

#[no_mangle]
pub unsafe extern "C" fn cf_pid_reset(p: *mut cf_pid_t) {
    if let Some(p) = p.as_mut() { p.integral = 0.0; p.last_error = 0.0; }
}

#[no_mangle]
pub unsafe extern "C" fn cf_pid_update(p: *mut cf_pid_t, error: f64, mut dt: f64) -> f64 {
    let p = match p.as_mut() { Some(ptr) => ptr, None => return 0.0 };
    if dt <= 0.0 { dt = 1e-4; }
    if error.abs() < p.deadband { p.last_error = error; return 0.0; }
    p.integral += error * dt;
    if p.integral_limit > 0.0 { p.integral = p.integral.clamp(-p.integral_limit, p.integral_limit); }
    let derivative = (error - p.last_error) / dt;
    p.last_error = error;
    let mut output = p.kp * error + p.ki * p.integral + p.kd * derivative;
    if p.output_limit > 0.0 { output = output.clamp(-p.output_limit, p.output_limit); }
    output
}

#[repr(C)]
pub struct cf_ekf_t {
    pub q_heading: f64, pub q_bias: f64, pub r_meas: f64,
    pub heading: f64, pub bias: f64,
    pub p00: f64, pub p01: f64, pub p11: f64,
}

#[no_mangle]
pub unsafe extern "C" fn cf_ekf_init(e: *mut cf_ekf_t, q: f64, r: f64, head: f64) {
    if let Some(e) = e.as_mut() {
        e.q_heading = q; e.q_bias = q * 0.1; e.r_meas = r;
        e.heading = head; e.bias = 0.0; e.p00 = 1.0; e.p01 = 0.0; e.p11 = 1.0;
    }
}

#[no_mangle]
pub unsafe extern "C" fn cf_ekf_predict(e: *mut cf_ekf_t, gyro: f64, mut dt: f64) -> f64 {
    let e = match e.as_mut() { Some(ptr) => ptr, None => return 0.0 };
    if dt <= 0.0 { dt = 1e-4; }
    e.heading += (gyro - e.bias) * dt;
    e.p00 += dt * (dt * e.p11 - 2.0 * e.p01 + e.q_heading);
    e.p01 -= dt * e.p11; e.p11 += e.q_bias * dt;
    e.heading
}

#[no_mangle]
pub unsafe extern "C" fn cf_ekf_update(e: *mut cf_ekf_t, measured: f64) -> f64 {
    let e = match e.as_mut() { Some(ptr) => ptr, None => return 0.0 };
    let p01_before = e.p01;
    let innovation = nav_normalize_angle(measured - e.heading);
    let s = e.p00 + e.r_meas;
    if s > 0.0 {
        let k0 = e.p00 / s;
        let k1 = p01_before / s;
        e.heading += k0 * innovation; e.bias += k1 * innovation;
        e.p00 -= k0 * e.p00; e.p01 -= k0 * e.p01; e.p11 -= k1 * p01_before;
    }
    nav_normalize_angle(e.heading)
}

#[no_mangle]
pub unsafe extern "C" fn cf_ekf_heading(e: *const cf_ekf_t) -> f64 {
    match e.as_ref() { Some(e) => nav_normalize_angle(e.heading), None => 0.0 }
}

#[no_mangle]
pub unsafe extern "C" fn gv_estimate_distance(pix_w: f64, m_w: f64, focal: f64) -> f64 {
    if !pix_w.is_finite() || !m_w.is_finite() || !focal.is_finite()
        || pix_w <= 5.0 || focal <= 0.0 || m_w <= 0.0 {
        f64::INFINITY
    } else { (m_w * focal) / pix_w }
}

#[no_mangle]
pub unsafe extern "C" fn gv_yaw_correction(tx: f64, cx: f64, dist: f64, focal: f64) -> f64 {
    if dist < 0.1 || focal <= 0.0 { 0.0 } else { (((tx - cx) * dist) / focal).atan2(dist) }
}

#[no_mangle]
pub unsafe extern "C" fn mixer_clamp(val: f64, lo: f64, hi: f64) -> f64 {
    let lo = if lo.is_finite() { lo } else { 0.0 };
    let hi = if hi.is_finite() { hi } else { lo };
    let val = if val.is_finite() { val } else { lo };
    val.clamp(lo.min(hi), lo.max(hi))
}

#[no_mangle]
pub unsafe extern "C" fn mixer_diff_drive(surge: f64, yaw: f64, pl: *mut i32, pr: *mut i32) {
    let s = surge.clamp(-1.0, 1.0); let y = yaw.clamp(-1.0, 1.0);
    let left = (1500.0 + (s - y) * 400.0).clamp(1100.0, 1900.0);
    let right = (1500.0 + (s + y) * 400.0).clamp(1100.0, 1900.0);
    if !pl.is_null() { *pl = (left + 0.5) as i32; }
    if !pr.is_null() { *pr = (right + 0.5) as i32; }
}

#[no_mangle]
pub unsafe extern "C" fn gv_pair_gate_advanced(
    reds: *const f64, r_cnt: i32, greens: *const f64, g_cnt: i32,
    vert_tol: f64, out_r: *mut i32, out_g: *mut i32, out_w: *mut f64,
) -> i32 {
    // B12: sanity clamp counts to prevent UB in from_raw_parts or OOM
    if reds.is_null() || greens.is_null() || r_cnt <= 0 || g_cnt <= 0 || r_cnt > 1024 || g_cnt > 1024 {
        return 0;
    }
    let r_s = std::slice::from_raw_parts(reds, (r_cnt * 5) as usize);
    let g_s = std::slice::from_raw_parts(greens, (g_cnt * 5) as usize);
    let (mut br, mut bg, mut bw, mut bdy) = (-1, -1, -1.0, f64::INFINITY);
    for i in 0..r_cnt as usize {
        let (rcx, rcy, rh) = (r_s[i*5], r_s[i*5+1], r_s[i*5+3]);
        for j in 0..g_cnt as usize {
            let (gcx, gcy, gh) = (g_s[j*5], g_s[j*5+1], g_s[j*5+3]);
            // merah kiri, hijau kanan; toleransi silau 30 px
            if rcx - gcx > 30.0 { continue; }
            let dy = (rcy - gcy).abs();
            let tol = ((rh + gh) * 0.375).clamp(15.0, vert_tol.max(15.0));
            if dy > tol { continue; }
            let sep = (rcx - gcx).abs();
            if sep < 10.0 { continue; }
            if dy < bdy - 5.0 || ((dy - bdy).abs() <= 5.0 && sep > bw) {
                br = i as i32; bg = j as i32; bw = sep; bdy = dy;
            }
        }
    }
    if br >= 0 {
        if !out_r.is_null() { *out_r = br; }
        if !out_g.is_null() { *out_g = bg; }
        if !out_w.is_null() { *out_w = bw; }
        1
    } else { 0 }
}

fn fuzzy_trap(x: f64, a: f64, b: f64, c: f64, d: f64) -> f64 {
    if x <= a || x >= d { 0.0 } else if x >= b && x <= c { 1.0 }
    else if x < b { (x - a) / (b - a) } else { (d - x) / (d - c) }
}

const G_D_MF: [[f64; 4]; 3] = [[-1e6, 0.0, 0.2, 0.4], [0.3, 0.5, 0.7, 0.8], [0.7, 0.8, 1.0, 1e6]];
const G_E_MF: [[f64; 4]; 3] = [[-1e6, 0.0, 20.0, 40.0], [30.0, 60.0, 100.0, 130.0], [110.0, 150.0, 320.0, 1e6]];
const G_RULES: [(usize, usize, f64); 9] = [
    (0, 0, 1.0), (0, 1, 1.9), (0, 2, 2.5),
    (1, 0, 1.0), (1, 1, 1.9), (1, 2, 2.5),
    (2, 0, 1.9), (2, 1, 2.5), (2, 2, 2.5),
];

#[no_mangle]
pub unsafe extern "C" fn fuzzy_gate_p_gain(dist: f64, err: f64) -> f64 {
    let (mut sa, mut so) = (0.0, 0.0);
    for &(di, ei, v) in &G_RULES {
        let a = fuzzy_trap(dist, G_D_MF[di][0], G_D_MF[di][1], G_D_MF[di][2], G_D_MF[di][3])
            .min(fuzzy_trap(err, G_E_MF[ei][0], G_E_MF[ei][1], G_E_MF[ei][2], G_E_MF[ei][3]));
        sa += a; so += a * v;
    }
    if sa <= 0.0 { 0.0 } else { so / sa }
}

const D_D_MF: [[f64; 4]; 3] = [[0.05, 0.08, 0.12, 0.15], [0.13, 0.18, 0.25, 0.35], [0.30, 0.40, 1.0, 1e6]];
const D_E_MF: [[f64; 4]; 3] = [[-1e6, 0.0, 15.0, 30.0], [25.0, 50.0, 80.0, 100.0], [90.0, 120.0, 320.0, 1e6]];
const D_RULES: [(usize, Option<usize>, f64); 7] = [
    (0, None, 0.5), (1, Some(0), 0.5), (1, Some(1), 1.2), (1, Some(2), 1.9),
    (2, Some(0), 1.2), (2, Some(1), 1.9), (2, Some(2), 1.9),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nav_normalize_angle_rem_euclid_no_hang() {
        let big = unsafe { nav_normalize_angle(1e17) };
        assert!(big.is_finite());
        assert!(big.abs() <= PI);
        let v = unsafe { nav_normalize_angle(-3.14) };
        assert!((v - (-3.14)).abs() < 1e-9);
    }

    #[test]
    fn cf_ekf_covariance_symmetric_and_semi_definite() {
        let mut e = cf_ekf_t { q_heading: 1e-3, q_bias: 1e-4, r_meas: 0.05, heading: 0.0, bias: 0.0, p00: 1.0, p01: 0.0, p11: 1.0 };
        unsafe { cf_ekf_init(&mut e as *mut cf_ekf_t, e.q_heading, e.r_meas, e.heading) };
        unsafe { cf_ekf_update(&mut e as *mut cf_ekf_t, 0.05) };
        unsafe { cf_ekf_update(&mut e as *mut cf_ekf_t, 0.05) };
        // P = [[p00, p01], [p01, p11]]; pastikan finite, diagonal >= 0, dan PSD.
        assert!(e.p00.is_finite() && e.p01.is_finite() && e.p11.is_finite());
        assert!(e.p00 >= -1e-9 && e.p11 >= -1e-9);
        let det = e.p00 * e.p11 - e.p01 * e.p01;
        assert!(det >= -1e-9);
    }

    #[test]
    fn cf_ekf_converges_to_constant_measured_heading() {
        let mut e = cf_ekf_t { q_heading: 1e-3, q_bias: 1e-4, r_meas: 0.05, heading: 0.0, bias: 0.0, p00: 1.0, p01: 0.0, p11: 1.0 };
        unsafe { cf_ekf_init(&mut e as *mut cf_ekf_t, e.q_heading, e.r_meas, e.heading) };
        for _ in 0..50 { unsafe { cf_ekf_update(&mut e as *mut cf_ekf_t, 0.1) }; }
        assert!(e.heading.is_finite());
        assert!((e.heading - 0.1).abs() < 0.05);
    }
}

#[no_mangle]
pub unsafe extern "C" fn fuzzy_docking_p_gain(dist: f64, err: f64) -> f64 {
    let (mut sa, mut so) = (0.0, 0.0);
    for &(di, ei, v) in &D_RULES {
        let mut a = fuzzy_trap(dist, D_D_MF[di][0], D_D_MF[di][1], D_D_MF[di][2], D_D_MF[di][3]);
        if let Some(idx) = ei {
            a = a.min(fuzzy_trap(err, D_E_MF[idx][0], D_E_MF[idx][1], D_E_MF[idx][2], D_E_MF[idx][3]));
        }
        sa += a; so += a * v;
    }
    if sa <= 0.0 { 0.0 } else { so / sa }
}

// ============================================================ SafetyCore
pub const SAFETY_MAX_POLY: usize = 32;
pub const SAFETY_FAULT_LINK: u32 = 1 << 0;
pub const SAFETY_FAULT_FRAME: u32 = 1 << 1;
pub const SAFETY_FAULT_CMD: u32 = 1 << 2;
pub const SAFETY_FAULT_BATTERY: u32 = 1 << 3;
pub const SAFETY_FAULT_GEOFENCE: u32 = 1 << 4;
pub const SAFETY_FAULT_RUST: u32 = 1 << 5;
pub const SAFETY_DISARMED: i32 = 0;
pub const SAFETY_READY: i32 = 1;
pub const SAFETY_RUNNING: i32 = 2;
pub const SAFETY_FAULT: i32 = 3;
pub const SAFETY_GEO_UNKNOWN: i32 = 0;
pub const SAFETY_GEO_OK: i32 = 1;
pub const SAFETY_GEO_OUTSIDE: i32 = 2;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct cf_safety_t {
    pub link_age_s: f64,
    pub frame_age_s: f64,
    pub cmd_age_s: f64,
    pub link_timeout_s: f64,
    pub frame_timeout_s: f64,
    pub cmd_ttl_s: f64,
    pub battery_cells: i32,
    pub battery_min_cell_v: f64,
    pub battery_min_pct: f64,
    pub battery_hyst_v: f64,
    pub battery_hold_s: f64,
    pub battery_low_since: f64,
    pub battery_fault: i32,
    pub gps_fix: i32,
    pub gps_sats: i32,
    pub gps_eph: f64,
    pub gps_ok: i32,
    pub poly_count: i32,
    pub poly: [[f64; 2]; SAFETY_MAX_POLY],
    pub geofence_inside: i32,
    pub geofence_outside: i32,
    pub geofence_status: i32,
    pub outside_since: f64,
    pub last_in_dist: f64,
    pub origin_lat: f64,
    pub origin_lon: f64,
    pub have_origin: i32,
    pub fault_mask: u32,
    pub thrust_gate: i32,
    pub supervisor: i32,
    pub running: i32,
}

fn finite_or(v: f64, fallback: f64) -> f64 {
    if v.is_finite() { v } else { fallback }
}

fn age_or_inf(now: f64, last: f64) -> f64 {
    if !now.is_finite() || !last.is_finite() || last <= 0.0 {
        f64::INFINITY
    } else {
        (now - last).max(0.0)
    }
}

fn haversine_bearing(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64) {
    if !lat1.is_finite() || !lon1.is_finite() || !lat2.is_finite() || !lon2.is_finite() {
        return (f64::INFINITY, 0.0);
    }
    let phi1 = lat1 * (PI / 180.0);
    let phi2 = lat2 * (PI / 180.0);
    let d_phi = (lat2 - lat1) * (PI / 180.0);
    let d_lambda = (lon2 - lon1) * (PI / 180.0);
    let mut a = (d_phi / 2.0).sin().powi(2)
        + phi1.cos() * phi2.cos() * (d_lambda / 2.0).sin().powi(2);
    if a < 0.0 { a = 0.0; }
    if a > 1.0 { a = 1.0; }
    let c = 2.0 * a.sqrt().atan2((1.0 - a).sqrt());
    let y = d_lambda.sin() * phi2.cos();
    let x = phi1.cos() * phi2.sin() - phi1.sin() * phi2.cos() * d_lambda.cos();
    (NAV_EARTH_RADIUS_M * c, y.atan2(x))
}

fn point_in_poly(poly: &[[f64; 2]; SAFETY_MAX_POLY], n: usize, x: f64, y: f64) -> bool {
    if n < 3 { return false; }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (poly[i][0], poly[i][1]);
        let (xj, yj) = (poly[j][0], poly[j][1]);
        if ((yi > y) != (yj > y))
            && x < (xj - xi) * (y - yi) / (yj - yi + 1e-12) + xi
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

#[no_mangle]
pub unsafe extern "C" fn safety_init(
    s: *mut cf_safety_t,
    cells: i32,
    min_cell_v: f64,
    min_pct: f64,
    hyst_v: f64,
    hold_s: f64,
    link_timeout_s: f64,
    frame_timeout_s: f64,
    cmd_ttl_s: f64,
) {
    if s.is_null() { return; }
    let cells = if cells > 0 && cells <= 32 { cells } else { 4 };
    let value = cf_safety_t {
        link_age_s: f64::INFINITY, frame_age_s: f64::INFINITY,
        cmd_age_s: f64::INFINITY,
        link_timeout_s: finite_or(link_timeout_s, 2.0).max(0.01),
        frame_timeout_s: finite_or(frame_timeout_s, 0.5).max(0.01),
        cmd_ttl_s: finite_or(cmd_ttl_s, 0.4).max(0.0),
        battery_cells: cells,
        battery_min_cell_v: finite_or(min_cell_v, 3.3).max(0.0),
        battery_min_pct: finite_or(min_pct, 20.0).max(0.0),
        battery_hyst_v: finite_or(hyst_v, 0.3).max(0.0),
        battery_hold_s: finite_or(hold_s, 3.0).max(0.0),
        battery_low_since: 0.0, battery_fault: 0,
        gps_fix: 0, gps_sats: 0, gps_eph: -1.0, gps_ok: 0,
        poly_count: 0, poly: [[0.0; 2]; SAFETY_MAX_POLY],
        geofence_inside: 0, geofence_outside: 0,
        geofence_status: SAFETY_GEO_UNKNOWN, outside_since: 0.0,
        last_in_dist: 0.0, origin_lat: 0.0, origin_lon: 0.0, have_origin: 0,
        fault_mask: 0, thrust_gate: 0, supervisor: SAFETY_DISARMED, running: 0,
    };
    core::ptr::write(s, value);
}

#[no_mangle]
pub unsafe extern "C" fn safety_set_polygon(s: *mut cf_safety_t, points: *const f64, count: i32) -> i32 {
    let s = match s.as_mut() { Some(v) => v, None => return 0 };
    if points.is_null() || count < 0 || count as usize > SAFETY_MAX_POLY { return 0; }
    let n = count as usize;
    for i in 0..n {
        let x = *points.add(i * 2);
        let y = *points.add(i * 2 + 1);
        if !x.is_finite() || !y.is_finite() { return 0; }
        s.poly[i][0] = x;
        s.poly[i][1] = y;
    }
    s.poly_count = count;
    s.geofence_inside = 0;
    s.geofence_outside = 0;
    s.geofence_status = SAFETY_GEO_UNKNOWN;
    s.outside_since = 0.0;
    s.last_in_dist = 0.0;
    1
}

#[no_mangle]
pub unsafe extern "C" fn safety_set_origin(s: *mut cf_safety_t, lat: f64, lon: f64) {
    if let Some(s) = s.as_mut() {
        if lat.is_finite() && lon.is_finite() {
            s.origin_lat = lat;
            s.origin_lon = lon;
            s.have_origin = 1;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn safety_clear_origin(s: *mut cf_safety_t) {
    if let Some(s) = s.as_mut() {
        s.have_origin = 0;
        s.origin_lat = 0.0;
        s.origin_lon = 0.0;
    }
}

#[no_mangle]
pub unsafe extern "C" fn safety_set_running(s: *mut cf_safety_t, running: i32) {
    if let Some(s) = s.as_mut() { s.running = if running != 0 { 1 } else { 0 }; }
}

#[no_mangle]
pub unsafe extern "C" fn safety_set_fault(s: *mut cf_safety_t, mask: u32) {
    if let Some(s) = s.as_mut() { s.fault_mask = (s.fault_mask & !SAFETY_FAULT_RUST) | (mask & SAFETY_FAULT_RUST); }
}

#[no_mangle]
pub unsafe extern "C" fn safety_update(
    s: *mut cf_safety_t,
    now: f64,
    last_link: f64,
    last_frame: f64,
    last_cmd: f64,
    voltage: f64,
    pct: f64,
    lat: f64,
    lon: f64,
    fix_type: i32,
    sats: i32,
    eph: f64,
) -> u32 {
    let s = match s.as_mut() { Some(v) => v, None => return SAFETY_FAULT_RUST };
    let now = finite_or(now, 0.0).max(0.0);
    s.link_age_s = age_or_inf(now, last_link);
    s.frame_age_s = age_or_inf(now, last_frame);
    s.cmd_age_s = age_or_inf(now, last_cmd);
    let link_ok = s.link_age_s <= s.link_timeout_s;
    let frame_ok = s.frame_age_s <= s.frame_timeout_s;
    let cmd_ok = s.cmd_age_s <= s.cmd_ttl_s;

    let v_ok = voltage.is_finite() && voltage > 0.0;
    let p_ok = pct.is_finite() && pct >= 0.0;
    let min_v = s.battery_cells as f64 * s.battery_min_cell_v;
    let threshold = if s.battery_fault != 0 { min_v + s.battery_hyst_v } else { min_v };
    let low = (v_ok && voltage < threshold) || (p_ok && pct < s.battery_min_pct);
    if low {
        if s.battery_low_since <= 0.0 { s.battery_low_since = now; }
        if now - s.battery_low_since >= s.battery_hold_s { s.battery_fault = 1; }
    } else {
        s.battery_low_since = 0.0;
        s.battery_fault = 0;
    }

    s.gps_fix = fix_type.max(0);
    s.gps_sats = sats.max(0);
    s.gps_eph = if eph.is_finite() { eph } else { -1.0 };
    let eph_ok = s.gps_eph <= 0.0 || s.gps_eph <= 2.0;
    s.gps_ok = if s.gps_fix >= 3 && s.gps_sats >= 6 && eph_ok { 1 } else { 0 };
    if s.gps_ok == 0 || s.poly_count < 3 || !lat.is_finite() || !lon.is_finite() {
        s.geofence_inside = 0;
        s.geofence_outside = 0;
        s.geofence_status = SAFETY_GEO_UNKNOWN;
        s.outside_since = 0.0;
    } else {
        if s.have_origin == 0 {
            s.origin_lat = lat;
            s.origin_lon = lon;
            s.have_origin = 1;
        }
        let (dist, bearing) = haversine_bearing(s.origin_lat, s.origin_lon, lat, lon);
        if !dist.is_finite() {
            s.geofence_status = SAFETY_GEO_UNKNOWN;
        } else {
            let x = dist * bearing.sin();
            let y = dist * bearing.cos();
            let n = s.poly_count as usize;
            let inside = point_in_poly(&s.poly, n, x, y);
            if inside {
                s.geofence_inside = 1;
                s.geofence_outside = 0;
                s.outside_since = 0.0;
                s.last_in_dist = dist;
                s.geofence_status = SAFETY_GEO_OK;
            } else if s.geofence_inside != 0 && dist > s.last_in_dist + 0.5 {
                s.geofence_inside = 0;
                s.geofence_outside = 1;
                if s.outside_since <= 0.0 { s.outside_since = now; }
                s.geofence_status = SAFETY_GEO_OUTSIDE;
            } else if s.geofence_inside == 0 {
                s.geofence_outside = 1;
                if s.outside_since <= 0.0 { s.outside_since = now; }
                s.geofence_status = SAFETY_GEO_OUTSIDE;
            }
        }
    }

    let mut faults = s.fault_mask & SAFETY_FAULT_RUST;
    if !link_ok { faults |= SAFETY_FAULT_LINK; }
    if !frame_ok { faults |= SAFETY_FAULT_FRAME; }
    if !cmd_ok { faults |= SAFETY_FAULT_CMD; }
    if s.battery_fault != 0 { faults |= SAFETY_FAULT_BATTERY; }
    if s.geofence_outside != 0 { faults |= SAFETY_FAULT_GEOFENCE; }
    s.fault_mask = faults;
    s.thrust_gate = if link_ok && frame_ok && cmd_ok && s.battery_fault == 0
        && s.geofence_outside == 0 && s.running != 0 { 1 } else { 0 };
    s.supervisor = if s.battery_fault != 0 || s.geofence_outside != 0
        || (faults & SAFETY_FAULT_RUST) != 0 {
        SAFETY_FAULT
    } else if !link_ok {
        SAFETY_DISARMED
    } else if s.running != 0 {
        SAFETY_RUNNING
    } else {
        SAFETY_READY
    };
    faults
}

#[no_mangle]
pub unsafe extern "C" fn safety_fault_mask(s: *const cf_safety_t) -> u32 {
    match s.as_ref() { Some(v) => v.fault_mask, None => SAFETY_FAULT_RUST }
}

#[no_mangle]
pub unsafe extern "C" fn safety_thrust_gate(s: *const cf_safety_t) -> i32 {
    match s.as_ref() { Some(v) => v.thrust_gate, None => 0 }
}

#[no_mangle]
pub unsafe extern "C" fn safety_supervisor(s: *const cf_safety_t) -> i32 {
    match s.as_ref() { Some(v) => v.supervisor, None => SAFETY_FAULT }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct cf_staleness_t {
    pub last_frame_t: f64,
    pub frame_ttl_s: f64,
    pub fault: i32,
}

#[no_mangle]
pub unsafe extern "C" fn staleness_init(s: *mut cf_staleness_t, now: f64, ttl: f64) {
    if let Some(s) = s.as_mut() {
        s.last_frame_t = finite_or(now, 0.0);
        s.frame_ttl_s = finite_or(ttl, 0.5).max(0.01);
        s.fault = 0;
    }
}

#[no_mangle]
pub unsafe extern "C" fn staleness_mark(s: *mut cf_staleness_t, now: f64, valid: i32) -> i32 {
    let s = match s.as_mut() { Some(v) => v, None => return 0 };
    let now = finite_or(now, s.last_frame_t);
    if valid != 0 { s.last_frame_t = now; }
    if now - s.last_frame_t > s.frame_ttl_s {
        s.fault = 1;
        0
    } else {
        s.fault = 0;
        1
    }
}

#[no_mangle]
pub unsafe extern "C" fn staleness_fresh(s: *const cf_staleness_t, now: f64) -> i32 {
    match s.as_ref() {
        Some(s) => if finite_or(now, 0.0) - s.last_frame_t <= s.frame_ttl_s { 1 } else { 0 },
        None => 0,
    }
}

// ============================================================ MissionCore
pub const MISSION_MAX_TRACKS: usize = 32;
pub const MISSION_MAX_DETS: usize = 48;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct cf_tracker_t {
    pub count: i32,
    pub next_id: i32,
    pub frame: i64,
    pub ids: [i32; MISSION_MAX_TRACKS],
    pub cx: [f64; MISSION_MAX_TRACKS],
    pub cy: [f64; MISSION_MAX_TRACKS],
    pub w: [f64; MISSION_MAX_TRACKS],
    pub h: [f64; MISSION_MAX_TRACKS],
    pub conf: [f64; MISSION_MAX_TRACKS],
    pub cls: [i32; MISSION_MAX_TRACKS],
    pub age: [i32; MISSION_MAX_TRACKS],
    pub missed: [i32; MISSION_MAX_TRACKS],
}

#[no_mangle]
pub unsafe extern "C" fn tracker_init(t: *mut cf_tracker_t) {
    if t.is_null() { return; }
    core::ptr::write(t, cf_tracker_t {
        count: 0, next_id: 1, frame: 0,
        ids: [0; MISSION_MAX_TRACKS], cx: [0.0; MISSION_MAX_TRACKS],
        cy: [0.0; MISSION_MAX_TRACKS], w: [0.0; MISSION_MAX_TRACKS],
        h: [0.0; MISSION_MAX_TRACKS], conf: [0.0; MISSION_MAX_TRACKS],
        cls: [0; MISSION_MAX_TRACKS], age: [0; MISSION_MAX_TRACKS],
        missed: [0; MISSION_MAX_TRACKS],
    });
}

#[no_mangle]
pub unsafe extern "C" fn tracker_update(
    t: *mut cf_tracker_t,
    boxes: *const f64,
    count: i32,
    confirm_frames: i32,
    max_missed: i32,
    out: *mut f64,
    out_cap: i32,
) -> i32 {
    let t = match t.as_mut() { Some(v) => v, None => return 0 };
    if out.is_null() || count < 0 || count as usize > MISSION_MAX_DETS
        || (count > 0 && boxes.is_null())
        || out_cap <= 0 || out_cap as usize > MISSION_MAX_TRACKS {
        return 0;
    }
    let confirm = confirm_frames.clamp(1, 10);
    let grace = max_missed.clamp(0, 30);
    t.frame = t.frame.saturating_add(1);
    let mut used = [false; MISSION_MAX_TRACKS];
    let mut det_matched = [false; MISSION_MAX_DETS];

    for i in 0..count as usize {
        let cx = *boxes.add(i * 6);
        let cy = *boxes.add(i * 6 + 1);
        let w = *boxes.add(i * 6 + 2);
        let h = *boxes.add(i * 6 + 3);
        let conf = *boxes.add(i * 6 + 4);
        let cls = *boxes.add(i * 6 + 5) as i32;
        if !cx.is_finite() || !cy.is_finite() || !w.is_finite() || !h.is_finite()
            || !conf.is_finite() || w <= 1.0 || h <= 1.0 || conf <= 0.0 {
            continue;
        }
        let mut best = -1i32;
        let mut best_d = f64::INFINITY;
        for j in 0..t.count as usize {
            if used[j] || t.cls[j] != cls { continue; }
            let dx = t.cx[j] - cx;
            let dy = t.cy[j] - cy;
            let d = (dx * dx + dy * dy).sqrt();
            let gate = (30.0_f64).max((t.w[j] + t.h[j] + w + h) * 0.4);
            if d <= gate && d < best_d {
                best = j as i32;
                best_d = d;
            }
        }
        if best >= 0 {
            let j = best as usize;
            used[j] = true;
            det_matched[i] = true;
            t.cx[j] = cx; t.cy[j] = cy; t.w[j] = w; t.h[j] = h;
            t.conf[j] = conf; t.age[j] = t.age[j].saturating_add(1); t.missed[j] = 0;
        } else if (t.count as usize) < MISSION_MAX_TRACKS {
            let j = t.count as usize;
            t.count += 1;
            t.ids[j] = t.next_id;
            t.next_id = t.next_id.saturating_add(1);
            t.cx[j] = cx; t.cy[j] = cy; t.w[j] = w; t.h[j] = h;
            t.conf[j] = conf; t.cls[j] = cls; t.age[j] = 1; t.missed[j] = 0;
            used[j] = true;
            det_matched[i] = true;
        }
    }
    for j in 0..t.count as usize {
        if !used[j] { t.missed[j] = t.missed[j].saturating_add(1); }
    }
    // Compact track yang sudah melewati grace period.
    let mut write = 0usize;
    for read in 0..t.count as usize {
        if t.missed[read] > grace { continue; }
        if write != read {
            t.ids[write] = t.ids[read]; t.cx[write] = t.cx[read]; t.cy[write] = t.cy[read];
            t.w[write] = t.w[read]; t.h[write] = t.h[read]; t.conf[write] = t.conf[read];
            t.cls[write] = t.cls[read]; t.age[write] = t.age[read]; t.missed[write] = t.missed[read];
        }
        write += 1;
    }
    t.count = write as i32;
    let mut n = 0i32;
    for j in 0..t.count as usize {
        if t.age[j] < confirm || t.missed[j] > grace { continue; }
        if n >= out_cap { break; }
        let o = (n as usize) * 7;
        *out.add(o) = t.cx[j];
        *out.add(o + 1) = t.cy[j];
        *out.add(o + 2) = t.w[j];
        *out.add(o + 3) = t.h[j];
        *out.add(o + 4) = t.conf[j];
        *out.add(o + 5) = t.cls[j] as f64;
        *out.add(o + 6) = t.ids[j] as f64;
        n += 1;
    }
    n
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct cf_mission_cfg_t {
    pub mission_enabled: i32,
    pub thrust_value: f64,
    pub search_thrust: f64,
    pub align_thrust: f64,
    pub retreat_thrust: f64,
    pub retreat_duration_s: f64,
    pub gate_width_m: f64,
    pub fuzzy_ref_gate_width_m: f64,
    pub focal_px: f64,
    pub processing_height: f64,
    pub gate_vertical_tol_px: f64,
    pub gate_pass_px: f64,
    pub gate_pass_cooldown_s: f64,
    pub min_buoy_area_px: f64,
    pub box_width_m: f64,
    pub box_approach_distance_m: f64,
    pub blue_box_width_m: f64,
    pub blue_approach_distance_m: f64,
    pub blue_lateral_offset_m: f64,
    pub blue_align_thrust: f64,
    pub blue_search_thrust: f64,
    pub red_box_width_m: f64,
    pub red_dock_distance_m: f64,
    pub dock_align_thrust: f64,
    pub dock_hold_duration_s: f64,
    pub search_yaw_rate_rad_s: f64,
    pub gate_green_left: i32,      
    pub vision_p_gain: f64,        
    pub gate_min_area_ratio: f64,  
    pub gate_max_sep_h_ratio: f64, 
}

#[repr(C)]
pub struct cf_mission_t {
    pub state: i32,
    pub status: i32,
    pub photo: i32,
    pub gate_passed: i32,
    pub gates_passed: i32,
    pub last_gate_pass_t: f64,
    pub single_cx: f64,
    pub single_cy: f64,
    pub single_area: f64,
    pub single_count: i32,
    pub task_timer: f64,
    pub state_started: f64,
    pub yaw_pid: cf_pid_t,
}

pub const MVISION: i32 = 0;
pub const MGATE_SEARCH: i32 = 1;
pub const MBOX_SEARCH: i32 = 2;
pub const MBOX_ALIGN: i32 = 3;
pub const MRETREAT: i32 = 4;
pub const MBLUE_SEARCH: i32 = 5;
pub const MBLUE_ALIGN: i32 = 6;
pub const MRED_SEARCH: i32 = 7;
pub const MRED_ALIGN: i32 = 8;
pub const MRED_DOCKED: i32 = 9;
pub const MCOMPLETE: i32 = 10;
pub const MSTATUS_NAV: i32 = 0;
pub const MSTATUS_GATE_SEARCH: i32 = 1;
pub const MSTATUS_GATE_TRACK: i32 = 2;
pub const MSTATUS_BUOY_TRACK: i32 = 3;
pub const MSTATUS_TIMEOUT: i32 = 4;
pub const MSTATUS_FINISHED: i32 = 5;
pub const MPHOTO_NONE: i32 = 0;
pub const MPHOTO_GREEN: i32 = 1;
pub const MPHOTO_BLUE: i32 = 2;

#[no_mangle]
pub unsafe extern "C" fn mission_init(m: *mut cf_mission_t) {
    if m.is_null() { return; }
    core::ptr::write(m, cf_mission_t {
        state: MVISION, status: MSTATUS_NAV, photo: MPHOTO_NONE,
        gate_passed: 0, gates_passed: 0, last_gate_pass_t: 0.0,
        single_cx: 0.0, single_cy: 0.0, single_area: 0.0, single_count: 0,
        task_timer: 0.0, state_started: 0.0,
        yaw_pid: cf_pid_t { kp: 1.0, ki: 0.0, kd: 0.05, deadband: 0.0,
            output_limit: 0.8, integral_limit: 0.5, integral: 0.0, last_error: 0.0 },
    });
}

fn mission_gate_pair_ext(
    reds: *const f64, r_cnt: i32, greens: *const f64, g_cnt: i32,
    vert_tol: f64, green_left: i32, min_area_ratio: f64, max_sep_h_ratio: f64,
    out_r: *mut i32, out_g: *mut i32, out_sep: *mut f64,
) -> i32 {
    if reds.is_null() || greens.is_null() || r_cnt <= 0 || g_cnt <= 0
        || r_cnt > MISSION_MAX_DETS as i32 || g_cnt > MISSION_MAX_DETS as i32 {
        return 0;
    }
    let min_ar = if min_area_ratio.is_finite() { min_area_ratio.clamp(0.0, 1.0) } else { 0.0 };
    let max_sh = if max_sep_h_ratio.is_finite() && max_sep_h_ratio > 0.0 {
        max_sep_h_ratio
    } else {
        f64::INFINITY
    };
    unsafe {
        let mut br = -1i32; let mut bg = -1i32; let mut bw = -1.0;
        let mut best_y = -1.0; let mut best_area = -1.0; let mut bdy = f64::INFINITY;
        for i in 0..r_cnt as usize {
            let rcx = *reds.add(i * 5); let rcy = *reds.add(i * 5 + 1);
            let rh = *reds.add(i * 5 + 3); let ra = *reds.add(i * 5 + 4);
            if !rcx.is_finite() || !rcy.is_finite() || !rh.is_finite() || !ra.is_finite() { continue; }
            for j in 0..g_cnt as usize {
                let gcx = *greens.add(j * 5); let gcy = *greens.add(j * 5 + 1);
                let gh = *greens.add(j * 5 + 3); let ga = *greens.add(j * 5 + 4);
                if !gcx.is_finite() || !gcy.is_finite() || !gh.is_finite() || !ga.is_finite() { continue; }
                // Toleransi silau 30 px; polaritas ikut Track A (merah kiri) / B (hijau kiri)
                let wrong_side = if green_left != 0 { gcx - rcx > 30.0 } else { rcx - gcx > 30.0 };
                if wrong_side { continue; }
                let dy = (rcy - gcy).abs();
                let tol = ((rh + gh) * 0.375).clamp(6.0, vert_tol.max(6.0));
                if dy > tol { continue; }
                let sep = (rcx - gcx).abs();
                if sep < 10.0 { continue; }
                let max_a = ra.max(ga);
                if max_a > 0.0 && (ra.min(ga) / max_a) < min_ar { continue; }
                let mean_h = 0.5 * (rh + gh);
                if mean_h > 0.0 && (sep / mean_h) > max_sh { continue; }
                // Prioritas: pasangan terdekat di depan kapal (area terbesar & y terbawah), lalu dy terkecil
                let pair_y = rcy.max(gcy);
                let pair_area = ra + ga;
                let better = if pair_area > best_area * 1.15 {
                    true
                } else if best_area > pair_area * 1.15 {
                    false
                } else if pair_y > best_y + 10.0 {
                    true
                } else if best_y > pair_y + 10.0 {
                    false
                } else {
                    dy < bdy
                };
                if br < 0 || better {
                    br = i as i32; bg = j as i32; bw = sep;
                    best_y = pair_y; best_area = pair_area; bdy = dy;
                }
            }
        }
        if br >= 0 {
            if !out_r.is_null() { *out_r = br; }
            if !out_g.is_null() { *out_g = bg; }
            if !out_sep.is_null() { *out_sep = bw; }
            1
        } else { 0 }
    }
}

#[allow(dead_code)]
fn mission_gate_pair(
    reds: *const f64, r_cnt: i32, greens: *const f64, g_cnt: i32,
    vert_tol: f64, out_r: *mut i32, out_g: *mut i32, out_sep: *mut f64,
) -> i32 {
    mission_gate_pair_ext(reds, r_cnt, greens, g_cnt, vert_tol, 0, 0.0, f64::INFINITY, out_r, out_g, out_sep)
}

#[no_mangle]
pub unsafe extern "C" fn mission_select_gate(
    m: *mut cf_mission_t,
    cfg: *const cf_mission_cfg_t,
    reds: *const f64, r_cnt: i32, greens: *const f64, g_cnt: i32,
    now: f64, out_r: *mut i32, out_g: *mut i32, out_single: *mut i32,
    out_dist: *mut f64,
) -> i32 {
    let m = match m.as_mut() { Some(v) => v, None => return 0 };
    let cfg = match cfg.as_ref() { Some(v) => v, None => return 0 };
    if out_dist.is_null() { return 0; }
    let cooling = (now - m.last_gate_pass_t) < cfg.gate_pass_cooldown_s;
    *out_dist = f64::INFINITY;
    if !out_r.is_null() { *out_r = -1; }
    if !out_g.is_null() { *out_g = -1; }
    if !out_single.is_null() { *out_single = 0; }
    if reds.is_null() || greens.is_null() || r_cnt < 0 || g_cnt < 0
        || r_cnt > MISSION_MAX_DETS as i32 || g_cnt > MISSION_MAX_DETS as i32 {
        return 0;
    }
    let mut rf = [0.0f64; MISSION_MAX_DETS * 5];
    let mut gf = [0.0f64; MISSION_MAX_DETS * 5];
    let mut rn = 0usize; let mut gn = 0usize;
    for i in 0..r_cnt as usize {
        let area = *reds.add(i * 5 + 4);
        if area.is_finite() && area >= cfg.min_buoy_area_px {
            for k in 0..5 { rf[rn * 5 + k] = *reds.add(i * 5 + k); }
            rn += 1;
        }
    }
    for j in 0..g_cnt as usize {
        let area = *greens.add(j * 5 + 4);
        if area.is_finite() && area >= cfg.min_buoy_area_px {
            for k in 0..5 { gf[gn * 5 + k] = *greens.add(j * 5 + k); }
            gn += 1;
        }
    }
    let mut rr = -1i32; let mut gg = -1i32; let mut sep = 0.0f64;
    if rn > 0 || gn > 0 {
        let single = if rn == 1 && gn == 0 { 0usize }
            else if gn == 1 && rn == 0 { 1usize } else { 2usize };
        if single < 2 {
            let arr: *const f64 = if single == 0 { rf.as_ptr() } else { gf.as_ptr() };
            let cx = *arr; let cy = *arr.add(1); let area = *arr.add(4);
            let same = (cx - m.single_cx).abs() <= 20.0
                && (cy - m.single_cy).abs() <= 20.0
                && (area - m.single_area).abs() <= 100.0;
            m.single_count = if same { m.single_count.saturating_add(1) } else { 1 };
            m.single_cx = cx; m.single_cy = cy; m.single_area = area;
            if m.single_count >= 3 {
                if !out_r.is_null() { *out_r = 0; }
                if !out_g.is_null() { *out_g = 0; }
                if !out_single.is_null() { *out_single = 1; }
                *out_dist = 10.0;
                return 1;
            }
            return 0;
        }
        m.single_count = 0;
    }
    if rn == 0 && gn == 0 {
        m.single_count = 0;
    }
    if rn == 0 || gn == 0 { return 0; }
    if mission_gate_pair_ext(rf.as_ptr(), rn as i32, gf.as_ptr(), gn as i32,
                             cfg.gate_vertical_tol_px, cfg.gate_green_left,
                             cfg.gate_min_area_ratio, cfg.gate_max_sep_h_ratio,
                             &mut rr, &mut gg, &mut sep) == 0 {
        return 0;
    }
    let pass = sep > cfg.gate_pass_px
        || (*rf.as_ptr().add(rr as usize * 5 + 1)).min(*gf.as_ptr().add(gg as usize * 5 + 1))
            > cfg.processing_height - 30.0;
    if pass {
        // latch: hitung hanya sekali per zona pass (gate_passed harus sudah di-reset)
        if m.gate_passed == 0 && (m.gates_passed == 0 || !cooling) {
            m.gate_passed = 1;
            m.last_gate_pass_t = now;
            m.gates_passed = m.gates_passed.saturating_add(1);
        }
    } else if !cooling {
        m.gate_passed = 0;
    }
    if !out_r.is_null() { *out_r = rr; }
    if !out_g.is_null() { *out_g = gg; }
    *out_dist = gv_estimate_distance(sep, cfg.gate_width_m, cfg.focal_px);
    1
}

fn mission_pid(m: &mut cf_mission_t, err: f64, dt: f64) -> f64 {
    unsafe { cf_pid_update(&mut m.yaw_pid as *mut cf_pid_t, err, dt) }
}

#[no_mangle]
pub unsafe extern "C" fn mission_set_state(m: *mut cf_mission_t, state: i32, now: f64) {
    if let Some(m) = m.as_mut() {
        m.state = state;
        m.state_started = finite_or(now, 0.0);
        m.photo = MPHOTO_NONE;
        if state == MVISION { m.gate_passed = 0; }
    }
}

#[no_mangle]
pub unsafe extern "C" fn mission_step(
    m: *mut cf_mission_t,
    cfg: *const cf_mission_cfg_t,
    gate_dist: f64,
    gate_error_px: f64,
    gate_single: i32,
    box_dist: f64,
    box_offset_px: f64,
    red_dist: f64,
    now: f64,
    dt: f64,
    current_yaw: f64,
    out_thrust: *mut f64,
    out_yaw: *mut f64,
    out_status: *mut i32,
) -> i32 {
    let m = match m.as_mut() { Some(v) => v, None => return MVISION };
    let cfg = match cfg.as_ref() { Some(v) => v, None => return m.state };
    let now = finite_or(now, 0.0);
    let dt = finite_or(dt, 0.001).clamp(0.001, 0.2);
    let current_yaw = finite_or(current_yaw, 0.0);
    let gate_ok = gate_dist.is_finite() && gate_dist > 0.0;
    let box_ok = box_dist.is_finite() && box_dist > 0.0;
    let red_ok = red_dist.is_finite() && red_dist > 0.0;
    let mut thrust = 0.0f64;
    let mut yaw = current_yaw;
    let mut status = MSTATUS_NAV;
    m.photo = MPHOTO_NONE;

    if m.state == MVISION {
        let dir = if cfg.gate_green_left != 0 { 1.0 } else { -1.0 };
        if gate_ok {
            if gate_single != 0 {
                yaw = nav_normalize_angle(current_yaw + dir * cfg.search_yaw_rate_rad_s * dt);
                thrust = cfg.search_thrust;
                status = MSTATUS_BUOY_TRACK;
            } else {
                let err = gv_yaw_correction(0.0, -gate_error_px, gate_dist, cfg.focal_px);
                let corr = mission_pid(m, err, dt);
                let g = cfg.vision_p_gain;
                let gain = if g.is_finite() && g > 0.0 { g.clamp(0.5, 1.5) } else { 1.0 };
                let limit = m.yaw_pid.output_limit.abs();
                let corr = (corr * gain).clamp(-limit, limit);
                yaw = nav_normalize_angle(current_yaw + corr);
                thrust = cfg.thrust_value;
                status = MSTATUS_GATE_TRACK;
                if gate_dist < 2.0 && cfg.mission_enabled != 0 && m.gate_passed != 0 {
                    m.gate_passed = 0;
                    m.state = MBOX_SEARCH;
                    m.state_started = now;
                }
            }
        } else {
            yaw = nav_normalize_angle(current_yaw + dir * cfg.search_yaw_rate_rad_s * dt);
            thrust = cfg.search_thrust;
            status = MSTATUS_GATE_SEARCH;
        }
    } else if m.state == MBOX_SEARCH {
        if box_ok { m.state = MBOX_ALIGN; m.state_started = now; }
        else {
            yaw = nav_normalize_angle(current_yaw - cfg.search_yaw_rate_rad_s * dt);
            thrust = cfg.search_thrust;
        }
    } else if m.state == MBOX_ALIGN {
        if box_ok {
            let err = gv_yaw_correction(0.0, -box_offset_px, box_dist, cfg.focal_px);
            yaw = nav_normalize_angle(current_yaw + mission_pid(m, err, dt));
            thrust = cfg.align_thrust;
            if box_dist < cfg.box_approach_distance_m {
                m.photo = MPHOTO_GREEN;
                m.state = MRETREAT;
                m.task_timer = now;
                m.state_started = now;
            }
        } else { m.state = MBOX_SEARCH; m.state_started = now; }
    } else if m.state == MRETREAT {
        thrust = cfg.retreat_thrust;
        if now - m.task_timer > cfg.retreat_duration_s {
            m.state = MBLUE_SEARCH; m.state_started = now;
        }
    } else if m.state == MBLUE_SEARCH {
        if box_ok { m.state = MBLUE_ALIGN; m.state_started = now; }
        else {
            yaw = nav_normalize_angle(current_yaw + cfg.search_yaw_rate_rad_s * dt);
            thrust = cfg.blue_search_thrust;
        }
    } else if m.state == MBLUE_ALIGN {
        if box_ok {
            let target_offset = box_offset_px
                + (cfg.blue_lateral_offset_m * cfg.focal_px / box_dist.max(0.1));
            let err = gv_yaw_correction(0.0, -target_offset, box_dist, cfg.focal_px);
            yaw = nav_normalize_angle(current_yaw + mission_pid(m, err, dt));
            thrust = cfg.blue_align_thrust;
            if box_dist < cfg.blue_approach_distance_m {
                m.photo = MPHOTO_BLUE;
                m.state = MRED_SEARCH; m.state_started = now;
            }
        } else { m.state = MBLUE_SEARCH; m.state_started = now; }
    } else if m.state == MRED_SEARCH {
        if red_ok { m.state = MRED_ALIGN; m.state_started = now; }
        else {
            yaw = nav_normalize_angle(current_yaw - cfg.search_yaw_rate_rad_s * dt);
            thrust = cfg.search_thrust;
        }
    } else if m.state == MRED_ALIGN {
        if red_ok {
            let err = gv_yaw_correction(0.0, -box_offset_px, red_dist, cfg.focal_px);
            yaw = nav_normalize_angle(current_yaw + mission_pid(m, err, dt));
            thrust = cfg.dock_align_thrust.min(0.25);
            if red_dist < cfg.red_dock_distance_m {
                m.state = MRED_DOCKED; m.task_timer = now; m.state_started = now;
            }
        } else { m.state = MRED_SEARCH; m.state_started = now; }
    } else if m.state == MRED_DOCKED {
        thrust = 0.05;
        if now - m.task_timer > cfg.dock_hold_duration_s {
            thrust = -0.2;
            if now - m.task_timer > cfg.dock_hold_duration_s + 1.0 {
                m.state = MCOMPLETE; m.state_started = now;
            }
        }
    } else if m.state == MCOMPLETE {
        thrust = 0.0;
        status = MSTATUS_FINISHED;
    }
    if !out_thrust.is_null() { *out_thrust = if thrust.is_finite() { thrust } else { 0.0 }; }
    if !out_yaw.is_null() { *out_yaw = nav_normalize_angle(yaw); }
    if !out_status.is_null() { *out_status = status; }
    m.status = status;
    m.state
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct cf_geofence_t {
    pub poly_count: i32,
    pub poly: [[f64; 2]; SAFETY_MAX_POLY],
    pub gps_ok: i32,
    pub gps_fix_type: i32,
    pub gps_sats: i32,
    pub gps_eph_m: f64,
    pub inside: i32,
    pub outside: i32,
    pub status: i32,
    pub last_in_dist: f64,
}

#[no_mangle]
pub unsafe extern "C" fn geofence_init(g: *mut cf_geofence_t, points: *const f64, count: i32) {
    if g.is_null() { return; }
    let mut poly = [[0.0f64; 2]; SAFETY_MAX_POLY];
    let mut n = count;
    if points.is_null() || count < 0 || count as usize > SAFETY_MAX_POLY { n = 0; }
    else {
        for i in 0..count as usize {
            let x = *points.add(i * 2);
            let y = *points.add(i * 2 + 1);
            if x.is_finite() && y.is_finite() {
                poly[i][0] = x; poly[i][1] = y;
            } else { n = 0; break; }
        }
    }
    core::ptr::write(g, cf_geofence_t {
        poly_count: n, poly, gps_ok: 0, gps_fix_type: 0, gps_sats: 0,
        gps_eph_m: -1.0, inside: 0, outside: 0, status: SAFETY_GEO_UNKNOWN,
        last_in_dist: 0.0,
    });
}

#[no_mangle]
pub unsafe extern "C" fn geofence_set_gps(g: *mut cf_geofence_t, fix_type: i32, sats: i32, eph: f64) {
    if let Some(g) = g.as_mut() {
        g.gps_fix_type = fix_type.max(0);
        g.gps_sats = sats.max(0);
        g.gps_eph_m = if eph.is_finite() { eph } else { -1.0 };
        let eph_ok = g.gps_eph_m <= 0.0 || g.gps_eph_m <= 2.0;
        g.gps_ok = if g.gps_fix_type >= 3 && g.gps_sats >= 6 && eph_ok { 1 } else { 0 };
    }
}

#[no_mangle]
pub unsafe extern "C" fn geofence_eval(g: *mut cf_geofence_t, x: f64, y: f64) -> i32 {
    let g = match g.as_mut() { Some(v) => v, None => return SAFETY_GEO_UNKNOWN };
    if g.gps_ok == 0 || g.poly_count < 3 || !x.is_finite() || !y.is_finite() {
        g.status = SAFETY_GEO_UNKNOWN;
        g.inside = 0;
        g.outside = 0;
        return g.status;
    }
    let in_arena = point_in_poly(&g.poly, g.poly_count as usize, x, y);
    let dist = (x * x + y * y).sqrt();
    if in_arena {
        g.inside = 1; g.outside = 0; g.last_in_dist = dist; g.status = SAFETY_GEO_OK;
    } else if g.inside != 0 && dist > g.last_in_dist + 0.5 {
        g.inside = 0; g.outside = 1; g.status = SAFETY_GEO_OUTSIDE;
    } else if g.inside == 0 {
        g.outside = 1; g.status = SAFETY_GEO_OUTSIDE;
    }
    g.status
}

// ============================================================ ABI metadata
// Naikkan versi bila layout struct C-ABI berubah.
#[no_mangle]
pub extern "C" fn nav_abi_version() -> u32 { 2 }

#[no_mangle]
pub extern "C" fn safety_struct_size() -> usize { core::mem::size_of::<cf_safety_t>() }
#[no_mangle]
pub extern "C" fn staleness_struct_size() -> usize { core::mem::size_of::<cf_staleness_t>() }
#[no_mangle]
pub extern "C" fn geofence_struct_size() -> usize { core::mem::size_of::<cf_geofence_t>() }
#[no_mangle]
pub extern "C" fn tracker_struct_size() -> usize { core::mem::size_of::<cf_tracker_t>() }
#[no_mangle]
pub extern "C" fn mission_cfg_size() -> usize { core::mem::size_of::<cf_mission_cfg_t>() }
#[no_mangle]
pub extern "C" fn mission_struct_size() -> usize { core::mem::size_of::<cf_mission_t>() }

#[cfg(test)]
mod core_tests {
    use super::*;

    #[test]
    fn safety_gate_and_geofence_fault() {
        unsafe {
            let mut s = core::mem::zeroed::<cf_safety_t>();
            safety_init(&mut s, 4, 3.3, 20.0, 0.3, 0.0, 2.0, 0.5, 0.4);
            let mut poly = [-5.0, -5.0, 5.0, -5.0, 5.0, 5.0, -5.0, 5.0];
            assert_eq!(safety_set_polygon(&mut s, poly.as_mut_ptr(), 4), 1);
            assert_eq!(safety_update(&mut s, 10.0, 10.0, 10.0, 10.0,
                                     16.0, 80.0, 0.0, 0.0, 3, 10, 0.8), 0);
            assert_eq!(s.geofence_status, SAFETY_GEO_OK);
            assert_eq!(safety_update(&mut s, 11.0, 11.0, 11.0, 11.0,
                                     16.0, 80.0, 0.001, 0.0, 3, 10, 0.8),
                       SAFETY_FAULT_GEOFENCE);
            assert_eq!(s.supervisor, SAFETY_FAULT);
        }
    }

    #[test]
    fn mission_rejects_mirrored_gate() {
        unsafe {
            let mut m = core::mem::zeroed::<cf_mission_t>();
            mission_init(&mut m);
            let cfg = core::mem::zeroed::<cf_mission_cfg_t>();
            let red = [500.0, 180.0, 10.0, 10.0, 200.0];
            let green = [250.0, 185.0, 10.0, 10.0, 200.0];
            let mut r = -1; let mut g = -1; let mut single = 0; let mut dist = 0.0;
            let ok = mission_select_gate(&mut m, &cfg, red.as_ptr(), 1, green.as_ptr(), 1,
                                         1.0, &mut r, &mut g, &mut single, &mut dist);
            assert_eq!(ok, 0);
        }
    }

    fn mission_cfg_fixture(green_left: i32) -> cf_mission_cfg_t {
        unsafe {
            let mut cfg = core::mem::zeroed::<cf_mission_cfg_t>();
            cfg.mission_enabled = 1;
            cfg.thrust_value = 0.8;
            cfg.search_thrust = 0.1;
            cfg.gate_width_m = 2.0;
            cfg.fuzzy_ref_gate_width_m = 2.0;
            cfg.focal_px = 458.0;
            cfg.processing_height = 480.0;
            cfg.gate_vertical_tol_px = 110.0;
            cfg.gate_pass_px = 500.0;
            cfg.gate_pass_cooldown_s = 3.0;
            cfg.min_buoy_area_px = 40.0;
            cfg.search_yaw_rate_rad_s = 0.5;
            cfg.gate_green_left = green_left;
            cfg.vision_p_gain = 1.2;
            cfg.gate_min_area_ratio = 0.35;
            cfg.gate_max_sep_h_ratio = 10.0;
            cfg
        }
    }

    #[test]
    fn mission_gate_polarity_track_a_and_b() {
        unsafe {
            let mut m = core::mem::zeroed::<cf_mission_t>();
            let mut r = -1; let mut g = -1; let mut s = 0; let mut d = 0.0;
            // Track A (green_left = 0): merah kiri, hijau kanan diterima
            let cfg_a = mission_cfg_fixture(0);
            mission_init(&mut m);
            let red_l = [250.0, 300.0, 22.0, 22.0, 500.0];
            let grn_r = [450.0, 302.0, 22.0, 22.0, 500.0];
            assert_eq!(mission_select_gate(&mut m, &cfg_a, red_l.as_ptr(), 1, grn_r.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 1);
            // kebalikannya ditolak
            mission_init(&mut m);
            assert_eq!(mission_select_gate(&mut m, &cfg_a, grn_r.as_ptr(), 1, red_l.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 0);
            // Track B (green_left = 1): hijau kiri, merah kanan diterima
            let cfg_b = mission_cfg_fixture(1);
            mission_init(&mut m);
            assert_eq!(mission_select_gate(&mut m, &cfg_b, grn_r.as_ptr(), 1, red_l.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!((r, g), (0, 0));
            // kebalikannya ditolak
            mission_init(&mut m);
            assert_eq!(mission_select_gate(&mut m, &cfg_b, red_l.as_ptr(), 1, grn_r.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 0);
        }
    }

    #[test]
    fn mission_gate_pair_prefers_near_big_pair() {
        unsafe {
            let cfg = mission_cfg_fixture(1); // Track B: hijau kiri, merah kanan
            let mut m = core::mem::zeroed::<cf_mission_t>();
            mission_init(&mut m);
            // pasangan jauh (area kecil, dy 2) diletakkan lebih dulu
            let reds = [
                373.0, 205.0, 13.0, 13.0, 208.0, // jauh, lintas gerbang
                410.0, 211.0, 24.0, 24.0, 600.0, // dekat, besar
            ];
            let greens = [
                480.0, 207.0, 13.0, 13.0, 200.0, // jauh, lintas gerbang
                230.0, 215.0, 24.0, 24.0, 580.0, // dekat, besar
            ];
            let mut r = -1; let mut g = -1; let mut s = 0; let mut d = 0.0;
            assert_eq!(mission_select_gate(&mut m, &cfg, reds.as_ptr(), 2, greens.as_ptr(), 2,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!((r, g), (1, 1));
            assert!((d - 2.0 * 458.0 / 180.0).abs() < 1e-6);
            // area ratio terlalu timpang -> ditolak
            mission_init(&mut m);
            let r_bad = [410.0, 211.0, 24.0, 24.0, 600.0];
            let g_bad = [230.0, 215.0, 24.0, 24.0, 100.0];
            assert_eq!(mission_select_gate(&mut m, &cfg, r_bad.as_ptr(), 1, g_bad.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 0);
            // sep/mean_h terlalu besar -> ditolak
            mission_init(&mut m);
            let r_far = [600.0, 300.0, 12.0, 12.0, 300.0];
            let g_far = [300.0, 300.0, 12.0, 12.0, 300.0];
            assert_eq!(mission_select_gate(&mut m, &cfg, r_far.as_ptr(), 1, g_far.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 0);
        }
    }

    #[test]
    fn mission_step_gate_gain_clamped() {
        unsafe {
            let mut cfg = mission_cfg_fixture(1);
            let mut m = core::mem::zeroed::<cf_mission_t>();
            mission_init(&mut m);
            let mut thrust = 0.0; let mut yaw = 0.0; let mut status = 0;
            let st = mission_step(&mut m, &cfg, 5.0, 165.0, 0, 0.0, 0.0, 0.0,
                                  1.0, 0.05, 0.0,
                                  &mut thrust, &mut yaw, &mut status);
            assert_eq!(st, MVISION);
            assert_eq!(status, MSTATUS_GATE_TRACK);
            assert!((thrust - cfg.thrust_value).abs() < 1e-9);
            let delta = nav_normalize_angle(yaw);
            assert!(delta > 0.0);
            assert!((delta - m.yaw_pid.output_limit).abs() < 1e-9);
            assert!(delta < 49.0f64.to_radians());

            // gain non-finite / <= 0 -> fallback 1.0, tetap di bawah output_limit
            for bad in [f64::NAN, f64::INFINITY, 0.0, -2.0] {
                cfg.vision_p_gain = bad;
                mission_init(&mut m);
                let st = mission_step(&mut m, &cfg, 5.0, 165.0, 0, 0.0, 0.0, 0.0,
                                      1.0, 0.05, 0.0,
                                      &mut thrust, &mut yaw, &mut status);
                assert_eq!(st, MVISION);
                assert_eq!(status, MSTATUS_GATE_TRACK);
                let delta = nav_normalize_angle(yaw);
                assert!(delta > 0.5 && delta < m.yaw_pid.output_limit);
            }
        }
    }

    #[test]
    fn mission_gate_pass_hysteresis_and_single_reset() {
        unsafe {
            let cfg = mission_cfg_fixture(1);
            let mut m = core::mem::zeroed::<cf_mission_t>();
            mission_init(&mut m);
            let mut r = -1; let mut g = -1; let mut s = 0; let mut d = 0.0;
            // hanya satu pelampung lewat batas bawah (454/455 > 450), satunya belum
            let red_one = [410.0, 455.0, 24.0, 24.0, 600.0];
            let grn_low = [230.0, 448.0, 24.0, 24.0, 580.0];
            assert_eq!(mission_select_gate(&mut m, &cfg, red_one.as_ptr(), 1, grn_low.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gate_passed, 0);
            assert_eq!(m.gates_passed, 0);
            // keduanya lewat batas bawah -> pass
            let red_hi = [410.0, 456.0, 24.0, 24.0, 600.0];
            let grn_hi = [230.0, 455.0, 24.0, 24.0, 580.0];
            assert_eq!(mission_select_gate(&mut m, &cfg, red_hi.as_ptr(), 1, grn_hi.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gate_passed, 1);
            assert_eq!(m.gates_passed, 1);
            // cooldown: tidak menambah gates_passed
            assert_eq!(mission_select_gate(&mut m, &cfg, red_hi.as_ptr(), 1, grn_hi.as_ptr(), 1,
                                           2.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gates_passed, 1);
            // pass hilang & cooling selesai -> gate_passed kembali 0
            assert_eq!(mission_select_gate(&mut m, &cfg, red_one.as_ptr(), 1, grn_low.as_ptr(), 1,
                                           5.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gate_passed, 0);
            assert_eq!(m.gates_passed, 1);

            // single_count reset saat kedua warna kosong
            let gonly = [230.0, 300.0, 24.0, 24.0, 580.0];
            let none = [0.0f64; 5];
            for i in 0..3 {
                let ok = mission_select_gate(&mut m, &cfg, none.as_ptr(), 0, gonly.as_ptr(), 1,
                                              10.0 + i as f64, &mut r, &mut g, &mut s, &mut d);
                assert_eq!(ok, if i == 2 { 1 } else { 0 });
            }
            assert_eq!(m.single_count, 3);
            assert_eq!(mission_select_gate(&mut m, &cfg, none.as_ptr(), 0, none.as_ptr(), 0,
                                           20.0, &mut r, &mut g, &mut s, &mut d), 0);
            assert_eq!(m.single_count, 0);
        }
    }

    #[test]
    fn mission_gate_pass_latch_no_double_count_after_cooldown() {
        unsafe {
            let cfg = mission_cfg_fixture(1);
            let mut m = core::mem::zeroed::<cf_mission_t>();
            mission_init(&mut m);
            let mut r = -1; let mut g = -1; let mut s = 0; let mut d = 0.0;
            let red_hi = [410.0, 456.0, 24.0, 24.0, 600.0];
            let grn_hi = [230.0, 455.0, 24.0, 24.0, 580.0];
            // pass pertama di t=1
            assert_eq!(mission_select_gate(&mut m, &cfg, red_hi.as_ptr(), 1, grn_hi.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gates_passed, 1);
            // masih di zona pass setelah cooldown lewat: tidak boleh double-count
            assert_eq!(mission_select_gate(&mut m, &cfg, red_hi.as_ptr(), 1, grn_hi.as_ptr(), 1,
                                           4.5, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gates_passed, 1);
            assert_eq!(m.gate_passed, 1);
            // keluar zona pass -> latch reset
            let red_lo = [410.0, 100.0, 24.0, 24.0, 600.0];
            let grn_lo = [230.0, 100.0, 24.0, 24.0, 580.0];
            assert_eq!(mission_select_gate(&mut m, &cfg, red_lo.as_ptr(), 1, grn_lo.as_ptr(), 1,
                                           5.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gate_passed, 0);
            // pass berikutnya (gerbang berbeda) dihitung lagi
            assert_eq!(mission_select_gate(&mut m, &cfg, red_hi.as_ptr(), 1, grn_hi.as_ptr(), 1,
                                           7.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gates_passed, 2);
        }
    }

    #[test]
    fn mission_gate_latch_blocks_double_count_across_missing_frames() {
        unsafe {
            let cfg = mission_cfg_fixture(1);
            let mut m = core::mem::zeroed::<cf_mission_t>();
            mission_init(&mut m);
            let mut r = -1; let mut g = -1; let mut s = 0; let mut d = 0.0;
            let red_hi = [410.0, 456.0, 24.0, 24.0, 600.0];
            let grn_hi = [230.0, 455.0, 24.0, 24.0, 580.0];
            let red_one = [330.0, 300.0, 24.0, 24.0, 600.0];
            let grn_low = [250.0, 300.0, 24.0, 24.0, 580.0];
            let empty = [0.0f64; 5];
            assert_eq!(mission_select_gate(&mut m, &cfg, red_hi.as_ptr(), 1, grn_hi.as_ptr(), 1,
                                           1.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gates_passed, 1);
            assert_eq!(m.gate_passed, 1);
            // pasangan hilang sesaat setelah cooldown (mis. tertutup tepi frame):
            // latch tetap, jangan hitung ulang gerbang yang sama.
            assert_eq!(mission_select_gate(&mut m, &cfg, empty.as_ptr(), 0, empty.as_ptr(), 0,
                                           4.5, &mut r, &mut g, &mut s, &mut d), 0);
            assert_eq!(m.gate_passed, 1);
            assert_eq!(mission_select_gate(&mut m, &cfg, red_hi.as_ptr(), 1, grn_hi.as_ptr(), 1,
                                           4.6, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gates_passed, 1);
            // keluar zona pass (pasangan terlihat tapi belum lewat) reset latch
            assert_eq!(mission_select_gate(&mut m, &cfg, red_one.as_ptr(), 1, grn_low.as_ptr(), 1,
                                           6.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gate_passed, 0);
            assert_eq!(mission_select_gate(&mut m, &cfg, red_hi.as_ptr(), 1, grn_hi.as_ptr(), 1,
                                           7.0, &mut r, &mut g, &mut s, &mut d), 1);
            assert_eq!(m.gates_passed, 2);
        }
    }

    #[test]
    fn tracker_grace_and_confirmation() {
        unsafe {
            let mut t = core::mem::zeroed::<cf_tracker_t>();
            tracker_init(&mut t);
            let det = [100.0, 100.0, 20.0, 20.0, 0.9, 1.0];
            let mut out = [0.0f64; 7];
            assert_eq!(tracker_update(&mut t, det.as_ptr(), 1, 2, 2, out.as_mut_ptr(), 1), 0);
            assert_eq!(tracker_update(&mut t, det.as_ptr(), 1, 2, 2, out.as_mut_ptr(), 1), 1);
            assert_eq!(tracker_update(&mut t, core::ptr::null(), 0, 2, 2, out.as_mut_ptr(), 1), 1);
        }
    }
}
