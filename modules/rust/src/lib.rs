//! asv-core — C-ABI compatible Rust implementation of core control & math.
#![allow(unsafe_code)]
#![allow(non_snake_case)]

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
