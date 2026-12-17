use serde;

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct BlimpAlgoConfig {
    /// [K]
    pub temperature: f64,
    /// Sea level [Pa]
    pub base_pressure: f64,
    pub attitude_pid: PidConfig<f64>,
    pub altitude_pid: PidConfig<f64>,
    pub pitch_pid: PidConfig<f64>,
    pub roll_pid: PidConfig<f64>,
    /// In Atti/AltiAtti modes, the rotation rate at max stick position [rad/s]
    pub attitude_setpoint_rate: f64,
    /// In AltiAtti mode, the climb/descent rate at max stick position [m/s]
    pub altitude_setpoint_rate: f64,
    /// In Atti/AltiAtti modes, what pitch should we aim at, typically 0
    pub pitch_setpoint: f64,
    /// In Atti/AltiAtti modes, what roll should we aim at, typically 0
    pub roll_setpoint: f64,
    /// When turned on, the navigation lights blinking frequency [Hz]
    pub nav_lights_freq: f32,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PidConfig<T> {
    pub k_p: T,
    pub k_i: T,
    pub k_d: T,
}
