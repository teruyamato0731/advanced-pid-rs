//! The `pi_d` module provides a PID controller where the derivative action is based on the process variable (PV).
//!
//! `PiD` is a structure that implements the [`PidController`] trait, which provides methods for creating a new controller and updating the controller.
//!
//! # Examples
//!
//! ```rust
//! use advanced_pid::{prelude::*, PiD, PidConfig};
//!
//! let config = PidConfig::new(1.0, 0.3, 0.1).with_limits(-1.0, 1.0);
//! let mut pid = PiD::new(config);
//!
//! let target = 1.0;
//! let actual = 0.0;
//! let dt = 1.0;
//!
//! println!("{}", pid.update(target, actual, dt));
//! ```
use crate::{config::AntiWindup, filter::DerivativeFilterRuntime, PidState};

use super::FloatType;
use super::PidConfig;
use super::PidController;

/// `PiD` is a structure that implements the [`PidController`] trait.
#[derive(Debug, Clone)]
pub struct PiD {
    config: PidConfig,
    i_term: FloatType,
    pre_actual: FloatType,
    state: PidState,
    derivative_filter: DerivativeFilterRuntime,
}

impl Default for PiD {
    /// Creates a new `PiD` with the default configuration.
    fn default() -> Self {
        Self::new(PidConfig::default())
    }
}

impl PidController for PiD {
    /// Creates a new `PiD` with the specified configuration.
    fn new(config: PidConfig) -> Self {
        let filter_cfg = config.derivative_filter;
        Self {
            config,
            i_term: 0.0,
            pre_actual: FloatType::NAN,
            state: PidState::default(),
            derivative_filter: DerivativeFilterRuntime::new(filter_cfg),
        }
    }

    /// Updates the `PiD` controller with the specified set point, actual value, and time delta.
    /// Returns the controller output.
    fn update(&mut self, set_point: FloatType, actual: FloatType, dt: FloatType) -> FloatType {
        let previous_output = self.state.output;
        self.derivative_filter
            .update_cfg(self.config.derivative_filter);
        let error = set_point - actual;
        let mut integrator = self.i_term + error * dt;
        integrator = clamp_integral(integrator, self.config.integral_min, self.config.integral_max);
        let d_raw = if self.pre_actual.is_nan() || dt == 0.0 {
            0.0
        } else {
            (actual - self.pre_actual) / dt
        };
        let d_filt = self.derivative_filter.apply(d_raw, dt);
        let p_contrib = self.config.gain.kp * error;
        let ki = self.config.gain.ki;
        let kd = self.config.gain.kd;
        let mut u_unsat = p_contrib + ki * integrator - kd * d_filt;
        let mut u_sat = u_unsat.clamp(self.config.min, self.config.max);
        let mut anti_windup_applied = false;
        match self.config.anti_windup {
            AntiWindup::None | AntiWindup::ClampIntegral => {}
            AntiWindup::Conditional => {
                if ki != 0.0 {
                    let delta_i = integrator - self.i_term;
                    if (u_unsat - u_sat) * (ki * delta_i) > 0.0 {
                        integrator = clamp_integral(self.i_term, self.config.integral_min, self.config.integral_max);
                        u_unsat = p_contrib + ki * integrator - kd * d_filt;
                        u_sat = u_unsat.clamp(self.config.min, self.config.max);
                        anti_windup_applied = true;
                    }
                }
            }
            AntiWindup::BackCalculation { gain } => {
                if ki != 0.0 && dt > 0.0 {
                    let correction = gain * (u_sat - u_unsat) / ki;
                    integrator = clamp_integral(
                        integrator + correction * dt,
                        self.config.integral_min,
                        self.config.integral_max,
                    );
                    u_unsat = p_contrib + ki * integrator - kd * d_filt;
                    u_sat = u_unsat.clamp(self.config.min, self.config.max);
                    anti_windup_applied = true;
                }
            }
        }
        let saturated = u_sat != u_unsat;
        self.i_term = integrator;
        self.pre_actual = actual;
        self.state = PidState {
            set_point,
            measurement: actual,
            error,
            p_term: p_contrib,
            i_term: ki * integrator,
            d_term: -kd * d_filt,
            unsaturated_output: u_unsat,
            output: u_sat,
            saturated,
            integrator,
            derivative_raw: d_raw,
            derivative_filtered: d_filt,
            delta_output: u_sat - previous_output,
            dt,
            anti_windup_applied,
        };
        u_sat
    }

    fn state(&self) -> PidState {
        self.state
    }
}

fn clamp_integral(value: FloatType, min: FloatType, max: FloatType) -> FloatType {
    if min <= max {
        value.clamp(min, max)
    } else {
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::AntiWindup;

    #[test]
    fn test_pi_d_controller_p() {
        let gain = crate::PidGain {
            kp: 1.0,
            ki: 0.0,
            kd: 0.0,
        };
        let mut pid = PiD::new(gain.into());

        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 1.0);
    }

    #[test]
    fn test_pi_d_controller_i() {
        let gain = crate::PidGain {
            kp: 0.0,
            ki: 1.0,
            kd: 0.0,
        };
        let mut pid = PiD::new(gain.into());

        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 1.0);
        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 2.0);
        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 3.0);
    }

    #[test]
    fn test_pi_d_controller_d() {
        let gain = crate::PidGain {
            kp: 0.0,
            ki: 0.0,
            kd: 1.0,
        };
        let mut pid = PiD::new(gain.into());

        let output = pid.update(0.0, 0.0, 1.0);
        assert_eq!(output, 0.0);
        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 0.0);
        let output = pid.update(1.0, 1.0, 1.0);
        assert_eq!(output, -1.0);
    }

    #[test]
    fn test_pi_d_derivative_filter() {
        let config = PidConfig::new(0.0, 0.0, 1.0).with_derivative_filter_hz(10.0);
        let mut pid = PiD::new(config);
        let _ = pid.update(0.0, 0.0, 0.1);
        let _ = pid.update(0.0, 1.0, 0.1);
        let state = pid.state();
        assert!(state.derivative_filtered.abs() < state.derivative_raw.abs());
    }

    #[test]
    fn test_pi_d_conditional_anti_windup_recovery() {
        let config = PidConfig::new(0.2, 1.0, 0.0)
            .with_limits(-1.0, 1.0)
            .with_anti_windup(AntiWindup::Conditional);
        let mut pid = PiD::new(config);

        for _ in 0..5 {
            let output = pid.update(5.0, 0.0, 1.0);
            assert!((output - 1.0).abs() < 1e-6);
        }

        let output = pid.update(0.0, 0.0, 1.0);
        assert!(output.abs() < 1e-6, "output should recover without windup, got {}", output);
    }
}
