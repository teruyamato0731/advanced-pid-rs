//! The `i_pd` module provides a PID controller where the proportional action is based on the process variable (PV).
//!
//! `Ipd` is a structure that implements the [`PidController`] trait, which provides methods for creating a new controller and updating the controller.
//!
//! # Examples
//!
//! ```rust
//! use advanced_pid::{i_pd::Ipd, PidConfig, PidController};
//!
//! let config = PidConfig::new(1.0, 0.3, 0.1).with_limits(-1.0, 1.0);
//! let mut pid = Ipd::new(config);
//!
//! let target = 1.0;
//! let actual = 0.0;
//! let dt = 1.0;
//!
//! println!("{}", pid.update(target, actual, dt));
//! ```
use crate::{config::AntiWindup, PidState};

use super::FloatType;
use super::PidConfig;
use super::PidController;

/// `Ipd` is a structure that implements the [`PidController`] trait.
#[derive(Debug, Clone)]
pub struct Ipd {
    config: PidConfig,
    i_term: FloatType,
    pre_actual: FloatType,
    state: PidState,
}

impl Default for Ipd {
    /// Creates a new `Ipd` with the default configuration.
    fn default() -> Self {
        Self::new(PidConfig::default())
    }
}

impl PidController for Ipd {
    /// Creates a new `Ipd` with the specified configuration.
    fn new(config: PidConfig) -> Self {
        Self {
            config,
            i_term: 0.0,
            pre_actual: FloatType::NAN,
            state: PidState::default(),
        }
    }

    /// Updates the `Ipd` controller with the specified set point, actual value, and time delta.
    /// Returns the controller output.
    fn update(&mut self, set_point: FloatType, actual: FloatType, dt: FloatType) -> FloatType {
        let previous_output = self.state.output;
        let error = set_point - actual;
        let mut integrator = self.i_term + error * dt;
        integrator = clamp_integral(integrator, self.config.integral_min, self.config.integral_max);
        let d_term = if self.pre_actual.is_nan() || dt == 0.0 {
            0.0
        } else {
            (actual - self.pre_actual) / dt
        };
        let ki = self.config.gain.ki;
        let mut u_unsat = ki * integrator
            - self.config.gain.kp * actual
            - self.config.gain.kd * d_term;
        let mut u_sat = u_unsat.clamp(self.config.min, self.config.max);
        let mut anti_windup_applied = false;
        match self.config.anti_windup {
            AntiWindup::None | AntiWindup::ClampIntegral => {}
            AntiWindup::Conditional => {
                if ki != 0.0 {
                    let delta_i = integrator - self.i_term;
                    if (u_unsat - u_sat) * (ki * delta_i) > 0.0 {
                        integrator = clamp_integral(self.i_term, self.config.integral_min, self.config.integral_max);
                        u_unsat = ki * integrator
                            - self.config.gain.kp * actual
                            - self.config.gain.kd * d_term;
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
                    u_unsat = ki * integrator
                        - self.config.gain.kp * actual
                        - self.config.gain.kd * d_term;
                    u_sat = u_unsat.clamp(self.config.min, self.config.max);
                    anti_windup_applied = true;
                }
            }
        }
        let saturated = u_sat != u_unsat;
        self.i_term = integrator;
        self.pre_actual = actual;
        let p_contrib = -self.config.gain.kp * actual;
        let i_contrib = ki * integrator;
        let d_contrib = -self.config.gain.kd * d_term;
        self.state = PidState {
            set_point,
            measurement: actual,
            error,
            p_term: p_contrib,
            i_term: i_contrib,
            d_term: d_contrib,
            unsaturated_output: u_unsat,
            output: u_sat,
            saturated,
            integrator,
            derivative_raw: d_term,
            derivative_filtered: d_term,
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
    fn test_i_pd_controller_p() {
        let gain = crate::PidGain {
            kp: 1.0,
            ki: 0.0,
            kd: 0.0,
        };
        let mut pid = Ipd::new(gain.into());

        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 0.0);
        let output = pid.update(1.0, 1.0, 1.0);
        assert_eq!(output, -1.0);
    }

    #[test]
    fn test_i_pd_controller_i() {
        let gain = crate::PidGain {
            kp: 0.0,
            ki: 1.0,
            kd: 0.0,
        };
        let mut pid = Ipd::new(gain.into());

        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 1.0);
        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 2.0);
        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 3.0);
    }

    #[test]
    fn test_i_pd_controller_d() {
        let gain = crate::PidGain {
            kp: 0.0,
            ki: 0.0,
            kd: 1.0,
        };
        let mut pid = Ipd::new(gain.into());

        let output = pid.update(0.0, 0.0, 1.0);
        assert_eq!(output, 0.0);
        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 0.0);
        let output = pid.update(1.0, 1.0, 1.0);
        assert_eq!(output, -1.0);
    }

    #[test]
    fn test_i_pd_conditional_anti_windup_recovery() {
        let config = PidConfig::new(0.2, 1.0, 0.0)
            .with_limits(-1.0, 1.0)
            .with_anti_windup(AntiWindup::Conditional);
        let mut pid = Ipd::new(config);

        for _ in 0..5 {
            let output = pid.update(5.0, -10.0, 1.0);
            assert!((output - 1.0).abs() < 1e-6);
        }

        let output = pid.update(0.0, 0.0, 1.0);
        assert!(output.abs() < 1e-6, "output should recover without windup, got {}", output);
    }
}
