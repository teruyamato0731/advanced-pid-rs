//! The `vel_pid` module provides a velocity form PID controller.
//!
//! `VelPid` is a structure that implements the [`PidController`] trait, which provides methods for creating a new controller and updating the controller.
//!
//! # Examples
//!
//! ```rust
//! use advanced_pid::{prelude::*, PidConfig, VelPid};
//!
//! let config = PidConfig::new(1.0, 0.3, 0.1).with_limits(-1.0, 1.0);
//! let mut pid = VelPid::new(config);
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

/// `VelPid` is a structure that implements the [`PidController`] trait.
#[derive(Debug, Clone)]
pub struct VelPid {
    config: PidConfig,
    output: FloatType,
    pre_error: FloatType,
    pre_p_term: FloatType,
    d_term_lpf: FloatType,
    state: PidState,
}

impl Default for VelPid {
    /// Creates a new `VelPid` with the default configuration.
    fn default() -> Self {
        Self::new(PidConfig::default())
    }
}

impl PidController for VelPid {
    /// Creates a new `VelPid` with the specified configuration.
    fn new(config: PidConfig) -> Self {
        Self {
            config,
            output: 0.0,
            pre_error: 0.0,
            pre_p_term: FloatType::NAN,
            d_term_lpf: 0.0,
            state: PidState::default(),
        }
    }

    /// Updates the `VelPid` controller with the specified set point, actual value, and time delta.
    /// Returns the controller output.
    fn update(&mut self, set_point: FloatType, actual: FloatType, dt: FloatType) -> FloatType {
        debug_assert!(dt > 0.0, "dt must be positive");
        let previous_output = self.output;
        let error = set_point - actual;
        let p_term = (error - self.pre_error) / dt;
        let d_term = if self.pre_p_term.is_nan() {
            0.0
        } else {
            (p_term - self.pre_p_term) / dt
        };
        self.d_term_lpf += (d_term - self.d_term_lpf) / 8.0;
        let ki_component = self.config.gain.ki * error;
        let p_contrib = self.config.gain.kp * p_term;
        let d_contrib = self.config.gain.kd * self.d_term_lpf;
        let mut du = p_contrib + ki_component + d_contrib;
        let mut tentative_output = self.output + du * dt;
        let mut clamped_output = tentative_output.clamp(self.config.min, self.config.max);
        let saturated_initial = tentative_output != clamped_output;
        let mut anti_windup_applied = false;
        match self.config.anti_windup {
            AntiWindup::None | AntiWindup::ClampIntegral => {}
            AntiWindup::Conditional => {
                if saturated_initial && ki_component != 0.0 {
                    let delta = tentative_output - clamped_output;
                    if delta * ki_component > 0.0 {
                        du -= ki_component;
                        tentative_output = self.output + du * dt;
                        clamped_output = tentative_output.clamp(self.config.min, self.config.max);
                        anti_windup_applied = true;
                    }
                }
            }
            AntiWindup::BackCalculation { gain } => {
                if dt > 0.0 {
                    du += gain * (clamped_output - tentative_output) / dt;
                    tentative_output = self.output + du * dt;
                    clamped_output = tentative_output.clamp(self.config.min, self.config.max);
                    anti_windup_applied = true;
                }
            }
        }
        let saturated_after_aw = tentative_output != clamped_output;
        let clamped_post_limits =
            clamp_integral(clamped_output, self.config.integral_min, self.config.integral_max);
        let integrator_clamped = clamped_post_limits != clamped_output;
        clamped_output = clamped_post_limits;
        self.pre_error = error;
        self.pre_p_term = p_term;
        self.output = clamped_output;
        self.state = PidState {
            set_point,
            measurement: actual,
            error,
            p_term: p_contrib,
            i_term: ki_component,
            d_term: d_contrib,
            unsaturated_output: tentative_output,
            output: clamped_output,
            saturated: saturated_initial || saturated_after_aw || integrator_clamped,
            integrator: clamped_output,
            derivative_raw: d_term,
            derivative_filtered: self.d_term_lpf,
            delta_output: clamped_output - previous_output,
            dt,
            anti_windup_applied,
        };
        self.output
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
    fn test_vel_pid_p() {
        let gain = crate::PidGain {
            kp: 1.0,
            ki: 0.0,
            kd: 0.0,
        };
        let mut pid = VelPid::new(gain.into());

        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 1.0);
    }

    #[test]
    fn test_vel_pid_i() {
        let gain = crate::PidGain {
            kp: 0.0,
            ki: 1.0,
            kd: 0.0,
        };
        let mut pid = VelPid::new(gain.into());

        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 1.0);
        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 2.0);
        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 3.0);
    }

    #[test]
    fn test_vel_pid_d() {
        let gain = crate::PidGain {
            kp: 0.0,
            ki: 0.0,
            kd: 1.0,
        };
        let mut pid = VelPid::new(gain.into());

        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 0.0);
        let output = pid.update(1.0, 5.0, 1.0);
        assert!(output < 0.0, "d_term: {} must be lesser than 0.0", output);
    }

    #[test]
    fn test_vel_pid_limits() {
        let config = PidConfig::new(1.0, 0.0, 0.0).with_limits(-0.5, 0.5);
        let mut pid = VelPid::new(config);

        let output = pid.update(1.0, 0.0, 1.0);
        assert_eq!(output, 0.5);
        let output = pid.update(-1.0, 0.0, 1.0);
        assert_eq!(output, -0.5);
    }

    #[test]
    fn test_vel_pid_conditional_anti_windup_recovery() {
        let config = PidConfig::new(0.5, 0.8, 0.0)
            .with_limits(-1.0, 1.0)
            .with_anti_windup(AntiWindup::Conditional);
        let mut pid = VelPid::new(config);

        for _ in 0..5 {
            let output = pid.update(5.0, 0.0, 1.0);
            assert!((output - 1.0).abs() < 1e-6);
        }

        let output = pid.update(0.0, 0.0, 1.0);
        assert!(output <= 1e-6, "output should drop after saturation release, got {}", output);
    }
}
