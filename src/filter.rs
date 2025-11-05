use crate::config::DerivativeFilter;

use super::FloatType;

#[cfg(not(feature = "f64"))]
const PI: FloatType = core::f32::consts::PI;
#[cfg(feature = "f64")]
const PI: FloatType = core::f64::consts::PI;
#[cfg(not(feature = "f64"))]
const TWO_PI: FloatType = core::f32::consts::TAU;
#[cfg(feature = "f64")]
const TWO_PI: FloatType = core::f64::consts::TAU;

#[inline]
fn epsilon() -> FloatType {
    if cfg!(feature = "f64") {
        core::f64::EPSILON as FloatType
    } else {
        core::f32::EPSILON as FloatType
    }
}

#[cfg(feature = "f64")]
#[inline]
fn sin_cos(value: FloatType) -> (FloatType, FloatType) {
    (libm::sin(value), libm::cos(value))
}

#[cfg(not(feature = "f64"))]
#[inline]
fn sin_cos(value: FloatType) -> (FloatType, FloatType) {
    (libm::sinf(value), libm::cosf(value))
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct DerivativeFilterRuntime {
    cfg: DerivativeFilter,
    first_order_state: FloatType,
    first_initialized: bool,
    x1: FloatType,
    x2: FloatType,
    y1: FloatType,
    y2: FloatType,
}

impl DerivativeFilterRuntime {
    pub fn new(cfg: DerivativeFilter) -> Self {
        Self {
            cfg,
            first_order_state: 0.0,
            first_initialized: false,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    pub fn update_cfg(&mut self, cfg: DerivativeFilter) {
        if self.cfg != cfg {
            self.cfg = cfg;
            self.reset();
        }
    }

    pub fn reset(&mut self) {
        self.first_order_state = 0.0;
        self.first_initialized = false;
        self.x1 = 0.0;
        self.x2 = 0.0;
        self.y1 = 0.0;
        self.y2 = 0.0;
    }

    pub fn apply(&mut self, input: FloatType, dt: FloatType) -> FloatType {
        match self.cfg {
            DerivativeFilter::None => input,
            DerivativeFilter::FirstOrder { cutoff_hz } => self.apply_first_order(cutoff_hz, input, dt),
            DerivativeFilter::SecondOrder { cutoff_hz, q } => {
                self.apply_second_order(cutoff_hz, q, input, dt)
            }
            DerivativeFilter::Notch { center_hz, q } => self.apply_notch(center_hz, q, input, dt),
        }
    }

    fn apply_first_order(&mut self, cutoff_hz: FloatType, input: FloatType, dt: FloatType) -> FloatType {
        if !cutoff_hz.is_finite() || cutoff_hz <= 0.0 || !dt.is_finite() || dt <= 0.0 {
            self.first_order_state = input;
            self.first_initialized = true;
            return input;
        }
        let rc = 1.0 / (TWO_PI * cutoff_hz);
        let alpha = dt / (rc + dt);
        if !self.first_initialized {
            self.first_order_state = input;
            self.first_initialized = true;
        } else {
            self.first_order_state += alpha * (input - self.first_order_state);
        }
        self.first_order_state
    }

    fn apply_second_order(
        &mut self,
        cutoff_hz: FloatType,
        q: FloatType,
        input: FloatType,
        dt: FloatType,
    ) -> FloatType {
        if !cutoff_hz.is_finite() || cutoff_hz <= 0.0 || !dt.is_finite() || dt <= 0.0 {
            return input;
        }
        let fs = 1.0 / dt;
        if !fs.is_finite() || fs <= 0.0 {
            return input;
        }
        let mut w0 = 2.0 * PI * (cutoff_hz / fs);
        if !w0.is_finite() || w0 <= 0.0 {
            return input;
        }
        let max_w0 = PI - 1e-4;
        if w0 > max_w0 {
            w0 = max_w0;
        }
        let q = if q.is_finite() && q > 0.0 { q } else { 0.707 };
        let (sin_w0, cos_w0) = sin_cos(w0);
        let alpha = sin_w0 / (2.0 * q);

        let mut b0 = (1.0 - cos_w0) / 2.0;
        let mut b1 = 1.0 - cos_w0;
        let mut b2 = (1.0 - cos_w0) / 2.0;
        let a0: FloatType = 1.0 + alpha;
        let mut a1 = -2.0 * cos_w0;
        let mut a2 = 1.0 - alpha;

        if a0.abs() < epsilon() {
            return input;
        }
        b0 /= a0;
        b1 /= a0;
        b2 /= a0;
        a1 /= a0;
        a2 /= a0;

        self.apply_biquad(b0, b1, b2, a1, a2, input)
    }

    fn apply_notch(
        &mut self,
        center_hz: FloatType,
        q: FloatType,
        input: FloatType,
        dt: FloatType,
    ) -> FloatType {
        if !center_hz.is_finite() || center_hz <= 0.0 || !dt.is_finite() || dt <= 0.0 {
            return input;
        }
        let fs = 1.0 / dt;
        if !fs.is_finite() || fs <= 0.0 {
            return input;
        }
        let mut w0 = 2.0 * PI * (center_hz / fs);
        if !w0.is_finite() || w0 <= 0.0 {
            return input;
        }
        let max_w0 = PI - 1e-4;
        if w0 > max_w0 {
            w0 = max_w0;
        }
        let q = if q.is_finite() && q > 0.0 { q } else { 5.0 };
        let (sin_w0, cos_w0) = sin_cos(w0);
        let alpha = sin_w0 / (2.0 * q);

        let mut b0 = 1.0;
        let mut b1 = -2.0 * cos_w0;
        let mut b2 = 1.0;
        let a0: FloatType = 1.0 + alpha;
        let mut a1 = -2.0 * cos_w0;
        let mut a2 = 1.0 - alpha;

        if a0.abs() < epsilon() {
            return input;
        }
        b0 /= a0;
        b1 /= a0;
        b2 /= a0;
        a1 /= a0;
        a2 /= a0;

        self.apply_biquad(b0, b1, b2, a1, a2, input)
    }

    fn apply_biquad(
        &mut self,
        b0: FloatType,
        b1: FloatType,
        b2: FloatType,
        a1: FloatType,
        a2: FloatType,
        input: FloatType,
    ) -> FloatType {
        let output = b0 * input + b1 * self.x1 + b2 * self.x2 - a1 * self.y1 - a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = input;
        self.y2 = self.y1;
        self.y1 = output;
        output
    }
}
