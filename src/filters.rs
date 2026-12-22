//! The IIR filters explorepy's impedance measurement runs on, ported from
//! SciPy: `butter` (via `buttap`, the `lp2*_zpk` transforms, `bilinear_zpk`
//! and `zpk2tf`) and `lfilter` with carried state. Frequencies are normalised
//! to Nyquist, as in `scipy.signal.butter` without `fs`.

use std::f64::consts::PI;
use std::ops::{Add, Div, Mul, Neg, Sub};

#[derive(Debug, Clone, Copy, PartialEq)]
struct C {
    re: f64,
    im: f64,
}

impl C {
    const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }
    fn real(re: f64) -> Self {
        Self::new(re, 0.0)
    }
    /// The principal square root, as NumPy's.
    fn sqrt(self) -> Self {
        let r = self.re.hypot(self.im);
        let re = ((r + self.re) / 2.0).sqrt();
        let im = ((r - self.re) / 2.0).sqrt().copysign(self.im);
        Self::new(re, im)
    }
}

impl Add for C {
    type Output = C;
    fn add(self, o: C) -> C {
        C::new(self.re + o.re, self.im + o.im)
    }
}
impl Sub for C {
    type Output = C;
    fn sub(self, o: C) -> C {
        C::new(self.re - o.re, self.im - o.im)
    }
}
impl Mul for C {
    type Output = C;
    fn mul(self, o: C) -> C {
        C::new(
            self.re * o.re - self.im * o.im,
            self.re * o.im + self.im * o.re,
        )
    }
}
impl Div for C {
    type Output = C;
    fn div(self, o: C) -> C {
        let d = o.re * o.re + o.im * o.im;
        C::new(
            (self.re * o.re + self.im * o.im) / d,
            (self.im * o.re - self.re * o.im) / d,
        )
    }
}
impl Neg for C {
    type Output = C;
    fn neg(self) -> C {
        C::new(-self.re, -self.im)
    }
}

fn prod(v: &[C]) -> C {
    v.iter().fold(C::real(1.0), |acc, &x| acc * x)
}

/// `numpy.poly`: the monic polynomial with these roots, highest power first,
/// real part kept (the roots come in conjugate pairs).
fn poly(roots: &[C]) -> Vec<f64> {
    let mut c = vec![C::real(1.0)];
    for &r in roots {
        let mut next = vec![C::real(0.0); c.len() + 1];
        for (i, &ci) in c.iter().enumerate() {
            next[i] = next[i] + ci;
            next[i + 1] = next[i + 1] - ci * r;
        }
        c = next;
    }
    c.into_iter().map(|x| x.re).collect()
}

/// The filter's band.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Band {
    Lowpass(f64),
    Highpass(f64),
    Bandpass(f64, f64),
    Bandstop(f64, f64),
}

/// `scipy.signal.butter(order, Wn, btype)`: `(b, a)`, with `Wn` in units of
/// Nyquist.
pub fn butter(order: usize, band: Band) -> (Vec<f64>, Vec<f64>) {
    // buttap
    let n = order as i32;
    let z: Vec<C> = Vec::new();
    let p: Vec<C> = (0..order)
        .map(|i| {
            let m = f64::from(-n + 1 + 2 * i as i32);
            let theta = PI * m / (2.0 * f64::from(n));
            // -exp(j*theta)
            -C::new(theta.cos(), theta.sin())
        })
        .collect();
    let k = 1.0;
    // Pre-warp for the bilinear transform at fs = 2.
    let fs = 2.0;
    let warp = |w: f64| 2.0 * fs * (PI * w / fs).tan();
    let (z, p, k) = match band {
        Band::Lowpass(w) => lp2lp(&z, &p, k, warp(w)),
        Band::Highpass(w) => lp2hp(&z, &p, k, warp(w)),
        Band::Bandpass(lo, hi) => {
            let (lo, hi) = (warp(lo), warp(hi));
            lp2bp(&z, &p, k, (lo * hi).sqrt(), hi - lo)
        }
        Band::Bandstop(lo, hi) => {
            let (lo, hi) = (warp(lo), warp(hi));
            lp2bs(&z, &p, k, (lo * hi).sqrt(), hi - lo)
        }
    };
    let (z, p, k) = bilinear(&z, &p, k, fs);
    let b = poly(&z).into_iter().map(|c| c * k).collect();
    (b, poly(&p))
}

type Zpk = (Vec<C>, Vec<C>, f64);

fn lp2lp(z: &[C], p: &[C], k: f64, wo: f64) -> Zpk {
    let degree = p.len() - z.len();
    let s = C::real(wo);
    (
        z.iter().map(|&x| x * s).collect(),
        p.iter().map(|&x| x * s).collect(),
        k * wo.powi(degree as i32),
    )
}

fn lp2hp(z: &[C], p: &[C], k: f64, wo: f64) -> Zpk {
    let degree = p.len() - z.len();
    let s = C::real(wo);
    let mut zh: Vec<C> = z.iter().map(|&x| s / x).collect();
    let ph = p.iter().map(|&x| s / x).collect();
    zh.extend(std::iter::repeat_n(C::real(0.0), degree));
    let neg = |v: &[C]| v.iter().map(|&x| -x).collect::<Vec<_>>();
    let kh = k * (prod(&neg(z)) / prod(&neg(p))).re;
    (zh, ph, kh)
}

fn lp2bp(z: &[C], p: &[C], k: f64, wo: f64, bw: f64) -> Zpk {
    let degree = p.len() - z.len();
    let half = C::real(bw / 2.0);
    let wo2 = C::real(wo * wo);
    let split = |v: &[C]| {
        let lp: Vec<C> = v.iter().map(|&x| x * half).collect();
        let mut out: Vec<C> = lp.iter().map(|&x| x + (x * x - wo2).sqrt()).collect();
        out.extend(lp.iter().map(|&x| x - (x * x - wo2).sqrt()));
        out
    };
    let mut zb = split(z);
    zb.extend(std::iter::repeat_n(C::real(0.0), degree));
    (zb, split(p), k * bw.powi(degree as i32))
}

fn lp2bs(z: &[C], p: &[C], k: f64, wo: f64, bw: f64) -> Zpk {
    let degree = p.len() - z.len();
    let half = C::real(bw / 2.0);
    let wo2 = C::real(wo * wo);
    let split = |v: &[C]| {
        let hp: Vec<C> = v.iter().map(|&x| half / x).collect();
        let mut out: Vec<C> = hp.iter().map(|&x| x + (x * x - wo2).sqrt()).collect();
        out.extend(hp.iter().map(|&x| x - (x * x - wo2).sqrt()));
        out
    };
    let mut zb = split(z);
    zb.extend(std::iter::repeat_n(C::new(0.0, wo), degree));
    zb.extend(std::iter::repeat_n(C::new(0.0, -wo), degree));
    let neg = |v: &[C]| v.iter().map(|&x| -x).collect::<Vec<_>>();
    let kb = k * (prod(&neg(z)) / prod(&neg(p))).re;
    (zb, split(p), kb)
}

fn bilinear(z: &[C], p: &[C], k: f64, fs: f64) -> Zpk {
    let degree = p.len() - z.len();
    let fs2 = C::real(2.0 * fs);
    let mut zz: Vec<C> = z.iter().map(|&x| (fs2 + x) / (fs2 - x)).collect();
    let pz = p.iter().map(|&x| (fs2 + x) / (fs2 - x)).collect();
    zz.extend(std::iter::repeat_n(C::real(-1.0), degree));
    let num = prod(&z.iter().map(|&x| fs2 - x).collect::<Vec<_>>());
    let den = prod(&p.iter().map(|&x| fs2 - x).collect::<Vec<_>>());
    (zz, pz, k * (num / den).re)
}

/// A filter with its state, per channel, as explorepy's `ExGFilter`: each
/// [`Filter::apply`] continues where the previous one ended (`lfilter` with
/// `zi`, starting from zeros).
#[derive(Debug, Clone)]
pub struct Filter {
    b: Vec<f64>,
    a: Vec<f64>,
    zi: Vec<Vec<f64>>,
}

impl Filter {
    pub fn new(b: Vec<f64>, a: Vec<f64>, channels: usize) -> Self {
        let n = b.len().max(a.len()) - 1;
        Self {
            b,
            a,
            zi: vec![vec![0.0; n]; channels],
        }
    }

    /// `butter(order, band)` for `channels` channels.
    pub fn butter(order: usize, band: Band, channels: usize) -> Self {
        let (b, a) = butter(order, band);
        Self::new(b, a, channels)
    }

    pub fn coefficients(&self) -> (&[f64], &[f64]) {
        (&self.b, &self.a)
    }

    /// Filters `data` (one row per channel) and returns the result, keeping
    /// the state for the next call.
    pub fn apply(&mut self, data: &[Vec<f64>]) -> Vec<Vec<f64>> {
        let n = self.zi.first().map_or(0, Vec::len);
        let len = n + 1;
        let a0 = self.a[0];
        let b: Vec<f64> = (0..len)
            .map(|i| self.b.get(i).copied().unwrap_or(0.0) / a0)
            .collect();
        let a: Vec<f64> = (0..len)
            .map(|i| self.a.get(i).copied().unwrap_or(0.0) / a0)
            .collect();
        data.iter()
            .zip(self.zi.iter_mut())
            .map(|(x, z)| {
                x.iter()
                    .map(|&xn| {
                        // Direct form II transposed, as lfilter.
                        let y = b[0] * xn + z.first().copied().unwrap_or(0.0);
                        for i in 0..n {
                            let next = if i + 1 < n { z[i + 1] } else { 0.0 };
                            z[i] = b[i + 1] * xn + next - a[i + 1] * y;
                        }
                        y
                    })
                    .collect()
            })
            .collect()
    }
}

/// `scipy.signal.iirnotch(w0, q, fs)`: `(b, a)`.
pub fn iirnotch(w0: f64, q: f64, fs: f64) -> (Vec<f64>, Vec<f64>) {
    let w0 = 2.0 * w0 / fs;
    let bw = w0 / q * PI;
    let w0 = w0 * PI;
    let gain = 1.0 / (1.0 + (bw / 2.0).tan());
    let b = vec![gain, -2.0 * gain * w0.cos(), gain];
    let a = vec![1.0, -2.0 * gain * w0.cos(), 2.0 * gain - 1.0];
    (b, a)
}

/// `scipy.signal.lfilter_zi(b, a)`: the state for a step response's steady
/// state (scale it by the input's first value).
pub fn lfilter_zi(b: &[f64], a: &[f64]) -> Vec<f64> {
    let n = a.len().max(b.len());
    let a0 = a[0];
    let pad = |v: &[f64]| {
        (0..n)
            .map(|i| v.get(i).copied().unwrap_or(0.0) / a0)
            .collect::<Vec<f64>>()
    };
    let (a, b) = (pad(a), pad(b));
    let m = n - 1;
    if m == 0 {
        return Vec::new();
    }
    // I - companion(a).T, with companion's first row -a[1:], ones below.
    let mut mat = vec![vec![0.0; m]; m];
    for (i, row) in mat.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            let companion_t = if j == 0 {
                -a[i + 1]
            } else if i + 1 == j {
                1.0
            } else {
                0.0
            };
            *cell = f64::from(u8::from(i == j)) - companion_t;
        }
    }
    let mut rhs: Vec<f64> = (0..m).map(|i| b[i + 1] - a[i + 1] * b[0]).collect();
    // Gaussian elimination with partial pivoting.
    for col in 0..m {
        let piv = (col..m)
            .max_by(|&x, &y| mat[x][col].abs().total_cmp(&mat[y][col].abs()))
            .expect("rows");
        mat.swap(col, piv);
        rhs.swap(col, piv);
        for row in col + 1..m {
            let f = mat[row][col] / mat[col][col];
            for k in col..m {
                mat[row][k] -= f * mat[col][k];
            }
            rhs[row] -= f * rhs[col];
        }
    }
    let mut zi = vec![0.0; m];
    for i in (0..m).rev() {
        let s: f64 = (i + 1..m).map(|k| mat[i][k] * zi[k]).sum();
        zi[i] = (rhs[i] - s) / mat[i][i];
    }
    zi
}

/// explorepy's filter types.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FilterType {
    Lowpass(f64),
    Highpass(f64),
    Bandpass(f64, f64),
    /// A power-line notch (`iirnotch`, Q = 30).
    Notch(f64),
    /// The impedance-mode notch: a 5th-order Butterworth band stop ±2 Hz.
    NotchImp(f64),
}

/// explorepy's `ExGFilter`: a filter for a stream, with its coefficient
/// rules (order 2 from 1 kHz up, cut-offs clamped into the valid band) and
/// its state, which [`ExgFilter::reset`] re-seeds from the next sample.
#[derive(Debug, Clone)]
pub struct ExgFilter {
    pub kind: FilterType,
    pub s_rate: f64,
    filter: Filter,
    reseed: bool,
}

impl ExgFilter {
    pub fn new(kind: FilterType, s_rate: f64, channels: usize) -> Self {
        let order = if s_rate >= 1000.0 { 2 } else { 5 };
        let nyq = s_rate / 2.0;
        let clamp_low = |lc: f64| {
            if lc <= 0.003 {
                log::warn!("Transient band for low cutoff frequency is too narrow. Low cutoff frequency is set to {:.2} Hz", 0.003 * nyq);
                0.003
            } else {
                lc
            }
        };
        let clamp_high = |hc: f64| {
            if hc >= 1.0 {
                log::error!("High cutoff frequency cannot be larger than or equal to the nyquist frequency. Setting the high cutoff frequency to {:.1} Hz!", nyq - 1.0);
                (nyq - 1.0) / nyq
            } else {
                hc
            }
        };
        let (b, a) = match kind {
            FilterType::Lowpass(f) => butter(order, Band::Lowpass(clamp_high(f / nyq))),
            FilterType::Highpass(f) => butter(order, Band::Highpass(clamp_low(f / nyq))),
            FilterType::Bandpass(lo, hi) => {
                let (lo, hi) = if lo >= hi {
                    log::error!("High cutoff frequency must be larger than low cutoff frequency. Applying a bandpass filter with [1, 40]Hz frequency band instead. ");
                    (1.0, 40.0)
                } else {
                    (lo, hi)
                };
                butter(
                    order,
                    Band::Bandpass(clamp_low(lo / nyq), clamp_high(hi / nyq)),
                )
            }
            FilterType::Notch(f) => iirnotch(f, 30.0, nyq * 2.0),
            FilterType::NotchImp(f) => butter(5, Band::Bandstop((f - 2.0) / nyq, (f + 2.0) / nyq)),
        };
        Self {
            kind,
            s_rate,
            filter: Filter::new(b, a, channels),
            reseed: false,
        }
    }

    pub fn channels(&self) -> usize {
        self.filter.zi.len()
    }

    /// Drops the state; the next sample seeds it as a steady state.
    pub fn reset(&mut self) {
        self.reseed = true;
    }

    /// The same filter for another rate (`rebuild_filters`), reset.
    pub fn rebuilt(&self, s_rate: f64) -> Self {
        let mut f = Self::new(self.kind, s_rate, self.channels());
        f.reset();
        f
    }

    pub fn apply(&mut self, data: &[Vec<f64>]) -> Vec<Vec<f64>> {
        if self.reseed && data.first().is_some_and(|r| !r.is_empty()) {
            let zi = lfilter_zi(&self.filter.b, &self.filter.a);
            for (state, row) in self.filter.zi.iter_mut().zip(data) {
                *state = zi.iter().map(|z| z * row[0]).collect();
            }
            self.reseed = false;
        }
        self.filter.apply(data)
    }
}

/// Peak to peak per row (`numpy.ptp(axis=1)`).
pub fn ptp(data: &[Vec<f64>]) -> Vec<f64> {
    data.iter()
        .map(|r| {
            let max = r.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let min = r.iter().copied().fold(f64::INFINITY, f64::min);
            max - min
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: &[f64], b: &[f64], tol: f64) {
        assert_eq!(a.len(), b.len());
        for (x, y) in a.iter().zip(b) {
            assert!((x - y).abs() <= tol * y.abs().max(1.0), "{a:?}\n!=\n{b:?}");
        }
    }

    // References from SciPy 1.17.1:
    // butter(5, [61/125, 64/125], btype='band') and
    // iirfilter(5, [48/125, 52/125], btype='bandstop', ftype='butter').
    include!("filters_reference.rs");

    #[test]
    fn butter_matches_scipy() {
        let (b, a) = butter(5, Band::Bandpass(61.0 / 125.0, 64.0 / 125.0));
        close(&b, BP_B, 1e-9);
        close(&a, BP_A, 1e-9);
        let (b, a) = butter(5, Band::Bandstop(48.0 / 125.0, 52.0 / 125.0));
        close(&b, BS_B, 1e-9);
        close(&a, BS_A, 1e-9);
        let (b, a) = butter(4, Band::Lowpass(0.2));
        close(&b, LP_B, 1e-9);
        close(&a, LP_A, 1e-9);
        let (b, a) = butter(3, Band::Highpass(0.1));
        close(&b, HP_B, 1e-9);
        close(&a, HP_A, 1e-9);
    }

    #[test]
    fn notch_zi_and_explore_filters() {
        let (b, a) = iirnotch(50.0, 30.0, 250.0);
        close(&b, NOTCH_B, 1e-12);
        close(&a, NOTCH_A, 1e-12);
        close(&lfilter_zi(BP_B, BP_A), ZI_BP, 1e-8);
        close(&lfilter_zi(NOTCH_B, NOTCH_A), ZI_NOTCH, 1e-10);
        // Order 2 at 1 kHz.
        let f = ExgFilter::new(FilterType::Bandpass(1.0, 40.0), 1000.0, 2);
        close(&f.filter.b, BP2_B, 1e-9);
        close(&f.filter.a, BP2_A, 1e-9);
        // A reset filter starts from a steady state: a constant passes a low pass unchanged.
        let mut lp = ExgFilter::new(FilterType::Lowpass(30.0), 250.0, 1);
        lp.reset();
        let y = lp.apply(&[vec![5.0; 10]]);
        assert!(y[0].iter().all(|v| (v - 5.0).abs() < 1e-9), "{y:?}");
    }

    #[test]
    fn lfilter_matches_scipy_across_calls() {
        let mut f = Filter::new(BP_B.to_vec(), BP_A.to_vec(), 1);
        let x: Vec<f64> = (0..32).map(|i| ((i * 7 % 11) as f64) - 5.0).collect();
        let mut y = f.apply(&[x[..16].to_vec()]).remove(0);
        y.extend(f.apply(&[x[16..].to_vec()]).remove(0));
        close(&y, LFILTER_Y, 1e-9);
    }
}
