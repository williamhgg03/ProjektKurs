// Small fixed-size matrices for the model, the LQR design (f64) and the Kalman filter (f32).
// No heap, no dependencies: sizes are const generics, so a dimension mistake is a compile error.
//
// Pure, no crate imports (host-tested through host_tests/controller.rs).

use std::ops::{Add, AddAssign, Div, Index, IndexMut, Mul, Neg, Sub, SubAssign};

/// The number types a matrix can hold.
pub trait Scalar:
    Copy
    + PartialOrd
    + std::fmt::Debug
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
    + AddAssign
    + SubAssign
{
    const ZERO: Self;
    const ONE: Self;
    fn abs(self) -> Self;
    fn from_f64(v: f64) -> Self;
    fn to_f64(self) -> f64;
}

impl Scalar for f32 {
    const ZERO: Self = 0.0;
    const ONE: Self = 1.0;
    fn abs(self) -> Self {
        f32::abs(self)
    }
    fn from_f64(v: f64) -> Self {
        v as f32
    }
    fn to_f64(self) -> f64 {
        self as f64
    }
}

impl Scalar for f64 {
    const ZERO: Self = 0.0;
    const ONE: Self = 1.0;
    fn abs(self) -> Self {
        f64::abs(self)
    }
    fn from_f64(v: f64) -> Self {
        v
    }
    fn to_f64(self) -> f64 {
        self
    }
}

/// R x C matrix, row major. A column vector is `Mat<N, 1, T>`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat<const R: usize, const C: usize, T = f64>(pub [[T; C]; R]);

impl<const R: usize, const C: usize, T: Scalar> Mat<R, C, T> {
    pub const fn from_rows(rows: [[T; C]; R]) -> Self {
        Self(rows)
    }

    pub fn zeros() -> Self {
        Self([[T::ZERO; C]; R])
    }

    pub fn transpose(&self) -> Mat<C, R, T> {
        let mut t = Mat::<C, R, T>::zeros();
        for r in 0..R {
            for c in 0..C {
                t.0[c][r] = self.0[r][c];
            }
        }
        t
    }

    pub fn scale(&self, k: T) -> Self {
        let mut m = *self;
        for row in &mut m.0 {
            for v in row {
                *v = *v * k;
            }
        }
        m
    }

    /// Largest absolute row sum (the infinity norm).
    pub fn norm_inf(&self) -> T {
        let mut best = T::ZERO;
        for row in &self.0 {
            let mut sum = T::ZERO;
            for v in row {
                sum += v.abs();
            }
            if sum > best {
                best = sum;
            }
        }
        best
    }

    pub fn cast<U: Scalar>(&self) -> Mat<R, C, U> {
        let mut m = Mat::<R, C, U>::zeros();
        for r in 0..R {
            for c in 0..C {
                m.0[r][c] = U::from_f64(self.0[r][c].to_f64());
            }
        }
        m
    }

    pub fn is_finite(&self) -> bool {
        self.0.iter().flatten().all(|v| v.to_f64().is_finite())
    }

    /// Copy `block` into this matrix with its top-left corner at (`r0`, `c0`).
    pub fn set_block<const BR: usize, const BC: usize>(
        &mut self,
        r0: usize,
        c0: usize,
        block: &Mat<BR, BC, T>,
    ) {
        for r in 0..BR {
            for c in 0..BC {
                self.0[r0 + r][c0 + c] = block.0[r][c];
            }
        }
    }

    /// The BR x BC block with its top-left corner at (`r0`, `c0`).
    pub fn block<const BR: usize, const BC: usize>(&self, r0: usize, c0: usize) -> Mat<BR, BC, T> {
        let mut b = Mat::<BR, BC, T>::zeros();
        for r in 0..BR {
            for c in 0..BC {
                b.0[r][c] = self.0[r0 + r][c0 + c];
            }
        }
        b
    }
}

impl<const N: usize, T: Scalar> Mat<N, N, T> {
    pub fn identity() -> Self {
        let mut m = Self::zeros();
        for i in 0..N {
            m.0[i][i] = T::ONE;
        }
        m
    }

    pub fn diag(d: [T; N]) -> Self {
        let mut m = Self::zeros();
        for i in 0..N {
            m.0[i][i] = d[i];
        }
        m
    }

    /// Average with the transpose, to remove rounding asymmetry from a covariance.
    pub fn symmetrize(&mut self) {
        let half = T::from_f64(0.5);
        for r in 0..N {
            for c in r + 1..N {
                let v = (self.0[r][c] + self.0[c][r]) * half;
                self.0[r][c] = v;
                self.0[c][r] = v;
            }
        }
    }

    /// Gauss-Jordan elimination with partial pivoting. None if (numerically) singular.
    pub fn inverse(&self) -> Option<Self> {
        let mut a = *self;
        let mut inv = Self::identity();
        let scale = self.norm_inf().to_f64().max(f64::MIN_POSITIVE);
        for col in 0..N {
            let pivot = (col..N)
                .max_by(|&i, &j| {
                    a.0[i][col]
                        .abs()
                        .partial_cmp(&a.0[j][col].abs())
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .unwrap();
            if a.0[pivot][col].abs().to_f64() <= scale * 1e-12 {
                return None;
            }
            a.0.swap(col, pivot);
            inv.0.swap(col, pivot);

            let p = a.0[col][col];
            for c in 0..N {
                a.0[col][c] = a.0[col][c] / p;
                inv.0[col][c] = inv.0[col][c] / p;
            }
            for r in 0..N {
                if r != col {
                    let f = a.0[r][col];
                    if f != T::ZERO {
                        for c in 0..N {
                            let (ac, ic) = (a.0[col][c], inv.0[col][c]);
                            a.0[r][c] -= f * ac;
                            inv.0[r][c] -= f * ic;
                        }
                    }
                }
            }
        }
        inv.is_finite().then_some(inv)
    }

    /// Matrix exponential by scaling and squaring of a Taylor series.
    pub fn expm(&self) -> Self {
        // Scale so the series converges fast, then square back up
        let mut squarings = 0;
        let mut norm = self.norm_inf().to_f64();
        while norm > 0.5 {
            norm /= 2.0;
            squarings += 1;
        }
        let a = self.scale(T::from_f64(0.5f64.powi(squarings)));

        let mut sum = Self::identity();
        let mut term = Self::identity();
        for k in 1..=18 {
            term = (term * a).scale(T::from_f64(1.0 / k as f64));
            sum = sum + term;
        }
        for _ in 0..squarings {
            sum = sum * sum;
        }
        sum
    }
}

impl<const R: usize, const C: usize, T> Index<(usize, usize)> for Mat<R, C, T> {
    type Output = T;
    fn index(&self, (r, c): (usize, usize)) -> &T {
        &self.0[r][c]
    }
}

impl<const R: usize, const C: usize, T> IndexMut<(usize, usize)> for Mat<R, C, T> {
    fn index_mut(&mut self, (r, c): (usize, usize)) -> &mut T {
        &mut self.0[r][c]
    }
}

impl<const R: usize, const C: usize, T: Scalar> Add for Mat<R, C, T> {
    type Output = Self;
    fn add(mut self, rhs: Self) -> Self {
        for r in 0..R {
            for c in 0..C {
                self.0[r][c] += rhs.0[r][c];
            }
        }
        self
    }
}

impl<const R: usize, const C: usize, T: Scalar> Sub for Mat<R, C, T> {
    type Output = Self;
    fn sub(mut self, rhs: Self) -> Self {
        for r in 0..R {
            for c in 0..C {
                self.0[r][c] -= rhs.0[r][c];
            }
        }
        self
    }
}

impl<const R: usize, const K: usize, const C: usize, T: Scalar> Mul<Mat<K, C, T>> for Mat<R, K, T> {
    type Output = Mat<R, C, T>;
    fn mul(self, rhs: Mat<K, C, T>) -> Mat<R, C, T> {
        let mut out = Mat::<R, C, T>::zeros();
        for r in 0..R {
            for k in 0..K {
                let a = self.0[r][k];
                if a != T::ZERO {
                    for c in 0..C {
                        out.0[r][c] += a * rhs.0[k][c];
                    }
                }
            }
        }
        out
    }
}
