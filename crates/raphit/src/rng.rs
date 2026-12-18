//! Deterministic, dependency-free pseudo random number generation.
//!
//! Layout results must be reproducible for a fixed `LayoutOptions::seed`.
//! This module deliberately avoids the standard library's `RandomState`
//! (whose iteration and hashing order is randomized per process) and exposes a
//! tiny SplitMix64 generator with exactly specified behaviour.

/// A small, fast, deterministic 64-bit PRNG (SplitMix64).
#[derive(Clone, Debug)]
pub struct Rng {
    state: u64,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    /// Derive a new generator from a seed and a domain separation tag.
    pub fn for_domain(seed: u64, domain: u64) -> Self {
        let mut r = Rng::new(seed);
        r.state = r
            .state
            .wrapping_add(domain.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        r.next_u64();
        r
    }

    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)`.
    #[inline]
    pub fn next_f64(&mut self) -> f64 {
        // Take the top 53 bits for exact IEEE-754 representability.
        (self.next_u64() >> 11) as f64 * (1.0 / ((1u64 << 53) as f64))
    }

    /// Uniform in `[lo, hi)`; returns `lo` if the interval is empty or invalid.
    #[inline]
    pub fn range_f64(&mut self, lo: f64, hi: f64) -> f64 {
        if !(hi > lo) {
            return lo;
        }
        lo + (hi - lo) * self.next_f64()
    }

    /// Uniform integer in `[0, bound)`; returns 0 when `bound == 0`.
    pub fn below(&mut self, bound: usize) -> usize {
        if bound <= 1 {
            return 0;
        }
        // Rejection sampling for an unbiased result.
        let bound_u64 = bound as u64;
        let zone = (u64::MAX - (u64::MAX % bound_u64)) as u64;
        loop {
            let v = self.next_u64();
            if v < zone {
                return (v % bound_u64) as usize;
            }
        }
    }

    /// Uniform integer in `[lo, hi]`.
    pub fn range_usize(&mut self, lo: usize, hi: usize) -> usize {
        if hi <= lo {
            return lo;
        }
        lo + self.below(hi - lo + 1)
    }

    /// Uniform signed value in `[-1, 1]`.
    #[inline]
    pub fn signed_unit(&mut self) -> f64 {
        self.next_f64() * 2.0 - 1.0
    }

    /// Approximately standard normal via Box-Muller (deterministic).
    pub fn gaussian(&mut self) -> f64 {
        let u1 = self.next_f64().max(1e-12);
        let u2 = self.next_f64();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }

    /// Fisher--Yates shuffle.
    pub fn shuffle<T>(&mut self, slice: &mut [T]) {
        for i in (1..slice.len()).rev() {
            let j = self.below(i + 1);
            slice.swap(i, j);
        }
    }

    /// Choose an index according to non-negative weights.  Returns 0 when the
    /// total weight is zero or no weights are given.
    pub fn weighted_index(&mut self, weights: &[f64]) -> usize {
        let total: f64 = weights.iter().filter(|w| w.is_finite() && **w > 0.0).sum();
        if !(total > 0.0) {
            return 0;
        }
        let mut target = self.next_f64() * total;
        for (i, w) in weights.iter().enumerate() {
            if w.is_finite() && *w > 0.0 {
                target -= *w;
                if target <= 0.0 {
                    return i;
                }
            }
        }
        weights.len().saturating_sub(1)
    }

    /// Pick a random element of a non-empty slice.
    pub fn choice<'a, T>(&mut self, slice: &'a [T]) -> Option<&'a T> {
        if slice.is_empty() {
            None
        } else {
            Some(&slice[self.below(slice.len())])
        }
    }

    /// A random permutation of `0..len`.
    pub fn permutation(&mut self, len: usize) -> Vec<usize> {
        let mut v: Vec<usize> = (0..len).collect();
        self.shuffle(&mut v);
        v
    }

    /// Random point inside a rectangle, optionally inset by a margin.
    pub fn point_in_rect(
        &mut self,
        rect: crate::geometry::Rect,
        margin: f64,
    ) -> crate::geometry::Point {
        let inner = rect.inflate(-margin);
        if inner.width <= 0.0 || inner.height <= 0.0 {
            return rect.center();
        }
        crate::geometry::Point::new(
            self.range_f64(inner.left(), inner.right()),
            self.range_f64(inner.top(), inner.bottom()),
        )
    }
}

impl Default for Rng {
    fn default() -> Self {
        Self::new(0x5945_444C_4159_4F55)
    }
}

/// Shared default seed for every layout (chosen to be stable and non-zero).
pub const DEFAULT_SEED: u64 = 0x5945_444C_4159_4F55;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deterministic_sequence() {
        let mut a = Rng::new(42);
        let mut b = Rng::new(42);
        for _ in 0..100 {
            assert_eq!(a.next_u64(), b.next_u64());
        }
    }

    #[test]
    fn ranges_are_respected() {
        let mut r = Rng::new(1);
        for _ in 0..1000 {
            let x = r.next_f64();
            assert!((0.0..1.0).contains(&x));
            let i = r.below(7);
            assert!(i < 7);
            let y = r.range_f64(-3.0, 5.0);
            assert!((-3.0..5.0).contains(&y));
        }
    }

    #[test]
    fn shuffle_is_permutation() {
        let mut r = Rng::new(9);
        let v = r.permutation(50);
        let mut sorted = v.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, (0..50).collect::<Vec<_>>());
    }

    #[test]
    fn weighted_selection_follows_weights() {
        let mut r = Rng::new(5);
        let mut counts = [0usize; 3];
        for _ in 0..10_000 {
            counts[r.weighted_index(&[1.0, 0.0, 3.0])] += 1;
        }
        assert_eq!(counts[1], 0);
        assert!(counts[2] > counts[0] * 2);
    }
}
