//! Configuration for the "no-nonsense" (NNS) placement engine.
//!
//! Port of the Python `nnsplace.placement_cfg.NnsConfig` (the C++
//! `NnsConfig` omits the neighbourhood knobs and the optional reserved
//! column; this port keeps the Python behaviour).

use std::fmt;

/// Default DSP/SRAM column.
pub const DEFAULT_RESERVED_COL: i64 = 27;

/// Configuration validation error (the Rust counterpart of the Python
/// `ValueError` / C++ `std::invalid_argument`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConfigError(pub String);

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ConfigError {}

/// No-Nonsense Placement configuration.
///
/// `grid[0]` is the width (columns), `grid[1]` the height (rows); `delta[0]`
/// and `delta[1]` are the per-axis wire-length cost weights.
#[derive(Debug, Clone, PartialEq)]
pub struct NnsConfig {
    /// Grid dimensions: `grid[0] = width`, `grid[1] = height`.
    pub grid: [i64; 2],
    /// Cost weight per unit length along each axis.
    pub delta: [i64; 2],
    /// Column reserved for DSP/SRAM, or `None` when the grid is too narrow.
    pub reserved_col: Option<i64>,
    /// Optional per-line core-capacity ratio.
    pub line_cap_ratio: Option<f64>,
    /// Initial +/- radius of the local legalisation window.
    pub neighborhood: Option<i64>,
    /// Safety cap on how far the legalisation window may widen.
    pub max_neighborhood: Option<i64>,
}

impl NnsConfig {
    /// Construct a configuration with the default reserved column.
    pub fn new(x: i64, y: i64, delta_x: i64, delta_y: i64) -> Result<Self, ConfigError> {
        Self::with_options(x, y, delta_x, delta_y, None, None, None, None)
    }

    /// Construct a configuration with every optional knob.
    ///
    /// A `None` `reserved_col` selects [`DEFAULT_RESERVED_COL`] when it fits
    /// the grid, otherwise no column is reserved (Python behaviour).
    #[allow(clippy::too_many_arguments)]
    pub fn with_options(
        x: i64,
        y: i64,
        delta_x: i64,
        delta_y: i64,
        reserved_col: Option<i64>,
        line_cap_ratio: Option<f64>,
        neighborhood: Option<i64>,
        max_neighborhood: Option<i64>,
    ) -> Result<Self, ConfigError> {
        if x < 3 {
            return Err(ConfigError(format!(
                "Grid width must be at least 3, got {x}"
            )));
        }
        if y < 3 {
            return Err(ConfigError(format!(
                "Grid height must be at least 3, got {y}"
            )));
        }
        if delta_x <= 0 {
            return Err(ConfigError(format!(
                "delta_x must be positive, got {delta_x}"
            )));
        }
        if delta_y <= 0 {
            return Err(ConfigError(format!(
                "delta_y must be positive, got {delta_y}"
            )));
        }
        if let Some(col) = reserved_col {
            if !(1..=x).contains(&col) {
                return Err(ConfigError(format!(
                    "reserved_col must be between 1 and {x}, got {col}"
                )));
            }
        }
        if let Some(ratio) = line_cap_ratio {
            if ratio <= 0.0 {
                return Err(ConfigError(format!(
                    "line_cap_ratio must be positive, got {ratio}"
                )));
            }
        }
        if let Some(radius) = neighborhood {
            if radius < 1 {
                return Err(ConfigError(format!(
                    "neighborhood must be positive, got {radius}"
                )));
            }
        }
        if let Some(radius) = max_neighborhood {
            if radius < 1 {
                return Err(ConfigError(format!(
                    "max_neighborhood must be positive, got {radius}"
                )));
            }
        }

        let reserved_col = reserved_col.or({
            if x >= DEFAULT_RESERVED_COL {
                Some(DEFAULT_RESERVED_COL)
            } else {
                None
            }
        });

        Ok(NnsConfig {
            grid: [x, y],
            delta: [delta_x, delta_y],
            reserved_col,
            line_cap_ratio,
            neighborhood,
            max_neighborhood,
        })
    }

    /// Per-axis cost weight.
    #[inline]
    pub fn delta_at(&self, axis: usize) -> i64 {
        self.delta[axis]
    }

    /// Grid size along `axis`.
    #[inline]
    pub fn grid_at(&self, axis: usize) -> i64 {
        self.grid[axis]
    }
}

impl Default for NnsConfig {
    fn default() -> Self {
        Self::new(30, 30, 1, 1).expect("default NnsConfig is valid")
    }
}
