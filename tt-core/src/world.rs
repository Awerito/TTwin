//! The world the ball flies in: the table, the surfaces it can hit, and the
//! environment (air density, gravity).
//!
//! Every numeric constant here is documented with its source or its status as
//! an estimate. Nothing is a tuning knob with no physical meaning.

use serde::{Deserialize, Serialize};

/// Contact properties of a surface, for the impulse-based collision model.
///
/// `restitution` and `friction` are *pair* properties (ball ↔ this surface),
/// not properties of the surface alone. There is exactly one restitution per
/// pair — no ambiguity about which value applies.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Surface {
    /// Coefficient of restitution `e ∈ [0, 1]`: ratio of separation to
    /// approach speed along the contact normal.
    pub restitution: f64,
    /// Coulomb friction coefficient `μ`, bounding the tangential impulse.
    pub friction: f64,
}

/// ITTF regulation table geometry. The table is centred at the origin; the
/// net plane is `x = 0`.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct TableSpec {
    /// Half the table length, m (full length 2.74 m).
    pub half_length: f64,
    /// Half the table width, m (full width 1.525 m).
    pub half_width: f64,
    /// Height of the playing surface above the floor, m.
    pub height: f64,
    /// Net height above the playing surface, m.
    pub net_height: f64,
    /// How far the net extends beyond each side line, m (full net 1.83 m).
    pub net_overhang: f64,
}

impl TableSpec {
    /// ITTF regulation table.
    pub fn ittf() -> Self {
        TableSpec {
            half_length: 1.37,
            half_width: 0.7625,
            height: 0.76,
            net_height: 0.1525,
            net_overhang: 0.1525,
        }
    }

    /// `y` coordinate of the playing surface.
    pub fn surface_y(&self) -> f64 {
        self.height
    }

    /// Whether the point `(x, z)` lies over the playing surface.
    pub fn is_over_table(&self, x: f64, z: f64) -> bool {
        x.abs() <= self.half_length && z.abs() <= self.half_width
    }
}

/// The complete environment of a simulation.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct World {
    pub table: TableSpec,
    /// Ball ↔ table-top contact.
    pub table_surface: Surface,
    /// Ball ↔ net contact.
    pub net_surface: Surface,
    /// Ball ↔ floor contact.
    pub floor_surface: Surface,
    /// Gravitational acceleration, m/s² (positive magnitude; acts in -y).
    pub gravity: f64,
    /// Air density, kg/m³. Configurable because it varies with altitude and
    /// temperature — play at altitude really is different.
    pub air_density: f64,
}

impl World {
    /// Standard setup: ITTF table, sea-level air at 20 °C, surface
    /// coefficients as documented below.
    pub fn ittf() -> Self {
        World {
            table: TableSpec::ittf(),
            // e = 0.90: the ITTF drop test (ball from 30.5 cm bounces to
            // ~24-26 cm) implies e = sqrt(0.25/0.305) ≈ 0.90. mu = 0.25: the
            // table is fairly slick; estimate.
            table_surface: Surface { restitution: 0.90, friction: 0.25 },
            // The net is treated as a wall that keeps a tenth of the normal
            // speed. e = 0.10, mu = 0.30: estimates, not measured.
            net_surface: Surface { restitution: 0.10, friction: 0.30 },
            // Floor: a hard surface, e ≈ 0.80; mu = 0.40 — estimates.
            floor_surface: Surface { restitution: 0.80, friction: 0.40 },
            gravity: 9.81,
            // Dry air at sea level, 20 °C.
            air_density: 1.204,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ittf_table_is_274_long() {
        let t = TableSpec::ittf();
        assert!((t.half_length * 2.0 - 2.74).abs() < 1e-9);
        assert!((t.half_width * 2.0 - 1.525).abs() < 1e-9);
    }

    #[test]
    fn point_off_the_side_is_not_over_table() {
        let t = TableSpec::ittf();
        assert!(t.is_over_table(0.0, 0.0));
        assert!(!t.is_over_table(0.0, 1.0));
        assert!(!t.is_over_table(2.0, 0.0));
    }
}
