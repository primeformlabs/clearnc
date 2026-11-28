//! Strict physical unit and dimension type system for ClearNC v1.

use serde::{Deserialize, Serialize};
use std::fmt;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Dimension {
    Length,       // mm
    Diameter,     // dia <N>mm (distinct from radius!)
    Radius,       // rad <N>mm
    Angle,        // deg
    SurfaceSpeed, // m/min
    SpindleSpeed, // rpm
    FeedPerRev,   // mm/rev
    FeedPerMin,   // mm/min
    FeedPerTooth, // mm/tooth
    Percent,      // %
    Count,        // bare scalar / integer
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Quantity {
    pub value: f64,
    pub dimension: Dimension,
}

impl Quantity {
    pub const fn new(value: f64, dimension: Dimension) -> Self {
        Self { value, dimension }
    }

    pub const fn mm(v: f64) -> Self {
        Self::new(v, Dimension::Length)
    }

    pub const fn dia(v: f64) -> Self {
        Self::new(v, Dimension::Diameter)
    }

    pub const fn rad(v: f64) -> Self {
        Self::new(v, Dimension::Radius)
    }

    pub const fn deg(v: f64) -> Self {
        Self::new(v, Dimension::Angle)
    }

    pub const fn count(v: f64) -> Self {
        Self::new(v, Dimension::Count)
    }

    pub fn as_int(&self) -> Result<i64, String> {
        if self.dimension != Dimension::Count {
            return Err(format!("Expected integer count, got {}", self));
        }
        if (self.value - self.value.round()).abs() > 1e-9 {
            return Err(format!("Expected whole integer count, got {}", self.value));
        }
        Ok(self.value.round() as i64)
    }

    pub fn neg(self) -> Self {
        Self::new(-self.value, self.dimension)
    }

    pub fn add(self, rhs: Self) -> Result<Self, String> {
        if self.dimension == rhs.dimension {
            return Ok(Self::new(self.value + rhs.value, self.dimension));
        }
        if self.dimension == Dimension::Diameter && rhs.dimension == Dimension::Length {
            return Ok(Self::new(self.value + rhs.value, Dimension::Diameter));
        }
        if self.dimension == Dimension::Radius && rhs.dimension == Dimension::Length {
            return Ok(Self::new(self.value + rhs.value, Dimension::Radius));
        }
        Err(format!("Cannot add {} and {}", self, rhs))
    }

    pub fn sub(self, rhs: Self) -> Result<Self, String> {
        if self.dimension == rhs.dimension {
            return Ok(Self::new(self.value - rhs.value, self.dimension));
        }
        if self.dimension == Dimension::Diameter && rhs.dimension == Dimension::Length {
            return Ok(Self::new(self.value - rhs.value, Dimension::Diameter));
        }
        if self.dimension == Dimension::Radius && rhs.dimension == Dimension::Length {
            return Ok(Self::new(self.value - rhs.value, Dimension::Radius));
        }
        Err(format!("Cannot subtract {} from {}", rhs, self))
    }

    pub fn mul(self, rhs: Self) -> Result<Self, String> {
        if self.dimension == Dimension::Count {
            return Ok(Self::new(self.value * rhs.value, rhs.dimension));
        }
        if rhs.dimension == Dimension::Count {
            return Ok(Self::new(self.value * rhs.value, self.dimension));
        }
        Err(format!(
            "Cannot multiply {} by {}; one operand must be a scalar count",
            self, rhs
        ))
    }

    pub fn div(self, rhs: Self) -> Result<Self, String> {
        if rhs.value.abs() < 1e-12 {
            return Err("Division by zero in ClearNC expression".into());
        }
        if rhs.dimension == Dimension::Count {
            return Ok(Self::new(self.value / rhs.value, self.dimension));
        }
        if self.dimension == rhs.dimension {
            return Ok(Self::new(self.value / rhs.value, Dimension::Count));
        }
        Err(format!("Cannot divide {} by {}", self, rhs))
    }
}

impl fmt::Display for Quantity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.dimension {
            Dimension::Length => write!(f, "{}mm", self.value),
            Dimension::Diameter => write!(f, "dia {}mm", self.value),
            Dimension::Radius => write!(f, "rad {}mm", self.value),
            Dimension::Angle => write!(f, "{}deg", self.value),
            Dimension::SurfaceSpeed => write!(f, "{} m/min", self.value),
            Dimension::SpindleSpeed => write!(f, "{} rpm", self.value),
            Dimension::FeedPerRev => write!(f, "{} mm/rev", self.value),
            Dimension::FeedPerMin => write!(f, "{} mm/min", self.value),
            Dimension::FeedPerTooth => write!(f, "{} mm/tooth", self.value),
            Dimension::Percent => write!(f, "{}%", self.value),
            Dimension::Count => write!(f, "{}", self.value),
        }
    }
}

pub fn apply_math_func(name: &str, args: &[Quantity]) -> Result<Quantity, String> {
    match name {
        "sin" | "cos" | "tan" => {
            if args.len() != 1 || args[0].dimension != Dimension::Angle {
                return Err(format!("{name}() expects 1 angle argument in deg"));
            }
            let r = args[0].value.to_radians();
            let v = match name {
                "sin" => r.sin(),
                "cos" => r.cos(),
                _ => r.tan(),
            };
            Ok(Quantity::count(v))
        }
        "abs" => {
            if args.len() != 1 {
                return Err("abs() expects 1 argument".into());
            }
            Ok(Quantity::new(args[0].value.abs(), args[0].dimension))
        }
        "sqrt" => {
            if args.len() != 1 || args[0].dimension != Dimension::Count {
                return Err("sqrt() expects 1 scalar argument".into());
            }
            if args[0].value < 0.0 {
                return Err("sqrt() of negative number".into());
            }
            Ok(Quantity::count(args[0].value.sqrt()))
        }
        "min" | "max" => {
            if args.len() < 2 {
                return Err(format!("{name}() expects at least 2 arguments"));
            }
            let dim = args[0].dimension;
            if args.iter().any(|a| a.dimension != dim) {
                return Err(format!("{name}() arguments must share the same unit dimension"));
            }
            let val = if name == "min" {
                args.iter().map(|a| a.value).fold(f64::INFINITY, f64::min)
            } else {
                args.iter().map(|a| a.value).fold(f64::NEG_INFINITY, f64::max)
            };
            Ok(Quantity::new(val, dim))
        }
        "dia_to_rad" => {
            if args.len() != 1 || args[0].dimension != Dimension::DIAMETER_ALIAS {
                return Err("dia_to_rad() expects 1 diameter argument".into());
            }
            Ok(Quantity::rad(args[0].value / 2.0))
        }
        "rad_to_dia" => {
            if args.len() != 1 || !matches!(args[0].dimension, Dimension::Radius | Dimension::Length) {
                return Err("rad_to_dia() expects 1 radius or length argument".into());
            }
            Ok(Quantity::dia(args[0].value * 2.0))
        }
        _ => Err(format!("Unknown pure math function '{name}'")),
    }
}

impl Dimension {
    const DIAMETER_ALIAS: Dimension = Dimension::Diameter;
}
