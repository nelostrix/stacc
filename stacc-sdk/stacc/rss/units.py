"""Dimensioned physical quantities for RSS model semantics.

This module is deliberately independent of STACC, simulators, ROS, and
hardware. RSS validators can use it to check dimensions before any backend
projection is selected.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from types import MappingProxyType
from typing import Mapping, Optional, Tuple

# Base dimensions are ordered as length, mass, time, current, temperature,
# and angle. Keeping angle independent from dimensionless scalars prevents
# degree/radian values from being accepted as lengths or motor ratios.
Dimension = Tuple[int, int, int, int, int, int]
DIMENSIONLESS: Dimension = (0, 0, 0, 0, 0, 0)
LENGTH: Dimension = (1, 0, 0, 0, 0, 0)
AREA: Dimension = (2, 0, 0, 0, 0, 0)
VOLUME: Dimension = (3, 0, 0, 0, 0, 0)
MASS: Dimension = (0, 1, 0, 0, 0, 0)
MASS_MOMENT_OF_INERTIA: Dimension = (2, 1, 0, 0, 0, 0)
TIME: Dimension = (0, 0, 1, 0, 0, 0)
ANGLE: Dimension = (0, 0, 0, 0, 0, 1)
FREQUENCY: Dimension = (0, 0, -1, 0, 0, 0)
LINEAR_SPEED: Dimension = (1, 0, -1, 0, 0, 0)
ANGULAR_SPEED: Dimension = (0, 0, -1, 0, 0, 1)
LINEAR_ACCELERATION: Dimension = (1, 0, -2, 0, 0, 0)
ANGULAR_ACCELERATION: Dimension = (0, 0, -2, 0, 0, 1)
FORCE: Dimension = (1, 1, -2, 0, 0, 0)
# Angle is tracked as an independent base dimension in RSS. Treating torque as
# energy/angle lets the language distinguish Nm from J while preserving the
# familiar SI magnitudes at conversion boundaries.
TORQUE: Dimension = (2, 1, -2, 0, 0, -1)
ROTATIONAL_STIFFNESS: Dimension = (2, 1, -2, 0, 0, -2)
ROTATIONAL_DAMPING: Dimension = (2, 1, -1, 0, 0, -2)
LINEAR_STIFFNESS: Dimension = (0, 1, -2, 0, 0, 0)
LINEAR_DAMPING: Dimension = (0, 1, -1, 0, 0, 0)
MASS_DENSITY: Dimension = (-3, 1, 0, 0, 0, 0)
ELECTRICAL_RESISTANCE: Dimension = (2, 1, -3, -2, 0, 0)
ELECTRICAL_INDUCTANCE: Dimension = (2, 1, -2, -2, 0, 0)
TORQUE_CONSTANT: Dimension = (2, 1, -2, -1, 0, -1)
CURRENT: Dimension = (0, 0, 0, 1, 0, 0)
VOLTAGE: Dimension = (2, 1, -3, -1, 0, 0)
POWER: Dimension = (2, 1, -3, 0, 0, 0)
ENERGY: Dimension = (2, 1, -2, 0, 0, 0)
PRESSURE: Dimension = (-1, 1, -2, 0, 0, 0)
TEMPERATURE: Dimension = (0, 0, 0, 0, 1, 0)
CHARGE: Dimension = (0, 0, 1, 1, 0, 0)
DYNAMIC_VISCOSITY: Dimension = (-1, 1, -1, 0, 0, 0)
KINEMATIC_VISCOSITY: Dimension = (2, 0, -1, 0, 0, 0)
THERMAL_CONDUCTIVITY: Dimension = (1, 1, -3, 0, -1, 0)
SPECIFIC_HEAT: Dimension = (2, 0, -2, 0, -1, 0)
HEAT_CAPACITY: Dimension = (2, 1, -2, 0, -1, 0)
THERMAL_EXPANSION: Dimension = (0, 0, 0, 0, -1, 0)
MAGNETIC_FLUX_DENSITY: Dimension = (0, 1, -2, -1, 0, 0)
MAGNETIC_FLUX: Dimension = (2, 1, -2, -1, 0, 0)
ELECTRICAL_CAPACITANCE: Dimension = (-2, -1, 4, 2, 0, 0)
ELECTRICAL_CONDUCTANCE: Dimension = (-2, -1, 3, 2, 0, 0)
KINEMATIC_JERK: Dimension = (1, 0, -3, 0, 0, 0)
ANGULAR_JERK: Dimension = (0, 0, -3, 0, 0, 1)
HELICAL_PITCH: Dimension = (1, 0, 0, 0, 0, -1)


@dataclass(frozen=True)
class UnitDefinition:
    symbol: str
    dimension: Dimension
    scale_to_si: float = 1.0
    offset_to_si: float = 0.0


@dataclass(frozen=True)
class Quantity:
    """A finite SI magnitude paired with its physical dimension."""

    magnitude: float
    dimension: Dimension
    source_unit: Optional[str] = None


class UnitError(ValueError):
    """An unknown unit or incompatible physical dimension."""


def _unit(symbol: str, dim: Dimension, scale: float = 1.0, offset: float = 0.0) -> UnitDefinition:
    return UnitDefinition(symbol, dim, scale, offset)


UNIT_DEFINITIONS: Mapping[str, UnitDefinition] = MappingProxyType({
    # Length, area, and volume.
    "m": _unit("m", LENGTH), "cm": _unit("cm", LENGTH, 1e-2),
    "mm": _unit("mm", LENGTH, 1e-3), "um": _unit("um", LENGTH, 1e-6),
    "in": _unit("in", LENGTH, 0.0254), "ft": _unit("ft", LENGTH, 0.3048),
    "m2": _unit("m2", AREA), "cm2": _unit("cm2", AREA, 1e-4),
    "mm2": _unit("mm2", AREA, 1e-6), "m3": _unit("m3", VOLUME),
    "cm3": _unit("cm3", VOLUME, 1e-6), "mm3": _unit("mm3", VOLUME, 1e-9),
    # Mass and time.
    "kg": _unit("kg", MASS), "g": _unit("g", MASS, 1e-3),
    "mg": _unit("mg", MASS, 1e-6), "s": _unit("s", TIME),
    "kgm2": _unit("kgm2", MASS_MOMENT_OF_INERTIA),
    "kgcm2": _unit("kgcm2", MASS_MOMENT_OF_INERTIA, 1e-4),
    "gcm2": _unit("gcm2", MASS_MOMENT_OF_INERTIA, 1e-7),
    "ms": _unit("ms", TIME, 1e-3), "us": _unit("us", TIME, 1e-6),
    "min": _unit("min", TIME, 60.0), "h": _unit("h", TIME, 3600.0),
    # Angle and rate.
    "rad": _unit("rad", ANGLE), "deg": _unit("deg", ANGLE, math.pi / 180.0),
    "rev": _unit("rev", ANGLE, 2.0 * math.pi),
    "rad/s": _unit("rad/s", ANGULAR_SPEED),
    "deg/s": _unit("deg/s", ANGULAR_SPEED, math.pi / 180.0),
    "rpm": _unit("rpm", ANGULAR_SPEED, 2.0 * math.pi / 60.0),
    "m/s": _unit("m/s", LINEAR_SPEED), "cm/s": _unit("cm/s", LINEAR_SPEED, 1e-2),
    "mm/s": _unit("mm/s", LINEAR_SPEED, 1e-3),
    "m/s^2": _unit("m/s^2", LINEAR_ACCELERATION),
    "mm/s^2": _unit("mm/s^2", LINEAR_ACCELERATION, 1e-3),
    "rad/s^2": _unit("rad/s^2", ANGULAR_ACCELERATION),
    "deg/s^2": _unit("deg/s^2", ANGULAR_ACCELERATION, math.pi / 180.0),
    "Hz": _unit("Hz", FREQUENCY), "hz": _unit("hz", FREQUENCY),
    "kHz": _unit("kHz", FREQUENCY, 1e3), "khz": _unit("khz", FREQUENCY, 1e3),
    "MHz": _unit("MHz", FREQUENCY, 1e6), "mhz": _unit("mhz", FREQUENCY, 1e6),
    # Mechanical quantities.
    "N": _unit("N", FORCE), "mN": _unit("mN", FORCE, 1e-3),
    "kN": _unit("kN", FORCE, 1e3), "Nm": _unit("Nm", TORQUE),
    "Nmm": _unit("Nmm", TORQUE, 1e-3),
    "Nm/rad": _unit("Nm/rad", ROTATIONAL_STIFFNESS),
    "Nms/rad": _unit("Nms/rad", ROTATIONAL_DAMPING),
    "N/m": _unit("N/m", LINEAR_STIFFNESS),
    "Ns/m": _unit("Ns/m", LINEAR_DAMPING),
    "kg/m3": _unit("kg/m3", MASS_DENSITY),
    "Pa": _unit("Pa", PRESSURE), "kPa": _unit("kPa", PRESSURE, 1e3),
    "MPa": _unit("MPa", PRESSURE, 1e6), "GPa": _unit("GPa", PRESSURE, 1e9),
    "bar": _unit("bar", PRESSURE, 1e5),
    "Pa*s": _unit("Pa*s", DYNAMIC_VISCOSITY),
    "mPa*s": _unit("mPa*s", DYNAMIC_VISCOSITY, 1e-3),
    "m2/s": _unit("m2/s", KINEMATIC_VISCOSITY),
    "W/mK": _unit("W/mK", THERMAL_CONDUCTIVITY),
    "J/kgK": _unit("J/kgK", SPECIFIC_HEAT), "J/K": _unit("J/K", HEAT_CAPACITY),
    "1/K": _unit("1/K", THERMAL_EXPANSION),
    # Electrical and thermal quantities.
    "A": _unit("A", CURRENT), "mA": _unit("mA", CURRENT, 1e-3),
    "V": _unit("V", VOLTAGE), "mV": _unit("mV", VOLTAGE, 1e-3),
    "ohm": _unit("ohm", ELECTRICAL_RESISTANCE), "mohm": _unit("mohm", ELECTRICAL_RESISTANCE, 1e-3),
    "H": _unit("H", ELECTRICAL_INDUCTANCE), "mH": _unit("mH", ELECTRICAL_INDUCTANCE, 1e-3),
    "F": _unit("F", ELECTRICAL_CAPACITANCE), "uF": _unit("uF", ELECTRICAL_CAPACITANCE, 1e-6),
    "nF": _unit("nF", ELECTRICAL_CAPACITANCE, 1e-9),
    "S": _unit("S", ELECTRICAL_CONDUCTANCE), "mS": _unit("mS", ELECTRICAL_CONDUCTANCE, 1e-3),
    "Nm/A": _unit("Nm/A", TORQUE_CONSTANT),
    "T": _unit("T", MAGNETIC_FLUX_DENSITY), "mT": _unit("mT", MAGNETIC_FLUX_DENSITY, 1e-3),
    "Wb": _unit("Wb", MAGNETIC_FLUX),
    "W": _unit("W", POWER), "mW": _unit("mW", POWER, 1e-3),
    "kW": _unit("kW", POWER, 1e3), "J": _unit("J", ENERGY),
    "Wh": _unit("Wh", ENERGY, 3600.0), "kWh": _unit("kWh", ENERGY, 3.6e6),
    "K": _unit("K", TEMPERATURE),
    "degC": _unit("degC", TEMPERATURE, 1.0, 273.15),
    "C": _unit("C", CHARGE), "Ah": _unit("Ah", CHARGE, 3600.0),
    "mAh": _unit("mAh", CHARGE, 3.6),
    "m/s^3": _unit("m/s^3", KINEMATIC_JERK),
    "rad/s^3": _unit("rad/s^3", ANGULAR_JERK),
    "m/rad": _unit("m/rad", HELICAL_PITCH),
    "mm/rad": _unit("mm/rad", HELICAL_PITCH, 1e-3),
})

# Suffix matching uses longest-first order so ``mm/s^2`` wins over ``m``.
UNIT_SUFFIXES = tuple(sorted(UNIT_DEFINITIONS, key=len, reverse=True))


def quantity(value: float, unit: Optional[str] = None) -> Quantity:
    """Convert a literal to SI while retaining its physical dimension."""
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise UnitError("quantity magnitude must be a finite number")
    magnitude = float(value)
    if unit is None:
        return Quantity(magnitude, DIMENSIONLESS)
    definition = UNIT_DEFINITIONS.get(unit)
    if definition is None:
        raise UnitError(f"unknown unit {unit!r}")
    si_value = (magnitude + definition.offset_to_si) * definition.scale_to_si
    if not math.isfinite(si_value):
        raise UnitError(f"quantity in {unit!r} exceeds the finite SI range")
    return Quantity(si_value, definition.dimension, source_unit=unit)


def require_dimension(
    value: float,
    unit: Optional[str],
    expected: Dimension,
    *,
    field: str = "value",
    allow_unitless: bool = False,
) -> Quantity:
    """Normalize a literal and enforce the field's required dimension."""
    result = quantity(value, unit)
    if result.dimension == DIMENSIONLESS and allow_unitless:
        return Quantity(result.magnitude, expected, source_unit=None)
    if result.dimension != expected:
        actual = unit or "unitless"
        raise UnitError(f"{field} requires dimension {expected}, got {actual!r}")
    return result
