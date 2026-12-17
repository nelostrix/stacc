"""Bounded first-quadrant motor torque-speed envelopes for RSS 2.0."""
from __future__ import annotations

from dataclasses import dataclass

from stacc.rss.domain_fields import fail, fields, number, text
from stacc.rss.errors import RSSModelError
from stacc.rss.units import ANGULAR_SPEED, POWER, TORQUE, Quantity


@dataclass(frozen=True)
class MotorPoint:
    speed: Quantity
    torque: Quantity


@dataclass(frozen=True)
class MotorCurve:
    name: str
    regime: str
    points: tuple[MotorPoint, ...]

    def torque_at(self, speed: Quantity) -> Quantity:
        if not isinstance(speed, Quantity) or speed.dimension != ANGULAR_SPEED:
            raise ValueError("speed requires angular-speed units")
        x = speed.magnitude
        if not self.points[0].speed.magnitude <= x <= self.points[-1].speed.magnitude:
            raise ValueError("speed is outside the declared curve")
        for a, b in zip(self.points, self.points[1:]):
            if x <= b.speed.magnitude:
                f = (x - a.speed.magnitude) / (b.speed.magnitude - a.speed.magnitude)
                return Quantity(a.torque.magnitude + f * (b.torque.magnitude - a.torque.magnitude), TORQUE)
        raise ValueError("speed is outside the declared curve")


def motor_curves(motor):
    try:
        return _motor_curves(motor)
    except RSSModelError as error:
        if error.code != "RSS-MODEL":
            raise
        raise RSSModelError(error.message, span=error.span, code="RSS-MOTOR-CURVE") from error


def _motor_curves(motor):
    curves, regimes, names = [], set(), set()
    for curve in motor.children:
        if curve.kind != "motor_curve" or not curve.name or curve.name in names:
            fail(curve, "motor requires uniquely named motor_curve children")
        names.add(curve.name)
        fields(curve, {"regime", "interpolation"})
        regime = text(curve, "regime", ("continuous", "peak"))
        text(curve, "interpolation", ("linear",))
        if regime in regimes:
            fail(curve, "duplicate motor curve regime", "regime")
        regimes.add(regime)
        points = []
        for point in curve.children:
            if point.kind != "motor_point" or point.children:
                fail(point, "motor_curve requires motor_point leaves")
            fields(point, {"speed", "torque"})
            speed = number(point, "speed", ANGULAR_SPEED, nonnegative=True)
            torque = number(point, "torque", TORQUE, nonnegative=True)
            if points and speed.magnitude <= points[-1].speed.magnitude:
                fail(point, "motor point speeds must be strictly increasing", "speed")
            maximum = motor.properties.get("max_speed")
            rating = motor.properties.get("rated_torque" if regime == "continuous" else "peak_torque")
            power = motor.properties.get("power")
            if isinstance(maximum, Quantity) and speed.magnitude > maximum.magnitude:
                fail(point, "motor point exceeds max_speed", "speed")
            if isinstance(rating, Quantity) and torque.magnitude > rating.magnitude:
                fail(point, "motor point exceeds torque rating", "torque")
            if isinstance(power, Quantity) and speed.magnitude * torque.magnitude > power.magnitude + 1e-9:
                fail(point, "motor mechanical power exceeds declared electrical power", "torque")
            if points and isinstance(power, Quantity):
                # The product of speed and linearly interpolated torque can
                # attain its maximum inside a segment.
                previous = points[-1]
                x0, y0 = previous.speed.magnitude, previous.torque.magnitude
                slope = (torque.magnitude - y0) / (speed.magnitude - x0)
                if slope < 0:
                    stationary = (slope * x0 - y0) / (2 * slope)
                    if x0 < stationary < speed.magnitude:
                        peak = stationary * (y0 + slope * (stationary - x0))
                        if peak > power.magnitude + 1e-9:
                            fail(point, "interpolated motor mechanical power exceeds declared electrical power", "torque")
            points.append(MotorPoint(speed, torque))
        if len(points) < 2:
            fail(curve, "motor_curve requires at least two points")
        curves.append(MotorCurve(curve.name, regime, tuple(points)))
    return tuple(curves)
