# RSS 2.0 equipment schema

Equipment is validated by `stacc.rss.equipment_schema.validate_equipment` during
model construction and deserialization. The canonical element tree retains
fields, quantities, source units and source spans. RSS 1.0 retains its legacy
behavior. This schema makes no execution or hardware compatibility claim.

See `tests/fixtures/equipment/servo_station.rss` for a complete example and
`SCHEMAS` in the module for the field-level registry.

## Sensors

Named sensor blocks require exactly one `frame` or `mount`. Mounts resolve
to a link, joint, frame or world. An optional `origin` is three lengths
followed by three angles. Sampling uses positive `sample_rate` or
`update_rate` in Hz, and latency uses time. Range uses length and field of
view uses angle. Optional power references resolve to a named power source.

A `calibration` child can declare dimensionless scale, a quantity offset,
reference text, date, frame and origin. A `noise` child declares distribution
(gaussian, uniform or none), unit, standard deviation, bias and resolution.
Noise quantities must match the declared unit. Standard deviation is
nonnegative and resolution is positive.

## Actuation and transmission

An actuator requires one joint or frame. Motor properties can appear on the
actuator or in one `motor` child, without duplicate declarations. Rated and
peak torque or force, speed, torque constant, inertia, resistance,
inductance, current, voltage, power and efficiency are dimension checked.
Peak values must meet or exceed rated values. A transmission names one
actuator input and one joint output, with a nonzero ratio and optional
efficiency, backlash, rotational stiffness and torque limit. An actuator's
transmission reference must agree with the transmission input.

## Power and interfaces

Power sources describe voltage bounds, current and power ratings, charge or
energy capacity, state of charge, efficiency and temperature bounds.
Nominal voltage must lie within declared bounds. Efficiency is in (0, 1] and
state of charge in [0, 1].

Sensors and actuators may declare `required_power`, `min_voltage` and
`max_voltage`. When a referenced supply declares its nominal voltage or
power rating, these requirements are checked against it. Aggregate load and
transient power analysis remain outside this check.

Named command and state interfaces require one target, a type and a unit
from the RSS unit registry. Targets resolve to joints, actuators, sensors,
links or frames. Position, velocity and effort units must match scalar joint
coordinates. Optional bounds must match the unit and be ordered. Each target
and channel can have one command and one state interface with matching type
and dimension. The default channel is the interface type. Hardware interface
references identify a named interface description only and grant no device
access. Credentials and device addresses remain outside RSS.
Use the string `"1"` for a dimensionless interface or noise unit.

Unknown equipment fields and unsupported children produce source-located
errors. Vendor-specific fields belong in registered namespaced extensions.
