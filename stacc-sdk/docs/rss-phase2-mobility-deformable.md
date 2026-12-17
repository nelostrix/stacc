# Phase 2 mobility and deformable contracts

These RSS 2.0 contracts describe model data and bounded calculations. They do
not select a simulator or establish hardware or general dynamics support.
The combined example is
[combined.rss](../tests/fixtures/rss_phase2_contract_numerics/combined.rss).

## Mobility

`mobility_views` exposes wheel, track, leg/contact and propulsion declarations.
Calculations use dimensioned SI quantities.

- `longitudinal_slip` computes signed tread minus ground speed divided by
  the largest speed magnitude or the explicit positive speed floor. Opposite
  motion can yield a magnitude of two. `saturated_traction` uses a supplied
  force-per-slip stiffness and the remaining circular Coulomb capacity after
  the supplied lateral force. It has no tire relaxation or terrain model.
- `track_response` assumes an ideal massless, no-slip belt and supplied
  tight/slack tensions. Torque is positive in the declared tight-side
  convention. `track_pitch_length` uses pitch times shoe count.
  `track_shear_force` uses a scalar linear shear stiffness and Coulomb cap.
  These calculations omit belt dynamics, ground sinkage and distributed shear.
- `multi_contact_wrench` checks supplied unilateral point forces against
  each contact's friction and optional normal-force limit. Positions, normals
  and forces must already be expressed in the same frame. The result is about
  that frame's origin. It does not allocate contact forces or model a support
  polygon. `spatial_contact_wrench` sums explicitly declared loads.
- `propulsor_thrust` interpolates a declared forward thrust curve within
  its sampled interval. `propulsor_shaft_power` checks supplied shaft torque
  and speed against declared limits. `propulsion_wrench` requires supplied
  thrust, signed reaction torque and transformed axes and positions for every
  propulsor. `buoyancy_force` uses the declared displaced volume and fluid
  density with supplied gravity. No aerodynamic, hydrodynamic, efficiency,
  wake or power-to-thrust law is implied.

## Solids and reduced coordinates

`neo_hookean_response` uses the compressible isochoric energy per reference
volume W = μ/2 (J^(-2/3) tr(FᵀF) − 3) + K/2 (ln J)², with J = det F > 0.
It returns first Piola stress dW/dF. Shear and bulk moduli must be positive.
The law has no plasticity, damage, viscosity or material history. Other
declared material laws retain their own contracts and are not evaluated by
this function.

A root `reduced_order_model` references a tetrahedral `deformable_body`.
Each `reduced_mode` contains a `mode_displacement` for every node, with a
dimensionless vector and a node reference. Fixed attachments require zero
displacement. Modes must be independent. Coordinates have length units.
`reduced_tetrahedral_response` evaluates affine tetrahedral deformation,
neo-Hookean energy, volume ratios and negative energy derivatives with
respect to the coordinates. It rejects inverted elements and unsupported
material laws. It does not integrate motion or infer mass, contact or membrane
constitutive behavior.

A separate root `reduced_deformable` declares `deformation_mode` blocks
with mass, stiffness, damping and a `mode_shape` displacement for each node.
`modal_response` evaluates independent linear modal equations using supplied
coordinates, velocities and generalized forces. It reports acceleration,
potential energy and dissipated power. Modal coefficients are supplied values,
not inferred from the mesh or the nonlinear constitutive law. Coupled mass,
stiffness and damping matrices are outside this contract.

## Tendons

Routes preserve segment waypoints, node/frame anchors and pulley guides.
`straight_tendon_response` requires resolved common-frame positions and a
supplied length rate. It evaluates a tension-only Kelvin–Voigt approximation
on a taut route, rejects tension above the declared limit, and returns point
forces. Slack routes exert zero force. It rejects pulley guides. For a single
planar circular pulley, `pulley_path_length` checks supplied tangent points
and signed wrap. `capstan_tension_bounds` gives a static bound from a supplied
low-side tension, friction and wrap. These functions do not solve for tangent
points, moving guides, distributed friction or dynamic tension.

## Evidence

The dedicated tests exercise source validation and JSON round trips, slip and
friction bounds, track power and shear, contact moments, propulsion limits and
buoyancy, finite-difference stress and modal force derivatives, fixed nodes,
linear modes and tendon geometry. This evidence covers the stated calculations
only. Backend execution and physical validation remain separate.

## RSS field reference

Both reduced declarations are root robot blocks and reference a declared
`deformable_body` by name. The following fragments assume nodes `a`, `b`, `c` and `d`
on `pad`, with `a` fixed. Include every node in each mode.

```rss
reduced_order_model elastic_pad {
    body: pad;
    reduced_mode stretch {
        mode_displacement at_a { node: a; vector: [0, 0, 0]; }
        mode_displacement at_b { node: b; vector: [1, 0, 0]; }
        mode_displacement at_c { node: c; vector: [0, 0, 0]; }
        mode_displacement at_d { node: d; vector: [0, 0, 0]; }
    }
}
```

`reduced_order_model` requires a tetrahedral mesh with neo-Hookean material
on each element. `vector` is dimensionless. The evaluator takes one
length-valued coordinate per mode.

```rss
reduced_deformable linear_pad {
    body: pad;
    deformation_mode stretch {
        mass: 2kg;
        stiffness: 100N/m;
        damping: 3Ns/m;
        mode_shape at_a { node: a; displacement: [0, 0, 0]; }
        mode_shape at_b { node: b; displacement: [1, 0, 0]; }
        mode_shape at_c { node: c; displacement: [0, 0, 0]; }
        mode_shape at_d { node: d; displacement: [0, 0, 0]; }
    }
}
```

`mass` and `stiffness` must be positive. `damping` must be nonnegative.
`displacement` is dimensionless and fixed nodes must have zero displacement.
The supplied modal coefficients describe independent coordinates. The model
does not derive these coefficients from the displacement shapes.

An optional `ground_contact` load requires all three of `load_position`
(length 3-vector), `load_normal` (unit 3-vector) and `load_force` (force
3-vector), plus the drive's `base_frame`. These load fields use the base
frame. The force must satisfy the contact's unilateral friction cone and
optional normal-force limit. The contact's `normal` remains in its own
`frame`. `spatial_contact_wrench` requires loads for every contact.

A `wheel` can declare `longitudinal_slip_stiffness` in force units.
`wheel_traction` combines that value with the explicit speed floor, normal
load, friction and lateral force. A `track` can declare `shoe_pitch` and
`shoe_count` together, `belt_speed_limit` in speed units and
`shear_stiffness` in force per length. A `propulsor` can declare
`max_torque`, `max_angular_speed`, `max_power` and ordered
`thrust_sample` children with `angular_speed` and `thrust`. These limits
and samples do not supply a complete propulsion law.
