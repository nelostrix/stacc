# RSS — a robot-modeling language

RSS ("Robot Style Sheets") is a domain-specific language for describing
robot designs. RSS 1.0 is a partial declarative format today. The target is
to make the language itself able to express and validate any robot model,
independently of which simulator, ROS stack, manufacturing tool, or hardware
can consume it. RSS is about building robot models, not general-purpose
application programming.

Language completeness and backend compatibility are separate milestones.
First RSS needs a backend-independent semantic model for robot structures,
kinematics, mechanisms, geometry, dynamics, sensing, actuation, power,
interfaces, assemblies, and reusable parameterized designs. Only after that
model is complete should URDF/SDF/MJCF/USD, ROS, simulation, or hardware
adapters be counted as compatibility work. A valid RSS model remains valid
even when a particular adapter cannot execute it; adapters must report any
unsupported or lost detail.

```
rss_version: "1.0";

robot warehouse_bot {
    chassis {
        shape: differential-drive;
        dimensions: [600mm, 450mm, 250mm];
    }

    sensors {
        lidar front { model: rplidar-a2; range: 12m; fov: 360deg; }
        camera front { model: realsense-d455; }
    }

    actuators {
        wheel left { motor: "BLDC-01"; radius: 120mm; }
        wheel right { motor: "BLDC-01"; radius: 120mm; }
    }
}
```

```bash
stacc rss model-check my_robot.rss       # validate RSS structure/semantics without a backend
stacc rss model-check my_robot.rss --verify-assets  # verify local asset paths, hashes, and sizes
stacc rss check my_robot.rss              # parse + compile, report only
stacc rss build my_robot.rss              # -> build/urdf, build/gazebo, build/ros2
stacc rss build my_robot.rss --format sdf # a single format
stacc rss build my_robot.rss --format stl # -> build/parts/*.stl, for 3D printing
stacc rss build my_robot.rss --format bom # -> build/bom.csv + build/bom.md
stacc rss run my_robot.rss --duration 10  # compile + simulate (headless by default)
stacc rss deploy my_robot.rss 192.168.1.50 --user pi  # package + real SSH deploy
```

The implementation lives in `stacc/rss/`: `lexer.py` → `parser.py` produce
an AST; `model.py` builds an initial backend-independent `RobotModel`; and
`compiler.py` can project the supported subset into a real
`stacc.core.robot_base.Robot`, which existing
stacc code (URDF/SDF exporters, the MuJoCo simulator, the real sensor
drivers in `stacc.sensors`) then does the actual work with. RSS itself adds
no physics or rendering of its own.

RSS remains a partial language. `model-check` currently validates named
links, joint references, frames, sensor mounts and reusable parameters while
retaining other robot-domain blocks in the semantic tree. It permits general
joint graphs that the current `Robot` projection cannot represent. This is
an early foundation, not the complete typed ontology, constraints system, or
all-family acceptance gate. `check`, `build`, `run` and `deploy` still use the
narrower runtime projection. See `NELO-Studio/docs/RSS_LANGUAGE_SPEC.md` for
the language-completion gate and the later adapter phase.

## Grammar

```
document      := [version_decl] statement*
version_decl  := 'rss_version' ':' STRING ';'
statement     := component_def | robot_def
component_def := 'component' name '{' block_body '}'
robot_def     := 'robot' name '{' block_body '}'
name          := STRING | IDENT

block_body    := block_item*
block_item    := use_directive | parameter | selector_rule | property | nested_block
use_directive := 'use' name ';'
parameter     := CUSTOM_PROP ':' value ';'
property      := IDENT ':' value ';'
nested_block  := IDENT [IDENT] '{' block_body '}'   # 2nd IDENT is an optional label
selector_rule := '#' IDENT '{' block_body '}' | '.' IDENT '{' block_body '}'
               | IDENT '[' IDENT '=' STRING ']' '{' block_body '}'
value         := STRING | NUMBER | IDENT | var_ref | calc_expr | array
var_ref       := 'var' '(' CUSTOM_PROP ')'
calc_expr     := 'calc' '(' expression ')'
expression    := term (('+' | '-') term)*
term          := unary (('*' | '/') unary)*
unary         := ('+' | '-') unary | primary
primary       := NUMBER | var_ref | function_call | '(' expression ')'
function_call := FUNC '(' expression (',' expression)* ')'
FUNC          := abs | sqrt | sin | cos | tan | asin | acos | atan | atan2 | min | max
array         := '[' (value (',' value)*)? ']'
```

New runtime-targeted files should begin with `rss_version: "1.0";`. The
backend-independent model checker also accepts `rss_version: "2.0";` with
strict units for its currently typed fields; `check`, `build`, `run` and
`deploy` intentionally reject 2.0 until language completion and adapters are
specified. Headerless files remain readable as legacy RSS during migration.
External components used by a versioned RSS 2.0 document must also declare
RSS 2.0. RSS 1.0 may import an unversioned legacy library. Nested imports
resolve relative to the library that declares them before checking the root
file's `--rss-path` directories.
This format-version gate does not mean every robot feature or backend is
supported yet; check the paired
`NELO-Studio/docs/RSS_LANGUAGE_SPEC.md` for capability status before relying
on a model feature.

- `// comment` to end of line.
- Strings: `"..."` (supports `\"`, `\\`, `\n`, `\t`).
- Numbers: an optional unit suffix with no space — `650mm`, `12m`, `360deg`,
  `1.5m/s`, `400hz`, `24V`, `2mm/s^2`, or a bare number (`6`, `10`). The
  shared RSS unit registry tracks dimensions and converts recognized units to
  SI. It covers lengths/areas/volumes, mass, time, angles and angular rates,
  linear speed/acceleration, force/torque/inertia, frequency, pressure,
  current/voltage/power/energy/charge, fluid viscosity, thermal transfer,
  electromagnetic quantities, jerk, and temperature. RSS 1.0 still accepts
  bare values in legacy fields. RSS 2.0 `model-check` requires explicit units
  for the physical fields currently covered by the semantic checker.
- Idents (bare words like `humanoid`, `matte`, `differential-drive`) may
  contain letters, digits, `_` and `-`. Namespaced extension block names use
  `vendor::kind` syntax.
- Arrays: `[600mm, 450mm, 250mm]`.
- A block can carry an optional label — `arm left { ... }`, `lidar front
  { ... }` — used to disambiguate multiple instances of the same block type.
- `component` blocks can declare reusable `--parameters`; each `use` site can
  override them in its own scope. Parameter references are resolved before
  the semantic model or supported runtime projection is built.
- `calc(...)` supports `+`, `-`, `*`, `/` and parentheses. Addition and
  subtraction require matching dimensions; multiplication and division
  combine dimensions, and division by zero fails validation. Use units on
  physical literals, for example `calc(2 * 150mm)` or
  `calc(var(--reach) / 3)`.
  The deterministic scalar functions `abs`, `sqrt`, `sin`, `cos`, `tan`,
  `asin`, `acos`, `atan`, `atan2`, `min` and `max` are also supported with
  dimension checks; for example `calc(sin(30deg) * 200mm)` is a length.
  `Nm` and `J` have distinct RSS dimensions because the language tracks angle.

## Language validation and backend projection

`stacc rss model-check design.rss` validates RSS references, common physical
field dimensions, and model structure without asking a simulator or file-format
adapter to accept the design. The returned Python API is
`stacc.rss.build_model(document)`; its
`RobotModel` keeps source locations, symbol/string distinctions, dimensioned
SI quantities and a recursive design tree. Its kinematic edges allow loops
and multiple roots. The runtime compiler remains narrower and may reject an
RSS-valid model when its current tree representation cannot lower it.
`RobotModel.to_dict()` and `RobotModel.from_dict()` round-trip the design
with schema version `rss-semantic-model/0.4`, including source file locations
for imported and embedded blocks, and rerun reference checks on import.
Versions 0.1, 0.2 and 0.3 still load.

The initial domain checks validate mimic-joint cycles and coordinate types,
gear/coupling/contact/tendon/loop references, and required reference counts
for common mobile systems. They preserve the declared relation data in the
semantic model; they do not solve a closed mechanism or run a mobility model.

For example, a parallel mechanism can have several joints that close a loop.
`model-check` can preserve and validate its declared graph; `stacc rss build`
still reports that its current runtime projection requires a rooted tree.
Neither result claims that a simulator can solve the constraint yet.

### Typed extension blocks

Robot builders can define reusable, versioned field schemas for new mechanism
blocks. Extension schemas are data-only: they validate namespaced blocks and
cannot execute code or make a backend claim. A model containing an extension
must be checked with the same schema so the field meaning can be revalidated
after serialization.

```rss
robot tendon_arm {
    link base {}
    link tool {}
    org::tendon_path shoulder_route {
        anchors: [base, tool];
        stiffness: 200N/m;
    }
}
```

An example `tendon.schema.json` is:

```json
{
  "schema_id": "org.example.robot-mechanisms",
  "version": "1.0",
  "block_kind": "org::tendon_path",
  "fields": {
    "anchors": {"kind": "array", "item_kind": "symbol", "reference_kind": "link", "required": true, "min_items": 2},
    "stiffness": {"kind": "number", "dimension": [0, 1, -2, 0, 0, 0], "required": true, "minimum": 0}
  }
}
```

Then validate without selecting an adapter:

```sh
stacc rss model-check examples/extensions/tendon_mechanism.rss --schema examples/extensions/tendon.schema.json
```

The complete runnable example lives in `examples/extensions/tendon_mechanism.rss`
with its field contract in `examples/extensions/tendon.schema.json`.

Dimension vectors follow `[length, mass, time, current, temperature, angle]`;
numeric bounds apply to normalized SI values. `build_model()` accepts the
same `ExtensionSchema` definitions in Python, and `RobotModel.from_dict()`
requires the same schemas for extension-bearing serialized models.
`reference_kind` may name any RSS block kind, including a namespaced extension
kind; standard `sensor` and `actuator` references also include their concrete
subtypes.

Named `asset` and `material` records are preserved in the canonical model.
Mesh geometry can refer to an asset by name and geometry can refer to a
material by name. Assets accept a URI/path plus an optional SHA-256 digest and
byte size. `resolve_model_assets()` and `stacc rss model-check --verify-assets`
resolve local files beside their declaring RSS file, constrain paths to the
selected workspace, and verify declared digest/size values. `package://name/path`
uses an explicit package root or a same-named workspace directory; network URI
schemes are rejected so model checking never downloads content. Helical/screw
joint pitch uses `m/rad` or `mm/rad`.

## Semantic mapping (RSS → `Robot`)

### Explicit rigid links and joints

For a family-independent robot model, RSS 1.0 can declare named rigid links
and connect them with joints. This path compiles one rooted tree into STACC's
Robot/RIR model; it does not yet provide general coordinate frames, closed
loops, mimic joints or complete backend parity.

```rss
robot arm {
    base: fixed;
    link base_link {
        mass: 2kg;
        visual { shape: box; dimensions: [200mm, 200mm, 80mm]; }
        collision { shape: box; dimensions: [200mm, 200mm, 80mm]; }
    }
    link upper_arm {
        mass: 0.8kg;
        visual { shape: cylinder; radius: 35mm; length: 300mm; }
    }
    joint shoulder {
        parent: base_link;
        child: upper_arm;
        type: revolute;
        axis: [0, 1, 0];
        origin: [0, 0, 80mm, 0deg, 0deg, 0deg];
        limits: [-90deg, 90deg];
        max_velocity: 90deg/s;
        max_effort: 18Nm;
    }
    actuator shoulder_drive { joint: shoulder; type: servo; interface: can; current_limit: 500mA; }
    frame camera_mount { parent: upper_arm; origin: [0, 0, 100mm, 0deg, 0deg, 0deg]; }
    sensors { camera wrist_camera { frame: camera_mount; } }
}
```

Link masses and geometry dimensions must be finite and positive. A link needs
an inertia block or visual geometry (which currently supplies an estimated
solid-shape inertia). `joint.origin` places the child link relative to its
parent; `link.origin` specifies the inertial/center-of-mass pose inside that
link. Visual and collision geometry are represented separately in RSS, RIR
and URDF. The current MuJoCo adapter fails closed for rotated inertial frames,
off-diagonal inertia, or different visual and collision shapes. A joint's
parent and child must name declared links; the graph must have exactly one
root and no disconnected links. Actuators bind to declared joints. Sensor
mounts must name declared links; a sensor without a registered runtime
driver remains inert metadata. `mA` converts to amperes for current limits.
Fixed frame blocks may parent a link, another frame, or `world`; the compiler
checks the parent chain for missing references and cycles, then includes it in
RIR. Current simulator/device drivers do not yet place sensors through these
arbitrary frame chains.

| RSS block | Becomes |
|---|---|
| `body` / `chassis` | The robot's root `Link`. A robot with legs, wheels or rotors, or a `differential-drive`/`ackermann`/`mecanum`/`omni` chassis, is free to move (`robot.fixed_base = False`); anything else is fixed to the floor. `base: fixed;` / `base: free;` overrides that. |
| `arm` / `leg` / `wheel` / `gripper` / `head` / `rotor` (directly under the robot, or nested one level inside `actuators { }`) | A child `Link` + `Joint`, mounted on the body — see "Where limbs go" below. `wheel` gets a `continuous` joint, `rotor` a fixed joint plus a thrust actuator, everything else `revolute`. |
| ...with `joints: N` (N > 1) | An **N-segment serial chain** instead of a single joint — `arm left { joints: 6; reach: 900mm; }` produces `arm_left_1 … arm_left_6`, each its own revolute joint, `reach` split evenly across segments. |
| `sensors { ... }` | Each child becomes a sensor via `Robot.attach_sensor`. `lidar`/`camera`/`imu` kinds are wired to the **real** `stacc.sensors` drivers (so they produce actual MuJoCo-backed data in `stacc rss run --sim`); any other kind falls back to a generic, inert `SensorSpec` so nothing is silently dropped. |
| `appearance` / `style` | Real CSS-like selectors + cascade — see "Styling: selectors, variables, cascade" below. |
| `component "name" { ... }` + `use name;` | The component's properties and custom parameters become **defaults** (the using block's values win on conflict); its child blocks are prepended. Applied recursively at every nesting depth, with cycle detection. |
| `use "path/to/file.rss:name";` | Cross-file component reuse — resolves against the declaring file's directory, then the root file's directory and `--rss-path` directories; versioned files must match the importing RSS version. |
| Anything else at the top level (e.g. a `navigation { ... }` block) | Not a recognized structural block, so nothing is built from it — but it's **never silently dropped**: its properties land in `robot.rss_metadata[block_name]`, and a warning is emitted (`stacc rss check`/`build` print it; also available as `robot.rss_warnings`). |
| Any property that doesn't map onto a `Link`/`Joint`/`Geometry` field (`payload`, `actuator`, `motor`, sensor `model:` strings, ...) | Preserved verbatim in `robot.rss_metadata[link_name]`, unit-normalized, so it's inspectable even though nothing consumes it structurally yet. |

## Where limbs go

Each limb's first joint sits on the body's surface, chosen from its label,
and each segment hangs **off** its joint (so joints pivot at the end of a
segment, the way real hardware does). +X is forward, +Y is left (ROS REP 103).

| Limb | Mounted | Grows |
|---|---|---|
| `leg` | under the body, at the corner its label names (`front_left`, `rear_right`, `fl`, `rr`, …; unlabeled legs fill corners in order) | down |
| `wheel` | on the side its label names, axle along Y, at the front/rear its label names | — |
| `rotor` | on top, at a corner | — |
| `arm` / `head` | on top, offset by `left`/`right`/`front`/`rear` in the label | up |
| `gripper` | at the tip of the arm with the same label (or the first arm) | up |

- `at: [x, y, z];` places the first joint explicitly (metres from the body's centre).
- `axes: [z, y, y];` (or `axis: z;` for a one-joint limb) sets each joint's rotation axis.
  Defaults: legs `x, y, y` (hip abduction, hip flexion, knee), arms
  `z, y, y, x, y, x` (base yaw, shoulder, elbow, wrist roll/pitch/roll), heads `z, y`.
- Fixed robots stand on the floor; mobile robots spawn just above it.
- A body resting only on two centre-line wheels tips over; the compiler warns.

## Joints and motors

| Property | Meaning |
|---|---|
| `effort: 2.5Nm;` | Motor stall torque — the most the joint can apply (MuJoCo `forcerange`). |
| `speed: 300rpm;` (also `deg/s`, `rad/s`; alias `velocity:`) | Motor no-load speed. |
| `damping: 0.1;` | Viscous joint damping, N·m·s/rad. |
| `friction: 0.02;` | Dry (Coulomb) joint friction, N·m (MuJoCo `frictionloss`). |
| `limits: [-90deg, 45deg];` | Range of a revolute joint. |

With both `effort` and `speed`, the joint behaves like a DC motor: available
torque falls linearly with speed, τ = τ_cmd − (effort / speed)·ω, so a wheel
settles at a top speed instead of accelerating forever. (`speed` without
`effort` is recorded and warned about.) Joints are servoed by MuJoCo itself —
a position actuator integrated implicitly, stable at any gains — and the
torque reported is what was actually applied.

## Rotors

`rotor front_left { thrust: 6N; radius: 64mm; }` is a thrust actuator on top
of the body: force along the rotor's axis, up to `thrust:` newtons, plus a yaw
reaction torque of `torque_ratio:` (default 0.016 m) per newton, opposite to
its `spin:` (`cw`/`ccw`; default is the X-quad pattern — front-left and
rear-right counter-clockwise). Command it through the runtime API with
`{"thrusts": [N, ...]}` (`command_thrusts` in the Python/C++/Rust clients), in
the order listed by telemetry's `thrusters`.

## RSS inside Python, C++ and Rust

A program can carry its robot's description between `<<<RSS>>>` and
`<<</RSS>>>`, somewhere its own language ignores:

```python
from stacc.rss import rss
ROBOT = rss("""<<<RSS>>>
robot scout { chassis { shape: differential-drive; } wheel front_left { radius: 60mm; } }
<<</RSS>>>""")
```

```cpp
/* <<<RSS>>>
robot arm { body { shape: box; } arm main { joints: 3; reach: 600mm; } }
<<</RSS>>> */
```

Lines may also share a comment leader (`# `, `// `, ` * `), which is
stripped. A file may hold several blocks (e.g. a component library and a
robot). Errors are reported at the line and column of the host file.

- Python: `rss(text)` compiles an inline description; `this_file()` compiles
  the calling file's blocks; `load_file(path)` compiles any `.rss` or host file.
- `stacc rss check|build|run|deploy` accept `.py`/`.cpp`/`.rs` files directly.
- The daemon's `/v1/rss/compile`, `/v1/rss/load` and `/v1/runtime/load_project`
  accept a whole host file; `RuntimeClient.load_file(__file__)` (Python),
  `stacc::Runtime::load_file(__FILE__)` (C++, `bindings/cpp/stacc_runtime.hpp`)
  and `Runtime::load_file(file!())` (Rust, `bindings/rust/stacc_runtime`) send it.
- Examples: `examples/embedded/scout_rover.py`, `examples/embedded/arm_reach.cpp`,
  `bindings/rust/stacc_runtime/examples/quadruped_crouch.rs`.

## Importing a `.rss` file into Python

Keep the robot in `design.rss` and the behaviour in Python. After
`import stacc.rss`, a `.rss` file imports like a module — found next to the
running script, on `sys.path`, or inside a package — and its contents come
with it:

```python
import stacc.rss
from design import robot, joints, classes, components

robot                                   # the compiled Robot
joints.leg_front_left_1                 # a Joint (also joints["leg_front_left_1"])
[j.name for j in classes.lead_leg.joints]   # joints of every part with `class: lead_leg;`
components["servo_leg"]                 # {"joints": 3, "reach": 0.35, ...} in SI units
```

| Name | What it is |
|---|---|
| `robot` | The robot, when the file defines exactly one. |
| `<robot name>`, `robots` | Every robot, by name. |
| `joints`, `links`, `sensors` | The robot's parts in compile order; attribute or `["name"]` access, iterable. |
| `classes` | Each RSS `class:` name → `.links` and `.joints` tagged with it. |
| `components` | Each `component` definition's own properties, unit-normalized. |
| `warnings`, `source` | Compile warnings; the file's text. |

- A `.py` module with the same name wins over the `.rss` file.
- `importlib.reload(design)` recompiles after an edit.
- A path that isn't a valid module name loads with
  `stacc.rss.module("./parts/arm-v2.rss")` (relative to the calling file).
- Syntax and compile errors are raised at import time, with the `.rss`
  file's line and column.

## Using a `.rss` file from C++ and Rust

C++ and Rust load the robot at run time through the bindings — the daemon
compiles it, so no Python is involved:

```cpp
stacc::Runtime rt;
rt.load_file("design.rss");        // `use "parts.rss:x";` resolves next to design.rss
```

For the names at compile time, generate declarations from the file:

```bash
python -m stacc.rss.codegen design.rss --lang cpp    # -> design.rss.hpp
python -m stacc.rss.codegen design.rss --lang rust   # -> design.rss.rs
```

```cpp
#include "design.rss.hpp"                           // C++17
cmd[design::joints::leg_front_left_1_joint] = 0.4;
for (std::size_t j : design::classes::lead_leg) ...
```

```rust
#[path = "design.rss.rs"]
mod design;
cmd[design::joints::LEG_FRONT_LEFT_1_JOINT] = 0.4;
for j in design::classes::LEAD_LEG { ... }
```

Joint indices follow the runtime's joint order (fixed joints included), so they
index the command and state arrays of the shared-memory channel directly, and a
misspelled joint is a compile error. Each file also has `robot_name`, `dof`,
`joints::count`/`names`, `links`, and one array per RSS `class:`. The daemon
serves the same output at `POST /v1/rss/codegen {source, file, lang}`.
NELO Studio regenerates `design.rss.hpp` / `design.rss.rs` whenever
`design.rss` changes, for any open file that includes it.

## Styling: selectors, variables, cascade

`appearance` / `style` blocks (the two names are aliases) support real
CSS-like selectors, `--custom-properties`, and a cascade — not just
per-link flat colors keyed by exact name.

```
robot demo {
    body { shape: box; }
    arm left_arm { joints: 3; class: primary; }
    arm right_arm { joints: 3; }

    sensors {
        camera front { model: realsense-d455; }
    }

    style {
        --primary: "#151515";
        --accent: "#00ffaa";

        body { color: var(--primary); }        // element type -> root link
        arm  { color: "#333333"; }              // element type -> every arm segment
        #left_arm { color: "red"; }              // id (a block's label) -> that whole limb
        .primary { emission: "yellow"; }         // class (declared via `class: primary;`)
        sensor[type="camera"] { color: "black"; } // attribute selector on sensor kind
        joint { material: "steel"; }             // element type -> every joint
    }
}
```

- **Element type selectors** — a bare `chassis`/`body`/`arm`/`leg`/`wheel`/
  `gripper`/`head`/`joint`/`sensor` matches every compiled element of that
  type (every segment of every multi-joint chain, every joint, every
  sensor).
- **`#id` selectors** — the id is a limb's own **label** (`arm left_arm { }`
  → `#left_arm`). Matches every link generated from that labeled block
  (all segments of a multi-joint chain share one id), so you can restyle
  one specific limb without touching the others.
- **`.class` selectors** — declare `class: name;` (or `classes: [a, b];`
  for more than one) on any structural block or sensor; `.name { ... }`
  then matches everything tagged with it.
- **Attribute selectors** — `sensor[type="camera"]` / `sensor[type="lidar"]`
  / `sensor[type="imu"]` match sensors by kind; any other
  `sensor[key="value"]` matches against that sensor's own metadata
  properties.
- **`--custom-properties` and `var()`** — declare `--name: value;` directly
  inside a `style`/`appearance` block (order matters: a `--x` can reference
  an earlier `--y`, not a later one), then use `var(--name)` anywhere a
  value is expected. Referencing an undeclared property is a real compile
  error (`RSSCompileError`), not a silent no-op.
- **Named colors** — `color: "red";`, `"black"`, `"white"`, and a small set
  of other CSS-style names work alongside hex strings (`"#RRGGBB"` /
  `"#RRGGBBAA"`); both must still be quoted like every other RSS string.
- **Cascade** — when more than one rule matches the same target, the
  highest-specificity rule wins (`#id` > `.class`/`attr[...]` > bare
  element type), and among equal-specificity rules the one written later
  wins — real CSS semantics, not "last rule in the file always wins."
- **Backward compatible** — the original addressing mode still works
  exactly as before: a bare child block whose name is either the root
  block's own name (`chassis`/`body`) or an exact compiled link name
  (e.g. spelling out `arm_left` directly) targets that one link, at the
  same specificity as an `#id` selector.
- **Real material properties** — `material: <name>;` applies a named preset
  (`aluminum`, `steel`, `brushed_steel`, `brass`, `copper`, `carbon_fiber`,
  `plastic`, `rubber`, `wood`, `glass`, `brushless`, `servo`) that sets real
  color + `metallic`/`roughness`; an explicit `color:`/`metallic:`/
  `roughness:` on the same block still wins for that specific field.
  `emission: "#RRGGBB";` and `transparency: 0..1;` (or `opacity: 0..1;`,
  its inverse) are real too. All of it is applied to `Link.visual`/
  `Link.collision` and flows into real output: MJCF gets a real
  `<asset><material>` (referenced by the geom instead of a placeholder
  rainbow color), SDF/Gazebo gets a real `<material><pbr><metal>` block.
  URDF has no material model beyond flat color at the format level, so it
  honestly only carries `color:` there — not a stacc limitation, a URDF one.
  Anything targeting a `sensor`/`joint` (which have no `Geometry` to color)
  is still captured faithfully in `.properties`/`robot.rss_metadata`.

## From idea to physical robot

`stacc rss build`/`deploy` cover the rest of the pipeline beyond simulation —
each one does real, honest work, with an explicit boundary where "honest"
means "tells you when it can't do something" rather than faking it:

- **`--format stl`** (`stacc/rss/mesh_export.py`) — one real, watertight STL
  per link (via `trimesh`, sized to the link's actual dimensions) plus a
  best-effort merged `<robot>_assembly.stl` for a print preview, written to
  `build/parts/`. **Limitation**: RSS's `Geometry` only models box/cylinder/
  sphere/mesh primitives — no fillets, chamfers, or CSG (holes, unions,
  subtractions). Real parametric CAD features like that need an actual
  B-Rep solid-modeling kernel (OpenCASCADE), which isn't wired in here; a
  link with an unrecognized/missing mesh is skipped with a warning, never
  given fake geometry.
- **`--format bom`** (`stacc/rss/bom.py`) — a real procurement checklist
  (`build/bom.csv`/`build/bom.md`) listing every link (as a part to print),
  every actuated joint (with its `actuator`/`motor` value from the `.rss`
  file), and every sensor (with its `model:` value). **Limitation**: names
  are exactly what you wrote in the `.rss` file — not resolved to a real
  distributor SKU, price, or datasheet (no parts database or internet
  lookup is available here). It's a shopping list, not a quote.
- **`stacc rss deploy <file.rss> <ip>`** — compiles the robot, writes a URDF
  + a **template** `src/robot.py` control script (one `MotorDriver`/`GPIO`
  stub per actuated joint, named from the joint), then uses the real SSH/
  SFTP client in `stacc.hal.deploy.Deployer` to connect to `<ip>` and upload
  it. A failed connection is reported as a failure and stops there — it
  never prints a fake "deployed successfully". **Limitation**: the control
  script's GPIO pins are always `None  # TODO` — physical wiring is
  something only you know, so it's generated as a template to fill in, not
  an autonomous guess. `stacc build --target=arduino/esp32/stm32` is
  refused outright with the same honesty: stacc has no C/C++ toolchain and
  generates no microcontroller firmware; use `stacc.hal.boards
  .FirmwareUploader` to flash a firmware image you already have.

The HAL layer these commands build on (`stacc/hal/gpio.py`, `motor.py`,
`serial_comm.py`, `can.py`, `i2c.py`, `spi.py`) does genuine hardware I/O on
Linux/Raspberry Pi/Jetson (falling back to an in-memory simulation only when
the actual library/hardware isn't present) — it isn't RSS-specific, RSS just
generates a starting point that targets it.

## Known simplifications (by design, for this version)

- A multi-joint limb (`joints: N`) is a straight serial chain. Axes, limits
  and motor properties apply to every joint of the limb alike; non-serial
  (closed-loop, differential, parallel) topologies aren't supported.
- Sensor `model:` strings (`rplidar-a2`, `realsense-d455`, ...) aren't
  matched to specific hardware profiles — only the generic sensor *kind*
  (`lidar`/`camera`/`imu`) selects a real driver; the model name is kept as
  metadata for now.
- `color:`/`material:`/`metallic:`/`roughness:`/`emission:`/`transparency:`
  all have real effects now (see "Styling" above), but still per whole
  link, not per-geometry — no texture maps/UVs, no decals, and URDF export
  only ever carries flat color (a real limit of the URDF format, not of
  stacc).
- Cross-file `use` resolves one file deep per reference (a library file can
  itself `use` other libraries — that's supported — but there's no package
  manager or versioning around it, just relative paths / `--rss-path`).
- No parametric expressions (`radius: radius * 2`), CSG, fillets/chamfers,
  constraints, or STEP export — see "From idea to physical robot" above.
  These need a real CAD kernel and are a separate, much larger effort.

## Reference examples

See `examples/*.rss`:

- `warehouse_bot.rss` — wheeled mobile robot, sensors, `actuators { }`.
- `arm_6dof.rss` — a 6-joint serial arm via `joints: 6`.
- `quadruped.rss` — four 3-joint legs (12 DOF total).
- `drone.rss` — a quadcopter with IMU/GPS/camera.
- `factorybot.rss` / `lib_industrial_arm.rss` / `factorybot_shared_lib.rss` —
  same-file vs. cross-file `component`/`use` reuse, side by side.
- `styled_quadruped.rss` — the same shape as `quadruped.rss`, demonstrating
  `--variables`, element/`#id`/`.class`/`attr[...]` selectors, and cascade.
