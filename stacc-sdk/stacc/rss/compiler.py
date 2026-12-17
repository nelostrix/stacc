"""Compiles a parsed RSS `Document`/`RobotDef` into a `stacc.core.robot_base.Robot`.

Semantic mapping (deliberately simple for the MVP — see the plan for the
documented fast-follows):

- `body` / `chassis` block  -> the robot's root `Link`.
- `arm` / `leg` / `wheel` / `gripper` / `head` blocks (whether directly under
  the robot, or nested one level inside an `actuators { ... }` container)
  -> one child `Link` + `Joint` each, attached to the root link. A named
  limb block produces a single Link+Joint pair, not an N-DOF serial chain,
  even when a `joints: N` property is given — that's stored as metadata
  instead. `wheel` gets a `continuous` joint; everything else `revolute`.
- `sensors { ... }` block -> each child becomes a `SensorSpec` attached via
  `Robot.attach_sensor`.
- `appearance` / `style` block -> `color` on a child whose name matches the
  root block's name (or an existing limb's link name) is applied to that
  link's `Geometry.color`.
- Anything else (payload, actuator/motor names, sensor models, fov, ...)
  that doesn't map onto a stacc dataclass field is preserved verbatim on
  `robot.rss_metadata[link_name]` so it isn't silently dropped.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Dict, FrozenSet, List, Optional, Tuple

from stacc.core.link import Geometry, Inertia, Link
from stacc.core.joint import Joint
from stacc.core.robot_base import Robot
from stacc.rss.ast_nodes import (
    Block, ComponentDef, Document, Expression, FunctionCall, IdentifierValue, NumberValue, RobotDef,
    Value, VarRef,
)
from stacc.rss.errors import RSSCompileError, RSSSyntaxError
from stacc.rss.versions import LEGACY_VERSION, require_matching_version, require_runtime_version
from stacc.rss.parser import parse
from stacc.rss.units import (
    ANGLE, ANGULAR_SPEED, CURRENT, DIMENSIONLESS, FORCE, LENGTH, LINEAR_SPEED, MASS, Quantity,
    MASS_MOMENT_OF_INERTIA, TORQUE, UnitError, quantity, require_dimension,
)

ROOT_BLOCK_NAMES = {"body", "chassis"}
LIMB_BLOCK_NAMES = {"arm", "leg", "wheel", "gripper", "head", "rotor"}
CONTAINER_BLOCK_NAMES = {"actuators"}
SENSOR_CONTAINER_NAMES = {"sensors"}
APPEARANCE_CONTAINER_NAMES = {"appearance", "style"}
EXPLICIT_TREE_BLOCK_NAMES = {"link", "joint", "actuator", "frame"}
KNOWN_GEOMETRY_SHAPES = {"box", "cylinder", "sphere", "mesh"}
MOBILE_SHAPES = {"differential-drive", "ackermann", "mecanum", "omni", "omnidirectional"}

SUPPORTED_RSS_VERSION = LEGACY_VERSION


@dataclass
class SensorSpec:
    """A sensor declared in RSS, kept generic since RSS doesn't (yet) map
    model strings like "rplidar-a2" onto stacc's concrete sensor driver
    classes in stacc.sensors.*.

    `enabled = False` (with no-op `should_update`/`read`) is a deliberate
    MVP simplification: there's no real driver behind this sensor, so the
    sim loop (`stacc/sim/engine.py`'s `Robot.sensors` iteration, which
    expects `.enabled`/`.should_update(t)`/`.read()`) must treat it as
    inert rather than crash on it.
    """

    kind: str
    label: Optional[str]
    properties: Dict[str, Any] = field(default_factory=dict)
    enabled: bool = False

    @property
    def name(self) -> str:
        """Same naming the real drivers use, so telemetry, capabilities and the
        sensor list treat this inert sensor like any other instead of crashing."""
        return f"{self.kind}_{self.label}" if self.label else self.kind

    def should_update(self, t: float) -> bool:  # pragma: no cover - inert stub
        return False

    def reset(self) -> None:  # pragma: no cover - inert stub
        return None

    def read(self) -> None:  # pragma: no cover - inert stub
        return None

    def to_dict(self) -> Dict[str, Any]:
        """Serialize inert generic sensors without pretending they are live drivers."""
        return {
            "name": self.name,
            "type": self.kind,
            "kind": self.kind,
            "label": self.label,
            "properties": dict(self.properties),
            "enabled": self.enabled,
            "mount": getattr(self, "_mount_position", None),
        }

    def __repr__(self) -> str:  # pragma: no cover - cosmetic
        return f"SensorSpec(kind={self.kind!r}, label={self.label!r})"


def normalize(value: Value) -> Any:
    """Convert a parsed Value into plain Python data, normalizing units to SI."""
    if isinstance(value, Quantity):
        return value.magnitude
    if isinstance(value, NumberValue):
        if value.unit is None:
            return value.value
        return quantity(value.value, value.unit).magnitude
    if isinstance(value, list):
        return [normalize(v) for v in value]
    if isinstance(value, IdentifierValue):
        return str(value)
    return value  # already a plain str


def _assert_dimension(raw: Any, expected: Tuple[int, int, int, int, int, int], message: str) -> None:
    """Apply the shared RSS dimensional registry to one numeric literal.

    Bare values remain accepted in RSS 1.0 for compatibility. RSS 2.0 will
    make unit requirements explicit per field in its typed schema.
    """
    if isinstance(raw, Quantity):
        if raw.dimension == expected or raw.dimension == DIMENSIONLESS:
            return
        raise RSSCompileError(message)
    if not isinstance(raw, NumberValue):
        return
    try:
        require_dimension(raw.value, raw.unit, expected, field="RSS property", allow_unitless=True)
    except UnitError as exc:
        raise RSSCompileError(message) from exc


# A small, deliberately non-exhaustive set of CSS-style named colors —
# common enough (black/white/red/...) that requiring hex for them would be
# an odd papercut for a language explicitly modeled on CSS.
_NAMED_COLORS = {
    "black": "#000000", "white": "#ffffff", "red": "#ff0000",
    "green": "#008000", "blue": "#0000ff", "yellow": "#ffff00",
    "orange": "#ffa500", "purple": "#800080", "gray": "#808080",
    "grey": "#808080", "cyan": "#00ffff", "magenta": "#ff00ff",
    "silver": "#c0c0c0", "gold": "#ffd700", "brown": "#a52a2a",
    "transparent": "#00000000",
}


def _hex_to_rgba(color: str) -> Optional[List[float]]:
    named = _NAMED_COLORS.get(color.lower())
    s = (named or color).lstrip("#")
    if len(s) not in (6, 8):
        return None
    try:
        r = int(s[0:2], 16) / 255.0
        g = int(s[2:4], 16) / 255.0
        b = int(s[4:6], 16) / 255.0
        a = int(s[6:8], 16) / 255.0 if len(s) == 8 else 1.0
        return [r, g, b, a]
    except ValueError:
        return None


# Named `material:` presets — real metallic/roughness/tint defaults, not
# just a label kept in metadata. An explicit `color:`/`metallic:`/
# `roughness:` alongside `material:` on the same block still wins (applied
# after the preset in `_apply_visual_properties`), so the preset is only
# ever a starting point, never a silent override of what you actually wrote.
MATERIAL_PRESETS: Dict[str, Dict[str, Any]] = {
    "aluminum":     {"color": [0.75, 0.76, 0.78, 1.0], "metallic": 0.9, "roughness": 0.35},
    "steel":        {"color": [0.56, 0.57, 0.58, 1.0], "metallic": 0.85, "roughness": 0.3},
    "brushed_steel": {"color": [0.6, 0.6, 0.62, 1.0], "metallic": 0.8, "roughness": 0.5},
    "brass":        {"color": [0.71, 0.65, 0.26, 1.0], "metallic": 0.85, "roughness": 0.3},
    "copper":       {"color": [0.72, 0.45, 0.2, 1.0], "metallic": 0.9, "roughness": 0.25},
    "carbon_fiber": {"color": [0.08, 0.08, 0.09, 1.0], "metallic": 0.2, "roughness": 0.4},
    "plastic":      {"color": [0.8, 0.8, 0.8, 1.0], "metallic": 0.0, "roughness": 0.6},
    "rubber":       {"color": [0.1, 0.1, 0.1, 1.0], "metallic": 0.0, "roughness": 0.9},
    "wood":         {"color": [0.55, 0.37, 0.2, 1.0], "metallic": 0.0, "roughness": 0.7},
    "glass":        {"color": [0.85, 0.9, 0.95, 0.25], "metallic": 0.0, "roughness": 0.05},
    "brushless":    {"color": [0.15, 0.15, 0.16, 1.0], "metallic": 0.7, "roughness": 0.4},
    "servo":        {"color": [0.2, 0.2, 0.22, 1.0], "metallic": 0.3, "roughness": 0.5},
}


def _apply_visual_properties(geo: Geometry, props: Dict[str, Any]) -> None:
    """Mutate a Geometry's real visual fields from resolved RSS properties.
    Shared by initial construction (`_block_to_geometry`) and the style
    cascade (`_apply_style_rules`) so `material:`/`color:`/`metallic:`/
    `roughness:`/`emission:`/`transparency:`/`opacity:` behave identically
    whether declared directly on a structural block or via a selector rule.
    """
    material_name = props.get("material")
    if isinstance(material_name, str) and material_name in MATERIAL_PRESETS:
        preset = MATERIAL_PRESETS[material_name]
        geo.color = list(preset["color"])
        geo.metallic = preset["metallic"]
        geo.roughness = preset["roughness"]
        geo.material_name = material_name

    color_val = props.get("color")
    if isinstance(color_val, str):
        rgba = _hex_to_rgba(color_val)
        if rgba:
            geo.color = rgba

    metallic_val = props.get("metallic")
    if isinstance(metallic_val, (int, float)):
        geo.metallic = max(0.0, min(1.0, float(metallic_val)))

    roughness_val = props.get("roughness")
    if isinstance(roughness_val, (int, float)):
        geo.roughness = max(0.0, min(1.0, float(roughness_val)))

    emission_val = props.get("emission")
    if isinstance(emission_val, str):
        rgba = _hex_to_rgba(emission_val)
        if rgba:
            geo.emission = rgba[:3]

    # transparency: 0 (opaque) .. 1 (fully transparent); opacity is its
    # inverse. Either can adjust the alpha channel of whatever color is
    # already set (from this same call or an earlier one).
    transparency_val = props.get("transparency")
    if isinstance(transparency_val, (int, float)):
        geo.color = [geo.color[0], geo.color[1], geo.color[2], max(0.0, min(1.0, 1.0 - float(transparency_val)))]
    opacity_val = props.get("opacity")
    if isinstance(opacity_val, (int, float)):
        geo.color = [geo.color[0], geo.color[1], geo.color[2], max(0.0, min(1.0, float(opacity_val)))]


# ══════════════════════════════════════════
# `use` resolution
# ══════════════════════════════════════════


def _load_external_component(
    ref: str,
    search_paths: List[Path],
    file_cache: Dict[str, Document],
    *,
    expected_format_version: str = SUPPORTED_RSS_VERSION,
) -> Tuple[ComponentDef, Dict[str, ComponentDef], Path]:
    """Resolve a cross-file `use "path/to/library.rss:component-name";`
    reference. `path/to/library.rss` is looked up relative to each of
    `search_paths` in order (typically: the directory of the .rss file
    currently being compiled, plus any --rss-path directories) — this is
    the actual "import a stylesheet from elsewhere" behavior; a bare `use
    name;` only ever sees components defined in the same file.
    """
    from stacc.rss.dependencies import split_component_reference
    try:
        file_part, comp_name = split_component_reference(ref)
    except ValueError:
        raise RSSCompileError(
            f"unknown component '{ref}' (referenced via 'use'); for a cross-file "
            f"reference use 'use \"path/to/file.rss:component-name\";'"
        )
    resolved_path = None
    for base in search_paths:
        candidate = Path(base) / file_part
        if candidate.exists():
            resolved_path = candidate
            break
    if resolved_path is None:
        searched = ", ".join(str(p) for p in search_paths) or "(none)"
        raise RSSCompileError(
            f"could not find '{file_part}' for 'use \"{ref}\";' — searched: {searched}"
        )

    cache_key = str(resolved_path.resolve())
    if cache_key not in file_cache:
        try:
            file_cache[cache_key] = parse(resolved_path.read_text(), source_name=str(resolved_path))
        except RSSSyntaxError:
            # Keep the imported file's coordinates and source line intact.
            raise
    doc = file_cache[cache_key]

    require_matching_version(doc.format_version, expected_format_version,
                             span=doc.version_span or doc.span, context=str(resolved_path))

    if comp_name not in doc.components:
        raise RSSCompileError(f"component '{comp_name}' not found in {resolved_path}")
    return doc.components[comp_name], doc.components, resolved_path.resolve()


def _resolve_component(
    name: str,
    components: Dict[str, ComponentDef],
    seen: FrozenSet[str],
    search_paths: List[Path],
    file_cache: Dict[str, Document],
    expected_format_version: str = SUPPORTED_RSS_VERSION,
    *,
    dependency_resolver=None,
    source_name=None,
    use_span=None,
) -> Block:
    if dependency_resolver is not None:
        definition, scope, paths, identity = dependency_resolver.resolve(
            name, components, search_paths, source=source_name, span=use_span,
            expected_version=expected_format_version,
        )
        if identity in seen:
            raise RSSCompileError(f"cyclic component reference involving '{name}'", span=use_span)
        return _resolve_block_uses(
            definition.block, dict(scope), seen | {identity}, list(paths), file_cache,
            expected_format_version=expected_format_version, dependency_resolver=dependency_resolver,
        )
    # Non-workspace validation must apply the same component release contract
    # as workspace resolution, without inventing a filesystem lock.
    from stacc.rss.dependencies import _require_component_version, _version
    requirement = ""
    if "@" in name:
        name, requirement = name.rsplit("@", 1)
        if not name or not requirement:
            raise RSSCompileError("invalid component version constraint", span=use_span)

    def component_body(definition):
        block = definition.block
        if expected_format_version == "1.0" and not requirement:
            return block
        version = block.properties.get("component_version", "")
        try:
            if "component_version" in block.properties:
                _version(version)
            _require_component_version(version, requirement)
        except ValueError as exc:
            raise RSSCompileError(f"component {name!r}: {exc}", span=use_span or block.span) from exc
        if "component_version" not in block.properties:
            return block
        return replace(block,
            properties={k: v for k, v in block.properties.items() if k != "component_version"},
            property_spans={k: v for k, v in block.property_spans.items() if k != "component_version"},
            value_spans={k: v for k, v in block.value_spans.items() if k != "component_version"})
    if name in components:
        if name in seen:
            raise RSSCompileError(f"cyclic component reference involving '{name}'", span=use_span)
        return _resolve_block_uses(
            component_body(components[name]), components, seen | {name}, search_paths, file_cache,
            expected_format_version=expected_format_version,
        )

    if ":" in name and search_paths:
        try:
            comp_def, ext_components, component_path = _load_external_component(
                name, search_paths, file_cache,
                expected_format_version=expected_format_version,
            )
        except RSSCompileError as exc:
            if exc.span is not None:
                raise
            raise RSSCompileError(exc.message, span=use_span) from exc
        if name in seen:
            raise RSSCompileError(f"cyclic component reference involving '{name}'", span=use_span)
        return _resolve_block_uses(
            component_body(comp_def), ext_components, seen | {name},
            [component_path.parent, *search_paths], file_cache,
            expected_format_version=expected_format_version,
        )

    raise RSSCompileError(f"unknown component '{name}' (referenced via 'use')", span=use_span)


def _resolve_block_uses(
    block: Block,
    components: Dict[str, ComponentDef],
    seen: FrozenSet[str],
    search_paths: List[Path],
    file_cache: Dict[str, Document],
    *,
    expected_format_version: str = SUPPORTED_RSS_VERSION,
    dependency_resolver=None,
) -> Block:
    """Merge `use` directives: a used component's properties become defaults
    (the block's own properties win), and its child blocks are prepended.
    Applied recursively at every nesting depth.
    """
    merged_properties = dict(block.properties)
    merged_property_spans = dict(block.property_spans)
    merged_value_spans = dict(block.value_spans)
    merged_var_decls: Dict[str, Any] = {}
    merged_var_spans: Dict[str, Any] = {}
    merged_children = list(block.children)
    property_providers = {}
    parameter_providers = {}

    for index, used_name in enumerate(block.uses):
        try:
            used_block = _resolve_component(
                used_name, components, seen, search_paths, file_cache,
                expected_format_version=expected_format_version,
                dependency_resolver=dependency_resolver,
                source_name=block.span.source_name if block.span else None,
                use_span=block.use_spans[index] if index < len(block.use_spans) else block.span,
            )
        except RSSCompileError as exc:
            span = block.use_spans[index] if index < len(block.use_spans) else block.span
            if exc.span is None:
                raise type(exc)(exc.message, span=span) from exc
            exc.import_span = span
            raise
        for k, v in used_block.properties.items():
            if (dependency_resolver is not None or expected_format_version == "2.0") and k not in block.properties and k in property_providers:
                raise RSSCompileError(
                    f"component property {k!r} is supplied by both {property_providers[k]!r} "
                    f"and {used_name!r}; override it explicitly in the consuming block",
                    span=block.use_spans[index] if index < len(block.use_spans) else block.span,
                )
            property_providers[k] = used_name
            if k not in merged_properties:
                merged_properties[k] = v
                if k in used_block.property_spans:
                    merged_property_spans[k] = used_block.property_spans[k]
                if k in used_block.value_spans:
                    merged_value_spans[k] = used_block.value_spans[k]
        for name, value in used_block.var_decls.items():
            if (dependency_resolver is not None or expected_format_version == "2.0") and name not in block.var_decls and name in parameter_providers:
                raise RSSCompileError(
                    f"component parameter {name!r} is supplied by both {parameter_providers[name]!r} "
                    f"and {used_name!r}; override it explicitly in the consuming block",
                    span=block.use_spans[index] if index < len(block.use_spans) else block.span,
                )
            parameter_providers[name] = used_name
            # Component declarations establish defaults. If two components
            # provide the same parameter, the first `use` wins; the consuming
            # block's declarations below always override both.
            if name not in merged_var_decls:
                merged_var_decls[name] = value
                if name in used_block.var_spans:
                    merged_var_spans[name] = used_block.var_spans[name]
        merged_children = list(used_block.children) + merged_children

    # Add local variables after component defaults so local declarations can
    # refer to component parameters and still override a same-named default.
    for name, value in block.var_decls.items():
        merged_var_decls[name] = value
        if name in block.var_spans:
            merged_var_spans[name] = block.var_spans[name]

    resolved_children = [
        _resolve_block_uses(
            c, components, seen, search_paths, file_cache,
            expected_format_version=expected_format_version,
            dependency_resolver=dependency_resolver,
        )
        for c in merged_children
    ]
    return Block(
        name=block.name,
        label=block.label,
        properties=merged_properties,
        children=resolved_children,
        uses=[],
        selector=block.selector,
        var_decls=merged_var_decls,
        span=block.span,
        property_spans=merged_property_spans,
        use_spans=[],
        var_spans=merged_var_spans,
        value_spans=merged_value_spans,
        label_span=block.label_span,
    )


def _resolve_vars_in_block(block: Block, inherited: Dict[str, Any]) -> Block:
    """Resolve scoped custom properties throughout a model block tree.

    Component `use` expansion happens first, so the consuming block can
    override component defaults. Style/appearance variables keep their
    existing CSS-like cascade and are resolved by `_apply_style_rules`.
    """
    if block.name in APPEARANCE_CONTAINER_NAMES:
        return block

    scope = dict(inherited)
    for name, raw_value in block.var_decls.items():
        scope[name] = _resolve_vars(raw_value, scope)

    properties = {
        name: _resolve_vars(value, scope)
        for name, value in block.properties.items()
    }
    children = [_resolve_vars_in_block(child, scope) for child in block.children]
    return replace(
        block,
        properties=properties,
        children=children,
        var_decls={name: scope[name] for name in block.var_decls},
    )


# ══════════════════════════════════════════
# Block -> Link / Geometry
# ══════════════════════════════════════════


def _prop(block: Block, key: str, default: Any = None) -> Any:
    if key in block.properties:
        return normalize(block.properties[key])
    return default


def _block_metadata(block: Block) -> Dict[str, Any]:
    return {k: normalize(v) for k, v in block.properties.items()}


def _classes_of(block: Block) -> List[str]:
    """CSS-style classes for selector matching (`.warning { ... }`) — declared
    on the structural block itself as `class: name;` or `classes: [a, b];`.
    Both spellings are accepted since either reads naturally depending on
    whether there's one or several.
    """
    classes: List[str] = []
    single = _prop(block, "class")
    if isinstance(single, str):
        classes.append(single)
    multi = _prop(block, "classes")
    if isinstance(multi, list):
        classes.extend(str(c) for c in multi if isinstance(c, str))
    return classes


def _block_to_geometry(block: Block, default_length: Optional[float] = None) -> Geometry:
    """`default_length` is used to size an otherwise-unspecified segment of a
    multi-joint limb chain (see `_limb_segment_lengths`) — ignored whenever
    the block gives its own shape/dimensions/radius/length, so single-joint
    limbs (the common case) are unaffected.
    """
    shape = _prop(block, "shape")
    dims = _prop(block, "dimensions")
    radius = _prop(block, "radius")
    length = _prop(block, "length")
    mesh_path = _prop(block, "mesh_path")
    mesh_scale = _prop(block, "mesh_scale")

    if shape in KNOWN_GEOMETRY_SHAPES:
        geom_shape = shape
    elif radius is not None:
        geom_shape = "cylinder"
    else:
        geom_shape = "box"

    kwargs: Dict[str, Any] = {}
    if geom_shape == "box":
        if isinstance(dims, list) and len(dims) == 3:
            kwargs["size"] = dims
        elif default_length is not None:
            kwargs["size"] = [0.05, 0.05, default_length]
    if geom_shape == "cylinder":
        kwargs["radius"] = radius if radius is not None else 0.03
        kwargs["length"] = length if length is not None else (default_length or 0.1)
    if geom_shape == "sphere" and radius is not None:
        kwargs["radius"] = radius
    if geom_shape == "mesh":
        kwargs["mesh_path"] = mesh_path
        if isinstance(mesh_scale, list) and len(mesh_scale) == 3:
            kwargs["mesh_scale"] = mesh_scale

    geometry = Geometry(shape=geom_shape, **kwargs)
    _apply_visual_properties(geometry, _block_metadata(block))
    return geometry


def _inertia_for_geometry(mass: float, geometry: Geometry) -> Inertia:
    """Solid-body inertia derived from the link's own geometry.

    AC4 (docs/PLATFORM_SPEC.md §9): a dimension edit must move the mass
    properties, not just the drawn mesh — so the tensor is derived from the
    geometry we just built rather than a fixed 0.1 m placeholder cube (which
    made every link's inertia independent of its actual size).
    """
    if geometry.shape == "cylinder":
        return Inertia.from_cylinder(mass, float(geometry.radius), float(geometry.length))
    if geometry.shape == "sphere":
        return Inertia.from_sphere(mass, float(geometry.radius))
    if geometry.shape == "mesh":
        scale = geometry.mesh_scale or [0.1, 0.1, 0.1]
        return Inertia.from_box(mass, float(scale[0]), float(scale[1]), float(scale[2]))
    size = geometry.size or [0.1, 0.1, 0.1]
    return Inertia.from_box(mass, float(size[0]), float(size[1]), float(size[2]))


def _block_to_link(block: Block, name: str, default_length: Optional[float] = None) -> Link:
    mass = _prop(block, "mass", 1.0)
    if not isinstance(mass, (int, float)):
        mass = 1.0
    geometry = _block_to_geometry(block, default_length=default_length)
    inertia = _inertia_for_geometry(float(mass), geometry)
    return Link(name=name, mass=float(mass), inertia=inertia, visual=geometry, collision=geometry)


def _required_block_name(block: Block, kind: str) -> str:
    name = block.label or _prop(block, "name")
    if not isinstance(name, str) or not name.strip():
        raise RSSCompileError(f"explicit {kind} block needs a label or a non-empty name property")
    return name.strip()


def _six_vector(block: Block, key: str, default: Optional[List[float]] = None) -> List[float]:
    raw = block.properties.get(key)
    value = _prop(block, key)
    if value is None and default is not None:
        return list(default)
    if not isinstance(value, list) or len(value) != 6 or not all(
        isinstance(item, (int, float)) and math.isfinite(float(item)) for item in value
    ):
        raise RSSCompileError(f"'{key}' must be a six-value pose [x, y, z, roll, pitch, yaw]")
    if isinstance(raw, list):
        for index, item in enumerate(raw):
            expected = LENGTH if index < 3 else ANGLE
            dimension_name = "length" if index < 3 else "angle"
            _assert_dimension(
                item, expected,
                f"'{key}' value {index + 1} must use a {dimension_name} unit",
            )
    return [float(item) for item in value]


def _validate_explicit_properties(block: Block, allowed: set, context: str) -> None:
    unknown = sorted(set(block.properties) - allowed)
    if unknown:
        raise RSSCompileError(
            f"{context} has unsupported propert{'y' if len(unknown) == 1 else 'ies'}: "
            + ", ".join(unknown)
        )


def _explicit_geometry(block: Block) -> Geometry:
    _validate_explicit_properties(
        block,
        {
            "shape", "dimensions", "radius", "length", "mesh_path", "mesh_scale", "origin",
            "material", "color", "metallic", "roughness", "emission", "transparency", "opacity",
        },
        f"{block.name} geometry",
    )
    if block.children:
        raise RSSCompileError(f"{block.name} geometry does not support nested blocks yet")
    shape = _prop(block, "shape")
    if not isinstance(shape, str) or shape not in KNOWN_GEOMETRY_SHAPES:
        raise RSSCompileError("explicit geometry requires shape box, cylinder, sphere or mesh")
    raw_dims = block.properties.get("dimensions")
    raw_radius = block.properties.get("radius")
    raw_length = block.properties.get("length")
    for key, raw_value in (("dimensions", raw_dims), ("radius", raw_radius), ("length", raw_length)):
        _assert_dimension(raw_value, LENGTH, f"geometry '{key}' must use a length unit")
        if isinstance(raw_value, list):
            for item in raw_value:
                _assert_dimension(item, LENGTH, f"geometry '{key}' must use length units")
    if shape == "box":
        dimensions = _prop(block, "dimensions")
        if not isinstance(dimensions, list) or len(dimensions) != 3 or not all(
            isinstance(value, (int, float)) and math.isfinite(float(value)) for value in dimensions
        ):
            raise RSSCompileError("box geometry requires three 'dimensions'")
        if any(float(value) <= 0 for value in dimensions):
            raise RSSCompileError("box dimensions must be positive")
    if shape in {"cylinder", "sphere"}:
        radius = _prop(block, "radius")
        if not isinstance(radius, (int, float)) or not math.isfinite(float(radius)) or float(radius) <= 0:
            raise RSSCompileError(f"{shape} geometry requires a positive radius")
    if shape == "cylinder":
        length = _prop(block, "length")
        if not isinstance(length, (int, float)) or not math.isfinite(float(length)) or float(length) <= 0:
            raise RSSCompileError("cylinder geometry requires a positive length")
    geometry = _block_to_geometry(block)
    geometry.origin = _six_vector(block, "origin", [0.0] * 6)
    if geometry.shape == "mesh":
        mesh_path = _prop(block, "mesh_path")
        if not isinstance(mesh_path, str) or not mesh_path.strip():
            raise RSSCompileError("mesh geometry requires a non-empty 'mesh_path'")
        geometry.mesh_path = mesh_path
        mesh_scale = _prop(block, "mesh_scale")
        if mesh_scale is not None:
            raw_scale = block.properties.get("mesh_scale")
            if isinstance(raw_scale, list) and any(
                isinstance(item, NumberValue) and item.unit is not None for item in raw_scale
            ):
                raise RSSCompileError("'mesh_scale' is dimensionless and cannot have units")
            if not isinstance(mesh_scale, list) or len(mesh_scale) != 3 or not all(
                isinstance(item, (int, float)) and math.isfinite(float(item)) and float(item) > 0
                for item in mesh_scale
            ):
                raise RSSCompileError("'mesh_scale' must contain three positive numbers")
            geometry.mesh_scale = [float(item) for item in mesh_scale]
    if geometry.shape == "box" and (
        not geometry.size
        or any(not math.isfinite(float(v)) or float(v) <= 0 for v in geometry.size)
    ):
        raise RSSCompileError("box geometry requires three positive 'dimensions'")
    if geometry.shape in {"cylinder", "sphere"} and (
        not math.isfinite(float(geometry.radius)) or float(geometry.radius) <= 0
    ):
        raise RSSCompileError(f"{geometry.shape} geometry requires a positive radius")
    if geometry.shape == "cylinder" and (
        not math.isfinite(float(geometry.length)) or float(geometry.length) <= 0
    ):
        raise RSSCompileError("cylinder geometry requires a positive length")
    return geometry


def _explicit_link(block: Block) -> Link:
    name = _required_block_name(block, "link")
    _validate_explicit_properties(
        block,
        {
            "name", "class", "classes", "mass", "origin", "shape", "dimensions", "radius", "length",
            "mesh_path", "mesh_scale", "material", "color", "metallic", "roughness", "emission",
            "transparency", "opacity",
        },
        f"link '{name}'",
    )
    unsupported_children = sorted({child.name for child in block.children} - {"visual", "collision", "inertia"})
    if unsupported_children:
        raise RSSCompileError(f"link '{name}' has unsupported child blocks: " + ", ".join(unsupported_children))
    for child_name in ("visual", "collision", "inertia"):
        if len(block.children_named(child_name)) > 1:
            raise RSSCompileError(f"link '{name}' may declare at most one '{child_name}' block")
    raw_mass = block.properties.get("mass")
    _assert_dimension(raw_mass, MASS, f"link '{name}' mass must use a mass unit")
    mass = _prop(block, "mass")
    if not isinstance(mass, (int, float)) or not math.isfinite(float(mass)) or float(mass) <= 0:
        raise RSSCompileError(f"link '{name}' requires a positive finite mass")

    visual_block = block.child("visual")
    collision_block = block.child("collision")
    shorthand_geometry = visual_block is None and collision_block is None and _prop(block, "shape") is not None
    # Link fields and children belong to the link. Pass only geometry fields to
    # the geometry validator when using the legacy inline spelling.
    if shorthand_geometry:
        geometry_keys = {"shape", "dimensions", "radius", "length", "mesh_path", "mesh_scale", "origin",
                         "material", "color", "metallic", "roughness", "emission", "transparency", "opacity"}
        visual_block = Block(name="visual", properties={k: v for k, v in block.properties.items() if k in geometry_keys})
    visual = _explicit_geometry(visual_block) if visual_block else None
    collision = _explicit_geometry(collision_block) if collision_block else visual

    inertia_block = block.child("inertia")
    if inertia_block is not None:
        _validate_explicit_properties(
            inertia_block,
            {"ixx", "iyy", "izz", "ixy", "ixz", "iyz"},
            f"link '{name}' inertia",
        )
        if inertia_block.children:
            raise RSSCompileError(f"link '{name}' inertia block does not support nested blocks")
        inertia_values: Dict[str, float] = {}
        for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"):
            raw_value = inertia_block.properties.get(key)
            _assert_dimension(
                raw_value, MASS_MOMENT_OF_INERTIA,
                f"link '{name}' inertia '{key}' must use an inertia unit such as kgm2",
            )
            value = _prop(inertia_block, key, 0.0)
            if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
                raise RSSCompileError(f"link '{name}' inertia '{key}' must be a finite SI value")
            inertia_values[key] = float(value)
        if any(inertia_values[key] <= 0 for key in ("ixx", "iyy", "izz")):
            raise RSSCompileError(f"link '{name}' inertia diagonal must be positive")
        ixx, iyy, izz = (inertia_values[key] for key in ("ixx", "iyy", "izz"))
        ixy, ixz, iyz = (inertia_values[key] for key in ("ixy", "ixz", "iyz"))
        minor2 = ixx * iyy - ixy * ixy
        determinant = ixx * (iyy * izz - iyz * iyz) - ixy * (ixy * izz - iyz * ixz) + ixz * (ixy * iyz - iyy * ixz)
        if minor2 <= 0 or determinant <= 0:
            raise RSSCompileError(f"link '{name}' inertia tensor must be positive definite")
        inertia = Inertia(**inertia_values)
    elif visual is not None:
        inertia = _inertia_for_geometry(float(mass), visual)
    else:
        raise RSSCompileError(f"link '{name}' requires an 'inertia' block or visual geometry")

    return Link(
        name=name,
        mass=float(mass),
        inertia=inertia,
        visual=visual,
        collision=collision,
        origin=_six_vector(block, "origin", [0.0] * 6),
    )


def _explicit_joint(block: Block) -> Joint:
    name = _required_block_name(block, "joint")
    _validate_explicit_properties(
        block,
        {
            "name", "parent", "child", "type", "axis", "limits", "origin", "max_velocity", "velocity",
            "max_effort", "effort", "damping", "friction",
        },
        f"joint '{name}'",
    )
    if block.children:
        raise RSSCompileError(f"joint '{name}' does not support nested blocks yet")
    parent = _prop(block, "parent")
    child = _prop(block, "child")
    joint_type = _prop(block, "type")
    if not isinstance(parent, str) or not isinstance(child, str):
        raise RSSCompileError(f"joint '{name}' requires 'parent' and 'child' link names")
    if joint_type not in Joint.VALID_TYPES:
        raise RSSCompileError(
            f"joint '{name}' has unsupported type {joint_type!r}; expected one of {', '.join(Joint.VALID_TYPES)}"
        )

    raw_axis = block.properties.get("axis")
    axis = _vector_prop(block, "axis")
    if raw_axis is not None and axis is None:
        raise RSSCompileError(f"joint '{name}' axis must be a three-value vector")
    if isinstance(raw_axis, list) and any(
        isinstance(value, NumberValue) and value.unit is not None for value in raw_axis
    ):
        raise RSSCompileError(f"joint '{name}' axis is dimensionless and cannot have units")
    axis = axis or [0.0, 0.0, 1.0]
    axis_norm = math.sqrt(sum(value * value for value in axis))
    if joint_type != "fixed" and axis_norm <= 1e-12:
        raise RSSCompileError(f"joint '{name}' axis must be non-zero")
    if joint_type != "fixed":
        axis = [value / axis_norm for value in axis]

    raw_limits_source = block.properties.get("limits")
    raw_limits = _prop(block, "limits")
    limits = None
    if raw_limits is not None:
        if not isinstance(raw_limits, list) or len(raw_limits) != 2 or not all(
            isinstance(value, (int, float)) and math.isfinite(float(value)) for value in raw_limits
        ):
            raise RSSCompileError(f"joint '{name}' limits must contain two finite values")
        limits = (float(raw_limits[0]), float(raw_limits[1]))
        if limits[0] > limits[1]:
            raise RSSCompileError(f"joint '{name}' lower limit exceeds its upper limit")
        if isinstance(raw_limits_source, list):
            expected_limits = ANGLE if joint_type in {"revolute", "continuous", "spherical"} else LENGTH
            quantity_name = "angular" if expected_limits == ANGLE else "linear"
            for raw_value in raw_limits_source:
                _assert_dimension(
                    raw_value, expected_limits,
                    f"joint '{name}' has units incompatible with {quantity_name} limits",
                )

    origin = _six_vector(block, "origin", [0.0] * 6)
    max_velocity = _prop(block, "max_velocity")
    if max_velocity is None:
        max_velocity = _prop(block, "velocity")
    raw_velocity = block.properties.get("max_velocity", block.properties.get("velocity"))
    velocity_dimension = (
        ANGULAR_SPEED if joint_type in {"revolute", "continuous", "spherical"}
        else LINEAR_SPEED
    )
    _assert_dimension(
        raw_velocity, velocity_dimension,
        f"joint '{name}' has a velocity unit incompatible with type '{joint_type}'",
    )
    if joint_type in {"revolute", "continuous", "spherical"}:
        angular = _angular_speed(block, "max_velocity", "velocity")
        if angular is not None:
            max_velocity = angular
    if max_velocity is None:
        max_velocity = 10.0
    if not isinstance(max_velocity, (int, float)) or not math.isfinite(float(max_velocity)) or float(max_velocity) <= 0:
        raise RSSCompileError(f"joint '{name}' max_velocity must be a positive finite value")

    max_effort = _prop(block, "max_effort")
    if max_effort is None:
        max_effort = _prop(block, "effort")
    raw_effort = block.properties.get("max_effort", block.properties.get("effort"))
    effort_dimension = TORQUE if joint_type in {"revolute", "continuous", "spherical"} else FORCE
    effort_message = (
        f"joint '{name}' effort must use Nm or another compatible torque unit"
        if effort_dimension == TORQUE
        else f"joint '{name}' effort must use N or another compatible force unit"
    )
    _assert_dimension(raw_effort, effort_dimension, effort_message)
    if max_effort is None:
        max_effort = 100.0
    if not isinstance(max_effort, (int, float)) or not math.isfinite(float(max_effort)) or float(max_effort) <= 0:
        raise RSSCompileError(f"joint '{name}' max_effort must be a positive finite value")

    damping = _prop(block, "damping", 0.0)
    friction = _prop(block, "friction", 0.0)
    for key in ("damping", "friction"):
        raw_value = block.properties.get(key)
        if isinstance(raw_value, NumberValue) and raw_value.unit is not None:
            raise RSSCompileError(f"joint '{name}' {key} must use canonical SI values without a suffix")
    if not isinstance(damping, (int, float)) or not math.isfinite(float(damping)) or float(damping) < 0:
        raise RSSCompileError(f"joint '{name}' damping must be non-negative")
    if not isinstance(friction, (int, float)) or not math.isfinite(float(friction)) or float(friction) < 0:
        raise RSSCompileError(f"joint '{name}' friction must be non-negative")
    return Joint(
        name=name,
        type=joint_type,
        parent_link=parent,
        child_link=child,
        axis=axis,
        limits=limits,
        max_velocity=float(max_velocity),
        max_effort=float(max_effort),
        damping=float(damping),
        friction=float(friction),
        origin=origin,
    )


def _explicit_frame(block: Block) -> Dict[str, Any]:
    name = _required_block_name(block, "frame")
    _validate_explicit_properties(block, {"name", "parent", "origin"}, f"frame '{name}'")
    if block.children:
        raise RSSCompileError(f"frame '{name}' does not support nested blocks yet")
    parent = _prop(block, "parent")
    if not isinstance(parent, str) or not parent.strip():
        raise RSSCompileError(f"frame '{name}' requires a non-empty parent link or frame")
    if parent == name:
        raise RSSCompileError(f"frame '{name}' cannot parent itself")
    return {
        "name": name,
        "parent": parent,
        "origin": _six_vector(block, "origin", [0.0] * 6),
    }


def _compile_explicit_tree(robot_def: RobotDef, resolved: Block) -> Robot:
    """Compile family-independent rigid links and joints into a rooted tree."""
    link_blocks = resolved.children_named("link")
    joint_blocks = resolved.children_named("joint")
    frame_blocks = resolved.children_named("frame")
    if not link_blocks:
        raise RSSCompileError("an explicit RSS model needs at least one 'link' block")

    root_or_limb = resolved.children_named(*(ROOT_BLOCK_NAMES | LIMB_BLOCK_NAMES))
    if root_or_limb:
        raise RSSCompileError("do not mix explicit 'link'/'joint' blocks with body/chassis/limb blocks")

    robot = Robot(name=robot_def.name)
    links: Dict[str, Link] = {}
    for block in link_blocks:
        link = _explicit_link(block)
        if link.name in links:
            raise RSSCompileError(f"duplicate explicit link name '{link.name}'")
        links[link.name] = link
        robot.add_link(link)
    if "world" in links:
        raise RSSCompileError("'world' is reserved as the root of the fixed-frame graph")

    joints: Dict[str, Joint] = {}
    child_parent: Dict[str, str] = {}
    adjacency: Dict[str, List[str]] = {name: [] for name in links}
    for block in joint_blocks:
        joint = _explicit_joint(block)
        if joint.name in joints:
            raise RSSCompileError(f"duplicate explicit joint name '{joint.name}'")
        if joint.parent_link not in links or joint.child_link not in links:
            raise RSSCompileError(
                f"joint '{joint.name}' references unknown link(s) '{joint.parent_link}' -> '{joint.child_link}'"
            )
        if joint.parent_link == joint.child_link:
            raise RSSCompileError(f"joint '{joint.name}' cannot connect a link to itself")
        if joint.child_link in child_parent:
            raise RSSCompileError(f"link '{joint.child_link}' has more than one parent")
        joints[joint.name] = joint
        child_parent[joint.child_link] = joint.parent_link
        adjacency[joint.parent_link].append(joint.child_link)
        # In explicit RSS, the joint origin is the transform that places the
        # child link in its parent. Supplying its translation also prevents
        # backends from inventing a geometry-derived offset.
        robot.connect(joint.parent_link, joint.child_link, joint, offset=joint.origin[:3])

    roots = [name for name in links if name not in child_parent]
    if len(roots) != 1:
        raise RSSCompileError(f"explicit link/joint model must have exactly one root; found {len(roots)}")
    root = roots[0]
    visited: set = set()
    active: set = set()

    def walk(name: str) -> None:
        if name in active:
            raise RSSCompileError(f"explicit link/joint model contains a cycle at '{name}'")
        if name in visited:
            return
        visited.add(name)
        active.add(name)
        for child in adjacency[name]:
            walk(child)
        active.remove(name)

    walk(root)
    if visited != set(links):
        disconnected = ", ".join(sorted(set(links) - visited))
        raise RSSCompileError(f"explicit model has links disconnected from root '{root}': {disconnected}")

    frames: Dict[str, Dict[str, Any]] = {}
    for block in frame_blocks:
        frame = _explicit_frame(block)
        if frame["name"] in links or frame["name"] in frames:
            raise RSSCompileError(f"frame name '{frame['name']}' conflicts with another model element")
        frames[frame["name"]] = frame
    frame_parent = {name: value["parent"] for name, value in frames.items()}
    for name, parent in frame_parent.items():
        if parent != "world" and parent not in links and parent not in frames:
            raise RSSCompileError(f"frame '{name}' references unknown parent link or frame {parent!r}")

    for frame_name in frames:
        trail: set = set()
        current = frame_name
        while current in frames:
            if current in trail:
                raise RSSCompileError(f"frame graph contains a cycle at '{current}'")
            trail.add(current)
            current = frame_parent[current]
        if current != "world" and current not in links:
            raise RSSCompileError(f"frame '{frame_name}' does not resolve to a link or world")

    base = _prop(resolved, "base", "fixed")
    if not isinstance(base, str) or base not in {"fixed", "free"}:
        raise RSSCompileError("robot 'base' must be either 'fixed' or 'free'")
    robot.fixed_base = base == "fixed"
    robot.rss_explicit_tree = True
    robot.frames = [frames[name] for name in frames]

    from stacc.core.rir import Actuator

    actuator_blocks = list(resolved.children_named("actuator"))
    for container in resolved.children_named("actuators"):
        actuator_blocks.extend(container.children_named("actuator"))
    actuators = []
    for block in actuator_blocks:
        actuator_name = block.label or _prop(block, "name") or "unnamed"
        if block.children:
            raise RSSCompileError(f"actuator '{actuator_name}' does not support nested blocks yet")
        _validate_explicit_properties(
            block,
            {"name", "joint", "type", "interface", "gear_ratio", "current_limit", "channel"},
            f"actuator '{actuator_name}'",
        )
        joint_name = _prop(block, "joint")
        if not isinstance(joint_name, str):
            raise RSSCompileError(f"actuator '{actuator_name}' requires a joint name")
        if joint_name not in joints:
            raise RSSCompileError(f"actuator '{actuator_name}' references unknown joint {joint_name!r}")
        try:
            gear_ratio = _prop(block, "gear_ratio", 1.0)
            raw_gear_ratio = block.properties.get("gear_ratio")
            if isinstance(raw_gear_ratio, NumberValue) and raw_gear_ratio.unit is not None:
                raise ValueError("gear_ratio is dimensionless and cannot have a unit")
            current_limit = _prop(block, "current_limit")
            raw_current = block.properties.get("current_limit")
            _assert_dimension(raw_current, CURRENT, "current_limit must use A or mA (or a compatible current unit)")
            if not isinstance(gear_ratio, (int, float)) or not math.isfinite(float(gear_ratio)) or float(gear_ratio) <= 0:
                raise ValueError("gear_ratio must be a positive finite number")
            if current_limit is not None and (
                not isinstance(current_limit, (int, float))
                or not math.isfinite(float(current_limit))
                or float(current_limit) <= 0
            ):
                raise ValueError("current_limit must be a positive finite number")
            channel = _prop(block, "channel", block.label)
            if channel is not None and not isinstance(channel, str):
                raise ValueError("channel must be a string")
            actuators.append(Actuator(
                joint_name=joint_name,
                type=_prop(block, "type", "servo"),
                interface=_prop(block, "interface", "pwm"),
                gear_ratio=float(gear_ratio),
                current_limit=current_limit,
                channel=channel,
            ))
        except (TypeError, ValueError) as exc:
            raise RSSCompileError(f"invalid actuator on joint '{joint_name}': {exc}") from exc
    robot.actuators = actuators

    metadata: Dict[str, Dict[str, Any]] = {"__robot__": _block_metadata(resolved)}
    for block, name in zip(link_blocks, links):
        metadata[name] = _block_metadata(block)
    robot.rss_metadata = metadata
    robot.rss_warnings = []
    link_kinds = {name: "link" for name in links}
    link_ids = {name: name for name in links}
    link_classes = {name: _classes_of(block) for block, name in zip(link_blocks, links)}
    _apply_style_rules(
        appearance_blocks=resolved.children_named(*APPEARANCE_CONTAINER_NAMES),
        root_block=None,
        root_name=root,
        all_links=links,
        link_kind=link_kinds,
        link_id=link_ids,
        link_classes=link_classes,
        robot=robot,
        metadata=metadata,
    )
    for sensors in resolved.children_named(*SENSOR_CONTAINER_NAMES):
        for sensor in sensors.children:
            if sensor.children:
                raise RSSCompileError(
                    f"sensor '{sensor.label or sensor.name}' has nested settings that are not supported yet"
                )
            frame = _prop(sensor, "frame")
            mount_alias = _prop(sensor, "mount")
            if frame is not None and mount_alias is not None and frame != mount_alias:
                raise RSSCompileError(f"sensor '{sensor.label or sensor.name}' cannot set different 'frame' and 'mount'")
            mount = frame if frame is not None else (mount_alias if mount_alias is not None else root)
            if not isinstance(mount, str) or (mount not in links and mount not in frames):
                raise RSSCompileError(f"sensor '{sensor.label or sensor.name}' references unknown frame {mount!r}")
            robot.attach_sensor(_build_sensor(sensor), position=mount)

    recognized = EXPLICIT_TREE_BLOCK_NAMES | SENSOR_CONTAINER_NAMES | APPEARANCE_CONTAINER_NAMES | {"actuators"}
    for child in resolved.children:
        if child.name in recognized:
            continue
        metadata[child.name] = _block_metadata(child)
        robot.rss_warnings.append(
            f"block '{child.name}' is preserved as metadata and has no explicit-tree semantics"
        )
    for container in resolved.children_named("actuators"):
        for child in container.children:
            if child.name != "actuator":
                robot.rss_warnings.append(
                    f"actuator entry '{child.name}' is preserved as metadata; use an explicit 'actuator' block"
                )
    return robot


def _limb_joint_count(limb: Block) -> int:
    n = _prop(limb, "joints")
    if isinstance(n, (int, float)) and n >= 1:
        return int(n)
    return 1


def _limb_segment_lengths(limb: Block, n: int) -> List[float]:
    """Split a limb's `reach` (already normalized to meters) evenly across
    its `joints: N` segments; fall back to a generic per-segment length
    when no reach is given.
    """
    reach = _prop(limb, "reach")
    if isinstance(reach, (int, float)) and reach > 0:
        return [reach / n] * n
    return [0.15] * n


def _degrees_value(block: Block, key: str, default: float) -> float:
    """Read a property as degrees regardless of how it was written — RSS
    normalizes `deg`-suffixed numbers to radians for Joint/Link consistency,
    but stacc's sensor drivers (LiDAR/Camera fov) take plain degrees.
    """
    raw = block.properties.get(key)
    if isinstance(raw, NumberValue):
        if raw.unit == "rad":
            return math.degrees(raw.value)
        return raw.value  # "deg" or unitless — already degrees
    return default


def _try_build_real_sensor(sub: Block):
    """Instantiate a real stacc.sensors driver for a recognized sensor
    `kind` (block name), or return None to fall back to the inert
    SensorSpec. Keeping this narrow and explicit — only wire kinds whose
    constructor shape we've actually checked — rather than guessing at
    every `model:` string in the wild.
    """
    try:
        from stacc.sensors.camera import Camera
        from stacc.sensors.imu import IMU
        from stacc.sensors.lidar import LiDAR
    except ImportError:
        return None

    kind = sub.name
    if kind == "lidar":
        return LiDAR(
            range_max=_prop(sub, "range", 30.0),
            fov_h=_degrees_value(sub, "fov", 360.0),
        )
    if kind == "camera":
        return Camera(fov=_degrees_value(sub, "fov", 60.0))
    if kind == "imu":
        return IMU()
    return None


def _build_sensor(sub: Block):
    """Build the sensor object attached for an RSS sensor sub-block: a real
    stacc.sensors driver when `sub.name` is a kind we know how to map
    (so `stacc rss run --sim` produces real MuJoCo-backed sensor data),
    else the generic inert SensorSpec so nothing is silently dropped.
    """
    real = _try_build_real_sensor(sub)
    if real is not None:
        # Give real drivers the same `.kind`/`.label`/`.properties` surface
        # SensorSpec has, so callers (stacc rss check, BOM, tests) don't need
        # to special-case type, and metadata like `model:` that didn't map
        # onto a constructor kwarg (e.g. "rplidar-a2") isn't lost.
        real.kind = sub.name
        real.label = sub.label
        real.properties = _block_metadata(sub)
        return real
    return SensorSpec(kind=sub.name, label=sub.label, properties=_block_metadata(sub))


def _resolve_vars(value: Any, variables: Dict[str, Any]) -> Any:
    """Substitute any `var(--name)` in a parsed value against already-resolved
    custom properties. Declaration order matters: a `--x` can reference an
    earlier `--y` in the same style block, not a later one (same as CSS
    custom properties evaluate top-to-bottom).
    """
    if isinstance(value, VarRef):
        if value.name not in variables:
            raise RSSCompileError(
                f"undefined custom property '{value.name}' (referenced via var()) "
                f"— declare it first with '{value.name}: ...;'"
            )
        return variables[value.name]
    if isinstance(value, Expression):
        left = _resolve_vars(value.left, variables)
        left_quantity = _expression_quantity(left)
        if value.operator == "neg":
            if left_quantity.source_unit == "degC":
                raise RSSCompileError("use Kelvin for arithmetic on absolute temperature")
            return _expression_result(-left_quantity.magnitude, left_quantity.dimension)
        if value.right is None:
            raise RSSCompileError("arithmetic expression is missing its right operand")
        right_quantity = _expression_quantity(_resolve_vars(value.right, variables))
        if left_quantity.source_unit == "degC" or right_quantity.source_unit == "degC":
            raise RSSCompileError("use Kelvin for arithmetic on absolute temperature")
        if value.operator in {"+", "-"}:
            if left_quantity.dimension != right_quantity.dimension:
                raise RSSCompileError("addition and subtraction require matching physical dimensions")
            magnitude = (
                left_quantity.magnitude + right_quantity.magnitude
                if value.operator == "+"
                else left_quantity.magnitude - right_quantity.magnitude
            )
            return _expression_result(magnitude, left_quantity.dimension)
        if value.operator == "*":
            dimension = tuple(a + b for a, b in zip(left_quantity.dimension, right_quantity.dimension))
            return _expression_result(left_quantity.magnitude * right_quantity.magnitude, dimension)
        if value.operator == "/":
            if right_quantity.magnitude == 0:
                raise RSSCompileError("division by zero in arithmetic expression")
            dimension = tuple(a - b for a, b in zip(left_quantity.dimension, right_quantity.dimension))
            return _expression_result(left_quantity.magnitude / right_quantity.magnitude, dimension)
        raise RSSCompileError(f"unsupported arithmetic operator {value.operator!r}")
    if isinstance(value, FunctionCall):
        arguments = [_expression_quantity(_resolve_vars(argument, variables)) for argument in value.arguments]
        return _evaluate_calc_function(value.name, arguments)
    if isinstance(value, list):
        return [_resolve_vars(v, variables) for v in value]
    return value


def _expression_result(magnitude: float, dimension: Tuple[int, int, int, int, int, int]) -> Quantity:
    if not math.isfinite(magnitude):
        raise RSSCompileError("arithmetic expression result must be finite")
    return Quantity(magnitude, dimension)


def _evaluate_calc_function(name: str, arguments: List[Quantity]) -> Quantity:
    """Evaluate the small, deterministic math set used by RSS design formulas."""
    arity = {"abs": (1, 1), "sqrt": (1, 1), "sin": (1, 1), "cos": (1, 1),
             "tan": (1, 1), "asin": (1, 1), "acos": (1, 1), "atan": (1, 1),
             "atan2": (2, 2), "min": (1, None), "max": (1, None)}
    if name not in arity:
        raise RSSCompileError(f"unsupported calc() function {name!r}")
    minimum, maximum = arity[name]
    if len(arguments) < minimum or (maximum is not None and len(arguments) > maximum):
        wanted = str(minimum) if minimum == maximum else f"at least {minimum}"
        raise RSSCompileError(f"calc({name}...) expects {wanted} argument(s)")

    if name in {"abs", "sqrt"}:
        value = arguments[0]
        if value.source_unit == "degC":
            raise RSSCompileError("use Kelvin in calc() functions for temperature values")
        if name == "abs":
            return _expression_result(abs(value.magnitude), value.dimension)
        if value.magnitude < 0:
            raise RSSCompileError("sqrt() requires a non-negative value")
        if any(power % 2 for power in value.dimension):
            raise RSSCompileError("sqrt() requires even powers in every physical dimension")
        return _expression_result(math.sqrt(value.magnitude), tuple(power // 2 for power in value.dimension))

    if name in {"sin", "cos", "tan"}:
        value = arguments[0]
        if value.dimension not in {ANGLE, DIMENSIONLESS}:
            raise RSSCompileError(f"{name}() requires an angle or dimensionless input")
        if value.source_unit == "degC":
            raise RSSCompileError("temperature cannot be used as an angle")
        function = {"sin": math.sin, "cos": math.cos, "tan": math.tan}[name]
        return _expression_result(function(value.magnitude), DIMENSIONLESS)

    if name in {"asin", "acos", "atan"}:
        value = arguments[0]
        if value.dimension != DIMENSIONLESS:
            raise RSSCompileError(f"{name}() requires a dimensionless input")
        if name in {"asin", "acos"} and not -1.0 <= value.magnitude <= 1.0:
            raise RSSCompileError(f"{name}() input must be between -1 and 1")
        function = {"asin": math.asin, "acos": math.acos, "atan": math.atan}[name]
        return _expression_result(function(value.magnitude), ANGLE)

    if name == "atan2":
        y, x = arguments
        if y.dimension != x.dimension:
            raise RSSCompileError("atan2() arguments must have matching physical dimensions")
        if y.magnitude == 0 and x.magnitude == 0:
            raise RSSCompileError("atan2() is undefined when both arguments are zero")
        return _expression_result(math.atan2(y.magnitude, x.magnitude), ANGLE)

    first = arguments[0]
    if any(value.dimension != first.dimension for value in arguments[1:]):
        raise RSSCompileError(f"{name}() arguments must have matching physical dimensions")
    chooser = min if name == "min" else max
    return _expression_result(chooser(value.magnitude for value in arguments), first.dimension)


def _expression_quantity(value: Any) -> Quantity:
    if isinstance(value, Quantity):
        return value
    if isinstance(value, NumberValue):
        try:
            return quantity(value.value, value.unit)
        except UnitError as exc:
            raise RSSCompileError(f"invalid value in arithmetic expression: {exc}") from exc
    if type(value) in (int, float):
        try:
            return quantity(value)
        except UnitError as exc:
            raise RSSCompileError(f"invalid value in arithmetic expression: {exc}") from exc
    raise RSSCompileError("arithmetic expressions can contain only numeric values and var() references")


def _apply_style_rules(
    appearance_blocks: List[Block],
    root_block: Optional[Block],
    root_name: str,
    all_links: Dict[str, Link],
    link_kind: Dict[str, str],
    link_id: Dict[str, str],
    link_classes: Dict[str, List[str]],
    robot: Robot,
    metadata: Dict[str, Dict[str, Any]],
) -> None:
    """Apply every `appearance`/`style` rule as a real cascade: resolve
    `--vars`, match each rule's selector against the compiled robot's
    links/joints/sensors, then apply in (specificity, source-order) so
    higher-specificity and later rules correctly win — the same idea `color:`
    already had for one exact-name match, generalized to real selectors
    (#id / .class / elem[attr="value"] / bare element-type) plus variables.

    Only `color` has a real effect today (the one visual property RSS's
    Geometry actually carries through to MJCF/URDF) — every other declared
    property is still captured faithfully in `robot.rss_metadata`, exactly
    like the original single-match version, rather than pretending a
    `material:`/`emission:` property does something the renderer doesn't
    support yet.
    """
    appearance_meta: Dict[str, Any] = metadata.setdefault("__appearance__", {})
    element_types = ROOT_BLOCK_NAMES | LIMB_BLOCK_NAMES | {"link"}

    # (specificity, source_order, target_kind, target, resolved_properties)
    applications: List[Tuple[int, int, str, Any, Dict[str, Any]]] = []
    order = 0

    for appearance_block in appearance_blocks:
        variables: Dict[str, Any] = {}
        for var_name, raw_value in appearance_block.var_decls.items():
            variables[var_name] = normalize(_resolve_vars(raw_value, variables))

        for sub in appearance_block.children:
            resolved_props = {
                k: normalize(_resolve_vars(v, variables)) for k, v in sub.properties.items()
            }
            appearance_meta[sub.name] = resolved_props
            selector = sub.selector

            if selector is None:
                # Legacy shape: a bare `name { ... }` child, checked from most
                # to least specific so a real match is never shadowed by a
                # coincidentally-named element type:
                #   1. names an exact compiled link (spelling out "arm_left"
                #      directly — the original, only way to target one part).
                #   2. names the root block's own name ("chassis"/"body").
                #   3. is a recognized element-type keyword -> every element
                #      of that type (new: previously these were inert).
                if sub.name in all_links:
                    applications.append((100, order, "link", sub.name, resolved_props))
                elif root_block is not None and sub.name == root_block.name:
                    applications.append((100, order, "link", root_name, resolved_props))
                elif sub.name in element_types:
                    for link_name, kind in link_kind.items():
                        if kind == sub.name:
                            applications.append((1, order, "link", link_name, resolved_props))
                elif sub.name == "joint":
                    for j in robot.joints:
                        applications.append((1, order, "joint", j.name, resolved_props))
                elif sub.name == "sensor":
                    for s in robot.sensors:
                        applications.append((1, order, "sensor", s, resolved_props))
                # else: an unrecognized name with nothing to match — already
                # captured above in appearance_meta, never silently dropped.
                order += 1
                continue

            # New selector-rule shape: #id, .class, and/or elem[attr="value"].
            specificity = selector.specificity()

            if selector.id is not None:
                for link_name, lid in link_id.items():
                    if lid == selector.id:
                        applications.append((specificity, order, "link", link_name, resolved_props))

            if selector.classes:
                for link_name, classes in link_classes.items():
                    if any(c in classes for c in selector.classes):
                        applications.append((specificity, order, "link", link_name, resolved_props))
                for s in robot.sensors:
                    s_classes = s.properties.get("classes") or []
                    single = s.properties.get("class")
                    if isinstance(single, str):
                        s_classes = [*s_classes, single]
                    if any(c in s_classes for c in selector.classes):
                        applications.append((specificity, order, "sensor", s, resolved_props))

            if selector.element == "sensor":
                for s in robot.sensors:
                    if selector.attr is None:
                        matches = True
                    elif selector.attr[0] == "type":
                        matches = s.kind == selector.attr[1]
                    else:
                        matches = s.properties.get(selector.attr[0]) == selector.attr[1]
                    if matches:
                        applications.append((specificity, order, "sensor", s, resolved_props))
            elif selector.element == "joint":
                for j in robot.joints:
                    applications.append((specificity, order, "joint", j.name, resolved_props))
            elif selector.element in element_types:
                for link_name, kind in link_kind.items():
                    if kind == selector.element:
                        applications.append((specificity, order, "link", link_name, resolved_props))

            order += 1

    # Stable sort: equal-specificity rules apply in source order, so a later
    # rule correctly wins the tie — real CSS cascade semantics.
    applications.sort(key=lambda a: (a[0], a[1]))

    for _, _, kind, target, props in applications:
        if kind == "link":
            link_obj = all_links.get(target)
            if link_obj is not None:
                if link_obj.visual:
                    _apply_visual_properties(link_obj.visual, props)
                if link_obj.collision:
                    _apply_visual_properties(link_obj.collision, props)
        elif kind == "sensor":
            target.properties.update(props)
        elif kind == "joint":
            metadata.setdefault(f"joint:{target}", {}).update(props)


def _unique_name(base: str, taken: set) -> str:
    name = base
    i = 2
    while name in taken:
        name = f"{base}_{i}"
        i += 1
    return name


# ══════════════════════════════════════════
# Robot compilation
# ══════════════════════════════════════════


# ─────────────────────────────────────────────────────────────────────────────
# Limb mounting. A limb's first joint sits on the surface of the root body
# (legs underneath, arms/heads on top, wheels on the sides), and each segment
# hangs *off* its joint along the limb's direction instead of being centred on
# it — so joints pivot at the segment's end, the way real hardware does. All
# positions are explicit connection offsets, so MuJoCo (mjcf_builder) and the
# Studio viewport (serialize_robot) place every part identically.
# ─────────────────────────────────────────────────────────────────────────────

_AXIS_VECTORS = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0]}

# Default joint axes per limb kind, repeated/truncated to the limb's joint count.
_DEFAULT_LIMB_AXES = {
    "arm": ["z", "y", "y", "x", "y", "x"],  # base yaw, shoulder, elbow, wrist roll/pitch/roll
    "leg": ["x", "y", "y", "y"],  # hip abduction, hip flexion, knee, ankle
    "head": ["z", "y"],  # pan, tilt
    "gripper": ["x"],
}

# Limbs grow up from the top of the body, except legs, which hang down.
_LIMB_DIRECTION = {"arm": 1.0, "head": 1.0, "gripper": 1.0, "leg": -1.0}


def _limb_axes(limb: Block, n: int) -> List[List[float]]:
    """`axes: [x, y, y];` (or `axis: z;` for a one-joint limb) overrides the
    per-kind default pattern; unknown entries fall back to the default."""
    default = _DEFAULT_LIMB_AXES.get(limb.name, ["y", "z"])
    raw = _prop(limb, "axes")
    if raw is None and _prop(limb, "axis") is not None:
        raw = [_prop(limb, "axis")]
    names: List[str] = []
    for i in range(n):
        name = None
        if isinstance(raw, list) and i < len(raw) and isinstance(raw[i], str):
            name = raw[i].strip().lower()
        if name not in _AXIS_VECTORS:
            name = default[i % len(default)]
        names.append(name)
    return [list(_AXIS_VECTORS[a]) for a in names]


def _half_extents(geometry: Optional[Geometry]) -> List[float]:
    if geometry is None:
        return [0.1, 0.1, 0.1]
    if geometry.shape == "box":
        return [float(v) / 2 for v in (geometry.size or [0.2, 0.2, 0.2])]
    if geometry.shape == "cylinder":
        r = float(geometry.radius)
        return [r, r, float(geometry.length) / 2]
    if geometry.shape == "sphere":
        r = float(geometry.radius)
        return [r, r, r]
    return [0.1, 0.1, 0.1]


def _segment_extent(geometry: Geometry) -> float:
    """Length of a limb segment along its own Z axis."""
    return 2 * _half_extents(geometry)[2]


_SIDE_CODES = {
    "fl": (1, 1), "fr": (1, -1), "rl": (-1, 1), "rr": (-1, -1),
    "bl": (-1, 1), "br": (-1, -1), "lf": (1, 1), "rf": (1, -1), "lh": (-1, 1), "rh": (-1, -1),
}


def _label_sides(label: Optional[str]) -> Tuple[int, int]:
    """(front/rear, left/right) from a limb label like `front_left`, `rear`,
    `left`, or a short code (`fl`, `rr`, ...). +X is forward and +Y is left
    (ROS REP 103). 0 means the label doesn't say."""
    text = (label or "").lower().strip()
    if text in _SIDE_CODES:
        return _SIDE_CODES[text]
    words = set(re.split(r"[_\-\s]+", text))
    for word in words:  # e.g. `rotor_fl`
        if word in _SIDE_CODES:
            return _SIDE_CODES[word]
    fx = 1 if words & {"front", "fore"} else -1 if words & {"rear", "back", "hind"} else 0
    fy = 1 if "left" in words else -1 if "right" in words else 0
    return fx, fy


_CORNER_ORDER = [(1, 1), (1, -1), (-1, 1), (-1, -1), (0, 1), (0, -1)]


def _vector_prop(block: Block, key: str) -> Optional[List[float]]:
    raw = _prop(block, key)
    if isinstance(raw, list) and len(raw) == 3 and all(isinstance(v, (int, float)) for v in raw):
        return [float(v) for v in raw]
    return None


def _angular_speed(block: Block, *keys: str) -> Optional[float]:
    """An angular speed property in rad/s (`300rpm`, `180deg/s`, `6rad/s`)."""
    for key in keys:
        raw = block.properties.get(key)
        if isinstance(raw, NumberValue):
            try:
                return require_dimension(
                    raw.value, raw.unit, ANGULAR_SPEED,
                    field=key, allow_unitless=True,
                ).magnitude
            except UnitError as exc:
                raise RSSCompileError(f"'{key}' must use an angular-speed unit") from exc
    return None


def _apply_motor(joint: Joint, limb: Block, warnings: List[str]) -> None:
    """Joint/motor properties from a limb block.

    `effort:` is the motor's stall torque (N·m) and `speed:` its no-load speed.
    Given both, the joint behaves like a DC motor: available torque falls
    linearly with speed, τ = τ_cmd − (effort / speed)·ω, so it can't spin up
    without bound. That speed-dependent term is MuJoCo joint damping, which is
    integrated implicitly (stable at any value)."""
    effort = _prop(limb, "effort")
    if isinstance(effort, (int, float)) and effort > 0:
        joint.max_effort = float(effort)
    speed = _angular_speed(limb, "speed", "velocity")
    if speed is not None and speed > 0:
        joint.max_velocity = speed
    damping = _prop(limb, "damping")
    if isinstance(damping, (int, float)) and damping >= 0:
        joint.damping = float(damping)
    friction = _prop(limb, "friction")
    if isinstance(friction, (int, float)) and friction >= 0:
        joint.friction = float(friction)
    limits = _prop(limb, "limits")
    if (
        joint.type == "revolute"
        and isinstance(limits, list)
        and len(limits) == 2
        and all(isinstance(v, (int, float)) for v in limits)
        and limits[0] < limits[1]
    ):
        joint.limits = (float(limits[0]), float(limits[1]))

    if speed is not None and speed > 0:
        if isinstance(effort, (int, float)) and effort > 0:
            joint.damping += float(effort) / speed  # motor back-EMF
        else:
            label = f" {limb.label}" if limb.label else ""
            message = (
                f"'{limb.name}{label}' declares speed: but no effort: — the motor's torque-speed "
                f"curve needs both (stall torque and no-load speed), so speed is only recorded."
            )
            if message not in warnings:  # once per limb, not once per segment
                warnings.append(message)


def _limb_mount(limb: Block, index_in_kind: int, root_half: List[float], wheel_half_width: float = 0.0) -> List[float]:
    """Where a limb's first joint sits, relative to the root body's centre.
    An explicit `at: [x, y, z];` always wins."""
    explicit = _vector_prop(limb, "at")
    if explicit is not None:
        return explicit
    hx, hy, hz = root_half
    fx, fy = _label_sides(limb.label)
    if limb.name == "leg":
        if (fx, fy) == (0, 0):
            fx, fy = _CORNER_ORDER[index_in_kind % len(_CORNER_ORDER)]
        return [fx * hx * 0.8, fy * hy * 0.8, -hz]
    if limb.name == "rotor":
        # On top of the body at its corners (an X layout for four rotors).
        if (fx, fy) == (0, 0):
            fx, fy = _CORNER_ORDER[index_in_kind % len(_CORNER_ORDER)]
        return [fx * hx, fy * hy, hz + 0.01]
    if limb.name == "wheel":
        if fy == 0:
            fy = 1 if index_in_kind % 2 == 0 else -1
        return [fx * hx * 0.7, fy * (hy + wheel_half_width + 0.005), -hz]
    # arms, heads, grippers on the body: on top, spread by label
    return [fx * hx * 0.6, fy * hy * 0.6, hz]


def compile_robot(
    robot_def: RobotDef,
    components: Dict[str, ComponentDef],
    search_paths: Optional[List[Path]] = None,
) -> Robot:
    """`search_paths` enables cross-file `use "path/to/lib.rss:name";` —
    typically [the .rss file's own directory] plus any --rss-path
    directories; omit it (or pass []) to only allow same-file components.
    """
    file_cache: Dict[str, Document] = {}
    resolved = _resolve_block_uses(
        robot_def.block, components, frozenset(), search_paths or [], file_cache
    )
    resolved = _resolve_vars_in_block(resolved, {})

    if resolved.children_named("link", "joint", "frame"):
        return _compile_explicit_tree(robot_def, resolved)

    robot = Robot(name=robot_def.name)
    # Properties that land directly on the robot's own root block (as opposed
    # to a body/chassis/limb child) — this is where a top-level `use` pulls in
    # component defaults like `joints: 6` or `payload: 10kg` that don't map
    # onto a specific stacc dataclass field.
    metadata: Dict[str, Dict[str, Any]] = {"__robot__": _block_metadata(resolved)}
    all_links: Dict[str, Link] = {}
    used_names: set = set()
    # Selector bookkeeping for the style/appearance pass below — which
    # element type, id (from a block's label), and CSS-style classes each
    # compiled link came from.
    link_kind: Dict[str, str] = {}
    link_id: Dict[str, str] = {}
    link_classes: Dict[str, List[str]] = {}

    # ── root link (body / chassis) ──
    root_block: Optional[Block] = None
    for candidate in ROOT_BLOCK_NAMES:
        root_block = resolved.child(candidate)
        if root_block is not None:
            break

    root_name = "base"
    used_names.add(root_name)
    if root_block is not None:
        root_link = _block_to_link(root_block, root_name)
        shape = _prop(root_block, "shape")
        metadata[root_name] = _block_metadata(root_block)
    else:
        root_link = Link(name=root_name, mass=2.0)
        shape = None

    robot.add_link(root_link)
    # Anything that walks or rolls is free to move; `base: fixed;` / `base: free;`
    # on the body (or the robot) says so explicitly.
    declared_base = (root_block is not None and _prop(root_block, "base")) or _prop(resolved, "base")
    has_locomotion = any(True for _ in resolved.children_named("leg", "wheel", "rotor")) or any(
        True for c in resolved.children_named(*CONTAINER_BLOCK_NAMES) for _ in c.children_named("leg", "wheel", "rotor")
    )
    if declared_base in ("fixed", "free"):
        robot.fixed_base = declared_base == "fixed"
    else:
        robot.fixed_base = shape not in MOBILE_SHAPES and not has_locomotion
    all_links[root_name] = root_link
    link_kind[root_name] = root_block.name if root_block is not None else "chassis"
    if root_block is not None:
        if root_block.label:
            link_id[root_name] = root_block.label
        link_classes[root_name] = _classes_of(root_block)

    # ── limbs: direct named blocks, plus one level inside `actuators { }` ──
    limb_blocks: List[Block] = list(resolved.children_named(*LIMB_BLOCK_NAMES))
    for container in resolved.children_named(*CONTAINER_BLOCK_NAMES):
        limb_blocks += list(container.children_named(*LIMB_BLOCK_NAMES))

    root_half = _half_extents(root_link.visual)
    pending_warnings: List[str] = []
    kind_counts: Dict[str, int] = {}
    # Distal link of each arm chain, so a gripper can mount on the arm's tip.
    arm_tips: List[Tuple[Optional[str], str, float]] = []
    # Arms first, so grippers declared before them can still find a tip.
    limb_blocks.sort(key=lambda b: 1 if b.name == "gripper" else 0)
    wheel_labels: List[Optional[str]] = []

    for limb in limb_blocks:
        base_name = f"{limb.name}_{limb.label}" if limb.label else limb.name
        index_in_kind = kind_counts.get(limb.name, 0)
        kind_counts[limb.name] = index_in_kind + 1
        limb_meta = _block_metadata(limb)
        parent_name = root_name

        if limb.name == "rotor":
            # A thin disc on a fixed joint carrying a thrust actuator (see
            # mjcf_builder): force along the disc's axis, plus the rotor's yaw
            # reaction torque, whose sign follows its spin direction.
            link_name = _unique_name(base_name, used_names)
            used_names.add(link_name)
            radius = float(_prop(limb, "radius", 0.06))
            link = _block_to_link(limb, link_name)
            if _prop(limb, "shape") is None:
                geometry = Geometry(shape="cylinder", radius=radius, length=0.01)
                _apply_visual_properties(geometry, _block_metadata(limb))
                link.visual = link.collision = geometry
            if not isinstance(_prop(limb, "mass"), (int, float)):
                link.mass = 0.02
            if link.visual is not None:
                link.inertia = _inertia_for_geometry(link.mass, link.visual)
            fx, fy = _label_sides(limb.label)
            if (fx, fy) == (0, 0):
                fx, fy = _CORNER_ORDER[index_in_kind % len(_CORNER_ORDER)]
            spin = _prop(limb, "spin")
            if spin not in ("cw", "ccw"):
                # X-quad convention: front-left and rear-right spin counter-clockwise.
                spin = "ccw" if fx * fy > 0 else "cw"
            max_thrust = _prop(limb, "thrust", 5.0)
            link.thruster = {
                "max_thrust": float(max_thrust) if isinstance(max_thrust, (int, float)) and max_thrust > 0 else 5.0,
                "torque_ratio": float(_prop(limb, "torque_ratio", 0.016)),
                "spin": spin,
            }
            joint = Joint(name=f"{link_name}_joint", type="fixed", parent_link=root_name, child_link=link_name)
            robot.attach(root_name, joint, link, offset=_limb_mount(limb, index_in_kind, root_half))
            robot.thrusters = list(getattr(robot, "thrusters", [])) + [link_name]
            chain_link_names = [link_name]
        elif limb.name == "wheel":
            # One continuous joint spinning about the lateral (Y) axis; the
            # cylinder is turned so its own axis lines up with the axle.
            link_name = _unique_name(base_name, used_names)
            used_names.add(link_name)
            radius = float(_prop(limb, "radius", 0.05))
            width = float(_prop(limb, "width", _prop(limb, "length", 0.04)))
            link = _block_to_link(limb, link_name)
            if _prop(limb, "shape") is None:
                # A wheel is a cylinder unless the file says otherwise.
                geometry = Geometry(shape="cylinder", radius=radius, length=width)
                _apply_visual_properties(geometry, _block_metadata(limb))
                link.visual = link.collision = geometry
            if link.visual is not None and link.visual.shape == "cylinder":
                link.visual.origin = [0.0, 0.0, 0.0, math.pi / 2, 0.0, 0.0]
            link.inertia = _inertia_for_geometry(link.mass, link.visual) if link.visual is not None else link.inertia
            joint = Joint(
                name=f"{link_name}_joint",
                type="continuous",
                parent_link=root_name,
                child_link=link_name,
                axis=[0.0, 1.0, 0.0],
            )
            _apply_motor(joint, limb, pending_warnings)
            mount = _limb_mount(limb, index_in_kind, root_half, wheel_half_width=width / 2)
            robot.attach(root_name, joint, link, offset=mount)
            chain_link_names = [link_name]
            wheel_labels.append(limb.label)
        else:
            n_joints = _limb_joint_count(limb)
            segment_lengths = _limb_segment_lengths(limb, n_joints)
            axes = _limb_axes(limb, n_joints)
            direction = _LIMB_DIRECTION.get(limb.name, 1.0)

            if limb.name == "gripper" and arm_tips and _vector_prop(limb, "at") is None:
                tip = next((t for t in arm_tips if t[0] == limb.label), arm_tips[0])
                parent_name, offset = tip[1], [0.0, 0.0, tip[2]]
            else:
                offset = _limb_mount(limb, index_in_kind, root_half)

            chain_link_names = []
            for seg_idx in range(n_joints):
                # A single-joint limb keeps the plain "arm_left" name for
                # backward compatibility; a multi-joint chain numbers its
                # segments "arm_left_1", "arm_left_2", ...
                seg_base = f"{base_name}_{seg_idx + 1}" if n_joints > 1 else base_name
                link_name = _unique_name(seg_base, used_names)
                used_names.add(link_name)

                link = _block_to_link(limb, link_name, default_length=segment_lengths[seg_idx])
                extent = _segment_extent(link.visual) if link.visual is not None else segment_lengths[seg_idx]
                if link.visual is not None:
                    # The segment hangs off its joint along the limb direction.
                    link.visual.origin = [0.0, 0.0, direction * extent / 2, 0.0, 0.0, 0.0]
                joint = Joint(
                    name=f"{link_name}_joint",
                    type="revolute",
                    parent_link=parent_name,
                    child_link=link_name,
                    axis=axes[seg_idx],
                )
                _apply_motor(joint, limb, pending_warnings)
                robot.attach(parent_name, joint, link, offset=offset)
                chain_link_names.append(link_name)
                parent_name = link_name
                offset = [0.0, 0.0, direction * extent]

            if limb.name == "arm":
                arm_tips.append((limb.label, chain_link_names[-1], offset[2]))

        for link_name in chain_link_names:
            all_links[link_name] = robot._links_by_name[link_name]
            metadata[link_name] = limb_meta
            link_kind[link_name] = limb.name
            if limb.label:
                link_id[link_name] = limb.label
            link_classes[link_name] = _classes_of(limb)

        # Sub-blocks of a limb that aren't structural (e.g. head { display{} camera{} })
        # become sensors mounted on the last (distal) segment of the chain.
        end_link_name = chain_link_names[-1]
        for sub in limb.children:
            robot.attach_sensor(_build_sensor(sub), position=end_link_name)

    # A body resting on two side wheels and nothing else tips onto its edge.
    if len(wheel_labels) == 2 and not any(_label_sides(l)[0] for l in wheel_labels) and "leg" not in kind_counts:
        pending_warnings.append(
            "only two wheels, both on the centre line: the body will tip onto its front or rear edge. "
            "Add front/rear wheels (e.g. `wheel front_left { ... }`) or casters."
        )

    # Fixed robots stand on the floor; mobile robots spawn just above it instead
    # of being dropped from height.
    if robot.fixed_base:
        robot.spawn_height = root_half[2]
    else:
        reach_down = 0.0
        for limb in limb_blocks:
            if limb.name == "leg":
                n = _limb_joint_count(limb)
                reach_down = max(reach_down, sum(_limb_segment_lengths(limb, n)))
            elif limb.name == "wheel":
                reach_down = max(reach_down, float(_prop(limb, "radius", 0.05)))
        robot.spawn_height = root_half[2] + reach_down + 0.02

    # ── sensors { lidar front { ... } camera front { ... } } ──
    for sensors_block in resolved.children_named(*SENSOR_CONTAINER_NAMES):
        for s in sensors_block.children:
            robot.attach_sensor(_build_sensor(s), position=s.label or "body")

    # ── appearance / style: real CSS-like selectors, variables, and cascade ──
    _apply_style_rules(
        appearance_blocks=resolved.children_named(*APPEARANCE_CONTAINER_NAMES),
        root_block=root_block,
        root_name=root_name,
        all_links=all_links,
        link_kind=link_kind,
        link_id=link_id,
        link_classes=link_classes,
        robot=robot,
        metadata=metadata,
    )

    # ── anything else at the top level (e.g. `navigation { ... }`) isn't a
    # recognized block type, so nothing gets built from it — but its
    # properties are still captured as metadata (never silently dropped),
    # and it's surfaced as a warning so a typo'd/unsupported block name is
    # visible instead of just quietly doing nothing.
    recognized_top_level = (
        ({root_block.name} if root_block is not None else set())
        | LIMB_BLOCK_NAMES
        | CONTAINER_BLOCK_NAMES
        | SENSOR_CONTAINER_NAMES
        | APPEARANCE_CONTAINER_NAMES
    )
    warnings: List[str] = list(pending_warnings)
    for child in resolved.children:
        if child.name in recognized_top_level:
            continue
        metadata[child.name] = _block_metadata(child)
        label_part = f" {child.label}" if child.label else ""
        warnings.append(
            f"block '{child.name}{label_part}' isn't a recognized block type "
            f"(body/chassis/arm/leg/wheel/gripper/head/actuators/sensors/"
            f"appearance/style) — nothing was built from it, but its properties "
            f"were kept in robot.rss_metadata['{child.name}']"
        )

    robot.rss_metadata = metadata
    # A single arm has an unambiguous flange, even with a separate gripper.
    # Preserve the distal offset used when attaching the gripper to the arm.
    if robot.fixed_base and len(arm_tips) == 1:
        _, link, dz = arm_tips[0]
        robot.rss_arm_tip = (link, dz)
    # RSS `class:` names per link, for `from design import classes` (stacc/rss/importer.py).
    robot.rss_classes = {name: list(cs) for name, cs in link_classes.items() if cs}
    robot.rss_warnings = warnings
    return robot


def compile_document(
    doc: Document,
    robot_name: Optional[str] = None,
    search_paths: Optional[List[Path]] = None,
) -> Robot:
    """Compile one robot out of a parsed Document.

    Args:
        robot_name: which `robot "X" { ... }` to compile, when the document
            defines more than one. Required in that case.
        search_paths: directories to look in for cross-file
            `use "path/to/lib.rss:name";` references (see `compile_robot`).
    """
    if doc.format_version == "2.0":
        # Establish language validity before reporting the runtime limitation.
        # This projection has no extension registry, so namespaced models
        # should be checked with build_model and their registered schemas.
        from stacc.rss.model import build_model
        build_model(doc, robot_name=robot_name, search_paths=search_paths)
    require_runtime_version(doc.format_version, doc.version_span)
    if not doc.robots:
        raise RSSCompileError("document contains no 'robot' definitions")

    if robot_name is not None:
        for r in doc.robots:
            if r.name == robot_name:
                return compile_robot(r, doc.components, search_paths)
        raise RSSCompileError(f"no robot named '{robot_name}' in document")

    if len(doc.robots) > 1:
        names = ", ".join(r.name for r in doc.robots)
        raise RSSCompileError(
            f"document defines multiple robots ({names}); pass robot_name= to pick one"
        )

    return compile_robot(doc.robots[0], doc.components, search_paths)
