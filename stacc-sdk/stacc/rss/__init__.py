"""RSS — a small declarative language for describing robots.

    robot "FactoryBot" {
        chassis { shape: differential-drive; dimensions: [600mm, 450mm, 250mm]; }
        arm left { joints: 6; actuator: servo; reach: 650mm; }
        wheel left { radius: 120mm; }
    }

Pipeline: `parse()` (text -> AST) -> `build_model()` (AST -> backend-neutral
`RobotModel`) -> optional `compile_document()` / `compile_robot()` projection
to `stacc.core.robot_base.Robot` -> existing stacc exporters/simulator
(`stacc.converters.urdf_mjcf_usd.ModelTranspiler.robot_to_urdf`, `stacc.simulate`).
"""

from __future__ import annotations

from stacc.rss.ast_nodes import Block, ComponentDef, Document, FunctionCall, NumberValue, RobotDef
from stacc.rss.assets import (
    ResolvedAsset, resolve_model_assets, asset_dependency_record, verify_asset_dependency_record,
)
from stacc.rss.compiler import SensorSpec, compile_document, compile_robot
from stacc.rss.embed import (
    CLOSE_MARKER,
    OPEN_MARKER,
    EmbeddedRSS,
    compile_embedded,
    extract_rss_blocks,
    has_embedded_rss,
    load_file,
    rss,
    this_file,
)
from stacc.rss.errors import RSSBackendUnsupportedError, RSSCompileError, RSSError, RSSSyntaxError, RSSVersionError
from stacc.rss.errors import RSSModelError
from stacc.rss.model_check import check_source
from stacc.rss.model import (
    ArithmeticExpression, ExtensionField, ExtensionSchema, FunctionExpression,
    KinematicEdge, ModelElement, RobotModel, Symbol, VariableReference,
    build_model, build_robot_model, migrate_semantic_record,
)
from stacc.rss.core_ontology import (
    Pose, CoordinateSystem, AppearanceView, CollisionFilter, EntityReference, InertiaTensor, GeometryView, LinkView, MaterialView,
    EquipmentView, SensorView, ActuatorView, TransmissionView, PowerView, InterfaceView, ParameterScope,
    CoreOntology, core_ontology,
)
from stacc.rss.kinematic_equations import (
    GraphComponent, EquationTerm, CoordinateEquation, FourBar, FourBarPose,
    CoordinateDependencies, CoordinateDependency, FreeCoordinate, coordinate_dependencies,
    KinematicAnalysis, analyze_kinematics, joint_motion, solve_four_bar,
)
from stacc.rss.semantic_structure import NamedEntity, ModelReference, ModelCoordinate, SemanticStructure, semantic_structure
from stacc.rss.kinematics_model import (
    JointCoordinate, MimicRelation, JointView, FrameView, ConstraintView, KinematicsView, kinematics_view,
)
from stacc.rss.soft_model import (
    SegmentedSoftBody, SoftMaterialLaw, SoftSegment, soft_body_views, FiniteStrainResponse, neo_hookean_response,
)
from stacc.rss.mobility_model import (
    WheelGeometry, TrackGeometry, SteeringGeometry, GroundContact, Propulsor, MobilitySystem, mobility_views,
    SpatialWrench, TrackResponse, wheel_traction, multi_contact_wrench, track_response,
    propulsion_wrench, buoyancy_force, longitudinal_slip, saturated_traction, spatial_contact_wrench,
    propulsor_shaft_power, propulsor_thrust, track_belt_speed, track_shear_force, track_pitch_length,
)
from stacc.rss.operating_model import ControllerMapping, PowerCycle, PowerInterval, controller_mappings, power_cycles
from stacc.rss.assembly_model import MountedPart, mounted_part_views
from stacc.rss.tendon_model import PulleyGuide, TendonResponse, straight_tendon_response, capstan_tension_bounds, pulley_path_length
from stacc.rss.mobility_physics import (
    RollingContact, MobilityPhysics, PlanarWrench, mobility_physics_views,
    rolling_residuals, friction_capacity, contact_wrench,
)
from stacc.rss.power_budget import BudgetLoad, PowerBudget, power_budget_views
from stacc.rss.motor_curves import MotorPoint, MotorCurve, motor_curves as motor_curve_views
from stacc.rss.coordination_contracts import (
    CoordinationView, coordination_views, coordination_transition_plan, hybrid_transition_plan,
)
from stacc.rss.identity_model import RobotIdentity, identity_view
from stacc.rss.design_profile import DesignProfile, design_profiles
from stacc.rss.scenario_model import Environment, Task, scenario_views
from stacc.rss.viscoelastic_model import RelaxationTerm, relaxation_terms, relaxed_moduli
from stacc.rss.deformable_model import (
    DeformableNode, DeformableElement, DeformableAttachment, DeformableBody, deformable_body_views,
    ReducedOrderModel, ReducedResponse, reduced_order_views, reduced_tetrahedral_response,
    DeformationMode, ReducedDeformable, ModalResponse, reduced_deformable_views, modal_response,
)
from stacc.rss.tendon_model import SegmentWaypoint, FrameAnchor, NodeAnchor, TendonRoute, tendon_route_views
from stacc.rss.assembly_model import AssemblyMember, AssemblyMount, RobotAssembly, assembly_views, project_placements
from stacc.rss.dependencies import DependencyResolver, validate_dependency_record, verify_dependency_record
from stacc.rss.workspace import WorkspaceModel, load_workspace_model
from stacc.rss.project_assembly import (
    load_locked_project, project_lock,
    ProjectInstance, SharedFrame, AttachmentPoint, AssemblyConnection, ProjectAssembly, load_project,
)
from stacc.rss.units import (
    ANGLE, ANGULAR_ACCELERATION, ANGULAR_JERK, ANGULAR_SPEED, AREA, CHARGE, CURRENT, Dimension,
    DIMENSIONLESS, DYNAMIC_VISCOSITY, ELECTRICAL_CAPACITANCE, ELECTRICAL_CONDUCTANCE,
    ELECTRICAL_INDUCTANCE, ELECTRICAL_RESISTANCE, ENERGY, FORCE, FREQUENCY, HEAT_CAPACITY,
    KINEMATIC_JERK, KINEMATIC_VISCOSITY, LENGTH, LINEAR_ACCELERATION, LINEAR_DAMPING,
    HELICAL_PITCH, LINEAR_SPEED, LINEAR_STIFFNESS, MAGNETIC_FLUX, MAGNETIC_FLUX_DENSITY, MASS,
    MASS_DENSITY, MASS_MOMENT_OF_INERTIA, POWER, PRESSURE, Quantity, ROTATIONAL_DAMPING,
    ROTATIONAL_STIFFNESS, SPECIFIC_HEAT, TEMPERATURE, THERMAL_CONDUCTIVITY,
    THERMAL_EXPANSION, TIME, TORQUE, TORQUE_CONSTANT, UNIT_DEFINITIONS, UnitDefinition,
    UnitError, VOLTAGE, VOLUME, quantity, require_dimension,
)
from stacc.rss.importer import install as _install_importer, module
from stacc.rss.parser import parse, syntax_errors
from stacc.rss.validation import diagnostic_catalog, validate_source, validation_diagnostic
from stacc.rss.language_catalog import language_catalog
from stacc.rss.compatibility import export_source
from stacc.rss.interaction_model import (
    AttachmentSample, BeltRoute, CompliantAttachment, DrivePoint, GearStage, GearTrain,
    InteractionView, ThermalDrive, interaction_views,
)
from stacc.rss.ros2_skeleton import write_ros2_package

__all__ = [
    "Pose", "CoordinateSystem", "AppearanceView", "CollisionFilter", "EntityReference", "InertiaTensor", "GeometryView", "LinkView", "MaterialView",
    "EquipmentView", "SensorView", "ActuatorView", "TransmissionView", "PowerView", "InterfaceView",
    "ParameterScope", "CoreOntology", "core_ontology",
    "check_source", "syntax_errors", "diagnostic_catalog", "language_catalog",
    "DesignProfile", "design_profiles", "export_source",
    "AttachmentSample", "BeltRoute", "CompliantAttachment", "DrivePoint", "GearStage",
    "GearTrain", "InteractionView", "ThermalDrive", "interaction_views",
    "RSSVersionError", "RSSBackendUnsupportedError", "migrate_semantic_record",
    "asset_dependency_record", "verify_asset_dependency_record",
    "NamedEntity", "ModelReference", "ModelCoordinate", "SemanticStructure", "semantic_structure",
    "GraphComponent", "EquationTerm", "CoordinateEquation", "FourBar", "FourBarPose", "KinematicAnalysis",
    "analyze_kinematics", "joint_motion", "solve_four_bar",
    "CoordinateDependencies", "CoordinateDependency", "FreeCoordinate", "coordinate_dependencies",
    "JointCoordinate", "MimicRelation", "JointView", "FrameView", "ConstraintView", "KinematicsView", "kinematics_view",
    "WheelGeometry", "TrackGeometry", "SteeringGeometry", "GroundContact", "Propulsor", "MobilitySystem", "mobility_views",
    "RollingContact", "MobilityPhysics", "PlanarWrench", "mobility_physics_views",
    "rolling_residuals", "friction_capacity", "contact_wrench",
    "BudgetLoad", "PowerBudget", "power_budget_views", "MotorPoint", "MotorCurve", "motor_curve_views",
    "ControllerMapping", "PowerCycle", "PowerInterval", "controller_mappings", "power_cycles",
    "MountedPart", "mounted_part_views", "PulleyGuide", "TendonResponse", "straight_tendon_response",
    "capstan_tension_bounds", "pulley_path_length", "SpatialWrench", "TrackResponse", "wheel_traction",
    "multi_contact_wrench", "track_response", "propulsion_wrench", "buoyancy_force", "longitudinal_slip",
    "saturated_traction", "spatial_contact_wrench", "propulsor_shaft_power", "propulsor_thrust",
    "track_belt_speed", "track_shear_force", "track_pitch_length",
    "CoordinationView", "coordination_views", "coordination_transition_plan", "hybrid_transition_plan",
    "project_placements", "RobotIdentity", "identity_view",
    "Environment", "Task", "scenario_views", "RelaxationTerm", "relaxation_terms", "relaxed_moduli",
    "DeformableNode", "DeformableElement", "DeformableAttachment", "DeformableBody", "deformable_body_views",
    "FiniteStrainResponse", "neo_hookean_response", "ReducedOrderModel", "ReducedResponse",
    "reduced_order_views", "reduced_tetrahedral_response", "DeformationMode", "ReducedDeformable",
    "ModalResponse", "reduced_deformable_views", "modal_response",
    "SegmentWaypoint", "FrameAnchor", "NodeAnchor", "TendonRoute", "tendon_route_views",
    "AssemblyMember", "AssemblyMount", "RobotAssembly", "assembly_views",
    "DependencyResolver", "validate_dependency_record", "ProjectInstance", "SharedFrame", "AttachmentPoint",
    "AssemblyConnection", "ProjectAssembly", "load_project",
    "load_locked_project", "project_lock",
    "WorkspaceModel", "load_workspace_model", "verify_dependency_record",
    "parse",
    "validate_source",
    "validation_diagnostic",
    "compile_document",
    "compile_robot",
    "write_ros2_package",
    "module",
    "rss",
    "this_file",
    "load_file",
    "compile_embedded",
    "extract_rss_blocks",
    "has_embedded_rss",
    "EmbeddedRSS",
    "OPEN_MARKER",
    "CLOSE_MARKER",
    "SensorSpec",
    "Document",
    "RobotDef",
    "ComponentDef",
    "Block",
    "NumberValue",
    "FunctionCall",
    "RSSError",
    "RSSSyntaxError",
    "RSSCompileError",
    "RSSModelError",
    "RobotModel",
    "ModelElement",
    "KinematicEdge",
    "Symbol",
    "VariableReference",
    "ArithmeticExpression",
    "FunctionExpression",
    "ExtensionField",
    "ExtensionSchema",
    "SegmentedSoftBody",
    "SoftMaterialLaw",
    "SoftSegment",
    "soft_body_views",
    "Quantity",
    "Dimension",
    "UnitDefinition",
    "UnitError",
    "UNIT_DEFINITIONS",
    "quantity",
    "require_dimension",
    "DIMENSIONLESS",
    "LENGTH",
    "AREA",
    "VOLUME",
    "MASS",
    "TIME",
    "ANGLE",
    "FREQUENCY",
    "LINEAR_SPEED",
    "ANGULAR_SPEED",
    "LINEAR_ACCELERATION",
    "ANGULAR_ACCELERATION",
    "KINEMATIC_JERK",
    "ANGULAR_JERK",
    "HELICAL_PITCH",
    "FORCE",
    "TORQUE",
    "ENERGY",
    "POWER",
    "MASS_MOMENT_OF_INERTIA",
    "MASS_DENSITY",
    "PRESSURE",
    "CURRENT",
    "VOLTAGE",
    "CHARGE",
    "TORQUE_CONSTANT",
    "ELECTRICAL_RESISTANCE",
    "ELECTRICAL_INDUCTANCE",
    "ELECTRICAL_CAPACITANCE",
    "ELECTRICAL_CONDUCTANCE",
    "MAGNETIC_FLUX",
    "MAGNETIC_FLUX_DENSITY",
    "TEMPERATURE",
    "THERMAL_EXPANSION",
    "THERMAL_CONDUCTIVITY",
    "SPECIFIC_HEAT",
    "HEAT_CAPACITY",
    "DYNAMIC_VISCOSITY",
    "KINEMATIC_VISCOSITY",
    "LINEAR_STIFFNESS",
    "ROTATIONAL_STIFFNESS",
    "LINEAR_DAMPING",
    "ROTATIONAL_DAMPING",
    "build_model",
    "build_robot_model",
    "ResolvedAsset",
    "resolve_model_assets",
]

# `import stacc.rss` makes .rss files importable: `from design import robot, joints`.
_install_importer()
