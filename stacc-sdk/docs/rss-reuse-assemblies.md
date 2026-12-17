# RSS 2.0 reusable designs and projects

## Components and versions

A component can declare defaults using `--name` and refer to them with
`var(--name)`. A consuming block can override defaults with its own declarations.
Nested blocks inherit the enclosing scope and may shadow it. Variables and
`calc(...)` retain their physical dimensions.

```rss
rss_version: "2.0";
component link_set {
    component_version: "1.2.3";
    --length: 100mm;
    link base {
        mass: 1kg;
        visual { shape: box; dimensions: [var(--length), 80mm, 40mm]; }
    }
}
robot arm {
    --length: 200mm;
    use link_set;
}
```

Workspace resolution also accepts `use "parts.rss:link_set@^1.2.0";`.
A quoted local reference such as `use "link_set@1.2.3";` works too.
A constraint requires a declared `component_version`. Exact versions,
caret ranges and tilde ranges use three numeric parts. Caret ranges follow
the first nonzero part, and tilde ranges stay within the minor version.
Prerelease and build suffixes are currently unsupported. RSS file versions
must match exactly across imports, independently of component release versions.

With the workspace resolver, two uses providing the same property or parameter
are an error unless the consuming block explicitly overrides that field.
Named model elements are also checked for duplicate names. Use distinct
instances where two physical parts are intended.

## Projects

`load_project(path, workspace, project_name=None)` reads an RSS file within
the workspace. A project robot contains one `project_assembly`. Each
`robot_instance` refers to a robot in the same document or to
`"relative/path.rss:robot_name"`. Instance parameters override parameters
declared at the referenced robot's root. Nested projects are currently rejected.

The project declares `shared_frame` records rooted at `world`, and
`attachment_point` records naming an instance and one of its local links or
frames. Each instance requires exactly one incoming `assembly_connection`.
Its origin places the child attachment relative to the parent attachment,
shared frame or world. Origins are six explicit quantities in translation
and roll/pitch/yaw order. Shared-frame and attachment names must be distinct.
Cycles, missing references and disconnected instances fail validation.

See the working example in Studio at
`examples/robotics/rss-project-cell.rss`. The project API retains each
instance's complete semantic model, attachment graph and asset inventory.

```python
from stacc.rss import load_project, ProjectAssembly

project = load_project("cell.rss", workspace="/absolute/workspace")
record = project.to_dict()
restored = ProjectAssembly.from_dict(record)
restored.verify("/absolute/workspace")
```

## Workspace and integrity

`load_workspace_model(path, workspace, robot_name=...)` loads a standalone
robot with the same confined resolver. Its `model` contains the semantic
record and its `assets` contains the verified asset inventory. Call
`verify(workspace)` to detect changes after taking the snapshot.

Imports resolve beside the declaring file first. All resolved paths,
including symlinks and explicit package roots, must remain inside the
workspace. Local paths, file URIs and `package://name/path` are supported
for assets. Package roots default to `workspace/name` and may be supplied
with `package_roots`. Network URIs are rejected. Asset declarations may
include `sha256` and `size_bytes`, which are checked against the file.
Material references and texture asset references are validated in the model.

Dependency records use workspace-relative paths, SHA-256 digests, byte sizes,
RSS versions, and component use locations and version constraints. Project
records include source libraries and per-instance asset inventories. Keep the
records with a trusted build artifact and verify them before reuse. An initial
load without a declared hash records the current bytes; it cannot establish
their authenticity.

## Studio and STACC

The Studio endpoint `POST /api/rss/project-check` accepts an absolute
`workspace`, a `path` inside it, and an optional `project` robot name.
It forwards to `POST /v1/rss/project-check`. A successful response contains
`project`, `diagnostics` and `execution: "not_evaluated"`. Failure returns
source-located diagnostics where available. This endpoint reads saved files.
It does not load a simulator or command hardware.

Project placement describes a tree. Closed physical constraints and backend
projection remain separate. Source names in semantic spans may be absolute;
rebase or reload the project when moving a workspace. Dependency and asset
inventory paths are portable within the workspace.
