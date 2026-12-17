# Assembly and coordination contracts

RSS project assemblies describe instance placement and coordination independently
of robot execution. Robot identity, version and license metadata remain in the
canonical robot record. Versions use SemVer syntax and licenses use SPDX
expression syntax. SPDX identifier membership is not verified.

## Placement

`stacc.rss.assembly_model.project_placements(project, coordinates=...)`
composes shared frames, connection origins and local attachment transforms.
The result gives the world transform of each instance's selected root link.
An instance with one directed root uses it by default. Supply `root_links`
to choose a local root explicitly. Coordinates are keyed by instance and joint
and contain dimensioned quantities. Missing geometry, ambiguous roots and
inconsistent joint closure make the affected placement unavailable with a reason.
This view does not solve joint constraints or establish physical feasibility.

## Phased coordination

A project may declare a state graph alongside its communication links and groups.

```rss
coordination_phase approach { group: leader; initial: true; }
coordination_phase inspect { group: peers; initial: false; }
coordination_transition start {
  source: approach; target: inspect; event: ready; min_dwell: 100ms;
}
```

Exactly one phase is initial. Every phase must be reachable, group references
must resolve, and events must be unique per source. The project record uses
`rss-project-assembly/3` when phases are present. Readers also accept versions
1 and 2. The phase graph is revalidated on reload.

`coordination_transition_plan(project, source, event, elapsed)` returns
ready, waiting or unhandled and the target phase. Elapsed time is a dimensioned
quantity. It does not schedule events or implement network transport.

## Hybrid reconfiguration

A `hybrid_mode` can declare `connections: [tool_dock]` or an empty list.
When any mode declares connections, every mode must declare them. Each
connection must be used by at least one mode. An interface may participate in
different connections in separate modes, but only once in any one mode.
Fixed latches cannot be released. Existing unscoped declarations retain their
static connection behavior.

`hybrid_transition_plan(coordination_views(model), source, event, elapsed)`
returns the declared disconnect and connect sets and the dwell decision.
The plan is descriptive. It does not actuate a latch or verify docking motion,
force, timing or interlocks.

## Scenarios

Task initial states respect scalar joint limit aliases. Frame goals use the
environment frame and must lie within declared workspace bounds. Obstacle
collision, reachability and task execution remain outside the contract.

## Evidence

Run `python -m pytest tests/test_rss_assembly_semantics_extended.py` from
the SDK directory. The combined cell fixture checks rotated attachment poses,
phased coordination, identity, task goals and JSON reload. The reconfiguration
fixture checks mode-specific connector selection. Negative tests cover invalid
transitions, dwell, occupancy, workspace bounds and identity links.
