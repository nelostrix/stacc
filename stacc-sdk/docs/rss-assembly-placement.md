# RSS 2.0 assembly placement

`robot_assembly` describes a placement tree of named local frames or links.
It can describe a fixture and tool arrangement without selecting a simulator.
The referenced frames are local to the enclosing robot model.

```rss
rss_version: "2.0";
robot cell {
    link pedestal { mass: 10kg; }
    frame flange { parent: pedestal; origin: [0m, 0m, 1m, 0deg, 0deg, 0deg]; }
    robot_assembly station {
        root: base_member;
        assembly_member base_member { frame: pedestal; }
        assembly_member flange_member { frame: flange; }
        assembly_mount flange_mount {
            parent: base_member;
            child: flange_member;
            origin: [0m, 0m, 1m, 0deg, 0deg, 0deg];
        }
    }
}
```

The root names a member. Each other member has exactly one incoming mount.
Mount origins contain translation in meters and roll, pitch, yaw in radians
after unit conversion, expressed relative to the parent member. Cycles,
disconnected members, missing origins and unresolved references are errors.
The placement tree is a separate declaration from the link/joint graph.
The checker does not reconcile its transforms with existing frame poses.

Use `stacc.rss.validate_source` or `build_model` for validation, and
`stacc.rss.assembly_model.assembly_views(model)` for immutable placement
records. `RobotModel.to_dict` and `RobotModel.from_dict` retain and revalidate
the declarations. RSS 1.0 retains legacy assembly data without this contract.

This contract does not resolve external robot projects, solve closed loops,
or command hardware. The current runtime compiler does not project RSS 2.0
assemblies. Backend mapping and acceptance remain separate work.
