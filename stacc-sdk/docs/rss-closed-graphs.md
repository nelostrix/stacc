# RSS closed joint graphs

RSS 2.0 `loop_constraint` declares a topological loop using a list of distinct
joint names. The joints must form one connected, undirected cycle. Each
participating link has degree two within the listed edges. Joint direction and
list order do not change this check. Two distinct joints connecting the same
pair of links also form a cycle. Other joints elsewhere in the robot are allowed.

The check does not establish pose consistency, geometric closure, mobility,
constraint rank, collision freedom, or dynamic feasibility. A loop passing
model validation has no implied simulator or hardware support. RSS 1.0 retains
its existing reference checks.

`stacc.rss.build_model(parse(source))` and `RobotModel.from_dict(record)`
both apply this validation. Errors point to the loop's joint list when a source
span is available. The canonical model preserves the graph and constraint
declaration without projecting them into a runtime robot.

The fixture and tests are in `tests/fixtures/rss_closed_four_bar.rss` and
`tests/test_rss_closed_four_bar_acceptance.py`. Run them from the SDK root with
`PYTHONPATH=. python3 -m unittest discover -s tests -p test_rss_closed_four_bar_acceptance.py`.
