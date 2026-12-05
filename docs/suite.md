# Regression suite

Every `robot_loop.cmd.suite` run, one row per version, cell and run, appended by the command and never edited. A cell is seed/camera/layout/physics, with `jittered` the default layout and `random` the default physics (runs without a physics ran `nominal`): `look` is `lrmate_batch`'s `camera=real` and `servo` its `camera=seeded`. Seeds 1 to 11 are the training bank and 12 to 21 the regression bank. Towers count full towers of stack runs, and level 0 placed counts level-0 bricks placed of those tried, each with its Wilson 95% interval. The gate pools every run of a version per cell.

| Version | Cell | Run | Towers | Level 0 placed |
|---|---|---|---|---|
