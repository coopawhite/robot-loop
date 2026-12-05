# Regression suite

Every `robot_loop.cmd.suite` run, one row per version, cell and run, appended by the command and never edited. A cell is seed/camera/layout/physics, with `jittered` the default layout: `look` is `lrmate_batch`'s `camera=real` and `servo` its `camera=seeded`. Seeds 1 to 11 are the training bank and 12 to 21 the regression bank. Towers count full towers of stack runs, and level 0 placed counts level-0 bricks placed of those tried, each with its Wilson 95% interval. The gate takes each version's newest run per cell, because a rerun replays the same seeded cases, and needs every cell of the suite on both sides.

| Version | Cell | Run | Towers | Level 0 placed |
|---|---|---|---|---|
| v14 | 7/look/jittered/nominal | `41f5a90ac24f4935a938fa7a10123da9` | 0/5 (0%–43%) | 1/5 (4%–62%) |
| v14 | 7/servo/jittered/nominal | `876abbc7cd0643aab933223caaaa9a34` | 0/5 (0%–43%) | 2/5 (12%–77%) |
| v14 | 12/look/jittered/nominal | `0c2dfaf332854b68aa15b7c4270b7f0f` | 0/5 (0%–43%) | 3/5 (23%–88%) |
| v14 | 12/servo/jittered/nominal | `d0b02958db864e48ba1b66dd270af6ab` | 0/5 (0%–43%) | 0/15 (0%–20%) |
| v14 | 13/look/jittered/nominal | `9fea1c22c4ba418caf0ebfc56eccfe54` | 0/5 (0%–43%) | 2/5 (12%–77%) |
| v14 | 13/servo/jittered/nominal | `87d3df5af3eb4f4e837b240f826fb1ef` | 0/5 (0%–43%) | 0/15 (0%–20%) |
| v16 | 7/look/jittered/nominal | `644720dc2d4549c49e12d97f07419ea7` | 5/5 (57%–100%) | 5/5 (57%–100%) |
| v16 | 7/servo/jittered/nominal | `0dee98e766a74b6795f86f27703d96ae` | 0/5 (0%–43%) | 1/10 (2%–40%) |
| v16 | 12/look/jittered/nominal | `100b0e51f2304c2e843de083a48fbd0d` | 5/5 (57%–100%) | 5/5 (57%–100%) |
| v16 | 12/servo/jittered/nominal | `e7364d3c61b24119a19f27f713d95673` | 0/5 (0%–43%) | 1/5 (4%–62%) |
| v16 | 13/look/jittered/nominal | `e29acfe6179e49539348c95a189bde6b` | 5/5 (57%–100%) | 5/5 (57%–100%) |
| v16 | 13/servo/jittered/nominal | `9d035b62a7624061a01c097c861f6a19` | 0/5 (0%–43%) | 0/5 (0%–43%) |
| v0 | 7/look/jittered/nominal | `21f13872452f4c1785100c701bd36cf9` | 5/5 (57%–100%) | 5/5 (57%–100%) |
| v0 | 7/servo/jittered/nominal | `148c4d5ccb2346648de14bdfe97dec17` | 0/5 (0%–43%) | 1/10 (2%–40%) |
| v0 | 12/look/jittered/nominal | `bd25e664f8f54f4797716a1fc60d7ee8` | 5/5 (57%–100%) | 5/5 (57%–100%) |
| v0 | 12/servo/jittered/nominal | `8af9615084c54c2c95bc2dd7bee4e2ff` | 0/5 (0%–43%) | 1/5 (4%–62%) |
| v0 | 13/look/jittered/nominal | `cf958265c2654eac99db7edf1ebe643e` | 1/5 (4%–62%) | 5/5 (57%–100%) |
| v0 | 13/servo/jittered/nominal | `70cc8e7ec6de429b9b4e2ef6a014a6c2` | 0/5 (0%–43%) | 0/5 (0%–43%) |
| v16 | 7/look/jittered/nominal | `6aa32d7438154349855389e85872f966` | 9/10 (60%–98%) | 10/10 (72%–100%) |
| v16 | 7/servo/jittered/nominal | `86b53724bcc946719cfc7fe7ea5873f2` | 0/10 (0%–28%) | 2/17 (3%–34%) |
