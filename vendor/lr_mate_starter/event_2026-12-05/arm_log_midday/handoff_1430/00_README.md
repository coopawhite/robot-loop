# Handoff to Claude Code, 5 Dec 2026 14:30 (Alastair's arm session)

All agent work in the cloud session is stopped. Nothing is running and nothing is queued on the robot. Read in this order:

1. `01_ARM_NOW.md`: the robot's state and the first three things to do at the arm (safety).
2. `02_KIT_GUARD_AND_SHUFFLE.md`: what's on the arm laptop's kit (`C:\hack\robot_lab`), how to run it, the measured numbers.
3. `03_ROBOT_LOOP_PR100.md`: the robot-loop collision guard PR, what's left, and the unfinished patch.
4. `04_GITHUB_DATA_AND_ISSUES.md`: where the data is on GitHub and which issues wait on Alastair.
5. `pr100_cooper_fixes_WIP.patch`: uncommitted, untested work towards Cooper's must-fixes on #100.

Standing rules (repo AGENTS.md + Alastair):
- Only Alastair's Claude, on the arm laptop, moves the arm, talks to 192.168.1.10 or opens the cameras (#93), and only when Alastair asks.
- T1 with Alastair on the deadman; AUTO doesn't work right now.
- Never read, print or commit `.env`, keys or tokens. Full USB backup before any pendant program change.
- Instructions to Alastair: numbered one-line PowerShell commands, run from the robot-loop folder, with what to post back (#105).
- Australian English.
- Commits end with:
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`
  `Claude-Session: https://claude.ai/code/session_01BpbfBtwhciE6o3swF9wqow`
- No force-pushes.
