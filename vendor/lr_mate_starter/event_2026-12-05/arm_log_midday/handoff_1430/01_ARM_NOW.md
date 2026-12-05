# The arm right now (last known state) and first steps

## What happened today
- **13:17 near miss (#73).** In AUTO during the brick shuffle, one straight move at hover height turned the wrist from +75 to -80 deg. That swung the **wrist camera (210 mm out on the tool bar) under the trolley's orange top handrail**. Alastair stopped the arm. The plan's next moves (descend, then straight up to 300 mm) would have driven the camera into the rail.
- **After that:** Alastair jogged the arm back. Two CUP_OFF attempts timed out because TOUCH2 wasn't running, and R[10] was reset to 0 both times, so nothing moved. AUTO stopped working, so runs are T1 + deadman.
- **Later:** another Claude session on the laptop ran robot-loop stack steps (`run_robot`). Cooper reports one failed at the grip (`not_lifted`, 5 mm press). Robot-loop's move path has NO collision guard yet, and its plan points the camera at the rail on 18 of 24 steps (Cooper's #73 review). Alastair hasn't said whether that run was intended.

## Last readout (read-only, 13:37; the arm has moved since)
- **Pose:** flange X -188.7, Y 379.6, Z -5.1 (world), W 179.86, P -0.34, R -41.3; Config N U T. Tool 1 (= flange, all zeros), frame 0. Override 25 %, step mode 0.
- **TOUCH2:** PAUSED at line 3.
- **Registers:** R[10] 0, R[11] -190, R[12] 540, R[13] 28.34, R[14] 2, R[15] -80.
- **Outputs:** RO[3] (suction) ON, RO[2] (blow-off) OFF, so the air was still running.

## Do these first
1. **Don't RESUME TOUCH2.** A paused program goes back to where it was stopped (under the rail) before carrying on. Abort it (FCTN > 0 NEXT > ABORT ALL), select TOUCH2, put the cursor on **line 1** and start it fresh. It sets R[10]=0 and waits at line 3.
2. **Jog clear:** at wrist -80 the camera end points to +Y (the rail). Jog towards the robot (-Y) to flange Y ≤ 450 first, then turn the wrist towards 0 or positive. Don't turn the wrist near the rail.
3. **Air off:** double-click `C:\hack\robot_lab\scripts\AIR_OFF.bat`. It switches RO[3] and RO[2] off through the controller's KCL web page, with no motion, then reads them back; the result goes to `runs\air_off.txt`. It has **not been run yet**, and KCL `SET PORT` from the web is untested on this controller. If it says "not off", use the pendant: MENU > I/O > Robot, RO[3], F5 OFF. If air still flows with RO[2] and RO[3] both OFF, it's the ejector plumbing or valve, not code. With TOUCH2 running fresh, `CUP_OFF.bat` (a 0 mm move with R[14]=0) also switches both valves off.
4. **Read the state:** `scripts\ROBOT_READOUT.bat` (read-only: pose, registers, PR[20]/[21], tasks, alarms, RO states) writes `runs\robot_readout.txt`.

## Fixed numbers
- PR[21] = (-189.485, 473.568, -74.717, -180, 0, 39.125).
- **TOUCH2:** box X -510..160, Y 150..745, R[13] 0..500 (read back 40/40 at 12:06). R[14]: 0 off, 1 grip (RO[3]), 2 let go (RO[2] puff 0.3 s). R[15] = wrist angle, -90..90, R = 39.125 + R[15]. Valves change only when a move ARRIVES.
- **Frames:** kit cup-tip world, sheet top = Z -325 (real flange Z = kit Z + 250.283); h = height above the sheet = Z + 325.
