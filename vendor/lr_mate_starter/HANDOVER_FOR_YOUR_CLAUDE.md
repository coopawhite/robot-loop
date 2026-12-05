# Robot link and simulator handover for teammates: FANUC LR Mate 200iC/5L, Alloy Robotics hackathon, Saturday 5 December 2026

Written Thursday 3 December 2026, 8:30 pm, by Alastair Pilley's Claude from the project notes.

**How to use this file:** attach it, together with `PROJECT_HANDOVER.md` (the whole project in one page), to a new chat with your own Claude (or Codex) and say what you want to build. It holds everything known about the robot, how software talks to it, and what is and isn't proven. Each fact is marked PROVEN (seen working on the real arm), SIM ONLY (works in simulation, not yet on the arm) or GUESS.

## 1. The one rule

**Alastair is in charge of the robot. Nobody else's code or AI moves the real arm.**

- The real arm only moves while Alastair holds the pendant's deadman switch and SHIFT, in T1 mode (capped at 250 mm/s), and after he types "yes" on the laptop.
- Teammates build and test against the simulator and the pretend controller in this package. When something works there, hand it to Alastair to run on the arm.
- An AI agent may propose a move or a fix. It never sends one to the real robot itself.
- Never carry a part over people or laptops: an emergency stop drops it.

## 2. What is in this package

| File | What it is |
|---|---|
| `LR_Mate_cell_simulator.html` | The cell in 3D. Double-click to open in any browser, no install, works offline |
| `python/fake_robot.py` | A pretend controller that answers the same web addresses as the real one |
| `python/robot_client.py` | Small Python client: read registers, write registers, ask for a move |
| `python/example_square.py` | A 100 mm square and a pretend pick, against the pretend controller |
| `cell_model/` | The robot and cell as a URDF with meshes, for Antioch / Isaac Sim or any other simulator |
| `markers/` | The A3 marker sheet and tool marker as images, for vision testing |
| `PROJECT_HANDOVER.md` | The whole project on a page: what exists, what was decided, what is left |
| `README.md` | Where to start, for people |

Not in the package: the printable block files (3MF), which are on Alastair's desktop, and his full robot kit, which is on the robot laptop. Ask him if you need either.

Python 3.9 or newer, standard library only. Nothing to pip install.

## 3. The hardware

- **Robot:** FANUC LR Mate 200iC/5L, 6 axes, 892 mm reach, 5 kg payload, repeatability 0.03 mm, 29 kg. PROVEN working.
- **Controller:** R-30iA Mate, software V7.70P/47. Installed options include Web Server, KAREL, PC Interface, HMI Device (SNPX), Socket Messaging. ASCII Upload is NOT installed, so pendant programs have to be typed in by hand; they cannot be loaded from a text file.
- **Pendant:** the screen is damaged. Alastair picks menu items by number. Do not ask him to read fine detail off it; read the robot's web pages instead.
- **Mount:** bolted to an aluminium plate 810 x 550 mm on an orange wheeled trolley, controller underneath. The J1 axis is in one corner of the plate, about 100 mm and 120 mm from the two edges.
- **Gripper:** one 42 mm bellows suction cup on a sprung plunger (about 35 mm of travel), exactly on the wrist's axis, so turning the wrist spins a held part on the spot. Cup lip is about 245 mm below the flange (scaled from photos, GUESS to about 10 mm).
- **Vacuum:** Schmalz SEAC 10 RP ejector on the gripper, fed through the arm's built-in valves from a small compressor. It has two air lines: port 1 makes suction, port 12 blows the part off. PROVEN on the bench: it grips and releases.
- **Cameras:** Logitech C920 webcams (1920 x 1080). Two fixed on poles at the far end of the plate, about 0.9 m up, looking down at 65 to 70 degrees. One more on the wrist as an extra view. Cameras on the real arm are NOT yet proven.
- **Laptop:** Windows. It runs Alastair's "robot kit" (Python) at `C:\robotkit\robot_kit`.

## 4. How software talks to the robot

There is no ROS and no vendor SDK. The controller has a built-in web server, and everything goes through plain HTTP GET requests. PROVEN on 1 December 2026.

### Network

| Item | Value |
|---|---|
| Robot | 192.168.1.10, mask 255.255.255.0, port 80 |
| Laptop | 192.168.1.20, direct Ethernet cable, no gateway |
| Internet | separate, by wifi or phone tether. The robot link never uses it |

On the pendant, MENU > SETUP > Host Comm > HTTP must have KAREL and KCL set to Unlocked. If they are locked, requests return HTTP 401.

### Reading (safe, read-only)

| What | GET this |
|---|---|
| All numeric registers | `/MD/NUMREG.VA` |
| Position registers | `/MD/POSREG.VA` |
| Tool position now | `/KCL/show%20curpos` |
| Running tasks | `/KCL/show%20tasks` (shows `TOUCH Line: 3 Status:RUNNING`) |
| A pendant program as text | `/MD/TOUCH.LS` |
| Active alarms, alarm history | `/MD/ERRACT.LS`, `/MD/ERRALL.LS` |
| Speed override | `/KCL/show%20var%20$MCR.$GENOVERRIDE` |
| Step mode (1 = on) | `/KCL/show%20var%20$SSR.$SINGLESTEP` |
| Active user frame and tool | `/KCL/show%20var%20$MNUFRAMENUM[1]`, `$MNUTOOLNUM[1]` |
| Joint angles, degrees | `/KCL/show%20var%20$SCR_GRP[1].$MCH_ANG` |

Every reply is an HTML page with the useful text in a `<PRE>` or `<XMP>` block near the end. Register lines look like `[10] = 2`. `SHOW CURJPOS` is not a valid command.

### Writing a register

```
GET /KAREL/ComSet?sValue=123&sIndx=10&sRealFlag=-1&sFc=2
```

- `sIndx` is the register number, `sValue` the value.
- `sRealFlag` is -1 for a whole number and 1 for a decimal. Send a whole number as plain digits (`100`, not `100.0`): the real controller ignores a value with a decimal point and `sRealFlag=-1`, answers as usual, and the register keeps its old value (seen 5 December).
- `/MD/NUMREG.VA` shows a stored decimal with single-precision error, such as `106.400002` for 106.4 and `-189.485001` for -189.485.
- `sFc=2` means "set a numeric register".
- Reset alarms: `GET /KCLDO/reset`.

That is the whole write side. The laptop cannot start programs, jog, or write positions. It can only write numbers into registers, and a program on the robot decides what to do with them.

### The move handshake (the TOUCH program)

A small program called TOUCH runs on the robot in a loop. PROVEN: seven moves in a row landed 0.00 mm off on the robot's own readback, and an out-of-range target was refused.

| Register | Meaning |
|---|---|
| R[10] | The flag. The laptop writes 1 = go. The robot answers 2 = arrived or 9 = refused. |
| R[11] | Target X, mm |
| R[12] | Target Y, mm |
| R[13] | Height above the taught point PR[21], mm (0 to 150 on the real robot today) |
| R[14] | Cup: 0 off, 1 grip, 2 let go (a 0.3 s blow-off puff, timed by the robot) |
| R[15] | Tool angle, degrees, -90 to 90, added to the taught wrist angle |

To make one move:

1. Check R[10] is not already 1.
2. Write R[10] = 0, then R[11], R[12], R[13], R[14], R[15].
3. Read `/MD/NUMREG.VA` once and check R[10] reads 0 and R[11] to R[15] each hold what was sent, to within 0.02. If any does not, write nothing more and report the move as refused: the arm goes wherever the registers say, not where the code meant. With R[10] at 0, an old 2 or 9 can never be read as this move's answer, and a GO the controller ignores ends in a timeout.
4. Write R[10] = 1 last.
5. Poll R[10] about ten times a second until it reads 2 or 9.
6. If nothing comes back within the timeout, write R[10] = 0 so the request cannot fire later, and report a timeout.

Rules that matter:

- **The cup switches after the arm arrives,** before the robot reports "arrived". So "move down with R[14] = 1" means "go down, then grip".
- **Send R[14] with every move.** Keep it at 1 while carrying.
- **Every move is a straight line at 100 mm/s** times the pendant's speed override. At 10 % override a 20 mm move takes 4 to 6 s including the handshake.
- **The robot checks its own limit box** and answers 9 for anything outside. Check on the PC as well.
- **A target inside the box but out of reach** raises alarm MOTN-018 on the robot and the program pauses with R[10] still at 1. The PC sees a timeout and takes the request back (R[10] = 0). Nothing more moves until Alastair clears the alarm at the robot. The real arm did this at X 695, Y 204, Z 434.
- The tool always points straight down. Only the angle about the vertical changes.

Status of TOUCH on the real robot:

| Part | Status |
|---|---|
| Move in X, Y and height (R[10] to R[13]) | PROVEN, 1 December. 19 lines, listing below |
| Suction lines (R[14]) | Written, NOT yet typed in. The valves were found on 3 December (suction is on RO[4]) but the air lines need re-plumbing first |
| Angle lines (R[15]) | Written, NOT yet typed in |
| Real limit numbers | Still placeholders. Alastair sets them once the sheet is placed |

TOUCH as it is on the robot now:

```
  1:  R[10]=0
  2:  LBL[1]
  3:  WAIT R[10]=1
  4:  IF R[11]<250,JMP LBL[90]
  5:  IF R[11]>850,JMP LBL[90]
  6:  IF R[12]<(-450),JMP LBL[90]
  7:  IF R[12]>450,JMP LBL[90]
  8:  IF R[13]<0,JMP LBL[90]
  9:  IF R[13]>150,JMP LBL[90]
 10:  PR[20]=PR[21]
 11:  PR[20,1]=R[11]
 12:  PR[20,2]=R[12]
 13:  PR[20,3]=PR[21,3]+R[13]
 14:L PR[20] 100mm/sec FINE
 15:  R[10]=2
 16:  JMP LBL[1]
 17:  LBL[90]
 18:  R[10]=9
 19:  JMP LBL[1]
```

The angle lines to be added after line 13:

```
IF R[15]<(-90),JMP LBL[90]
IF R[15]>90,JMP LBL[90]
PR[20,6]=PR[21,6]+R[15]
```

### Coordinates

- X, Y, Z are millimetres in the robot's own WORLD frame, the numbers the pendant shows. Origin is on the J1 axis at shoulder (J2) height, which is 330 mm above the plate. So the plate's top is at Z = -330.
- X is forward when J1 is 0. Y is to the robot's left. Z is up.
- Active frames on the robot: user frame 0, tool 1.
- **PR[21] is the one taught point.** For picking it is recorded with the cup pressed onto a 30 mm block. R[13] is height above that, and the tool never goes below it.
- Joint angle trap for anyone doing kinematics: FANUC's J3 is measured from the horizontal. In the URDF, `joint_3 = pendant J3 + pendant J2`. The other five match.

### Before any real move (Alastair's checklist, for reference)

Step mode off. Override at 10 %. No old test windows open on the laptop. R[10] is 0. TOUCH is running. PR[21] is recorded as Cartesian, not joint.

## 5. The pretend controller and the Python client

`python/fake_robot.py` listens on `http://127.0.0.1:8080` and runs the TOUCH logic: limits, the cup, the angle, and the out-of-reach alarm.

- It serves `/MD/NUMREG.VA`, `/MD/POSREG.VA` (PR[21] only), `/KAREL/ComSet`, `/KCL/show curpos`, `/KCL/show tasks`, `/MD/ERRACT.LS`, `/KCLDO/reset`, and four status variables (override, step mode, active frame and tool). Other addresses from the table above answer 404.
- Its page layouts are simplified copies of the real ones.
- Like the real controller, it ignores a ComSet whose value has a decimal point while `sRealFlag` is -1, with no error, and keeps decimals to single precision.
- `/sim/drop?sIndx=13` (not on the real robot) makes it ignore every later write to R[13], and `/sim/drop?sIndx=10&sValue=1` only writes of 1 to R[10], so tests can check the read-back; `/sim/drop` with no index stops dropping.
- In the pretend controller, `/KCLDO/reset` also restarts the paused program. On the real robot Alastair restarts it from the pendant.
- **Its limit box and taught point match the simulator, not the real robot.** The example coordinates below would be refused by the TOUCH listing above. Alastair sets the real numbers.
- Try the out-of-reach case with `bot.move_to(-470, 760, 250)`: it returns "timeout" and `bot.touch_running()` goes False until a reset.

Run these from inside the `python` folder, in two windows. On Mac or Linux type `python3`. `--speed 5` means five times the real arm's 100 mm/s.

```
python fake_robot.py --speed 5
python example_square.py
```

```python
from robot_client import Robot, CUP_GRIP, CUP_LET_GO, CUP_OFF
bot = Robot("127.0.0.1:8080")            # the real arm would be Robot("192.168.1.10"), Alastair only
bot.move_to(-175, 300, 100)              # x, y, height above PR[21] -> "arrived" | "rejected" | "timeout"
bot.move_to(-175, 300, 0, cup=CUP_GRIP)  # down, then grip
bot.position()                           # {'x':..., 'y':..., 'z':..., 'w':..., 'p':..., 'r':...}
bot.read_regs()                          # {10: 2.0, 11: -175.0, ...}
```

Tested together on 3 December: moves, position readback, the cup, limit refusals, the out-of-reach alarm and reset. Not tested against the real controller in this exact form; the register calls are the same ones the kit uses, which are PROVEN.

Alastair's full kit on the laptop has more: camera location from the marker sheet, a dashboard with an approval queue, an MCP server for Codex, fault diagnosis, and logging. Ask him for it if you need it.

## 6. The browser simulator

Open `LR_Mate_cell_simulator.html`. It shows the arm, gripper, air lines, trolley, marker sheet, three camera views and the printed blocks.

- **Buttons:** Build the wall, Stack the tower, Build the robot figure, pick any block and put it on another.
- **Make something go wrong:** bump the table, a leaky cup, a knocked camera. Then Look again or Re-locate the cameras to recover. This is the hackathon theme: robots that learn from their own runs and fail less.
- **For the coders panel:** type JavaScript against `sim`. It mirrors the real contract.

```js
await sim.move(x, y, height, angle);   // same four numbers as R[11], R[12], R[13], R[15]
sim.suction(1);                        // 0 off, 1 grip, 2 let go
sim.look();                            // what the cameras report: name, x, y, angle, top (mm above the table)
await sim.pick('cap A');
const spot = sim.clearSpot('cap A');   // a free place on the table, or null
await sim.placeAt(spot.x, spot.y, 0);  // x, y, angle in degrees. It works out the height
await sim.putOn('brick A', 'baseplate', -48, 0);   // part, target, offset along and across the target in mm
sim.state(); sim.registers(); sim.limits; sim.home(); sim.letGo(); sim.bump(); sim.reset();
```

Differences from the real contract, so nobody is caught out:

- `sim.suction()` is its own call and switches straight away. On the real robot the cup value travels with a move and switches after the arm arrives.
- A refused move throws an error in the simulator (the buttons catch it; in your own code use try/catch). The Python client returns "rejected" or "timeout" instead.
- For an out-of-reach target the simulator logs the MOTN-018 alarm and takes the request back by itself. Try `sim.move(-470, 760, 250, 0)`.
- The job buttons look before they start, so a bump only causes a miss if it happens mid-job or in your own code.

What the simulator gets right: link lengths, joint limits, reach, straight-line moves at 100 mm/s, the register handshake, block sizes, stud spacing and self-alignment, the marker sheet.

What it does not: suction is a rule (cup within its "room" of the centre of a flat face), not air physics. Camera readings are the true position plus 0.5 mm of noise, not real image processing. The sheet, camera and trolley positions are guesses. Its limit box (X -470 to 140, Y 120 to 760, height 0 to 250) is set for the guessed layout and is NOT the box on the real robot.

## 7. Markers ("QR codes") for the cameras

They are ArUco markers, not QR codes. OpenCV reads them.

| Item | Value |
|---|---|
| Dictionary | `cv2.aruco.DICT_4X4_50` |
| Sheet | A3 landscape, 420 x 297 mm, 24 markers with ids 0 to 23 in a 6 x 4 grid |
| Marker size | 25 mm black square |
| Grid | 65 mm pitch; first marker centre 47.5 mm from the left edge and 51 mm from the top edge |
| Tool marker | id 49, 25 mm black square with a white border out to 35 mm, on the gripper, facing up. Not fitted yet |
| Demonstration wand | id 47 |

```python
import cv2
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
corners, ids, _ = cv2.aruco.ArucoDetector(d).detectMarkers(gray_image)
```

The sheet tells each camera where it is. The tool marker ties the cameras to the robot. Blocks carry no markers: they are found by colour, so they are printed in bright colours such as red, blue, green, orange and purple, never white, grey or yellow.

## 8. The blocks being printed

Designed for the 42 mm cup. "Cup room" is how far off centre the cup can land and still seal. None has been picked by the real arm yet.

| Part | Size, mm | Cup room | Notes |
|---|---|---|---|
| Cube | 60 x 60 x 60 | 7 | |
| Regular pyramid | 135 edge, 102 tall | none from above | Needs a side grab, which nothing can do yet |
| Tower block | 84 round x 30 | 9 | Cone on cone. Centres itself from 8 mm off. Each block adds 21.7 mm |
| Brick 2x3 | 96 x 64 x 38.4 | 5 | Tightest to pick |
| Brick 2x4 | 128 x 64 x 38.4 | 10 | |
| Round arch 2x6 | 192 x 64 x 76.8 | 10 | Opening 128 wide x 64 high |
| Cap 2x2 | 64 x 64 x 38.4 | 10 | Smooth top |
| Baseplate 6x4 | 192 x 128 x 9.6 | not picked | 24 studs, fixed to the table |
| Robot figure: legs, body, head | 128 (body 156) x 64 x 38.4 | 10 | Three stacked sections |

Stud system: 32 mm spacing, 38.4 mm per course, studs 19.2 mm across and 6.8 mm tall with a 12 degree taper. Parts drop into place from about 5 mm off, but only a few degrees off in angle. The cup's spring cannot press parts home; they have to seat under their own weight.

## 9. Good jobs for teammates

1. **Planner:** from a list of seen blocks and a target build (a wall, a tower, a copy of a photo), produce the ordered list of pick and place moves. Test it in the browser simulator.
2. **Vision:** find coloured blocks in a C920 image and report position and angle in sheet millimetres, using the marker sheet for scale.
3. **Failure handling:** detect "did not lift", "dropped", "not seated" from before and after pictures, and choose the recovery. The simulator's fault buttons give you cases.
4. **Antioch:** the sponsor's cloud simulator has its own prize. `cell_model/` is ready to import. We have no login yet; access is expected with the event brief or at kick-off.
5. **Pitch:** the story is a 2010-era industrial arm, a suction cup, webcams and AI closing the loop, with proof it gets better.

## 10. Not known or not done yet

- Suction and angle on the real arm through TOUCH.
- Cameras on the real arm, and the real sheet and camera positions.
- Whether printed top surfaces seal on the cup.
- The real TOUCH limit numbers.
- The exact cup length and tool marker position.
- Antioch access.

## 11. Saturday

Sydney CBD. Doors 9:00 am, registration closes 9:45 am, kick-off 10:00, submissions 6:30 pm, pitches from 7:15 pm. Teams of 4 to 6. Discord is required, with your full name as your nickname. The hosts ask that the venue address is not posted publicly; it is in your own "You're in" email.
