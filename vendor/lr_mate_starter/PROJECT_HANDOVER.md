# Project handover: FANUC LR Mate 200iC/5L at the Alloy Robotics | OpenAI Physical AI Hackathon

Saturday 5 December 2026, Sydney. Written Thursday 3 December, about 8:45 pm, by Alastair Pilley's Claude from the project's notes across all chats.

This is the whole project on one page: what exists, what was decided, what is proven and what is left. It lists only what the project is going with. Ideas that were dropped are named once at the end so nobody spends time on them. For the robot link in detail, read `HANDOVER_FOR_YOUR_CLAUDE.md`.

Status words: **PROVEN** = seen working on the real arm. **SIM ONLY** = works in simulation or against a pretend controller. **NOT DONE** = designed or planned only.

## 1. The idea

An ordinary second-hand industrial arm, a suction cup, a few webcams and AI, made to do useful assembly and to **notice and fix its own failures, with proof that the fix worked**. The event's theme is robots that learn from their own runs and fail less, and the host's own benchmark says no agent yet delivers a fix plus proof the new build is better. That proof is the centre of the pitch.

Demo on the day: the robot builds things from printed blocks (a wall with an arch, a tower, a three-part robot figure) from wherever the blocks happen to be lying. The cameras judge every pick and place. When something goes wrong (table bumped, cup leaks, camera knocked) the system says what happened, recovers, and shows before-and-after numbers.

## 2. The event

| Item | Detail |
|---|---|
| When | Saturday 5 December 2026. Doors 9:00 am, registration closes 9:45, kick-off 10:00, submissions 6:30 pm sharp, finalists 7:00, pitches 7:15, winners 8:15, out by 9:00 pm |
| Where | Sydney CBD, Level 1 (lift needed for the trolley). The hosts ask that the address is not posted publicly; it is in each person's "You're in" email |
| Hosts and sponsors | Alloy Robotics, OpenAI, Cloudflare, Antioch |
| Teams | 4 to 6 people. A team must be submitted on the event Discord. Discord nickname must be your full name |
| Prizes | Placings paid in Cloudflare and OpenAI credits, plus separate awards for best use of Antioch and best use of OpenAI/Codex |
| Rules | Simulation entries are judged the same way as hardware. No stated rule on pre-built code |
| Internet | About 160 people, so expect bad wifi. Use a phone tether by USB. The robot link is a cable and does not need internet |

## 3. Who does what

- **Alastair** owns and runs the robot. He is the only person who moves the real arm. Background: design and technology teacher, electronics and making, not a software engineer.
- **Everyone else** builds against the simulator and the pretend controller, then hands working code to Alastair to try on the arm.
- AI agents may propose moves and fixes. They never send them to the real robot themselves.

## 4. Hardware, as built

| Part | Detail | Status |
|---|---|---|
| Robot | FANUC LR Mate 200iC/5L, 892 mm reach, 5 kg payload. Robot number YH57419 | PROVEN working |
| Controller | R-30iA Mate, software V7.70P/47. Web Server, KAREL, PC Interface, HMI Device, Socket Messaging installed. No ASCII Upload, so pendant programs are typed by hand | PROVEN |
| Pendant | Screen damaged. Menu items are picked by number; programs are checked by reading them back over the network | Works |
| Trolley | Orange tube frame on castors, aluminium plate 810 x 550 mm, controller underneath. Robot's J1 axis is in one corner | Built |
| Gripper | One 42 mm bellows suction cup on a sprung plunger (about 35 mm travel), exactly on the wrist axis. Aluminium bar and 3D printed holder. Lip about 245 mm below the flange | Built. Not yet picked a block |
| Vacuum | Schmalz SEAC 10 RP ejector on the gripper. Port 1 = suction, port 12 = blow-off. Fed through the arm's built-in valves (suction is on robot output RO[4]). Compressor: 750 W, 13 L tank | Grips and releases on the bench. Air lines need one re-plumb so the cup can rest |
| Cameras | Logitech C920 webcams. Two on poles at the far end of the plate, about 0.9 m up, looking down 65 to 70 degrees. One on the wrist as an extra view | NOT yet proven on the real arm |
| Markers | A3 sheet of 24 ArUco markers on the plate; one marker (id 49) on the gripper | Sheet printed. Tool marker not fitted |
| Laptop | Windows, cabled to the robot. Robot 192.168.1.10, laptop 192.168.1.20 | PROVEN |

## 5. How the robot is controlled (the method we are going with)

1. **A small program on the robot, called TOUCH,** waits for numbers in registers and makes one straight-line move at a time: X, Y, height, cup, angle. It checks its own limits.
2. **The laptop writes those registers over the controller's built-in web server** and polls for "arrived" or "refused". No ROS, no vendor SDK, no KAREL.
3. **The cameras tell the laptop where things are,** using the marker sheet for position and scale. Blocks are found by colour.
4. **After every action the cameras look again and judge it:** placed, never lifted, dropped, not seated.
5. **Failures are logged as incidents,** a cause is worked out, a fix is proposed, and the fix is proven with a before-and-after run.
6. **Alastair approves every real move.** T1 mode, deadman held, a typed "yes".

What is proven on the real arm: the laptop moved it. Seven moves in a row landed 0.00 mm off on the robot's own readback, a 200 mm move worked at 50 % speed, and an out-of-range target was refused. That was 1 December.

## 6. Tools that exist, and where they are

### In this package

| Tool | What it does | Status |
|---|---|---|
| `LR_Mate_cell_simulator.html` | 3D simulator in a browser: arm, gripper, air lines, marker sheet, three camera views, all the printed blocks, the three build jobs, fault buttons, and a panel for running your own code | SIM ONLY. Tested: all three builds correct in 60 of 60 repeat runs |
| `python/fake_robot.py` | Pretend controller: same web addresses and register handshake as the real one | SIM ONLY. Tested with the client |
| `python/robot_client.py` | Read registers, write registers, ask for a move, read the position | Register calls are the PROVEN ones. This file itself has only run against the pretend controller |
| `cell_model/` | The robot and cell as URDF with meshes, checked against FANUC's published figures and the real arm's reach test. For Antioch or any simulator | Checked in Python. Not yet loaded into Antioch |
| `markers/` | The A3 marker sheet and tool marker as images | Read back correctly by OpenCV |

### On Alastair's robot laptop (`C:\robotkit\robot_kit`): the "robot kit"

A Python toolkit built over the past week. About 190 automated tests pass in simulation. Ask Alastair for a copy if you need any of it.

| Part | What it does | Status |
|---|---|---|
| `check_robot.py` and the `setup\*.bat` files | Network set-up, link test, safe first moves with pre-checks (step mode off, override low, TOUCH running) | PROVEN |
| `touch.py locate` | Works out where the cameras, sheet and robot are from the markers | SIM ONLY |
| `touch.py` tasks | Look, find, touch, pick, place, push, park, from plain words, JSON, a dashboard or an API | SIM ONLY |
| Pick and place with the cup | Pick, carry, put down, look again and judge; up to three tries | SIM ONLY. Written 2 and 3 December, not all installed on the laptop yet |
| Find by words | "the red brick", "the biggest one": colours and positions on the laptop, then an optional vision model | SIM ONLY |
| Closed-loop reliability | Incident log, drift alarms, root-cause ranking, fixes with before-and-after proof | SIM ONLY. In simulation it named the right cause 30 times out of 30 |
| AI investigator | An OpenAI model, or Codex through an MCP server, reads the incident and proposes probes and fixes, each approved by Alastair | SIM ONLY |
| Dashboard | Web page with run, reliability, team and export tabs, a STOP button and an approval queue | SIM ONLY |
| Learning by watching | A person moves a printed wand; the robot copies and learns the task | SIM ONLY. Stretch goal |
| Data export | MCAP logs, Rerun, LeRobot format, automatic video and figures | SIM ONLY |

### On Alastair's desktop

| Thing | Detail |
|---|---|
| Block designs | Autodesk Fusion document plus 11 files in `Documents\Robot pick parts 3MF`, ready to print on his Bambu H2D |
| Gripper holder | His own Fusion design, `suction-cup-holder-v3` |

## 7. The printed blocks (final set)

All sized for the 42 mm cup. Bright colours only; white, grey and yellow are not seen by the colour finder. None has been picked by the real arm yet.

| Part | Size, mm | Notes |
|---|---|---|
| Cube | 60 | |
| Regular pyramid | 135 edge, 102 tall | Needs a side grab. Stretch goal only |
| Tower block | 84 round x 30 | Cone on cone, centres itself from 8 mm off, 21.7 mm per block |
| Brick 2x3 | 96 x 64 x 38.4 | Only 5 mm of cup room: the fussy one |
| Brick 2x4 | 128 x 64 x 38.4 | |
| Round arch 2x6 | 192 x 64 x 76.8 | |
| Cap 2x2 | 64 x 64 x 38.4 | Smooth top |
| Baseplate 6x4 | 192 x 128 x 9.6 | Fixed to the table |
| Robot figure | legs, body, head, each 38.4 tall | Three stacked sections |

Brick system: 32 mm stud spacing, 38.4 mm per course, tapered studs that let a part drop into place from about 5 mm off. The cup cannot press parts home.

## 8. Decisions made

- **Suction cup, not fingers.** One sprung bellows cup on the wrist axis.
- **Schmalz ejector for Saturday,** switched by the arm's built-in valves. No vacuum sensor: the cameras judge whether the part is held.
- **TOUCH over the web link.** Proven, simple, and enough for pick and place.
- **Cameras at the far end of the plate, looking back at the robot.** Not overhead: the arm hides the work from above.
- **Blocks found by colour, positions from the marker sheet.** No markers on the blocks.
- **Wrist rotation is wanted** for laying bricks at any angle, limited to a quarter turn each way. Three more pendant lines; added only after straight picks work.
- **T1 mode with the deadman on Saturday.** AUTO mode only if it has been proven clean at the workshop first.
- **Hardware freezes Friday night.** No code changes after 9 pm Friday.
- **Antioch for the simulation side,** because it is a sponsor with its own award. No login yet.
- **Use the simulator as the fallback entry** if the arm cannot be brought or fails on the day.

## 9. What is left, in order

1. Re-plumb the two air lines so the cup can rest; confirm which outputs work the second valve.
2. Type the suction lines into TOUCH and read them back.
3. Fit the tool marker; measure cup length and marker position.
4. Cameras on their poles; camera test on the sheet; `locate`.
5. First straight pick and place on the real arm, at 10 % speed.
6. Seal test on a printed block; fit test on two bricks.
7. Set the real limit numbers in TOUCH.
8. Then, if time: wrist angle lines, the builds, a fault and recovery run with before-and-after numbers.
9. Friday: timed pack-down and set-up, everything on a USB stick, compressor and power sorted with the hosts.
10. Antioch: import `cell_model/` once access arrives.

## 10. Safety, in full

- T1 only, 250 mm/s cap. The arm moves only while Alastair holds the deadman and SHIFT.
- Taped exclusion zone. Castors locked. Nobody else on the pendant. Servos off when he steps away.
- Limits are checked twice: on the laptop and in the robot program.
- Before any move: step mode off, override at 10 %, no old test windows open, nothing waiting in R[10].
- Never carry a part over people or equipment. An emergency stop or power loss drops it.

## 11. Dropped or parked (do not spend time on these)

- Three-finger, soft and wrist-driven grippers: replaced by the suction cup.
- A pusher tool on the wrist: dropped for Saturday.
- KAREL socket link, a home-made KAREL compiler, ready-made ROS drivers: after Saturday.
- Table tennis, fruit sorting, the timber moulder scan station, sanding: other projects, not this event.
- A vacuum switch wired to the robot: no plug for the connector; cameras do the job.
- A fully custom robot simulator in the kit: kept, but Antioch and the browser simulator are what the team uses.

## 12. Not known yet

- Whether printed top surfaces seal on the cup.
- Real positions of the sheet, cameras and tool marker.
- Whether three webcams run smoothly on the laptop (if not, Alastair switches to a desktop PC).
- When Antioch access arrives.
- Floor space, power points and compressor noise at the venue.
