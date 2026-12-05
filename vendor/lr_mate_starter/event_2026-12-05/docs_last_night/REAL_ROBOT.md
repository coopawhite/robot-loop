# Getting the streaming link onto the real R-30iA

This is a post-hackathon job. Nothing here has been run on the arm yet.
**Do a full controller backup to USB before loading anything.**

## What goes on the controller

| File | Kind | How it gets there |
|---|---|---|
| `karel/src/tlsrv.kl` | KAREL source | must be compiled to `TLSRV.PC` for V7.70 (see below), then loaded from USB or FTP |
| `karel/tp/tlmove.ls` | TP program, 7 lines | typed on the pendant (no ASCII Upload option on this controller) |

The PC side is `lab/robots.py: SocketRobot`, used automatically by
`python -m lab.server --robot tcp://192.168.1.10:59002`.

## 1. Compile TLSRV.KL

Two ways, and the second is the cross-check for the first:

1. **With this kit** (new 4 December):
   `python -m karel compile karel/src/tlsrv.kl -o TLSRV.pc --version V7.70 --strict`
   It checks the program, generates the file, reads it back and verifies it, and refuses anything its code
   generator has not matched against a FANUC build. The generator reproduces FANUC's own output for every
   routine of 13 reference programs (`docs/KAREL.md`), but no file it made has been on a controller yet.
2. **With FANUC's translator** (Roboguide trial from FANUC Oceania, Huntingwood, (02) 8822 4600, as the owner
   of robot YH57419, V7.70; or anyone with Roboguide): `ktrans tlsrv.kl /ver V7.70-1`. If you get one, run
   `python -m karel listing` on both files and diff the two listings.

Either way, back up the controller to USB first (all files and the image), and load with the arm in T1.

## 2. Load it

USB: copy `TLSRV.PC` to the stick, MENU > FILE > select UD1: > LOAD. Or FTP to `md:`.

## 3. Type TLMOVE on the pendant

```
 1:  F[1]=(OFF) ;
 2:  RUN TLSRV ;
 3:  LBL[1] ;
 4:  WAIT F[1]=ON ;
 5:  F[1]=(OFF) ;
 6:L PR[40] R[41]mm/sec CNT R[42] ;
 7:  JMP LBL[1] ;
```

Hints for the damaged screen (number keys as recorded on 1 Dec):
* Line 6: F1 POINT, pick the `L P[] 100mm/sec FINE` entry (3), then on `P[1]`: F4 CHOICE > PR[] (2), 40.
  On the speed: F4 CHOICE > R[ ], 41. On FINE: F4 CHOICE > CNT, then CHOICE > R[ ], 42.
* After typing, Claude can read it back from `http://192.168.1.10/MD/TLMOVE.LS`, as was done for TOUCH.
* `RUN` needs the multitasking instruction set; the ROS-Industrial driver relies on it on V7.70, but
  check it is in your INST list. If it is not, start TLSRV from SELECT before starting TLMOVE.

## 4. Tool and frame

TLSRV refuses to start unless **UTOOL 1** and **UFRAME 0** are active, because its limit box and the
PC's targets are cup-tip positions in WORLD.

* Set UTOOL 1 to the cup tip: Z = flange face to cup lip, measured (the kit guesses 140 mm; update
  `config/cell.json` `tool.cup_offset_z` to the same number).
* Copy the limit box from `config/cell.json` into the constants at the top of `tlsrv.kl` before compiling.
  The defaults are guesses based on the plate layout from 1 Dec.

## 5. First run, in this order (T1, override 10 %, deadman held)

1. Select TLMOVE, SHIFT+FWD. The TP display should say `TLSRV: waiting for PC on port 59002`.
2. On the PC: `python -c "from lab.robots import SocketRobot; r=SocketRobot('192.168.1.10'); print(r.state())"`.
   Check the position and joints match the pendant. Nothing moves.
3. One small single move: `r.move_linear(<current pose with Z + 10>, 20)`.
4. Refusal checks: a target outside the box and a 100 mm streamed step must both be refused (`R`).
5. Heartbeat: stream one target 35 mm away at 20 mm/s, then stop sending. The arm must stop short.
6. Vacuum: `r.set_vacuum(True)` switches RO[1]; closing the connection must switch it off.
7. Only then: `scripts\lab_real_robot.bat` and drive slowly with the page.

Watch for MOTN-018 (target not reachable) and step mode (it was on during the 1 Dec session and is hidden by
the screen damage; read `$SSR.$SINGLESTEP` first).

## Not known yet

* Whether `CNV_STR_REAL` on V7.70 accepts the leading `+` in our number fields. fanucpy uses the same format on
  R-30iA controllers, so it is expected to work.
* The real round-trip time over TLSRV. The virtual controller takes about 3 ms; the real controller will be slower.
* Whether `BYTES_AHEAD` reports a disconnected client as an error on this version (the code also checks `IO_STATUS`).
