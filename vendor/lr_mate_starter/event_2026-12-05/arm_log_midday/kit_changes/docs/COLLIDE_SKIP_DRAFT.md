# DRAFT ONLY: letting the laptop stop a move under way (TOUCH3 idea)

> **DRAFT. NOT FOR THE ROBOT TODAY. This changes nothing.** Nothing here has been typed on the pendant, run on
> the pretend controller, or checked against the R-30iA's manuals. TOUCH2 (docs/TOUCH_V2.md) stays exactly as it is.
> The webcams are not a safety device: the deadman, T1 speed, the e-stop and the people at the robot stay the real
> protection, with or without this.

## Why

Today the laptop can only refuse a move **before** it starts, or end the run **between** moves. `link.halt()` only
clears R[10]; TOUCH2 is already inside `L PR[20] 100mm/sec FINE` and finishes the whole straight line. So when the
live watch (`collide/monitor.py`, LiveWatch) sees a hand or a falling brick mid-move, the arm still travels the
rest of that move. At 100 mm/s a 400 mm move is 4 s of travel nobody on the laptop side can cut short.

FANUC's **SKIP CONDITION** + the **`Skip,LBL[]` motion option** can cut a move short: while the motion runs, the
controller checks the condition every interpolation cycle; if it comes true, the motion is stopped (normal
deceleration, not an e-stop) and the program carries on at the **next line**; if the move finishes without the
condition coming true, the program **jumps to the label**. Note the direction: the label is the *normal* path.

## The listing (TOUCH3 = TOUCH2 + 8 lines, marked `NEW`)

R[16] is the new "laptop says stop" register: 0 = carry on, anything else = stop. The laptop (agent GUARD's code,
not LiveWatch, which only reports) would write R[16] = 1 when `LiveWatch.tripped()` returns a "stop" event.

```
  1:  R[10]=0
  2:  LBL[1]
  3:  WAIT R[10]=1
  4:  IF R[11]<(-510),JMP LBL[90]
  5:  IF R[11]>160,JMP LBL[90]
  6:  IF R[12]<150,JMP LBL[90]
  7:  IF R[12]>745,JMP LBL[90]
  8:  IF R[13]<0,JMP LBL[90]
  9:  IF R[13]>500,JMP LBL[90]
 10:  IF R[14]<0,JMP LBL[90]
 11:  IF R[14]>2,JMP LBL[90]
 12:  IF R[15]<(-90),JMP LBL[90]
 13:  IF R[15]>90,JMP LBL[90]
 14:  IF R[16]<>0,JMP LBL[80]                NEW  stop flag already set: do not start the move
 15:  PR[20]=PR[21]
 16:  PR[20,1]=R[11]
 17:  PR[20,2]=R[12]
 18:  PR[20,3]=PR[21,3]+R[13]
 19:  PR[20,6]=PR[21,6]+R[15]
 20:  SKIP CONDITION R[16]<>0                NEW  watched during the next motion line only
 21:L PR[20] 100mm/sec FINE Skip,LBL[60]     NEW  (was line 19 without "Skip,LBL[60]")
 22:  JMP LBL[80]                            NEW  only reached if the skip fired: the move was cut short
 23:  LBL[60]                                NEW  normal arrival
 24:  IF R[14]=1,JMP LBL[30]
 25:  IF R[14]=2,JMP LBL[40]
 26:  RO[3]=OFF
 27:  RO[2]=OFF
 28:  JMP LBL[50]
 29:  LBL[30]
 30:  RO[2]=OFF
 31:  RO[3]=ON
 32:  WAIT .30(sec)
 33:  JMP LBL[50]
 34:  LBL[40]
 35:  RO[3]=OFF
 36:  RO[2]=ON
 37:  WAIT .30(sec)
 38:  RO[2]=OFF
 39:  LBL[50]
 40:  R[10]=2
 41:  JMP LBL[1]
 42:  LBL[80]                                NEW
 43:  R[10]=8                                NEW  8 = stopped by the laptop; valves NOT changed, R[16] left set
 44:  JMP LBL[1]                             NEW
 45:  LBL[90]
 46:  R[10]=9
 47:  JMP LBL[1]
```

(RO[3] suction and RO[2] blow-off as on the robot since 5 Dec 01:40.)

Why it is built this way:
- **A stop never touches the valves** (lines 42-44 skip the cup code), so a held brick stays held, like a refusal.
- **R[16] stays set** until the laptop clears it, and line 14 refuses every later move while it is set: the run
  cannot carry on by accident; a person looks, then the laptop writes R[16] = 0.
- **R[10] = 8** is a new answer ("stopped part-way"): the laptop must treat it as "the arm is somewhere on the line,
  not at the target", read the position back, and end the run.
- Line 14 also covers a flag set between moves: one source says a condition that is already true **before** the
  motion starts may not count as a skip (unverified for this controller), so it is checked explicitly.

## Things to check before this goes anywhere near the robot (unknowns, in order)

1. **Does this controller's SKIP CONDITION accept a numeric register?** The examples found are mostly DI/RI. One
   (low-quality, R-J3 v5.11) source says R[] works but only on a **0 -> 1 change during the motion**. Check on the
   pendant: F1 [INST] > SKIP > `SKIP CONDITION`: does the item list offer `R[ ]`? If not: the same idea with a flag
   `F[ ]` or a spare `DO[ ]` that the laptop can set, or a BG Logic line `F[1]=(R[16]<>0)` (needs the BG Logic option).
2. **Skip direction** (motion stops and the NEXT line runs when the condition comes true; the label is taken when
   the move finishes normally): confirm on the pretend controller and then in T1 with nothing on the cup.
3. Is `Skip,LBL[]` available on this software (it is a standard motion option, but check the option list) and
   does it work with FINE at 100 mm/s?
4. How long from the laptop's register write to the controller seeing it (the link's write time), and the stopping
   distance at 100 mm/s (normal deceleration). Measure, don't assume.

## Expected benefit (estimate, not measured on the robot)

Unstoppable travel after something appears:
- **today:** the rest of the current move (up to the whole move).
- **with this:** about speed x (camera pipeline ~60-100 ms, unmeasured + LiveWatch detection ~70-120 ms measured
  with fake cameras + register write over the link, unmeasured + one interpolation cycle + deceleration).
  At 100 mm/s that is roughly 20-35 mm; at the 250 mm/s T1 cap roughly 50-90 mm. Still not a safety function.

## How it would be tested (when someone decides to)

1. USB backup first (as in TOUCH_V2.md section 0). Copy TOUCH2 to **TOUCH3**; TOUCH2 stays untouched.
2. Type the 8 new lines; read the listing back from the laptop (`http://192.168.1.10/MD/TOUCH3.LS`) and compare
   line by line with this listing (47 lines).
3. Pretend controller first, if it can run SKIP (if it cannot, say so and skip to 4).
4. T1, override 10 %, nothing on the cup, the owner on the deadman, a clear table:
   a. R[16] = 0: a normal 300 mm move: arrives, R[10] = 2 (the label path works).
   b. R[16] = 1 before sending: R[10] = 8 at once, the arm does not move, valves unchanged.
   c. A long move; halfway, the laptop writes R[16] = 1 by hand: the arm stops part-way, R[10] = 8; read the
      position back; note the stopping distance. Then R[16] = 0 and a normal move works again.
   d. Same as c with suction on and a brick held: it stays held.
   e. Then, and only then, wire `LiveWatch.tripped()` to the R[16] write (GUARD's runner hook), and repeat c with a
      hand-sized card pushed into a pole camera's view.
5. Until all of 4 passes, TOUCH2 stays the program in use.
