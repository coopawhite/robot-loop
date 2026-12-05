# TOUCH v2: suction (R[14]) and wrist angle (R[15])

**CHANGED 5 Dec 2026, midday, for the tall tower: lines 4-7 and 9 below now read X -510..160, Y 150..745, R[13] 0..500. The robot still has the 01:40 values (X -505..105, Y 185..695, R[13] 0..150) until those five numbers are retyped on the pendant (USB backup first) and READ_TOUCH2.bat shows 0 differences. Only the five constants change; nothing else.**

**On the robot since 5 Dec 2026, 01:40, read back 40/40.** Suction is RO[3], blow-off RO[2]. Lines 4-7 use the box for the A3 sheet beside the robot (X -505..105, Y 185..695). PR[21] = (-189.485, 473.568, -74.717, -180, 0, 39.125), tool 1, frame 0.

For Friday night, 4 December 2026. Adds the two registers the team's plan uses (`move(x, y, height, cup, angle)`).
Nothing here is tested on the robot yet. Read the program back from the laptop after typing it (step 6).

## 0. Before touching the pendant

1. **Full backup to USB.** Insert the stick, then MENU > FILE > [UTIL] Set Device > USB (UD1:), then
   [BACKUP] > All of above. Wait for it to finish. Label the stick "pre-TOUCH2 4 Dec".
2. **Don't edit TOUCH. Make a copy called TOUCH2** (SELECT > [FCTN] or NEXT > COPY, name it TOUCH2) and edit the copy.
   The old TOUCH stays exactly as it is, so going back is just running TOUCH again.
3. Find your two outputs (MENU > I/O > Robot, toggle each RO with the air on):
   - **S** = the RO that switches suction (Schmalz port 1)
   - **B** = the RO that switches blow-off (Schmalz port 12)
   Write them down. In the listing below, replace `RO[S]` and `RO[B]` with those numbers.
   If there's only one valve (no blow-off), use the "single valve" variant at the end.
4. T1, override 10 %, step mode OFF afterwards (read `$SSR.$SINGLESTEP` from the laptop: 0 = off).

## 1. TOUCH2 listing (40 lines)

New lines are marked `NEW`. Everything else is TOUCH as read back on 2 December.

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
 10:  IF R[14]<0,JMP LBL[90]                 NEW  cup code 0..2 only
 11:  IF R[14]>2,JMP LBL[90]                 NEW
 12:  IF R[15]<(-90),JMP LBL[90]             NEW  wrist turn at most a quarter turn each way
 13:  IF R[15]>90,JMP LBL[90]                NEW
 14:  PR[20]=PR[21]
 15:  PR[20,1]=R[11]
 16:  PR[20,2]=R[12]
 17:  PR[20,3]=PR[21,3]+R[13]
 18:  PR[20,6]=PR[21,6]+R[15]                NEW  R (turn about Z) = taught R + angle
 19:L PR[20] 100mm/sec FINE
 20:  IF R[14]=1,JMP LBL[30]                 NEW  1 = grip
 21:  IF R[14]=2,JMP LBL[40]                 NEW  2 = let go
 22:  RO[S]=OFF                              NEW  0 = everything off
 23:  RO[B]=OFF                              NEW
 24:  JMP LBL[50]                            NEW
 25:  LBL[30]                                NEW
 26:  RO[B]=OFF                              NEW
 27:  RO[S]=ON                               NEW
 28:  WAIT .30(sec)                          NEW  let the seal form before "arrived"
 29:  JMP LBL[50]                            NEW
 30:  LBL[40]                                NEW
 31:  RO[S]=OFF                              NEW
 32:  RO[B]=ON                               NEW
 33:  WAIT .30(sec)                          NEW  blow-off puff
 34:  RO[B]=OFF                              NEW
 35:  LBL[50]                                NEW
 36:  R[10]=2
 37:  JMP LBL[1]
 38:  LBL[90]
 39:  R[10]=9
 40:  JMP LBL[1]
```

Why it's built this way:
- A refused target (R[10]=9) never changes the valves, so a held cube stays held.
- The valve changes only **after** the arm arrives, then "arrived" (R[10]=2) is reported. The laptop writes R[14] with every move, so a stale value can't leave suction on.
- Speed stays fixed at 100 mm/s in the program itself, in T1 and in AUTO.
- `PR[21,6]` is the R angle of the taught pose. **Check the direction on the first test:** R[15]=+20 should turn the cup the same way the run script expects (Cooper's plan calls this "wrist angle", checked against R[15]).

## 2. Pendant keys (your number-key method)

- Registers: F1 [INST] > 1 Registers > 1 `...=...` or 2 `...=...+...`; left side 1 R[ ], 3 PR[ ], 4 PR[i,j].
- IF: F1 [INST] > 3 IF/SELECT; `<` is 3, `>` is 5. Pick **Constant** (not R[ ]) for 0, 2, 90, 150, 250 and so on.
  Last time `R[1]` and `R[150]` slipped in where constants were meant; the readback catches this.
- WAIT: F1 [INST] > 4 WAIT; the timed wait is the plain `WAIT ...(sec)` item, value .30.
- I/O: F1 [INST] > I/O > `RO[ ]=...`, then ON or OFF.
- JMP/LBL: F1 [INST] > 5 JMP/LBL; 1 `JMP LBL[ ]`, 2 `LBL[ ]`.

## 3. Registers to initialise once

Set R[14]=0 and R[15]=0 on the pendant (DATA > Registers) before the first run.

## 4. First tests (T1, deadman, 10 %, nothing on the cup)

1. Laptop writes X/Y/height as before with R[14]=0, R[15]=0, then R[10]=1: the arm moves exactly as with TOUCH.
2. Same target with R[14]=1: arrives, suction hisses on, R[10]=2.
3. Same target with R[14]=2: suction off, short blow-off puff.
4. R[15]=20, then -20: the cup turns about 20° each way. Note which way is positive.
5. R[14]=5 or R[15]=120: refused (R[10]=9), nothing moves, valves unchanged.

## 5. Laptop side

- `python -m realarm ... --touch-v2` writes R[14] and R[15] with every move. Without `--touch-v2` the kit
  assumes plain TOUCH (manual vacuum, angle ignored).
- The kit's pretend controller can run this listing too (rehearse first).

## 6. Read it back (catches typos)

From the laptop's Chrome, open `http://192.168.1.10/MD/TOUCH2.LS`, or let the kit's readback compare it with
this listing. Send the text to Claude if anything looks off.

## Single valve variant (no separate blow-off)

Replace lines 20–35 with:
```
 20:  IF R[14]=1,JMP LBL[30]
 21:  RO[S]=OFF
 22:  JMP LBL[50]
 23:  LBL[30]
 24:  RO[S]=ON
 25:  WAIT .30(sec)
 26:  LBL[50]
```
and renumber the rest (R[10]=2, JMP LBL[1], LBL[90], R[10]=9, JMP LBL[1]). Code 2 then just means off.
