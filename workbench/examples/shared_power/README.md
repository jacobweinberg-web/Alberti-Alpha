# Shared mechanical power

Build this folder and run the simulation for at least six seconds. Watch the
three-spoke flywheel on the middle shaft and the perforated handwheel on the
right. Both draw power from one motor through two 18-to-36 gear pairs.

| Time  | What to watch                                                                                                     |
| ----- | ----------------------------------------------------------------------------------------------------------------- |
| Start | The flywheel approaches −20 rpm and the handwheel +10 rpm.                                                        |
| 2 s   | The handwheel jams and stalls the entire train.                                                                   |
| 3 s   | Its clutch opens. The output gear resumes turning beneath the stopped handwheel. The flywheel approaches −40 rpm. |
| 4 s   | The jam clears. The handwheel stays disengaged.                                                                   |
| 5 s   | The clutch closes and both wheels return to their original speeds.                                                |

The loads reflect 18/2 + 36/4 = 18 N·mm to the input. The drive supplies
30 × 0.9 = 27 N·mm at stall after losses. Its linear curve predicts
120 × (1 − 18/27) = 40 rpm at the input, rising to 80 rpm with only the
flywheel engaged.

The motor and clutch are ideal. The wheel stems illustrate alignment through
the gear bores. Zero backlash and nominal bore fits are simulation assumptions.
The build stays incomplete because the static checks leave scheduled changes,
loaded tooth contact and bending strength unverified. Verify supports, shaft
retention, clutch hardware and fits separately before fabricating.
