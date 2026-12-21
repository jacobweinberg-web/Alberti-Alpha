# Four-shaft power split

Build [this design](design.yaml), then choose **Simulate** and **Play**.
Watch the five-blade fan and the perforated drum for six seconds. The fan
stops when the drum jams even though they share no belt or chain.

The motor drives two paths. A 12 mm pulley drives the fan's 24 mm pulley.
An 18-tooth pinion turns a 36-tooth gear on the layshaft, which carries
the three-spoke flywheel. A 12-tooth sprocket on that shaft drives the
drum's 24-tooth sprocket. Only the gear mesh reverses direction.

| Simulation time | Motor | Fan | Flywheel | Drum | What changes                                         |
| --------------- | ----: | --: | -------: | ---: | ---------------------------------------------------- |
| Start           |    40 |  20 |      −20 |  −10 | All three loads are engaged.                         |
| 2 s             |     0 |   0 |        0 |    0 | The drum locks and stalls the motor.                 |
| 3 s             |    80 |  40 |      −40 |    0 | The drum clutch opens. Its sprocket reaches −20 rpm. |
| 4 s             |    80 |  40 |      −40 |    0 | The lock clears while the clutch stays open.         |
| 5 s             |    40 |  20 |      −20 |  −10 | Reconnecting the drum slows the fan again.           |

The table gives steady speeds in rpm after each transition. With 90%
efficiency per stage, the fan and flywheel each draw 9 × 0.5 / 0.9 = 5 N·mm
at the motor. The drum draws 32.4 × 0.25 / 0.9² = 10 N·mm through two stages.
With all three engaged the linear drive reaches 120 × (1 − 20/30) = 40 rpm.
Opening the drum clutch removes 10 N·mm and doubles the speed.

In the assembly view, the belt and perforated chain show routing envelopes.
During playback a marker follows the belt and moving links replace the
chain envelope. The inspector shows signed power on both sides of each
connection. While the winch is disconnected, its chain still travels
but carries zero steady power in this ideal model.
The chain centre distance comes from the approximate 46-link layout at
3.175 mm pitch. Wheel stems and stepped seats show the axes. Couplings,
clutches and the motor are ideal constraints. The loads are illustrative
constant torques. The preview excludes fan aerodynamics, cord winding,
actual clutch engagement, slip, tooth strength and bearing life. Check
fits, retention, guards and load ratings separately before fabrication.
