# Program a computer box

This example reserves a 90 by 60 by 20 mm volume for a controller and
servo. The housing and contents weigh 86.4 g together. A vertical shaft
drives a pointer. The dimensions and mass are illustrative. No specific
board, circuit or servo mounting has been verified.

## Run from the checkout

With the [engine and viewer dependencies](../../README.md) installed,
start in the repository root in PowerShell. Only build trusted designs.
Building executes the design's Python geometry code.

```powershell
Push-Location workbench/engine
uv run --frozen tcad build ../examples/computer_box
Pop-Location
$example = "workbench/examples/computer_box"
$run = vp exec node packages/workbench-viewer/src/computer.ts "$example/build/model.glb" "$example/program.json" | ConvertFrom-Json
$run.trace | Where-Object { $_.tick % 10 -eq 0 } | Format-Table
```

The program reads the simulated angle after each control tick. It commands
75 degrees until the pointer crosses 65, holds the command for 20 ticks,
then commands 10 degrees until the pointer falls to 15 or below. The next
tick starts the loop again. The run ends after 180 ticks, currently three
seconds. Compare `position` with `target` to see lag and overshoot.

## Change the behavior

Edit [program.json](program.json) and rerun the last two commands. Try
changing the middle state's `value` from 20 to 40 to double the dwell.
The command-line experiment uses this file directly. Viewer Play uses the
`simulation_controller` block in [design.yaml](design.yaml). Edit that block and
rebuild to change viewer playback. Removing it disconnects the pointer drive.
After the final tick the viewer holds the last target.

- Version 1 binds `box` to a modeled subsystem and `joint` to one
  powered joint. Use a rated hinge with finite stops or a rated slide.
  Targets and position thresholds use degrees or mm respectively.
- Each state gives a target, condition, value and zero-based next state.
  Conditions are `at_least`, `at_most` and `after_ticks`. State 0 runs
  first. Each tick advances four physics steps before testing the condition.
  A transition resets the timer. An unreachable condition stays active
  until the tick budget expires.
- Programs allow 1 to 64 states and 1 to 3600 ticks. There is no host
  script execution in this instruction format. The program reads one
  ideal position sensor and writes one position command. Physical drive
  effort and speed still limit motion.

This headless experiment does not emulate a Pi, GPIO, wiring, power draw
or firmware timing. Its trace never contributes an engineering pass.
