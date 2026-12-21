# Alberti roadmap

## Public alpha readiness

The [source alpha](../README.md#try-it-from-source) focuses on designing a part or small mechanism with an agent, inspecting the geometry, revising it and exporting files locally.

1. **Get started.** Install the engine and web app from the frozen dependency files. Build the included hinged box and inspect its lid and drawer.
2. **Revise a design.** Select a face or piece, describe the change and check the new dimensions. Review the difference between versions and try undo and redo.
3. **Evaluate the result.** Use the [robot repair challenge](engine/benchmarks/README.md#robot-repair-challenge) to compare agents under the same requirements. Reopen exported geometry independently and confirm the dimensions you care about.

## What we need to learn

- Where does an installation or first design fail on a new computer?
- Which assemblies look plausible but cannot be put together or retained?
- Can an agent repair a fault without losing a previous requirement?
- Which predicted results agree with measured hardware?

[Report a reproducible issue](https://github.com/jacobweinberg-web/Alberti-Alpha/issues/new/choose) with a small shareable design. Remove private details before posting.

## Engineering scope

Checks apply to the modeled geometry, declared requirements and sampled cases. A simulation can constrain parts that an actual assembly would allow to separate. Review physical stops, retention and manufacturing tolerances separately. Autonomous design approval and predictive validation require stronger evidence than the alpha provides.

See the [feature registry](FEATURES.md), [simulation guide](PHYSICS.md) and [calibration procedures](CALIBRATION.md).
