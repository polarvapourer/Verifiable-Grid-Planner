# Verifiable Grid Planner

A Java demo of grid-based route planning and verification. It shows why finding a good route and checking that it is safe are separate tasks—and why even a correct checker cannot catch facts missing from its environment map.

The demo uses a 6×6 grid. The robot starts at `(1,0)`, the goal is `(4,5)`, and obstacles are defined in the program.

## What the demo shows

Running the program performs three experiments:

| Experiment | Result |
| --- | --- |
| Fewest steps | Breadth-first search finds an 8-step, 5-turn route. The checker approves it and the simulation reaches the goal. |
| Fewest turns | Dijkstra's algorithm finds a 10-step, 3-turn route. The same checker approves it and the simulation reaches the goal. |
| Incomplete map | The checker is missing obstacle `(0,3)`, so it approves a 10-step, 2-turn route. The simulation detects the obstacle and reports a collision on step 4. |

## How it works

The code in [`src/GridVerifierDemo.java`](src/GridVerifierDemo.java) separates four responsibilities:

- **`GridSpec`** stores the grid, start, goal, and known obstacles.
- **`RoutePlanner`** searches for routes, optimizing for steps or turns.
- **`RuleChecker`** checks route legality against the supplied grid specification.
- **`SimulatedWorld`** executes a route against the true obstacle layout.

The checker does not choose or optimize routes. It only verifies that a route obeys the rules and map it was given.

## Requirements

- Java 21 or newer.

## Run

Download the [Verifiable-Grid-Planner-1.0.0.jar](https://github.com/polarvapourer/Verifiable-Grid-Planner/releases/download/v1.0.0/Verifiable-Grid-Planner-1.0.0.jar) from the [latest release](https://github.com/polarvapourer/Verifiable-Grid-Planner/releases/latest), then run it with Java 21 or newer:

```powershell
java -jar Verifiable-Grid-Planner-1.0.0.jar
```

## Reference

Fan, W., Hu, K., Diao, H., Hu, S., Wang, Z., Huang, Z., & Liu, Z. (2026). *LEAP: Lean as Policy for Verifiable Robot Control*. [arXiv preprint arXiv:2611.36564](https://arxiv.org/abs/2611.36564).
