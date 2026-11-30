# Verifiable Grid Planner

A lightweight Java 25 demonstration inspired by Fan et al. (2026), *"LEAP: Lean as Policy for Verifiable Robot Control"*.

In robotics and AI planning, generating an efficient path and verifying that the path obeys physical constraints are two distinct jobs. This project models that separation on a 6×6 grid, showing how an optimization objective can change completely without touching the safety rules—and how an incomplete environment specification can cause a verified route to fail during execution.

---

## Architecture

`GridVerifierDemo.java` separates environment data, formal verification, route optimization, and physical execution into four independent components:

1. **`GridSpec` (Environment Specification):** An immutable snapshot defining the 6×6 grid boundaries (`0..5`), start square `S = (1,0)`, goal square `G = (4,5)`, and known obstacle coordinates.
2. **`RuleChecker` (Hard Constraints):** Verifies that a proposed route starts at `S`, ends at `G`, stays inside bounds, avoids known obstacles, and moves strictly one orthogonal square at a time (up, down, left, right). It has zero knowledge of step counts or turn counts.
3. **`RoutePlanner` (Soft Preferences):** Searches for legal routes according to a chosen optimization objective:
   - **Fewest Steps:** Uses Breadth-First Search (BFS) to guarantee the minimum total number of moves.
   - **Fewest Turns:** Uses Dijkstra's algorithm with a `1,000`-point penalty per 90-degree turn and a `1`-point cost per straight step.
4. **`SimulatedWorld` (Ground Truth):** Executes an approved route step-by-step against the true physical obstacle layout.

---

## Experiments & Results

Running `GridVerifierDemo` executes three experiments on a 6×6 grid with seven true obstacles at `(0,3)`, `(1,2)`, `(2,3)`, `(3,1)`, `(3,4)`, `(4,2)`, and `(5,4)`:

### 1. Fewest Steps (Accurate Checker)
- **Objective:** Minimize total steps.
- **Result:** Finds an **8-step, 5-turn** route through the center (`[(1,0), (2,0), (2,1), (2,2), (3,2), (3,3), (4,3), (4,4), (4,5)]`).
- **Outcome:** `RuleChecker` prints `APPROVED` and `SimulatedWorld` prints `SUCCESS! Robot safely reached (4,5).`

### 2. Fewest Turns (Same Accurate Checker)
- **Objective:** Minimize direction changes while leaving `RuleChecker` 100% unchanged.
- **Result:** Switches to a **10-step, 3-turn** route along the bottom corridor (`[(1,0), (2,0), (3,0), (4,0), (5,0), (5,1), (5,2), (5,3), (4,3), (4,4), (4,5)]`).
- **Outcome:** `RuleChecker` prints `APPROVED` and `SimulatedWorld` prints `SUCCESS! Robot safely reached (4,5).`

### 3. Specification Gap (Obstacle `(0,3)` Omitted from Checker)
- **Setup:** Obstacle `(0,3)` is removed from the specification given to `RuleChecker` and `RoutePlanner`, while remaining present in `SimulatedWorld`.
- **Result:** The planner selects the **10-step, 2-turn** top corridor (`[(1,0), (0,0), (0,1), (0,2), (0,3), (0,4), (0,5), (1,5), (2,5), (3,5), (4,5)]`).
- **Outcome:** `RuleChecker` prints **`APPROVED`** (the route satisfies every rule in its incomplete specification), while `SimulatedWorld` prints **`CRASH! Robot hit an obstacle at (0,3) on step 4.`**

```text
  * * * X * *
  S . # . . *
  . . . # . *
  . # . . # *
  . . # . . G
  . . . . # .
```
*(Legend: `S` = Start, `G` = Goal, `#` = Obstacle, `*` = Route, `X` = Collision)*

---

## Build and Run

### Prerequisites
- **Java 21 or newer** (developed and tested on Amazon Corretto JDK 25)

### Run from source

From the project root:

```powershell
New-Item -ItemType Directory -Force -Path build/classes | Out-Null
javac --release 21 -d build/classes src/GridVerifierDemo.java
java -cp build/classes GridVerifierDemo
```

Make sure `java -version` uses Java 21 or newer as well; the runtime and compiler on your `PATH` may be from different installations.

*(If you have Microsoft's **Extension Pack for Java** installed in VS Code, you can also open `src/GridVerifierDemo.java` and click the **Run Java** play icon `▷` in the top-right corner.)*

### Build a release JAR

From the project root, compile for Java 21 and package an executable JAR:

```powershell
New-Item -ItemType Directory -Force -Path build/classes, dist | Out-Null
javac --release 21 -d build/classes src/GridVerifierDemo.java
jar --create --file dist/Verifiable-Grid-Planner-1.0.0.jar --main-class GridVerifierDemo -C build/classes .
```

Run the JAR with Java 21 or newer:

```powershell
java -jar dist/Verifiable-Grid-Planner-1.0.0.jar
```

The generated `build/` and `dist/` folders and JAR files are ignored by Git. Attach the JAR from `dist/` to a GitHub Release; it is not included in source commits.

### Keeping local files private

Keep credentials and personal files out of the repository. `.gitignore` excludes environment files, common private-key/keystore formats, and the root `secrets/` and `private-data/` folders. These rules only affect untracked files; check Git's tracked-file list before publishing and rotate any credentials that were previously committed.

---

## Reference

Fan, W., Hu, K., Diao, H., Hu, S., Wang, Z., Huang, Z., & Liu, Z. (2026). *LEAP: Lean as Policy for Verifiable Robot Control*. arXiv preprint arXiv:2611.36564.