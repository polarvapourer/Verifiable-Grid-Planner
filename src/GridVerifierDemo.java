// @Author: Ibrahim Bashir
// @Date: 30 November 2026
// @Version: 1.0.0
// This program demonstrates separating strict movement rules from route preferences (fewest steps vs. fewest turns) on a 6×6 grid, and shows how an incomplete map specification can approve a path that still crashes in simulation.

import java.util.*;

/**
 * Verifiable Grid Planner — Inspired by Fan et al. (2026), "LEAP: Lean as Policy for Verifiable Robot Control".
 *
 * Demonstrates:
 * 1. Separating hard safety rules (RuleChecker) from soft preferences (RoutePlanner).
 * 2. Swapping preferences (fewest steps vs. fewest turns) without touching safety rules.
 * 3. A "specification gap" where an incomplete checker map approves a route that crashes in simulation.
 */
public class GridVerifierDemo {

    // A 'record' is a compact Java data holder. Point(row, col) represents one square on our 6x6 grid.
    record Point(int row, int col) {
        @Override
        public String toString() {
            return "(" + row + "," + col + ")";
        }
    }

    // The four allowed compass directions on a grid (no diagonal jumps allowed).
    enum Direction {
        UP(-1, 0), DOWN(1, 0), LEFT(0, -1), RIGHT(0, 1);

        final int dRow; // Change in row (-1 moves up, +1 moves down)
        final int dCol; // Change in column (-1 moves left, +1 moves right)

        Direction(int dRow, int dCol) {
            this.dRow = dRow;
            this.dCol = dCol;
        }
    }

    // =========================================================================
    // 1. THE ENVIRONMENT SPECIFICATION (Grid Size, Start, Goal, and Obstacles)
    // =========================================================================
    static class GridSpec {
        final int size;
        final Point start;
        final Point goal;
        final Set<Point> obstacles;

        GridSpec(int size, Point start, Point goal, Set<Point> obstacles) {
            this.size = size;
            this.start = start;
            this.goal = goal;
            // Set.copyOf makes an unmodifiable snapshot so planners cannot accidentally alter the map.
            this.obstacles = Set.copyOf(obstacles);
        }

        // Checks whether a coordinate sits inside the 0..5 grid boundaries.
        boolean isInBounds(Point p) {
            return p.row() >= 0 && p.row() < size && p.col() >= 0 && p.col() < size;
        }
    }

    // =========================================================================
    // 2. HARD CONSTRAINTS: The Rule Checker (Analogous to Lean 4 in LEAP)
    //    This class knows NOTHING about "fewest steps" or "fewest turns".
    //    It only answers one question: Is this complete route legal?
    // =========================================================================
    static class RuleChecker {
        private final GridSpec spec;

        RuleChecker(GridSpec spec) {
            this.spec = spec;
        }

        // Returns a list of rule violations. If the list is empty, the route is APPROVED.
        List<String> verifyRoute(List<Point> route) {
            List<String> violations = new ArrayList<>();

            // Rule 1: The route cannot be empty.
            if (route == null || route.isEmpty()) {
                violations.add("Route is empty.");
                return violations;
            }

            // Rule 2: The route must begin at the exact start square and end at the goal square.
            if (!route.getFirst().equals(spec.start)) {
                violations.add("Must start at " + spec.start + " but started at " + route.getFirst());
            }
            if (!route.getLast().equals(spec.goal)) {
                violations.add("Must end at " + spec.goal + " but ended at " + route.getLast());
            }

            // Check every square and every step transition along the route.
            for (int i = 0; i < route.size(); i++) {
                Point current = route.get(i);

                // Rule 3: Every square must stay inside the 6x6 grid.
                if (!spec.isInBounds(current)) {
                    violations.add("Step " + i + " is out of bounds: " + current);
                }

                // Rule 4: No square may overlap a known obstacle in this specification.
                if (spec.obstacles.contains(current)) {
                    violations.add("Step " + i + " hits a blocked square at " + current);
                }

                // Rule 5: Each move must step exactly 1 square orthogonally (up, down, left, or right).
                if (i > 0) {
                    Point previous = route.get(i - 1);
                    int manhattanDistance = Math.abs(current.row() - previous.row())
                            + Math.abs(current.col() - previous.col());
                    if (manhattanDistance != 1) {
                        violations.add("Illegal jump from " + previous + " to " + current);
                    }
                }
            }

            return violations;
        }
    }

    // =========================================================================
    // 3. SOFT PREFERENCES: The Route Planner
    //    Finds a route according to a chosen preference ("fewest steps" or "fewest turns").
    // =========================================================================
    static class RoutePlanner {

        /**
         * Preference A: Fewest Steps.
         * Uses Breadth-First Search (BFS) — an algorithm that explores the grid wave-by-wave
         * (1 step away, then 2 steps away, etc.) so the first path to reach the goal is guaranteed
         * to have the fewest total steps.
         */
        static List<Point> findFewestStepsRoute(GridSpec spec) {
            Queue<Point> frontier = new ArrayDeque<>(); // Squares waiting to be explored
            Map<Point, Point> cameFrom = new HashMap<>(); // Remembers how we reached each square

            frontier.add(spec.start);
            cameFrom.put(spec.start, null);

            while (!frontier.isEmpty()) {
                Point current = frontier.poll();

                if (current.equals(spec.goal)) {
                    return reconstructPath(cameFrom, spec.goal);
                }

                for (Direction dir : Direction.values()) {
                    Point next = new Point(current.row() + dir.dRow, current.col() + dir.dCol);
                    if (spec.isInBounds(next) && !spec.obstacles.contains(next) && !cameFrom.containsKey(next)) {
                        cameFrom.put(next, current);
                        frontier.add(next);
                    }
                }
            }
            return List.of(); // No route found
        }

        /**
         * Preference B: Fewest Turns.
         * Uses Dijkstra's algorithm — a weighted shortest-path search that gives every 90-degree
         * turn a heavy penalty (1,000 points) and every straight step a tiny penalty (1 point).
         * That way, the planner always prefers straight lines over zig-zags.
         */
        static List<Point> findFewestTurnsRoute(GridSpec spec) {
            // A SearchNode tracks our position, which direction we arrived from, and our total cost.
            record SearchNode(Point pos, Direction facing, int cost, List<Point> path) {}

            // PriorityQueue always pops the SearchNode with the lowest accumulated cost first.
            PriorityQueue<SearchNode> pq = new PriorityQueue<>(Comparator.comparingInt(SearchNode::cost));
            Map<String, Integer> bestCostSeen = new HashMap<>();

            pq.add(new SearchNode(spec.start, null, 0, List.of(spec.start)));

            while (!pq.isEmpty()) {
                SearchNode current = pq.poll();

                if (current.pos().equals(spec.goal)) {
                    return current.path();
                }

                // Track visited states by BOTH square and incoming direction, because arriving
                // facing RIGHT vs. facing DOWN affects whether the next move requires a turn.
                String stateKey = current.pos() + ":" + current.facing();
                if (current.cost() > bestCostSeen.getOrDefault(stateKey, Integer.MAX_VALUE)) {
                    continue;
                }

                for (Direction nextDir : Direction.values()) {
                    Point nextPos = new Point(current.pos().row() + nextDir.dRow, current.pos().col() + nextDir.dCol);

                    if (!spec.isInBounds(nextPos) || spec.obstacles.contains(nextPos)) {
                        continue;
                    }

                    // Moving in a new direction adds 1,000 to the cost; continuing straight adds 0 turn cost.
                    boolean turned = (current.facing() != null && current.facing() != nextDir);
                    int nextCost = current.cost() + 1 + (turned ? 1000 : 0);

                    String nextKey = nextPos + ":" + nextDir;
                    if (nextCost < bestCostSeen.getOrDefault(nextKey, Integer.MAX_VALUE)) {
                        bestCostSeen.put(nextKey, nextCost);
                        List<Point> nextPath = new ArrayList<>(current.path());
                        nextPath.add(nextPos);
                        pq.add(new SearchNode(nextPos, nextDir, nextCost, nextPath));
                    }
                }
            }
            return List.of();
        }

        // Walks backward from the goal using the 'cameFrom' map to build the final route in forward order.
        private static List<Point> reconstructPath(Map<Point, Point> cameFrom, Point goal) {
            LinkedList<Point> path = new LinkedList<>();
            for (Point at = goal; at != null; at = cameFrom.get(at)) {
                path.addFirst(at);
            }
            return path;
        }
    }

    // =========================================================================
    // 4. SIMULATED PHYSICAL WORLD (Ground Truth)
    //    Executes an approved route step-by-step against the true environment.
    // =========================================================================
    static class SimulatedWorld {
        private final GridSpec trueWorld;

        SimulatedWorld(GridSpec trueWorld) {
            this.trueWorld = trueWorld;
        }

        void execute(List<Point> route) {
            for (int step = 0; step < route.size(); step++) {
                Point p = route.get(step);
                if (!trueWorld.isInBounds(p) || trueWorld.obstacles.contains(p)) {
                    System.out.println("  [SIMULATION] CRASH! Robot hit an obstacle at " + p + " on step " + step + ".");
                    return;
                }
            }
            System.out.println("  [SIMULATION] SUCCESS! Robot safely reached " + trueWorld.goal + ".");
        }
    }

    // Helper to count how many times a route changes direction.
    static int countTurns(List<Point> route) {
        int turns = 0;
        for (int i = 2; i < route.size(); i++) {
            int prevDRow = route.get(i - 1).row() - route.get(i - 2).row();
            int prevDCol = route.get(i - 1).col() - route.get(i - 2).col();
            int currDRow = route.get(i).row() - route.get(i - 1).row();
            int currDCol = route.get(i).col() - route.get(i - 1).col();
            if (prevDRow != currDRow || prevDCol != currDCol) {
                turns++;
            }
        }
        return turns;
    }

    // Helper to print an ASCII map of the 6x6 grid with the route overlaid.
    static void printGrid(GridSpec spec, List<Point> route) {
        Set<Point> routeSet = new HashSet<>(route);
        for (int r = 0; r < spec.size; r++) {
            StringBuilder rowText = new StringBuilder("  ");
            for (int c = 0; c < spec.size; c++) {
                Point p = new Point(r, c);
                if (p.equals(spec.start)) rowText.append("S ");
                else if (p.equals(spec.goal)) rowText.append("G ");
                else if (spec.obstacles.contains(p) && routeSet.contains(p)) rowText.append("X "); // Collision!
                else if (spec.obstacles.contains(p)) rowText.append("# ");
                else if (routeSet.contains(p)) rowText.append("* ");
                else rowText.append(". ");
            }
            System.out.println(rowText);
        }
    }

    // =========================================================================
    // 5. MAIN EXPERIMENT RUNNER
    // =========================================================================
    public static void main(String[] args) {
        Point start = new Point(1, 0);
        Point goal = new Point(4, 5);

        // The TRUE obstacles present in the physical 6x6 room.
        Set<Point> trueObstacles = Set.of(
                new Point(0, 3), // Blocks the fast top corridor
                new Point(1, 2),
                new Point(2, 3),
                new Point(3, 1),
                new Point(3, 4),
                new Point(4, 2),
                new Point(5, 4)  // Forces the bottom corridor to take 3 turns instead of 2
        );

        GridSpec realWorldSpec = new GridSpec(6, start, goal, trueObstacles);
        SimulatedWorld simulator = new SimulatedWorld(realWorldSpec);
        RuleChecker accurateChecker = new RuleChecker(realWorldSpec);

        // --- EXPERIMENT 1: Preference = Fewest Steps ---
        System.out.println("=== EXPERIMENT 1: Fewest Steps (Accurate Checker) ===");
        List<Point> fewestStepsRoute = RoutePlanner.findFewestStepsRoute(realWorldSpec);
        runTrial(fewestStepsRoute, accurateChecker, simulator, realWorldSpec);

        // --- EXPERIMENT 2: Preference = Fewest Turns (Same RuleChecker!) ---
        System.out.println("\n=== EXPERIMENT 2: Fewest Turns (Same Accurate Checker) ===");
        List<Point> fewestTurnsRoute = RoutePlanner.findFewestTurnsRoute(realWorldSpec);
        runTrial(fewestTurnsRoute, accurateChecker, simulator, realWorldSpec);

        // --- EXPERIMENT 3: Specification Gap (Remove (0,3) from Checker's Map) ---
        System.out.println("\n=== EXPERIMENT 3: Specification Gap (Obstacle (0,3) Omitted from Checker) ===");
        Set<Point> incompleteObstacles = new HashSet<>(trueObstacles);
        incompleteObstacles.remove(new Point(0, 3)); // Leave (0,3) off the checker's map!

        GridSpec flawedSpec = new GridSpec(6, start, goal, incompleteObstacles);
        RuleChecker flawedChecker = new RuleChecker(flawedSpec);

        // The planner and checker both rely on the incomplete specification...
        List<Point> unverifiedTopRoute = RoutePlanner.findFewestTurnsRoute(flawedSpec);
        // ...but the simulator runs in the REAL world where (0,3) still exists!
        runTrial(unverifiedTopRoute, flawedChecker, simulator, realWorldSpec);
    }

    private static void runTrial(List<Point> route, RuleChecker checker, SimulatedWorld simulator, GridSpec displaySpec) {
        int steps = route.size() - 1;
        int turns = countTurns(route);
        System.out.println("  Proposed Route (" + steps + " steps, " + turns + " turns): " + route);

        List<String> violations = checker.verifyRoute(route);
        if (violations.isEmpty()) {
            System.out.println("  [CHECKER]    APPROVED — Route satisfies all stated rules.");
        } else {
            System.out.println("  [CHECKER]    REJECTED — " + violations);
        }

        simulator.execute(route);
        printGrid(displaySpec, route);
    }
}