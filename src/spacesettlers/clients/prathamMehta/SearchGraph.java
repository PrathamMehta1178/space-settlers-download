package spacesettlers.clients.prathamMehta;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;

import spacesettlers.objects.AbstractObject;
import spacesettlers.objects.Asteroid;
import spacesettlers.objects.Beacon;
import spacesettlers.objects.Ship;
import spacesettlers.objects.Star;
import spacesettlers.simulator.Toroidal2DPhysics;
import spacesettlers.utilities.Position;

/**
 * this builds a grid-based navigation graph over the game world for a* pathfinding.
 * splits the world into a 20x9 grid, puts a vertex at the center of each cell
 * thats not blocked by an obstacle, and connects adjacent free cells as edges.
 * uses toroidal euclidean distance as the heuristic for a* search.
 */
public class SearchGraph {

    // grid dimensions - 20 columns and 9 rows splits the 1600x1080 world into
    // roughly 80x120 pixel cells which is a good balance between detail and speed
    public static final int GRID_COLS = 20;
    public static final int GRID_ROWS = 9;

    // all the passable vertices in the graph
    private List<SearchVertex> vertices;

    // positions of blocked cells so the graphics can draw them
    private List<Position> blockedCells;

    // dimensions of a single grid cell in pixels
    private double cellW;
    private double cellH;

    // world size in pixels, saved so we dont have to recalculate
    private double worldW;
    private double worldH;

    /**
     * creates a new graph from the current world state.
     * figures out cell sizes and immediately builds all the vertices and edges.
     */
    public SearchGraph(Toroidal2DPhysics space) {
        this.cellW = (double) space.getWidth()  / GRID_COLS;
        this.cellH = (double) space.getHeight() / GRID_ROWS;
        this.worldW = space.getWidth();
        this.worldH = space.getHeight();
        this.vertices = new ArrayList<>();
        this.blockedCells = new ArrayList<>();
        buildGraph(space);
    }

    /**
     * does the actual work of building the graph in two steps:
     * 1. goes through every cell, checks if its free of obstacles, and drops a vertex there if so
     * 2. connects each vertex to its 4 neighbors (up/down/left/right), wrapping around
     *    at the edges because the world is toroidal
     */
    private void buildGraph(Toroidal2DPhysics space) {
        // 2d array so we can easily look up neighbors by row/col
        SearchVertex[][] grid = new SearchVertex[GRID_ROWS][GRID_COLS];

        // step 1: put a vertex in every cell that doesnt have an obstacle in it
        for (int row = 0; row < GRID_ROWS; row++) {
            for (int col = 0; col < GRID_COLS; col++) {
                double cx = col * cellW + cellW / 2.0;
                double cy = row * cellH + cellH / 2.0;
                Position center = new Position(cx, cy);

                if (isCellFree(space, center)) {
                    grid[row][col] = new SearchVertex(center);
                    vertices.add(grid[row][col]);
                } else {
                    blockedCells.add(center);
                }
            }
        }

        // step 2: match up each vertex to its 4 neighbors
        // the modulo math handles wrapping around at world edges
        int[][] directions = { {-1, 0}, {1, 0}, {0, -1}, {0, 1} };

        for (int row = 0; row < GRID_ROWS; row++) {
            for (int col = 0; col < GRID_COLS; col++) {
                SearchVertex v = grid[row][col];
                if (v == null) continue; // cell is blocked, skip it

                for (int[] dir : directions) {
                    int nr = (row + dir[0] + GRID_ROWS) % GRID_ROWS;
                    int nc = (col + dir[1] + GRID_COLS) % GRID_COLS;

                    SearchVertex neighbor = grid[nr][nc];
                    if (neighbor != null) {
                        v.addNeighbor(neighbor);
                    }
                }
            }
        }
    }

    /**
     * checks if a grid cell is clear of impassable stuff. ships, beacons, stars,
     * and mineable asteroids are fine to fly through since theyre either collectible
     * or moving around too fast to treat as walls. non-mineable asteroids and
     * bases are the only real obstacles.
     *
     * uses toroidal distance on each axis so obstacles near the world boundary
     * correctly block cells on the other side of the wrap.
     */
    private boolean isCellFree(Toroidal2DPhysics space, Position center) {
        double halfW  = cellW / 2.0;
        double halfH  = cellH / 2.0;

        for (AbstractObject obj : space.getAllObjects()) {
            // these are all passable, so skip them
            if (obj instanceof Ship)   continue;
            if (obj instanceof Beacon) continue;
            if (obj instanceof Star)   continue;
            if (obj instanceof Asteroid && ((Asteroid) obj).isMineable()) continue;

            // bounding box overlap check with toroidal wrapping
            Position op = obj.getPosition();
            double rawDx = Math.abs(op.getX() - center.getX());
            double rawDy = Math.abs(op.getY() - center.getY());
            double dx = Math.min(rawDx, worldW - rawDx);
            double dy = Math.min(rawDy, worldH - rawDy);

            if (dx < halfW + obj.getRadius() && dy < halfH + obj.getRadius()) {
                return false;
            }
        }
        return true;
    }

    /**
     * a* search from start to goal. uses a priority queue sorted by fCost (g + h)
     * so it always expands the most promising vertex first. the heuristic is
     * toroidal euclidean distance which is admissible (never overestimates) and
     * consistent.
     *
     * returns the optimal path as a list of vertices, or null if no path exists.
     */
    public List<SearchVertex> astar(SearchVertex start, SearchVertex goal) {
        // reset all vertices for a fresh search
        for (SearchVertex v : vertices) {
            v.resetVisited();
            v.resetCosts();
        }

        // start vertex has zero cost to reach
        start.setGCost(0);
        start.setFCost(heuristic(start, goal));

        PriorityQueue<SearchVertex> openSet = new PriorityQueue<>();
        Map<SearchVertex, SearchVertex> parent = new HashMap<>();

        openSet.add(start);
        parent.put(start, null);

        while (!openSet.isEmpty()) {
            SearchVertex current = openSet.poll();

            // skip if we already expanded this vertex (it got re-added with a worse cost)
            if (current.isVisited()) continue;
            current.markVisited();

            // found the goal, trace back the path
            if (current == goal) {
                return reconstructPath(parent, goal);
            }

            for (SearchVertex neighbor : current.getNeighbors()) {
                if (neighbor.isVisited()) continue;

                // cost to get to this neighbor through the current vertex
                double edgeCost = toroidalDistance(current.getPosition(), neighbor.getPosition());
                double tentativeG = current.getGCost() + edgeCost;

                // only update if this is a cheaper way to reach the neighbor
                if (tentativeG < neighbor.getGCost()) {
                    neighbor.setGCost(tentativeG);
                    neighbor.setFCost(tentativeG + heuristic(neighbor, goal));
                    parent.put(neighbor, current);
                    openSet.add(neighbor);
                }
            }
        }

        // no path exists between start and goal
        return null;
    }

    /**
     * the heuristic for a*. uses toroidal euclidean distance which is the
     * straight line distance between two points on a torus (accounts for wrapping).
     * this is admissible because the straight line is always <= the actual path,
     * and consistent because moving one step closer can never reduce the estimate
     * by more than the step cost.
     */
    private double heuristic(SearchVertex a, SearchVertex b) {
        return toroidalDistance(a.getPosition(), b.getPosition());
    }

    /**
     * calculates the shortest straight-line distance between two positions
     * on a toroidal world. checks both the direct distance and the wrapped
     * distance on each axis, and picks the shorter one.
     */
    private double toroidalDistance(Position p1, Position p2) {
        double rawDx = Math.abs(p1.getX() - p2.getX());
        double rawDy = Math.abs(p1.getY() - p2.getY());
        double dx = Math.min(rawDx, worldW - rawDx);
        double dy = Math.min(rawDy, worldH - rawDy);
        return Math.sqrt(dx * dx + dy * dy);
    }

    /**
     * traces back through the parent map from goal to start, then flips it
     * around so the path goes in the right direction.
     */
    private List<SearchVertex> reconstructPath(Map<SearchVertex, SearchVertex> parent, SearchVertex goal) {
        List<SearchVertex> path = new ArrayList<>();
        for (SearchVertex v = goal; v != null; v = parent.get(v)) {
            path.add(v);
        }
        Collections.reverse(path);
        return path;
    }

    /**
     * finds the closest graph vertex to a given world position. uses toroidal
     * distance so it works right near the edges of the map where things wrap around.
     */
    public SearchVertex findNearestVertex(Position p) {
        SearchVertex nearest = null;
        double bestDist = Double.MAX_VALUE;

        for (SearchVertex v : vertices) {
            double dist = toroidalDistance(v.getPosition(), p);
            if (dist < bestDist) {
                bestDist = dist;
                nearest = v;
            }
        }
        return nearest;
    }

    /**
     * checks if any of the next few waypoints in the path are now blocked.
     * only looks ahead a limited number of steps so we dont replan because
     * of an asteroid thats near a distant waypoint the ship wont reach for
     * a while (it might move away by then). this keeps replanning focused
     * on actual immediate threats to the current route.
     */
    public boolean isPathBlocked(Toroidal2DPhysics space, List<SearchVertex> path, int fromIndex) {
        int lookAhead = Math.min(fromIndex + 4, path.size());
        for (int i = fromIndex; i < lookAhead; i++) {
            if (!isCellFree(space, path.get(i).getPosition())) {
                return true;
            }
        }
        return false;
    }

    // getter for the graphics renderer to draw all the vertices
    public List<SearchVertex> getVertices() {
        return vertices;
    }

    // cell width in pixels
    public double getCellWidth() {
        return cellW;
    }

    // cell height in pixels
    public double getCellHeight() {
        return cellH;
    }

    // positions of blocked cells for drawing obstacles on the graphics overlay
    public List<Position> getBlockedCells() {
        return blockedCells;
    }
}
