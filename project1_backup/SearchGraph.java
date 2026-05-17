package spacesettlers.clients.prathamMehta;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedList;
import java.util.List;
import java.util.Map;
import java.util.Queue;

import spacesettlers.objects.AbstractObject;
import spacesettlers.objects.Asteroid;
import spacesettlers.objects.Beacon;
import spacesettlers.objects.Ship;
import spacesettlers.objects.Star;
import spacesettlers.simulator.Toroidal2DPhysics;
import spacesettlers.utilities.Position;

/**
 * builds a grid-based navigation graph over the game world for bfs pathfinding.
 * splits the world into a 20x9 grid, puts a vertex at the center of each cell
 * thats not blocked by an obstacle, and connects adjacent free cells as edges.
 */
public class SearchGraph {

    // grid dimensions - 20 columns and 9 rows splits the 1600x1080 world into
    // roughly 80x120 pixel cells which is a good balance between detail and speed
    public static final int GRID_COLS = 20;
    public static final int GRID_ROWS = 9;

    // all the passable vertices in the graph
    private List<SearchVertex> vertices;

    // dimensions of a single grid cell in pixels
    private double cellW;
    private double cellH;

    /**
     * creates a new graph from the current world state.
     * figures out cell sizes and immediately builds all the vertices and edges.
     */
    public SearchGraph(Toroidal2DPhysics space) {
        this.cellW = (double) space.getWidth()  / GRID_COLS;
        this.cellH = (double) space.getHeight() / GRID_ROWS;
        this.vertices = new ArrayList<>();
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
                }
            }
        }

        // step 2: hook up each vertex to its 4 neighbors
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
     * and mineable asteroids are fine to fly through. non-mineable asteroids and
     * bases are solid and will block the cell.
     *
     * uses toroidal distance on each axis so obstacles near the world boundary
     * correctly block cells on the other side of the wrap.
     */
    private boolean isCellFree(Toroidal2DPhysics space, Position center) {
        double halfW  = cellW / 2.0;
        double halfH  = cellH / 2.0;
        double worldW = space.getWidth();
        double worldH = space.getHeight();

        for (AbstractObject obj : space.getAllObjects()) {
            // these are all passable, skip them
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
     * standard bfs from start to goal. resets all visited flags first, then
     * explores in fifo order which guarantees the shortest path (fewest hops).
     * returns the full path as a list of vertices, or null if theres no way to get there.
     */
    public List<SearchVertex> bfs(SearchVertex start, SearchVertex goal) {
        // clear visited flags from last search
        for (SearchVertex v : vertices) {
            v.resetVisited();
        }

        Queue<SearchVertex> queue = new LinkedList<>();
        Map<SearchVertex, SearchVertex> parent = new HashMap<>();

        queue.add(start);
        start.markVisited();
        parent.put(start, null);

        while (!queue.isEmpty()) {
            SearchVertex current = queue.poll();

            // found it, trace back the path
            if (current == goal) {
                return reconstructPath(parent, goal);
            }

            for (SearchVertex neighbor : current.getNeighbors()) {
                if (!neighbor.isVisited()) {
                    neighbor.markVisited();
                    parent.put(neighbor, current);
                    queue.add(neighbor);
                }
            }
        }

        // no path exists between start and goal
        return null;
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

        double worldW = cellW * GRID_COLS;
        double worldH = cellH * GRID_ROWS;

        for (SearchVertex v : vertices) {
            double rawDx = Math.abs(v.getPosition().getX() - p.getX());
            double rawDy = Math.abs(v.getPosition().getY() - p.getY());
            double dx = Math.min(rawDx, worldW - rawDx);
            double dy = Math.min(rawDy, worldH - rawDy);
            double dist = Math.sqrt(dx * dx + dy * dy);
            if (dist < bestDist) {
                bestDist = dist;
                nearest = v;
            }
        }
        return nearest;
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
}
