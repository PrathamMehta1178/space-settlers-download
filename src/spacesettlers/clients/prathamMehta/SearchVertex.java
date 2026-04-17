package spacesettlers.clients.prathamMehta;

import java.util.ArrayList;
import java.util.List;

import spacesettlers.utilities.Position;

/**
 * represents a single node in the navigation graph. each one sits at the center
 * of a grid cell and connects to its neighbors (up/down/left/right) if those
 * cells are also passable. bfs uses the visited flag to avoid going in circles.
 */
public class SearchVertex {

    // where this vertex is in the world (center of its grid cell)
    Position position;

    // the adjacent vertices this one connects to (4-connected grid)
    List<SearchVertex> neighbors;

    // bfs sets this to true when it first discovers this vertex
    boolean visited;

    // makes a new vertex at the given position with no connections yet
    public SearchVertex(Position p) {
        this.position = p;
        this.neighbors = new ArrayList<>();
        this.visited = false;
    }

    public Position getPosition() {
        return position;
    }

    // adds a connection to a neighboring vertex
    public void addNeighbor(SearchVertex v) {
        neighbors.add(v);
    }

    public List<SearchVertex> getNeighbors() {
        return neighbors;
    }

    // bfs marks vertices as visited so it doesnt revisit them
    public void markVisited() {
        visited = true;
    }

    // called before each new bfs search to start fresh
    public void resetVisited() {
        visited = false;
    }

    public boolean isVisited() {
        return visited;
    }
}
