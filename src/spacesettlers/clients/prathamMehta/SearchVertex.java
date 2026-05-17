package spacesettlers.clients.prathamMehta;

import java.util.ArrayList;
import java.util.List;

import spacesettlers.utilities.Position;

/**
 * represents a single node in the navigation graph. each one sits at the center
 * of a grid cell and connects to its neighbors (up/down/left/right) if those
 * cells are also passable. a* uses gCost and fCost to find the cheapest path,
 * and the comparable interface lets the priority queue sort by fCost automatically.
 */
public class SearchVertex implements Comparable<SearchVertex> {

    // where this vertex is in the world (center of its grid cell)
    Position position;

    // the adjacent vertices this one connects to (4-connected grid)
    List<SearchVertex> neighbors;

    // a* sets this to true when it pulls this vertex off the priority queue
    boolean visited;

    // gCost = actual distance traveled from the start vertex to get here
    // fCost = gCost + heuristic estimate to the goal (what a* sorts by)
    double gCost;
    double fCost;

    // makes a new vertex at the given position with no connections yet
    public SearchVertex(Position p) {
        this.position = p;
        this.neighbors = new ArrayList<>();
        this.visited = false;
        this.gCost = Double.MAX_VALUE;
        this.fCost = Double.MAX_VALUE;
    }

    // returns this vertexs position in the world
    public Position getPosition() {
        return position;
    }

    // adds a connection to a neighboring vertex
    public void addNeighbor(SearchVertex v) {
        neighbors.add(v);
    }

    // returns all the vertices this one connects to
    public List<SearchVertex> getNeighbors() {
        return neighbors;
    }

    // a* marks vertices as visited once theyre expanded so it doesnt revisit them
    public void markVisited() {
        visited = true;
    }

    // called before each new search to start fresh
    public void resetVisited() {
        visited = false;
    }

    // returns whether this vertex has already been expanded in the current search
    public boolean isVisited() {
        return visited;
    }

    // returns the actual cost to reach this vertex from the start
    public double getGCost() {
        return gCost;
    }

    // sets the actual cost to reach this vertex from the start
    public void setGCost(double g) {
        this.gCost = g;
    }

    // returns the estimated total cost (g + heuristic) used for priority queue sorting
    public double getFCost() {
        return fCost;
    }

    // sets the estimated total cost (g + heuristic)
    public void setFCost(double f) {
        this.fCost = f;
    }

    // resets costs back to infinity for a fresh search
    public void resetCosts() {
        this.gCost = Double.MAX_VALUE;
        this.fCost = Double.MAX_VALUE;
    }

    // priority queue uses this to sort vertices by fCost (lowest first)
    @Override
    public int compareTo(SearchVertex other) {
        return Double.compare(this.fCost, other.fCost);
    }
}
