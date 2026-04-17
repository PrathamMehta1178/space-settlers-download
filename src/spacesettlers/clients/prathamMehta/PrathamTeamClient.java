package spacesettlers.clients.prathamMehta;

import java.awt.Color;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.UUID;

import spacesettlers.actions.AbstractAction;
import spacesettlers.actions.DoNothingAction;
import spacesettlers.actions.MoveAction;
import spacesettlers.actions.MoveToObjectAction;
import spacesettlers.actions.PurchaseCosts;
import spacesettlers.actions.PurchaseTypes;
import spacesettlers.clients.TeamClient;
import spacesettlers.game.AbstractGameAgent;
import spacesettlers.graphics.CircleGraphics;
import spacesettlers.graphics.LineGraphics;
import spacesettlers.graphics.SpacewarGraphics;
import spacesettlers.objects.AbstractActionableObject;
import spacesettlers.objects.AbstractObject;
import spacesettlers.objects.Beacon;
import spacesettlers.objects.Ship;
import spacesettlers.objects.powerups.SpaceSettlersPowerupEnum;
import spacesettlers.objects.resources.ResourcePile;
import spacesettlers.simulator.Toroidal2DPhysics;
import spacesettlers.utilities.Position;
import spacesettlers.utilities.Vector2D;

/**
 * main agent class that controls the ship using bfs to navigate to beacons.
 * it builds a grid graph over the world, runs bfs to find the shortest path,
 * and follows waypoints using moveaction to get to beacons without hitting stuff.
 */
public class PrathamTeamClient extends TeamClient {

    // per-ship state maps, keyed by ship uuid

    // which beacon each ship is going after right now
    private Map<UUID, AbstractObject> shipTargets;

    // the bfs path the ship is currently following (list of vertices from start to goal)
    private Map<UUID, List<SearchVertex>> shipPaths;

    // which waypoint in the path the ship is heading to next
    private Map<UUID, Integer> shipPathIndices;

    // how many ticks the ship has been stuck at the same waypoint without moving forward
    private Map<UUID, Integer> shipStuckTicks;

    // tracks which beacons are already claimed by a ship so we dont send two ships to the same one
    private Map<UUID, UUID> claimedBeacons;

    // the navigation graph shared by all ships, gets rebuilt if bfs cant find a path
    private SearchGraph graph;

    // how close (as a fraction of cell size) the ship needs to be before we move on to the next waypoint.
    // 0.6 means it doesnt need to hit the exact center, just get reasonably close
    private static final double ADVANCE_FRACTION = 0.6;

    // controls how fast the ship moves between waypoints. divides the direction vector
    // to get a target velocity. smaller = faster but might overshoot, 4.5 works well
    private static final double VELOCITY_COEF = 4.5;

    // if the ship hasnt made progress on its path for this many ticks, we assume
    // its stuck and rebuild the graph + replan. 60 ticks is about 2 seconds
    private static final int STUCK_THRESHOLD = 60;

    /**
     * runs once when the game starts. sets up all the maps and builds the initial
     * navigation graph from the current world state.
     */
    @Override
    public void initialize(Toroidal2DPhysics space) {
        shipTargets     = new HashMap<>();
        shipPaths       = new HashMap<>();
        shipPathIndices = new HashMap<>();
        shipStuckTicks  = new HashMap<>();
        claimedBeacons  = new HashMap<>();
        graph = new SearchGraph(space);
    }

    /**
     * called every tick. loops through all our ships and bases and picks an action
     * for each one. ships get the bfs pathfinding logic, bases just do nothing.
     */
    @Override
    public Map<UUID, AbstractAction> getMovementStart(Toroidal2DPhysics space,
            Set<AbstractActionableObject> actionableObjects) {

        Map<UUID, AbstractAction> actions = new HashMap<>();

        for (AbstractActionableObject obj : actionableObjects) {
            if (obj instanceof Ship) {
                actions.put(obj.getId(), decideAction(space, (Ship) obj));
            } else {
                // bases dont need to do anything
                actions.put(obj.getId(), new DoNothingAction());
            }
        }
        return actions;
    }

    /**
     * the main decision logic for a single ship each tick. figures out if we need a
     * new target beacon, plans a bfs path if so, then follows the path by issuing
     * moveactions toward each waypoint. switches to movetoobjectaction on the last
     * leg so we actually dock with the beacon properly.
     */
    private AbstractAction decideAction(Toroidal2DPhysics space, Ship ship) {
        UUID id = ship.getId();

        // first time seeing this ship, set up its entries in all the maps
        shipPaths.putIfAbsent(id, null);
        shipPathIndices.putIfAbsent(id, 0);
        shipTargets.putIfAbsent(id, null);
        shipStuckTicks.putIfAbsent(id, 0);

        AbstractObject currentTarget = shipTargets.get(id);

        // check if we need a new target. have to query the live object from physics
        // because the stored reference is a stale clone and its isAlive() never updates
        boolean retarget = true;
        if (currentTarget != null) {
            AbstractObject liveTarget = space.getObjectById(currentTarget.getId());
            retarget = (liveTarget == null || !liveTarget.isAlive());
        }

        // pick a new beacon and plan a fresh bfs path
        if (retarget) {
            // let go of whatever beacon we were chasing before
            if (currentTarget != null) {
                claimedBeacons.remove(currentTarget.getId());
            }

            currentTarget = findNearestFreeBeacon(space, ship);

            if (currentTarget == null) {
                // no beacons available, just chill
                shipTargets.put(id, null);
                return new DoNothingAction();
            }

            // claim this beacon so other ships on our team dont go for it too
            claimedBeacons.put(currentTarget.getId(), id);
            shipTargets.put(id, currentTarget);

            List<SearchVertex> newPath = planPath(space, ship.getPosition(), currentTarget.getPosition());
            shipPaths.put(id, newPath);
            shipPathIndices.put(id, 0);
            shipStuckTicks.put(id, 0);
        }

        // follow the bfs path
        List<SearchVertex> path = shipPaths.get(id);

        // if bfs couldnt find a path, just go straight for the beacon
        if (path == null || path.isEmpty()) {
            return new MoveToObjectAction(space, ship.getPosition(), currentTarget);
        }

        int idx = shipPathIndices.get(id);

        // skip past waypoints the ship is already close to
        double advanceThreshold = Math.min(graph.getCellWidth(), graph.getCellHeight()) * ADVANCE_FRACTION;
        int idxBefore = idx;
        while (idx < path.size() - 1) {
            double dist = space.findShortestDistance(ship.getPosition(), path.get(idx).getPosition());
            if (dist < advanceThreshold) {
                idx++;
            } else {
                break;
            }
        }
        shipPathIndices.put(id, idx);

        // stuck detection: if the ship hasnt moved to a new waypoint in a while,
        // something is probably blocking the path so we rebuild and try again
        if (idx > idxBefore) {
            shipStuckTicks.put(id, 0);
        } else {
            int stuckTicks = shipStuckTicks.get(id) + 1;
            shipStuckTicks.put(id, stuckTicks);

            if (stuckTicks >= STUCK_THRESHOLD) {
                // been stuck too long, rebuild the whole graph and get a new path
                graph = new SearchGraph(space);
                List<SearchVertex> freshPath = planPath(space, ship.getPosition(), currentTarget.getPosition());
                shipPaths.put(id, freshPath);
                shipPathIndices.put(id, 0);
                shipStuckTicks.put(id, 0);
                return new MoveToObjectAction(space, ship.getPosition(), currentTarget);
            }
        }

        // on the last waypoint, switch to movetoobjectaction to dock with the beacon
        if (idx >= path.size() - 1) {
            return new MoveToObjectAction(space, ship.getPosition(), currentTarget);
        }

        // for intermediate waypoints we use moveaction with a velocity vector that
        // points toward the NEXT waypoint. this way the ship carries its momentum
        // through each grid node instead of braking to a stop at every cell
        Position currentPos  = ship.getPosition();
        Position waypointPos = path.get(idx).getPosition();

        double cellW  = graph.getCellWidth();
        double cellH  = graph.getCellHeight();
        double worldW = cellW * SearchGraph.GRID_COLS;
        double worldH = cellH * SearchGraph.GRID_ROWS;

        // figure out where the next waypoint is so we can point our velocity that way
        Position nextWP = (idx + 1 < path.size())
                ? path.get(idx + 1).getPosition()
                : currentTarget.getPosition();

        // direction from current waypoint to next waypoint, with toroidal wrap handling
        double vdx = nextWP.getX() - waypointPos.getX();
        double vdy = nextWP.getY() - waypointPos.getY();
        if (Math.abs(vdx) > worldW / 2.0) vdx = vdx > 0 ? vdx - worldW : vdx + worldW;
        if (Math.abs(vdy) > worldH / 2.0) vdy = vdy > 0 ? vdy - worldH : vdy + worldH;

        Vector2D velocity = new Vector2D(vdx / VELOCITY_COEF, vdy / VELOCITY_COEF);
        return new MoveAction(space, currentPos, waypointPos, velocity);
    }

    /**
     * runs bfs from the nearest vertex to 'from' to the nearest vertex to 'to'.
     * if bfs fails (path is null), it rebuilds the graph and tries one more time
     * in case the old graph was stale.
     */
    private List<SearchVertex> planPath(Toroidal2DPhysics space, Position from, Position to) {
        SearchVertex start = graph.findNearestVertex(from);
        SearchVertex goal  = graph.findNearestVertex(to);

        if (start == null || goal == null) return null;

        List<SearchVertex> path = graph.bfs(start, goal);

        if (path == null) {
            // graph might be outdated, rebuild and try once more
            graph = new SearchGraph(space);
            start = graph.findNearestVertex(from);
            goal  = graph.findNearestVertex(to);
            if (start != null && goal != null) {
                path = graph.bfs(start, goal);
            }
        }
        return path;
    }

    /**
     * runs after all ships have moved each tick. does two cleanup tasks:
     * 1. removes collected/dead beacons from the claimed map so new ones can be targeted
     * 2. if a ship died this tick, clears all its state so it replans immediately on respawn
     *    instead of trying to follow some stale path from its old position
     */
    @Override
    public void getMovementEnd(Toroidal2DPhysics space,
            Set<AbstractActionableObject> actionableObjects) {

        // drop claims on beacons that got collected or disappeared
        claimedBeacons.entrySet().removeIf(entry -> {
            AbstractObject obj = space.getObjectById(entry.getKey());
            return obj == null || !obj.isAlive();
        });

        // if any of our ships died, wipe their state so they start fresh on respawn
        for (AbstractActionableObject obj : actionableObjects) {
            if (obj instanceof Ship) {
                Ship ship = (Ship) obj;
                if (!ship.isAlive()) {
                    UUID id = ship.getId();
                    AbstractObject target = shipTargets.get(id);
                    if (target != null) {
                        claimedBeacons.remove(target.getId());
                    }
                    shipTargets.put(id, null);
                    shipPaths.put(id, null);
                    shipPathIndices.put(id, 0);
                    shipStuckTicks.put(id, 0);
                }
            }
        }
    }

    /**
     * finds the closest beacon that isnt already claimed by one of our other ships.
     * uses toroidal distance so it works correctly near the world edges.
     */
    private Beacon findNearestFreeBeacon(Toroidal2DPhysics space, Ship ship) {
        Beacon best = null;
        double bestDist = Double.MAX_VALUE;
        for (Beacon b : space.getBeacons()) {
            if (claimedBeacons.containsKey(b.getId())) continue;
            double d = space.findShortestDistance(ship.getPosition(), b.getPosition());
            if (d < bestDist) {
                bestDist = d;
                best = b;
            }
        }
        return best;
    }

    /**
     * draws debug graphics every tick so we can see whats going on:
     * - white grid lines showing the cell boundaries
     * - cyan dots at each passable vertex in the graph
     * - yellow lines showing the bfs path the ship is currently following
     */
    @Override
    public Set<SpacewarGraphics> getGraphics() {
        Set<SpacewarGraphics> graphics = new HashSet<>();
        if (graph == null) return graphics;

        double cellW  = graph.getCellWidth();
        double cellH  = graph.getCellHeight();
        double worldW = cellW * SearchGraph.GRID_COLS;
        double worldH = cellH * SearchGraph.GRID_ROWS;

        // vertical grid lines
        for (int col = 0; col <= SearchGraph.GRID_COLS; col++) {
            Position start = new Position(col * cellW, 0);
            LineGraphics line = new LineGraphics(start, new Vector2D(0, worldH));
            line.setLineColor(Color.WHITE);
            line.setStrokeWidth(1f);
            graphics.add(line);
        }
        // horizontal grid lines
        for (int row = 0; row <= SearchGraph.GRID_ROWS; row++) {
            Position start = new Position(0, row * cellH);
            LineGraphics line = new LineGraphics(start, new Vector2D(worldW, 0));
            line.setLineColor(Color.WHITE);
            line.setStrokeWidth(1f);
            graphics.add(line);
        }

        // small cyan dot at every passable vertex
        for (SearchVertex v : graph.getVertices()) {
            graphics.add(new CircleGraphics(6, Color.CYAN, v.getPosition()));
        }

        // draw the remaining bfs path for each ship in yellow
        for (Map.Entry<UUID, List<SearchVertex>> entry : shipPaths.entrySet()) {
            List<SearchVertex> path = entry.getValue();
            if (path == null || path.size() < 2) continue;

            int startIdx = shipPathIndices.getOrDefault(entry.getKey(), 0);

            for (int i = startIdx; i < path.size() - 1; i++) {
                Position p1 = path.get(i).getPosition();
                Position p2 = path.get(i + 1).getPosition();

                // handle toroidal wrap so lines dont go across the whole screen
                double dx = p2.getX() - p1.getX();
                double dy = p2.getY() - p1.getY();
                if (Math.abs(dx) > cellW * 1.5) dx = dx > 0 ? dx - worldW : dx + worldW;
                if (Math.abs(dy) > cellH * 1.5) dy = dy > 0 ? dy - worldH : dy + worldH;

                LineGraphics line = new LineGraphics(p1, new Vector2D(dx, dy));
                line.setLineColor(Color.YELLOW);
                line.setStrokeWidth(3f);
                graphics.add(line);
            }
        }

        return graphics;
    }

    // we dont buy anything, just focus on collecting beacons
    @Override
    public Map<UUID, PurchaseTypes> getTeamPurchases(Toroidal2DPhysics space,
            Set<AbstractActionableObject> actionableObjects,
            ResourcePile resourcesAvailable,
            PurchaseCosts purchaseCosts) {
        return new HashMap<>();
    }

    // no powerups needed for this project
    @Override
    public Map<UUID, SpaceSettlersPowerupEnum> getPowerups(Toroidal2DPhysics space,
            Set<AbstractActionableObject> actionableObjects) {
        return new HashMap<>();
    }

    // not used for project 1
    @Override
    public Map<UUID, AbstractGameAgent> getGameSearch(Toroidal2DPhysics space,
            Set<AbstractActionableObject> actionableObjects) {
        return null;
    }

    @Override
    public void shutDown(Toroidal2DPhysics space) {
        // nothing to clean up
    }
}
