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
import spacesettlers.graphics.RectangleGraphics;
import spacesettlers.graphics.SpacewarGraphics;
import spacesettlers.objects.AbstractActionableObject;
import spacesettlers.objects.AbstractObject;
import spacesettlers.objects.Asteroid;
import spacesettlers.objects.Base;
import spacesettlers.objects.Beacon;
import spacesettlers.objects.Ship;
import spacesettlers.objects.powerups.SpaceSettlersPowerupEnum;
import spacesettlers.objects.resources.ResourcePile;
import spacesettlers.simulator.Toroidal2DPhysics;
import spacesettlers.utilities.Position;
import spacesettlers.utilities.Vector2D;

/**
 * main agent class that controls the ship using a* to navigate around the world.
 * it builds a grid graph, runs a* to find optimal paths, and follows waypoints
 * using moveaction. targets mineable asteroids for resources, beacons for energy,
 * and returns to base to deposit resources when carrying enough.
 */
public class PrathamTeamClient extends TeamClient {

    // per-ship state maps, keyed by ship uuid

    // what each ship is currently going after (asteroid, beacon, or base)
    private Map<UUID, AbstractObject> shipTargets;

    // whether the ship is currently heading to base to drop off resources
    private Map<UUID, Boolean> shipAimingForBase;

    // the a* path the ship is currently following (list of vertices from start to goal)
    private Map<UUID, List<SearchVertex>> shipPaths;

    // which waypoint in the path the ship is heading to next
    private Map<UUID, Integer> shipPathIndices;

    // how many ticks the ship has been stuck at the same waypoint without moving forward
    private Map<UUID, Integer> shipStuckTicks;

    // tracks how many ticks since we last replanned for each ship.
    // the rubric says we cant replan every tick, so we enforce a minimum gap
    private Map<UUID, Integer> shipReplanCooldowns;

    // tracks which targets are already claimed by a ship so we dont send two ships to the same one
    private Map<UUID, UUID> claimedTargets;

    // the navigation graph shared by all ships, gets rebuilt if a* cant find a path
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

    // minimum number of ticks between replans. the rubric requires >= 10 ticks
    // between plans, so we use 15 to be safe
    private static final int REPLAN_COOLDOWN = 15;

    // if the ships energy drops below this, forget whatever were doing and go
    // get a beacon before we die. 2000 gives enough time to reach one
    private static final double LOW_ENERGY_THRESHOLD = 2000;

    // once the ship is carrying this many total resources, head to base to
    // deposit them so they count toward our score
    private static final int RESOURCE_THRESHOLD = 500;

    /**
     * runs once when the game starts. sets up all the maps and builds the initial
     * navigation graph from the current world state.
     */
    @Override
    public void initialize(Toroidal2DPhysics space) {
        shipTargets         = new HashMap<>();
        shipAimingForBase   = new HashMap<>();
        shipPaths           = new HashMap<>();
        shipPathIndices     = new HashMap<>();
        shipStuckTicks      = new HashMap<>();
        shipReplanCooldowns = new HashMap<>();
        claimedTargets      = new HashMap<>();
        graph = new SearchGraph(space);
    }

    /**
     * called every tick. loops through all our ships and bases and picks an action
     * for each one. ships get the a* pathfinding logic, bases just do nothing.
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
     * the main decision logic for a single ship each tick. picks a target based
     * on priority: 
     * (1) beacon if energy is low, 
     * (2) base if carrying resources,
     * (3) nearest mineable asteroid otherwise. plans an a* path and follows
     * waypoints using moveaction, switching to movetoobjectaction on the last leg.
     */
    private AbstractAction decideAction(Toroidal2DPhysics space, Ship ship) {
        UUID id = ship.getId();

        // first time seeing this ship, set up its entries in all the maps
        shipPaths.putIfAbsent(id, null);
        shipPathIndices.putIfAbsent(id, 0);
        shipTargets.putIfAbsent(id, null);
        shipAimingForBase.putIfAbsent(id, false);
        shipStuckTicks.putIfAbsent(id, 0);
        shipReplanCooldowns.putIfAbsent(id, 0);

        // tick the replan cooldown counter up each tick
        shipReplanCooldowns.put(id, shipReplanCooldowns.get(id) + 1);

        AbstractObject currentTarget = shipTargets.get(id);
        boolean aimingForBase = shipAimingForBase.get(id);

        // check if we need a new target
        boolean retarget = false;

        if (currentTarget == null) {
            retarget = true;
        } else {
            // query the live object because our stored reference is a stale clone
            AbstractObject liveTarget = space.getObjectById(currentTarget.getId());
            if (liveTarget == null || !liveTarget.isAlive()) {
                retarget = true;
            }
        }

        // if we just delivered resources to base, pick a new target
        if (aimingForBase && ship.getResources().getTotal() == 0) {
            retarget = true;
            shipAimingForBase.put(id, false);
            aimingForBase = false;
        }

        // emergency: if energy is low and were not already going for a beacon, switch
        if (ship.getEnergy() < LOW_ENERGY_THRESHOLD && !retarget) {
            if (!(currentTarget instanceof Beacon)) {
                retarget = true;
            }
        }

        // if were carrying enough resources and not already heading to base, go deposit
        if (ship.getResources().getTotal() > RESOURCE_THRESHOLD && !aimingForBase && !retarget) {
            retarget = true;
        }

        // pick a new target and plan a fresh a* path
        if (retarget) {
            // let go of whatever we were chasing before
            if (currentTarget != null) {
                claimedTargets.remove(currentTarget.getId());
            }

            currentTarget = chooseTarget(space, ship);

            if (currentTarget == null) {
                shipTargets.put(id, null);
                return new DoNothingAction();
            }

            claimedTargets.put(currentTarget.getId(), id);
            shipTargets.put(id, currentTarget);

            List<SearchVertex> newPath = planPath(space, ship.getPosition(), currentTarget.getPosition());
            shipPaths.put(id, newPath);
            shipPathIndices.put(id, 0);
            shipStuckTicks.put(id, 0);
        }

        // follow the a* path
        List<SearchVertex> path = shipPaths.get(id);

        // if a* couldnt find a path, just go straight for the target
        if (path == null || path.isEmpty()) {
            AbstractObject liveObj = space.getObjectById(currentTarget.getId());
            if (liveObj != null) {
                return new MoveToObjectAction(space, ship.getPosition(), liveObj);
            }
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
            shipStuckTicks.put(id, shipStuckTicks.get(id) + 1);
        }

        // check if we need to replan, but only if the cooldown has passed.
        // we replan when: (1) ship is stuck for too long, or (2) an obstacle
        // has drifted into our planned path. both mean the current path is bad.
        boolean needsReplan = false;
        if (shipStuckTicks.get(id) >= STUCK_THRESHOLD) {
            needsReplan = true;
        } else if (graph.isPathBlocked(space, path, idx)) {
            needsReplan = true;
        }

        if (needsReplan && shipReplanCooldowns.get(id) >= REPLAN_COOLDOWN) {
            // get the live target position since it may have moved
            AbstractObject liveTarget = space.getObjectById(currentTarget.getId());
            Position targetPos = (liveTarget != null) ? liveTarget.getPosition() : currentTarget.getPosition();

            graph = new SearchGraph(space);
            List<SearchVertex> freshPath = planPath(space, ship.getPosition(), targetPos);
            shipPaths.put(id, freshPath);
            shipPathIndices.put(id, 0);
            shipStuckTicks.put(id, 0);
            shipReplanCooldowns.put(id, 0);

            // update path and let the normal path-following code below handle movement
            // instead of jumping straight at the target for a tick
            path = freshPath;
            idx = 0;
        }

        // on the last waypoint, switch to movetoobjectaction to dock with the target.
        // use the live object so we track its current position, not where it was
        // when we first picked it as a target
        if (idx >= path.size() - 1) {
            AbstractObject liveObj = space.getObjectById(currentTarget.getId());
            if (liveObj != null) {
                return new MoveToObjectAction(space, ship.getPosition(), liveObj);
            }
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
     * runs a* from the nearest vertex to 'from' to the nearest vertex to 'to'.
     * if a* fails (path is null), it rebuilds the graph and tries one more time
     * in case the old graph was stale.
     */
    private List<SearchVertex> planPath(Toroidal2DPhysics space, Position from, Position to) {
        SearchVertex start = graph.findNearestVertex(from);
        SearchVertex goal  = graph.findNearestVertex(to);

        if (start == null || goal == null) return null;

        List<SearchVertex> path = graph.astar(start, goal);

        if (path == null) {
            // graph might be outdated, rebuild and try once more
            graph = new SearchGraph(space);
            start = graph.findNearestVertex(from);
            goal  = graph.findNearestVertex(to);
            if (start != null && goal != null) {
                path = graph.astar(start, goal);
            }
        }
        return path;
    }

    /**
     * runs after all ships have moved each tick. does two cleanup tasks:
     * 1. removes collected/dead targets from the claimed map so they can be retargeted
     * 2. if a ship died this tick, clears all its state so it replans on respawn
     */
    @Override
    public void getMovementEnd(Toroidal2DPhysics space,
            Set<AbstractActionableObject> actionableObjects) {

        // drop claims on targets that got collected or disappeared
        claimedTargets.entrySet().removeIf(entry -> {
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
                        claimedTargets.remove(target.getId());
                    }
                    shipTargets.put(id, null);
                    shipAimingForBase.put(id, false);
                    shipPaths.put(id, null);
                    shipPathIndices.put(id, 0);
                    shipStuckTicks.put(id, 0);
                    shipReplanCooldowns.put(id, 0);
                }
            }
        }
    }

    /**
     * picks the best target for the ship based on its current state:
     * 1. if energy is low, go for the nearest beacon to recharge
     * 2. if carrying enough resources, go to our nearest base to deposit them
     * 3. otherwise go for the nearest mineable asteroid to collect resources
     * 4. if no asteroids around, fall back to beacons for points
     */
    private AbstractObject chooseTarget(Toroidal2DPhysics space, Ship ship) {
        UUID id = ship.getId();

        // priority 1: low energy, get a beacon before we die
        if (ship.getEnergy() < LOW_ENERGY_THRESHOLD) {
            shipAimingForBase.put(id, false);
            return findNearest(space, ship, space.getBeacons());
        }

        // priority 2: carrying resources, go to base to deposit
        if (ship.getResources().getTotal() > RESOURCE_THRESHOLD) {
            shipAimingForBase.put(id, true);
            return findNearestFriendlyBase(space, ship);
        }

        // priority 3: go for the nearest mineable asteroid
        shipAimingForBase.put(id, false);
        AbstractObject bestAsteroid = findNearestMineableAsteroid(space, ship);
        if (bestAsteroid != null) {
            return bestAsteroid;
        }

        // fallback: no asteroids, just grab a beacon for points
        return findNearest(space, ship, space.getBeacons());
    }

    /**
     * finds the nearest mineable asteroid that isnt already claimed by another
     * ship on our team. mineable asteroids give us resources and count toward
     * our coop score when collected.
     */
    private AbstractObject findNearestMineableAsteroid(Toroidal2DPhysics space, Ship ship) {
        AbstractObject best = null;
        double bestDist = Double.MAX_VALUE;

        for (Asteroid a : space.getAsteroids()) {
            if (!a.isMineable()) continue;
            if (claimedTargets.containsKey(a.getId())) continue;

            double d = space.findShortestDistance(ship.getPosition(), a.getPosition());
            if (d < bestDist) {
                bestDist = d;
                best = a;
            }
        }
        return best;
    }

    /**
     * finds our teams nearest base. we need to go here to deposit resources
     * so they count toward the score.
     */
    private AbstractObject findNearestFriendlyBase(Toroidal2DPhysics space, Ship ship) {
        AbstractObject best = null;
        double bestDist = Double.MAX_VALUE;

        for (Base base : space.getBases()) {
            if (!base.getTeamName().equals(ship.getTeamName())) continue;

            double d = space.findShortestDistance(ship.getPosition(), base.getPosition());
            if (d < bestDist) {
                bestDist = d;
                best = base;
            }
        }
        return best;
    }

    /**
     * helper that finds the nearest object from a set that isnt already
     * claimed by one of our other ships.
     */
    private <T extends AbstractObject> AbstractObject findNearest(
            Toroidal2DPhysics space, Ship ship, Set<T> objects) {
        AbstractObject best = null;
        double bestDist = Double.MAX_VALUE;

        for (T obj : objects) {
            if (claimedTargets.containsKey(obj.getId())) continue;
            double d = space.findShortestDistance(ship.getPosition(), obj.getPosition());
            if (d < bestDist) {
                bestDist = d;
                best = obj;
            }
        }
        return best;
    }

    /**
     * draws debug graphics every tick so we can see the graph and pathfinding:
     * - white grid lines showing the cell boundaries
     * - red filled rectangles for blocked cells (obstacles in the graph)
     * - cyan dots at each passable vertex in the graph
     * - yellow lines showing the a* path the ship is currently following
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

        // red filled rectangles for blocked cells so you can see where obstacles are
        Color blockedColor = new Color(255, 0, 0, 80);
        for (Position p : graph.getBlockedCells()) {
            RectangleGraphics rect = new RectangleGraphics(
                    (int) cellW, (int) cellH, blockedColor, p);
            rect.setFill(true);
            graphics.add(rect);
        }

        // small cyan dot at every passable vertex
        for (SearchVertex v : graph.getVertices()) {
            graphics.add(new CircleGraphics(6, Color.CYAN, v.getPosition()));
        }

        // draw the remaining a* path for each ship in yellow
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

    // we dont buy anything for now, just focus on collecting resources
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

    // not used for this project
    @Override
    public Map<UUID, AbstractGameAgent> getGameSearch(Toroidal2DPhysics space,
            Set<AbstractActionableObject> actionableObjects) {
        return null;
    }

    // called when the game ends, nothing to clean up
    @Override
    public void shutDown(Toroidal2DPhysics space) {
    }
}
