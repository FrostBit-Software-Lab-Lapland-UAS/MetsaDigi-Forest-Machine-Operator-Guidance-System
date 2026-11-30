package fi.lapinamk.metsadigi.path_assistant.service;

import fi.lapinamk.metsadigi.path_assistant.entity.Corridor;
import fi.lapinamk.metsadigi.path_assistant.entity.GnssCoordinate;
import fi.lapinamk.metsadigi.path_assistant.repository.CorridorRepository;
import fi.lapinamk.metsadigi.path_assistant.util.MapProjection;
import fi.lapinamk.metsadigi.path_assistant.util.PolylineGeometry;
import fi.lapinamk.metsadigi.path_assistant.util.PolylineGeometry.ClosestPoint;
import org.springframework.stereotype.Service;
import org.springframework.transaction.annotation.Transactional;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Set;

/**
 * Finds the corridors nearest to the machine, by perpendicular distance to the
 * track each one recorded.
 *
 * <p>There is deliberately no notion of "left" and "right" here. A harvester
 * regularly drives perpendicular to the corridors to reach trees, so any side
 * assignment taken from its heading swaps around while it works. Distance to
 * the corridor itself does not care which way the machine is pointing.
 * Where a left/right split is wanted (the driver's HUD glasses), it is made
 * downstream from the live heading: see {@code data_analyzer/g1_hud_node}.
 */
@Service
public class CorridorProximityService {

    /** Corridors further away than this are not reported at all. */
    public static final double MAX_DISTANCE_METERS = 60.0;

    /** How many of the nearest corridors to report. */
    public static final int MAX_NEARBY_CORRIDORS = 3;

    /**
     * One corridor near the machine.
     *
     * <p>The arrays are not copied on the way out; callers must treat them as
     * read-only. Being a record with array components, this also inherits
     * identity {@code equals} and must not be compared with {@code assertEquals}.
     *
     * @param corridor       the finalized corridor
     * @param track          its recorded track, map-frame [x, y] in ros_stamp order
     * @param closestPoint   map-frame [x, y] of the closest point on that track,
     *                       usually between two recorded points rather than on one
     * @param distanceMeters perpendicular distance from the machine to the track
     */
    public record NearbyCorridor(Corridor corridor, List<double[]> track,
                                 double[] closestPoint, double distanceMeters) {
    }

    private final CorridorRepository corridorRepository;

    public CorridorProximityService(CorridorRepository corridorRepository) {
        this.corridorRepository = corridorRepository;
    }

    /**
     * The nearest corridors to the given position, nearest first, at most
     * {@link #MAX_NEARBY_CORRIDORS} and none further than
     * {@link #MAX_DISTANCE_METERS}. Never null; empty when nothing is in range.
     *
     * <p>This walks every finalized corridor's full track on every call. If that
     * ever becomes too slow as a stand grows, the next step is a bounding-box
     * prefilter on gnss_coordinate (points are ~1 m apart, so a box around the
     * machine is effectively exact and makes the cost independent of stand
     * size), and only then an in-memory cache of projected tracks.
     *
     * @param currentLatLon current position {@code [latitude, longitude]} in degrees
     */
    @Transactional(readOnly = true)
    public List<NearbyCorridor> findNearbyCorridors(double[] currentLatLon) {
        double[] position = MapProjection.latLonToMap(currentLatLon[0], currentLatLon[1]);

        List<NearbyCorridor> candidates = new ArrayList<>();
        for (Corridor corridor : corridorRepository.findFinalizedWithCoordinates()) {
            if (corridor.getEndPoint() == null) {
                continue; // still being recorded; the query filters these too
            }
            List<double[]> track = projectTrack(corridor);
            ClosestPoint closest = PolylineGeometry.closestPointOnPolyline(position, track);
            if (closest == null || closest.distanceMeters() > MAX_DISTANCE_METERS) {
                continue;
            }
            candidates.add(new NearbyCorridor(corridor, track, closest.point(), closest.distanceMeters()));
        }

        candidates.sort(Comparator.comparingDouble(NearbyCorridor::distanceMeters));
        return List.copyOf(candidates.subList(0, Math.min(candidates.size(), MAX_NEARBY_CORRIDORS)));
    }

    /** The corridor's points in recording order, projected to the map frame. */
    private static List<double[]> projectTrack(Corridor corridor) {
        Set<GnssCoordinate> points = corridor.getGnssCoordinates();
        if (points == null) {
            return List.of();
        }
        return points.stream()
                .sorted(Comparator.comparing(GnssCoordinate::getRosStamp))
                .map(p -> MapProjection.latLonToMap(p.getLatitude(), p.getLongitude()))
                .toList();
    }

}
