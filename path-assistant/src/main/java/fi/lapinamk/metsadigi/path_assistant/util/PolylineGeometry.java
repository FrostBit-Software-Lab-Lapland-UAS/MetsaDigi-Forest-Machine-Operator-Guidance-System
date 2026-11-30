package fi.lapinamk.metsadigi.path_assistant.util;

import java.util.List;

/**
 * Point-to-polyline geometry in the map frame.
 *
 * <p>All coordinates are map-frame {@code [x, y]} in metres (see
 * {@link MapProjection}), so plain Euclidean maths applies. A corridor's track
 * is a polyline through its recorded GNSS points, and the point on it closest
 * to the machine almost always lies between two recorded points rather than on
 * one of them.
 */
public final class PolylineGeometry {

    // Segments shorter than a micrometre are treated as a single point.
    private static final double MIN_SEGMENT_LENGTH_SQ = 1e-12;

    /**
     * @param point          map-frame [x, y]; generally between two vertices
     * @param distanceMeters straight-line distance from the query position
     */
    public record ClosestPoint(double[] point, double distanceMeters) {
    }

    private PolylineGeometry() {
    }

    /**
     * Closest point on {@code track} to {@code position}.
     *
     * @param track consecutive map-frame vertices in order; a single vertex is
     *              measured as a point, and repeated vertices are tolerated
     * @return {@code null} when the track has no vertices
     */
    public static ClosestPoint closestPointOnPolyline(double[] position, List<double[]> track) {
        if (track == null || track.isEmpty()) {
            return null;
        }
        double[] first = track.getFirst();
        double[] best = {first[0], first[1]}; // copy so callers can't mutate the track through us
        double bestMeters = GeoDistance.planarMeters(position, best);

        for (int i = 1; i < track.size(); i++) {
            double[] candidate = closestPointOnSegment(position, track.get(i - 1), track.get(i));
            double meters = GeoDistance.planarMeters(position, candidate);
            if (meters < bestMeters) {
                bestMeters = meters;
                best = candidate;
            }
        }
        return new ClosestPoint(best, bestMeters);
    }

    /**
     * Closest point on the segment {@code a}-{@code b} to {@code position}: the
     * projection parameter clamped to [0, 1]. A zero-length segment returns a
     * copy of {@code a} rather than dividing by zero.
     */
    public static double[] closestPointOnSegment(double[] position, double[] a, double[] b) {
        double dx = b[0] - a[0];
        double dy = b[1] - a[1];
        double lengthSq = (dx * dx) + (dy * dy);
        if (lengthSq < MIN_SEGMENT_LENGTH_SQ) {
            return new double[]{a[0], a[1]};
        }
        double t = (((position[0] - a[0]) * dx) + ((position[1] - a[1]) * dy)) / lengthSq;
        t = Math.clamp(t, 0.0, 1.0); // clamp keeps the result on the segment, not its infinite line
        return new double[]{a[0] + (t * dx), a[1] + (t * dy)};
    }
}
