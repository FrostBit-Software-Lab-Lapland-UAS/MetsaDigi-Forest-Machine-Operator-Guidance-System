package fi.lapinamk.metsadigi.path_assistant.util;

/**
 * Distance helpers shared by the GNSS pipeline.
 *
 * <p>Each method only computes a distance in metres; callers decide the
 * threshold and whether "near" or "far" is the case they care about.
 */
public final class GeoDistance {

    private static final double EARTH_RADIUS_METERS = 6_371_000.0;

    private GeoDistance() {
    }

    /**
     * Euclidean distance in metres between two planar points {@code [x, y]}
     * already expressed in metres (e.g. UTM map coordinates).
     */
    public static double planarMeters(double[] a, double[] b) {
        double dx = b[0] - a[0];
        double dy = b[1] - a[1];
        return Math.sqrt((dx * dx) + (dy * dy));
    }

    /**
     * Distance in metres between two {@code [latitude, longitude]} points in
     * degrees, using the equirectangular approximation. Accurate to well below
     * a metre over the short distances used here.
     */
    public static double latLonMeters(double[] a, double[] b) {
        double dLat = Math.toRadians(b[0] - a[0]);
        double dLon = Math.toRadians(b[1] - a[1]);
        double meanLat = Math.toRadians((a[0] + b[0]) / 2.0);
        double x = dLon * Math.cos(meanLat);
        return Math.sqrt((dLat * dLat) + (x * x)) * EARTH_RADIUS_METERS;
    }
}
