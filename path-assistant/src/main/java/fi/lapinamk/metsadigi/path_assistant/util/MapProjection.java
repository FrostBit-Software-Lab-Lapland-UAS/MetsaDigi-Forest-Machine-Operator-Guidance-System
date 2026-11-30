package fi.lapinamk.metsadigi.path_assistant.util;

/**
 * Shared WGS84 -> map-frame projection for the GNSS pipeline.
 *
 * <p>Every producer that publishes into the RViz {@code map} frame (vehicle
 * path, boundary polygons, ...) must use this class so they all share one
 * datum origin and one UTM implementation and can never drift apart.
 *
 * <p>The datum and the UTM maths are ported 1:1 from the C++
 * {@code GpsMapOdomTfNode} (sbg_utm.cpp). The datum below MUST stay in sync
 * with {@code datum_lat}/{@code datum_lon} declared there and in
 * {@code run.launch.py}.
 */
public final class MapProjection {

    // Map frame origin — must match datum_lat/datum_lon in GpsMapOdomTfNode.
    public static final double DATUM_LAT = 66.480397;
    public static final double DATUM_LON = 25.720337;

    // Pre-compute the datum UTM origin once — same subtraction as the C++ node.
    private static final double[] DATUM_UTM     = latLonToUtm(DATUM_LAT, DATUM_LON);
    private static final double   DATUM_EASTING  = DATUM_UTM[0];
    private static final double   DATUM_NORTHING = DATUM_UTM[1];

    private MapProjection() {
    }

    /**
     * Converts WGS84 lat/lon (degrees) to map-frame metres {@code [x, y]}.
     * Matches the C++ GpsMapOdomTfNode exactly:
     * <pre>
     *   x = utm_easting  - datum_easting
     *   y = utm_northing - datum_northing
     * </pre>
     */
    public static double[] latLonToMap(double lat, double lon) {
        double[] utm = latLonToUtm(lat, lon);
        return new double[]{utm[0] - DATUM_EASTING, utm[1] - DATUM_NORTHING};
    }

    public static double datumEasting() {
        return DATUM_EASTING;
    }

    public static double datumNorthing() {
        return DATUM_NORTHING;
    }

    // ---------------------------------------------------------------------------
    // UTM conversion — ported 1:1 from sbg_utm.cpp / GpsMapOdomTfNode.cpp
    // Returns [easting, northing] in metres.
    // ---------------------------------------------------------------------------
    private static int utmZoneNumber(double lat, double lon) {
        double lonTemp = (lon + 180) - (int) ((lon + 180) / 360) * 360 - 180;
        int zone = (int) ((lonTemp + 180) / 6) + 1;
        if (lat >= 56.0 && lat < 64.0 && lonTemp >= 3.0 && lonTemp < 12.0) zone = 32;
        if (lat >= 72.0 && lat < 84.0) {
            if      (lonTemp <  9.0) zone = 31;
            else if (lonTemp < 21.0) zone = 33;
            else if (lonTemp < 33.0) zone = 35;
            else if (lonTemp < 42.0) zone = 37;
        }
        return zone;
    }

    public static double[] latLonToUtm(double lat, double lon) {
        final double WGS84_A  = 6378137.0;
        final double WGS84_E  = 0.0818191908;
        final double UTM_K0   = 0.9996;
        final double UTM_E2   = WGS84_E * WGS84_E;

        int    zone      = utmZoneNumber(lat, lon);
        double lonOrigin = (zone - 1) * 6 - 180 + 3;

        double lonTemp   = (lon + 180) - (int) ((lon + 180) / 360) * 360 - 180;
        double latRad    = Math.toRadians(lat);
        double lonRad    = Math.toRadians(lonTemp);
        double lonOrRad  = Math.toRadians(lonOrigin);

        double ecc2 = UTM_E2 / (1 - UTM_E2);
        double N    = WGS84_A / Math.sqrt(1 - UTM_E2 * Math.sin(latRad) * Math.sin(latRad));
        double T    = Math.tan(latRad) * Math.tan(latRad);
        double C    = ecc2 * Math.cos(latRad) * Math.cos(latRad);
        double A    = Math.cos(latRad) * (lonRad - lonOrRad);
        double M    = WGS84_A * (
                (1 - UTM_E2/4 - 3*UTM_E2*UTM_E2/64    - 5*UTM_E2*UTM_E2*UTM_E2/256)   * latRad
                        - (3*UTM_E2/8   + 3*UTM_E2*UTM_E2/32    + 45*UTM_E2*UTM_E2*UTM_E2/1024) * Math.sin(2*latRad)
                        +                (15*UTM_E2*UTM_E2/256   + 45*UTM_E2*UTM_E2*UTM_E2/1024) * Math.sin(4*latRad)
                        -                (35*UTM_E2*UTM_E2*UTM_E2/3072)                           * Math.sin(6*latRad));

        double easting  = UTM_K0 * N * (A + (1-T+C)*Math.pow(A,3)/6
                + (5-18*T+T*T+72*C-58*ecc2)*Math.pow(A,5)/120) + 500000.0;
        double northing = UTM_K0 * (M + N*Math.tan(latRad)*(A*A/2
                + (5-T+9*C+4*C*C)*Math.pow(A,4)/24
                + (61-58*T+T*T+600*C-330*ecc2)*Math.pow(A,6)/720));
        if (lat < 0) northing += 10000000.0;

        return new double[]{easting, northing};
    }
}
