package fi.lapinamk.metsadigi.path_assistant.util;

import fi.lapinamk.metsadigi.path_assistant.util.PolylineGeometry.ClosestPoint;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Map-frame metres throughout, so every expectation is exact.
 */
class PolylineGeometryTest {

    private static final double EPS = 1e-9;

    @Test
    void projectsOntoTheSegmentBetweenVertices() {
        // The whole point of the refactor: both vertices are ~51 m away, the line is 10 m away.
        List<double[]> track = List.of(new double[]{0, 0}, new double[]{0, 100});

        ClosestPoint closest = PolylineGeometry.closestPointOnPolyline(new double[]{10, 50}, track);

        assertEquals(0.0, closest.point()[0], EPS);
        assertEquals(50.0, closest.point()[1], EPS);
        assertEquals(10.0, closest.distanceMeters(), EPS);
    }

    @Test
    void clampsBeforeTheFirstVertex() {
        List<double[]> track = List.of(new double[]{0, 0}, new double[]{0, 100});

        ClosestPoint closest = PolylineGeometry.closestPointOnPolyline(new double[]{10, -20}, track);

        assertEquals(0.0, closest.point()[0], EPS);
        assertEquals(0.0, closest.point()[1], EPS);
        assertEquals(Math.sqrt(500), closest.distanceMeters(), EPS);
    }

    @Test
    void clampsAfterTheLastVertex() {
        List<double[]> track = List.of(new double[]{0, 0}, new double[]{0, 100});

        ClosestPoint closest = PolylineGeometry.closestPointOnPolyline(new double[]{0, 150}, track);

        assertEquals(100.0, closest.point()[1], EPS);
        assertEquals(50.0, closest.distanceMeters(), EPS);
    }

    @Test
    void picksTheNearestOfSeveralSegments() {
        List<double[]> lShaped = List.of(
                new double[]{0, 0}, new double[]{0, 100}, new double[]{100, 100});

        ClosestPoint closest = PolylineGeometry.closestPointOnPolyline(new double[]{50, 90}, lShaped);

        assertEquals(50.0, closest.point()[0], EPS);
        assertEquals(100.0, closest.point()[1], EPS);
        assertEquals(10.0, closest.distanceMeters(), EPS);
    }

    @Test
    void treatsASingleVertexTrackAsAPoint() {
        ClosestPoint closest = PolylineGeometry.closestPointOnPolyline(
                new double[]{5, 0}, List.of(new double[]{5, 5}));

        assertEquals(5.0, closest.point()[0], EPS);
        assertEquals(5.0, closest.point()[1], EPS);
        assertEquals(5.0, closest.distanceMeters(), EPS);
    }

    @Test
    void handlesDuplicateConsecutiveVertices() {
        List<double[]> track = List.of(
                new double[]{0, 0}, new double[]{0, 0}, new double[]{0, 100});

        ClosestPoint closest = PolylineGeometry.closestPointOnPolyline(new double[]{10, 50}, track);

        assertFalse(Double.isNaN(closest.distanceMeters()), "zero-length segment must not divide by zero");
        assertEquals(10.0, closest.distanceMeters(), EPS);
    }

    @Test
    void returnsNullForAnEmptyOrMissingTrack() {
        assertNull(PolylineGeometry.closestPointOnPolyline(new double[]{0, 0}, List.of()));
        assertNull(PolylineGeometry.closestPointOnPolyline(new double[]{0, 0}, null));
    }

    @Test
    void returnsZeroWhenThePositionLiesOnTheTrack() {
        List<double[]> track = List.of(new double[]{0, 0}, new double[]{0, 100});

        ClosestPoint closest = PolylineGeometry.closestPointOnPolyline(new double[]{0, 50}, track);

        assertEquals(0.0, closest.distanceMeters(), EPS);
        assertFalse(Double.isNaN(closest.distanceMeters()));
    }

    @Test
    void doesNotAliasTheCallersVertexArray() {
        double[] vertex = {5, 5};
        List<double[]> track = List.of(vertex);

        ClosestPoint closest = PolylineGeometry.closestPointOnPolyline(new double[]{5, 0}, track);
        closest.point()[0] = 999.0;

        assertEquals(5.0, vertex[0], EPS, "the track's own vertex must not be modified");
    }
}
