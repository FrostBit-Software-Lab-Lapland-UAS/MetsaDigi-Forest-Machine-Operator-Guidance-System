package fi.lapinamk.metsadigi.path_assistant.service;

import fi.lapinamk.metsadigi.path_assistant.entity.Corridor;
import fi.lapinamk.metsadigi.path_assistant.entity.GnssCoordinate;
import fi.lapinamk.metsadigi.path_assistant.entity.Vehicle;
import fi.lapinamk.metsadigi.path_assistant.repository.CorridorRepository;
import fi.lapinamk.metsadigi.path_assistant.service.CorridorProximityService.NearbyCorridor;
import fi.lapinamk.metsadigi.path_assistant.util.MapProjection;
import org.junit.jupiter.api.Test;
import sensor_msgs.msg.dds.NavSatFix;

import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

/**
 * Geometry around the datum (66.4804 N, 25.7203 E), where 0.001 degrees of
 * latitude is about 111.5 m and 0.001 degrees of longitude about 44.5 m. Test
 * corridors are north-south lines, so a longitude offset from the machine is
 * its perpendicular distance. Assertions allow 1 m, comfortably outside UTM's
 * ~0.04% scale error.
 */
class CorridorProximityServiceTest {

    private static final double METERS_10 = 0.00022460; // in degrees of longitude
    private static final double METERS_1 = METERS_10 / 10.0;

    private static final double MACHINE_LAT = 66.4801;
    private static final double MACHINE_LON = 25.7200;
    private static final double[] MACHINE = {MACHINE_LAT, MACHINE_LON};

    private static final Vehicle VEHICLE = new Vehicle("test", "test", "test", "test");

    private final CorridorRepository corridorRepository = mock(CorridorRepository.class);
    private final CorridorProximityService service = new CorridorProximityService(corridorRepository);

    private int nextStamp = 1;

    @Test
    void measuresDistanceToTheLineBetweenRecordedPoints() {
        // A 1.1 km corridor with only two recorded points, passing 10 m east of
        // the machine. Both recorded points are ~557 m away, the line is 10 m
        // away: measuring to the nearest recorded point would report ~557.
        Corridor corridor = corridor(
                point(66.4750, MACHINE_LON + METERS_10),
                point(66.4850, MACHINE_LON + METERS_10));
        when(corridorRepository.findFinalizedWithCoordinates()).thenReturn(List.of(corridor));

        List<NearbyCorridor> result = service.findNearbyCorridors(MACHINE);

        assertEquals(1, result.size());
        assertEquals(10.0, result.getFirst().distanceMeters(), 1.0);

        double[] expected = MapProjection.latLonToMap(MACHINE_LAT, MACHINE_LON + METERS_10);
        assertEquals(expected[0], result.getFirst().closestPoint()[0], 1.0);
        assertEquals(expected[1], result.getFirst().closestPoint()[1], 1.0);
    }

    @Test
    void prefersACorridorThatPassesCloseOverOneWhoseMidpointIsNearer() {
        // "passing" runs 10 m east but stretches 1.1 km north, so its midpoint is
        // ~550 m away. "decoy" is a short corridor whose midpoint sits 30 m away.
        // Ranking by midpoint puts decoy first; ranking by true distance does not.
        Corridor passing = corridor(
                point(66.4800, MACHINE_LON + METERS_10),
                point(66.4900, MACHINE_LON + METERS_10));
        Corridor decoy = corridor(
                point(66.48005, MACHINE_LON + (METERS_10 * 3)),
                point(66.48015, MACHINE_LON + (METERS_10 * 3)));
        when(corridorRepository.findFinalizedWithCoordinates()).thenReturn(List.of(decoy, passing));

        List<NearbyCorridor> result = service.findNearbyCorridors(MACHINE);

        assertSame(passing, result.get(0).corridor());
        assertEquals(10.0, result.get(0).distanceMeters(), 1.0);
        assertSame(decoy, result.get(1).corridor());
        assertEquals(30.0, result.get(1).distanceMeters(), 1.0);
    }

    @Test
    void sortsNearestFirst() {
        Corridor far = northSouthCorridorAt(METERS_10 * 2.5);
        Corridor near = northSouthCorridorAt(-METERS_10 * 0.5);
        Corridor middle = northSouthCorridorAt(METERS_10 * 1.5);
        when(corridorRepository.findFinalizedWithCoordinates()).thenReturn(List.of(far, near, middle));

        List<NearbyCorridor> result = service.findNearbyCorridors(MACHINE);

        assertSame(near, result.get(0).corridor());
        assertSame(middle, result.get(1).corridor());
        assertSame(far, result.get(2).corridor());
        assertTrue(result.get(0).distanceMeters() <= result.get(1).distanceMeters());
        assertTrue(result.get(1).distanceMeters() <= result.get(2).distanceMeters());
    }

    @Test
    void returnsAtMostThreeCorridors() {
        Corridor nearest = northSouthCorridorAt(METERS_10 * 0.5);
        Corridor second = northSouthCorridorAt(METERS_10);
        Corridor third = northSouthCorridorAt(METERS_10 * 1.5);
        when(corridorRepository.findFinalizedWithCoordinates()).thenReturn(List.of(
                northSouthCorridorAt(METERS_10 * 2.5),
                third,
                northSouthCorridorAt(METERS_10 * 2.0),
                nearest,
                second));

        List<NearbyCorridor> result = service.findNearbyCorridors(MACHINE);

        assertEquals(CorridorProximityService.MAX_NEARBY_CORRIDORS, result.size());
        assertSame(nearest, result.get(0).corridor());
        assertSame(second, result.get(1).corridor());
        assertSame(third, result.get(2).corridor());
    }

    @Test
    void dropsCorridorsBeyondFiftyMetres() {
        Corridor near = northSouthCorridorAt(METERS_10);
        Corridor beyondCap = northSouthCorridorAt(METERS_1 * 60);
        when(corridorRepository.findFinalizedWithCoordinates()).thenReturn(List.of(near, beyondCap));

        List<NearbyCorridor> result = service.findNearbyCorridors(MACHINE);

        assertEquals(1, result.size());
        assertSame(near, result.getFirst().corridor());
    }

    @Test
    void returnsEmptyListWhenEverythingIsTooFar() {
        when(corridorRepository.findFinalizedWithCoordinates())
                .thenReturn(List.of(northSouthCorridorAt(METERS_1 * 60)));

        assertTrue(service.findNearbyCorridors(MACHINE).isEmpty());
    }

    @Test
    void ignoresUnfinalizedCorridors() {
        Corridor recording = northSouthCorridorAt(METERS_1 * 2);
        recording.setEndPoint(null);
        Corridor finalized = northSouthCorridorAt(METERS_10 * 2);
        when(corridorRepository.findFinalizedWithCoordinates()).thenReturn(List.of(recording, finalized));

        List<NearbyCorridor> result = service.findNearbyCorridors(MACHINE);

        assertEquals(1, result.size());
        assertSame(finalized, result.getFirst().corridor());
    }

    @Test
    void skipsCorridorsWithoutCoordinates() {
        Corridor empty = new Corridor();
        empty.setGnssCoordinates(new LinkedHashSet<>());
        empty.setEndPoint(point(MACHINE_LAT, MACHINE_LON));

        Corridor nullPoints = new Corridor();
        nullPoints.setEndPoint(point(MACHINE_LAT, MACHINE_LON));

        Corridor valid = northSouthCorridorAt(METERS_10);
        when(corridorRepository.findFinalizedWithCoordinates())
                .thenReturn(List.of(empty, nullPoints, valid));

        List<NearbyCorridor> result = service.findNearbyCorridors(MACHINE);

        assertEquals(1, result.size());
        assertSame(valid, result.getFirst().corridor());
    }

    @Test
    void returnsEmptyListWhenNoCorridorsExist() {
        when(corridorRepository.findFinalizedWithCoordinates()).thenReturn(List.of());

        assertTrue(service.findNearbyCorridors(MACHINE).isEmpty());
    }

    @Test
    void returnsTheTrackInRosStampOrder() {
        // Inserted newest-first; the track must still come back in recording
        // order, since that is the polyline the band and the projection use.
        GnssCoordinate first = point(66.4800, MACHINE_LON + METERS_10);
        GnssCoordinate second = point(66.4805, MACHINE_LON + METERS_10);
        GnssCoordinate third = point(66.4810, MACHINE_LON + METERS_10);
        Corridor corridor = corridorOf(third, second, first);
        when(corridorRepository.findFinalizedWithCoordinates()).thenReturn(List.of(corridor));

        List<double[]> track = service.findNearbyCorridors(MACHINE).getFirst().track();

        assertEquals(3, track.size());
        assertTrue(track.get(0)[1] < track.get(1)[1], "track must run south to north");
        assertTrue(track.get(1)[1] < track.get(2)[1], "track must run south to north");
    }

    /** A two-point north-south corridor offset east of the machine by the given degrees of longitude. */
    private Corridor northSouthCorridorAt(double lonOffset) {
        return corridor(
                point(MACHINE_LAT - 0.0005, MACHINE_LON + lonOffset),
                point(MACHINE_LAT + 0.0005, MACHINE_LON + lonOffset));
    }

    private Corridor corridor(GnssCoordinate... points) {
        return corridorOf(points);
    }

    /** Builds a finalized corridor, preserving the given insertion order in the set. */
    private Corridor corridorOf(GnssCoordinate... points) {
        Corridor corridor = new Corridor();
        Set<GnssCoordinate> set = new LinkedHashSet<>(List.of(points));
        corridor.setGnssCoordinates(set);
        corridor.setEndPoint(points[points.length - 1]);

        // Mirrors CorridorService.finalizeCorridor, so midpoint-based ranking
        // would see the same values the old implementation did.
        GnssCoordinate start = points[0];
        GnssCoordinate end = points[points.length - 1];
        corridor.setMidLati((start.getLatitude() + end.getLatitude()) / 2.0);
        corridor.setMidLongi((start.getLongitude() + end.getLongitude()) / 2.0);
        return corridor;
    }

    /** Each point gets a strictly increasing stamp, since stamp order defines the track. */
    private GnssCoordinate point(double lat, double lon) {
        NavSatFix msg = new NavSatFix();
        msg.setLatitude(lat);
        msg.setLongitude(lon);
        msg.getHeader().getStamp().setSec(nextStamp++);
        return GnssCoordinate.fromNavSatFix(msg, VEHICLE);
    }
}
