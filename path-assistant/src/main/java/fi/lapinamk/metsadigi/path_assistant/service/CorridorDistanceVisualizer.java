package fi.lapinamk.metsadigi.path_assistant.service;

import fi.lapinamk.metsadigi.path_assistant.service.CorridorProximityService.NearbyCorridor;
import fi.lapinamk.metsadigi.path_assistant.util.GeoDistance;
import fi.lapinamk.metsadigi.path_assistant.util.MapProjection;
import geometry_msgs.msg.dds.Pose;
import geometry_msgs.msg.dds.PoseArray;
import jakarta.annotation.PostConstruct;
import jakarta.annotation.PreDestroy;
import org.springframework.stereotype.Service;
import std_msgs.msg.dds.Header;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Publisher;
import us.ihmc.jros2.ROS2Topic;
import visualization_msgs.msg.dds.Marker;
import visualization_msgs.msg.dds.MarkerArray;

import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/**
 * Draws guidance to the corridors nearest the machine: a line and a distance
 * label to each on {@code /corridor_distance}, and the corridor's recorded
 * track as a band on {@code /corridor_path}.
 *
 * <p>The same result also goes out as plain data on {@code /nearby_corridors}
 * for consumers that are not RViz, such as the driver's HUD glasses.
 */
@Service
public class CorridorDistanceVisualizer {

    private static final String TOPIC = "/corridor_distance";
    private static final String FRAME_ID = "map";
    private static final String NAMESPACE = "corridor_distance";

    // One line/label slot per rank, so slots beyond the current count can be cleared.
    private static final int MAX_RANKS = CorridorProximityService.MAX_NEARBY_CORRIDORS;

    private static final double LINE_WIDTH = 0.4;  // metres
    private static final double LINE_Z = 0.5;      // match PolygonMaker's ribbon height
    private static final double TEXT_HEIGHT = 8.0; // letter height in metres
    private static final double TEXT_Z = 1.5;      // float the label above the line

    // Nearest first, so the closest corridor reads as the most prominent.
    private static final float[][] RANK_LINE_COLORS = {
            {1.0f, 0.8f, 0.0f}, {0.7f, 0.55f, 0.0f}, {0.5f, 0.4f, 0.0f}};
    private static final float[][] RANK_LABEL_COLORS = {
            {1.0f, 0.55f, 0.0f}, {0.7f, 0.4f, 0.0f}, {0.5f, 0.3f, 0.0f}};

    // Nearest-corridor tracks, on their own topic so RViz can toggle them separately.
    // Tiles use the same decimation and dimensions as the live trail in
    // GnssStreamTopology, so the two read as the same kind of ribbon.
    private static final String PATH_TOPIC = "/corridor_path";
    private static final String PATH_NAMESPACE = "corridor_path";
    private static final double PATH_MIN_SEGMENT_METERS = 6.0;
    private static final double PATH_WIDTH = 4.0;
    private static final double PATH_HEIGHT = 0.1;
    private static final double PATH_Z = 1.0;
    private static final float[] PATH_COLOR = {1.0f, 0.0f, 0.0f};

    // The closest point on each nearby corridor as data: map-frame poses,
    // nearest first, published even when empty so "nothing in range" is a
    // message rather than silence.
    private static final String NEARBY_TOPIC = "/nearby_corridors";

    private final CorridorProximityService proximityService;

    private ROS2Node node;
    private ROS2Publisher<MarkerArray> publisher;
    private ROS2Publisher<MarkerArray> pathPublisher;
    private ROS2Publisher<PoseArray> nearbyPublisher;

    // Corridor ids whose bands are on screen, and how many tile markers they
    // used last time. Only touched from the GNSS subscriber callback thread.
    private Set<Integer> drawnBands = Set.of();
    private int drawnTiles = 0;

    public CorridorDistanceVisualizer(CorridorProximityService proximityService) {
        this.proximityService = proximityService;
    }

    @PostConstruct
    public void start() {
        node = new ROS2Node("corridor_distance_visualizer");
        publisher = node.createPublisher(new ROS2Topic<>(TOPIC, MarkerArray.class));
        pathPublisher = node.createPublisher(new ROS2Topic<>(PATH_TOPIC, MarkerArray.class));
        nearbyPublisher = node.createPublisher(new ROS2Topic<>(NEARBY_TOPIC, PoseArray.class));
    }

    /**
     * Looks up the nearest corridors and publishes the distance lines, labels
     * and track bands.
     *
     * @param currentLatLon current position {@code [latitude, longitude]} in degrees
     */
    public void publishDistances(double[] currentLatLon) {
        List<NearbyCorridor> nearby = proximityService.findNearbyCorridors(currentLatLon);
        double[] position = MapProjection.latLonToMap(currentLatLon[0], currentLatLon[1]);

        // Always fill every rank slot: ADD where occupied, DELETE where not, so a
        // corridor dropping out of range can never leave a line behind.
        MarkerArray markerArray = new MarkerArray();
        for (int rank = 0; rank < MAX_RANKS; rank++) {
            if (rank < nearby.size()) {
                fillRank(markerArray, position, nearby.get(rank), rank);
            } else {
                delete(markerArray.getMarkers().add(), lineId(rank));
                delete(markerArray.getMarkers().add(), labelId(rank));
            }
        }
        publisher.publish(markerArray);

        drawCorridorPaths(nearby);

        // Last, so a failure here can never cost RViz its markers.
        publishNearby(nearby);
    }

    /**
     * The closest point on each nearby corridor, nearest first, as a PoseArray
     * in the map frame. Distances and left/right are left to the consumer: it
     * measures from its own, fresher machine pose and heading.
     */
    private void publishNearby(List<NearbyCorridor> nearby) {
        PoseArray message = new PoseArray();

        Header header = message.getHeader();
        header.getFrameId().append(FRAME_ID);
        long now = System.currentTimeMillis();
        header.getStamp().setSec((int) (now / 1000));
        header.getStamp().setNanosec((int) ((now % 1000) * 1_000_000));

        for (NearbyCorridor corridor : nearby) {
            Pose pose = message.getPoses().add();
            pose.getPosition().setX(corridor.closestPoint()[0]);
            pose.getPosition().setY(corridor.closestPoint()[1]);
            pose.getOrientation().setW(1.0); // identity, so RViz's PoseArray display accepts it
        }
        nearbyPublisher.publish(message);
    }

    private static int lineId(int rank) {
        return 2 * rank;
    }

    private static int labelId(int rank) {
        return (2 * rank) + 1;
    }

    /**
     * Publishes the corridor tracks, gated on the set of corridors on screen so
     * two of them merely swapping rank leaves the geometry untouched — the
     * machine sits near-equidistant between two trails for long stretches, and
     * the tiles are expensive to rebuild. Keeping every band the same colour is
     * what makes that safe.
     *
     * <p>All bands go out in one message; published tile by tile they would
     * overrun the DDS writer history and RViz would receive only the first few.
     */
    private void drawCorridorPaths(List<NearbyCorridor> nearby) {
        Set<Integer> wanted = new LinkedHashSet<>();
        for (NearbyCorridor corridor : nearby) {
            wanted.add(corridor.corridor().getId());
        }
        if (wanted.equals(drawnBands)) {
            return; // same corridors on screen
        }

        MarkerArray bands = new MarkerArray();
        int tileId = 0;
        for (NearbyCorridor corridor : nearby) {
            tileId = fillBand(bands, corridor.track(), tileId);
        }
        // Clear tiles a previous, longer set of bands used but this one doesn't.
        for (int staleId = tileId; staleId < drawnTiles; staleId++) {
            deleteBand(bands.getMarkers().add(), staleId);
        }
        pathPublisher.publish(bands);
        drawnBands = wanted;
        drawnTiles = tileId;
    }

    /** A line from the machine to the corridor, and the distance as a floating label. */
    private void fillRank(MarkerArray markerArray, double[] position, NearbyCorridor nearby, int rank) {
        double[] target = nearby.closestPoint();

        // A thin cylinder laid like a cable between the machine and the corridor.
        Marker line = base(markerArray.getMarkers().add(), lineId(rank));
        line.setType(Marker.CYLINDER);
        float[] lineColor = RANK_LINE_COLORS[rank];
        paint(line, lineColor[0], lineColor[1], lineColor[2]);
        spanCylinder(line, position, target);

        Marker label = base(markerArray.getMarkers().add(), labelId(rank));
        label.setType(Marker.TEXT_VIEW_FACING);
        label.getScale().setZ(TEXT_HEIGHT); // TEXT_VIEW_FACING reads the letter height from scale.z
        float[] labelColor = RANK_LABEL_COLORS[rank];
        paint(label, labelColor[0], labelColor[1], labelColor[2]);
        label.getPose().getPosition().setX((position[0] + target[0]) / 2.0);
        label.getPose().getPosition().setY((position[1] + target[1]) / 2.0);
        label.getPose().getPosition().setZ(TEXT_Z);
        label.getText().append(String.format("%.1f m", nearby.distanceMeters()));
    }

    private Marker base(Marker marker, int id) {
        marker.getHeader().getFrameId().append(FRAME_ID);
        marker.getNs().append(NAMESPACE);
        marker.setId(id);
        marker.setAction(Marker.ADD);
        // Identity orientation avoids RViz's "uninitialized quaternion" warning.
        marker.getPose().getOrientation().setW(1.0);
        return marker;
    }

    private void delete(Marker marker, int id) {
        marker.getNs().append(NAMESPACE);
        marker.setId(id);
        marker.setAction(Marker.DELETE);
    }

    private void paint(Marker marker, float r, float g, float b) {
        marker.getColor().setR(r);
        marker.getColor().setG(g);
        marker.getColor().setB(b);
        marker.getColor().setA(1.0f); // alpha must be non-zero or the marker is invisible
    }

    /**
     * Shapes a CYLINDER marker as a {@value #LINE_WIDTH} m diameter "cable"
     * running from {@code from} to {@code to} at {@link #LINE_Z}. Unlike a
     * LINE_STRIP, a cylinder ignores {@code points}: its axis is the local +Z,
     * so we set its length on scale.z, place it at the segment midpoint, and
     * rotate +Z onto the segment direction.
     */
    private void spanCylinder(Marker marker, double[] from, double[] to) {
        double dx = to[0] - from[0];
        double dy = to[1] - from[1];
        double length = Math.sqrt((dx * dx) + (dy * dy));

        marker.getScale().setX(LINE_WIDTH); // diameter
        marker.getScale().setY(LINE_WIDTH); // diameter
        marker.getScale().setZ(length);     // length along the cylinder axis

        marker.getPose().getPosition().setX((from[0] + to[0]) / 2.0);
        marker.getPose().getPosition().setY((from[1] + to[1]) / 2.0);
        marker.getPose().getPosition().setZ(LINE_Z);

        if (length < 1e-6) {
            return; // endpoints coincide; keep the identity orientation from base()
        }
        // Quaternion rotating +Z onto the horizontal unit direction:
        // axis = Z x d = (-dy, dx, 0), angle 90 deg, so w = 1 + Z.d = 1.
        double qx = -dy / length;
        double qy = dx / length;
        double norm = Math.sqrt((qx * qx) + (qy * qy) + 1.0);
        marker.getPose().getOrientation().setX(qx / norm);
        marker.getPose().getOrientation().setY(qy / norm);
        marker.getPose().getOrientation().setZ(0.0);
        marker.getPose().getOrientation().setW(1.0 / norm);
    }

    /**
     * Lays one corridor's track out as flat CUBE tiles, each spanning a segment
     * of at least {@link #PATH_MIN_SEGMENT_METERS} so consecutive tiles meet end
     * to end instead of piling up. A trailing tile covers the remainder to the
     * corridor's last point, which the streaming trail has no need for.
     *
     * @return the next free tile marker id
     */
    private int fillBand(MarkerArray bands, List<double[]> track, int nextId) {
        if (track.isEmpty()) {
            return nextId;
        }
        double[] anchor = track.getFirst();
        for (double[] point : track) {
            if (GeoDistance.planarMeters(anchor, point) > PATH_MIN_SEGMENT_METERS) {
                fillTile(bands.getMarkers().add(), anchor, point, nextId++);
                anchor = point;
            }
        }
        double[] last = track.getLast();
        if (GeoDistance.planarMeters(anchor, last) > 1e-6) {
            fillTile(bands.getMarkers().add(), anchor, last, nextId++);
        }
        return nextId;
    }

    /** One flat tile spanning {@code from}-{@code to}: a CUBE is sized by scale and placed by pose. */
    private void fillTile(Marker marker, double[] from, double[] to, int id) {
        marker.getHeader().getFrameId().append(FRAME_ID);
        marker.getNs().append(PATH_NAMESPACE);
        marker.setId(id);
        marker.setType(Marker.CUBE);
        marker.setAction(Marker.ADD);

        double dx = to[0] - from[0];
        double dy = to[1] - from[1];
        double length = Math.sqrt((dx * dx) + (dy * dy));

        marker.getScale().setX(length);      // long axis runs along the segment
        marker.getScale().setY(PATH_WIDTH);  // width across travel
        marker.getScale().setZ(PATH_HEIGHT);

        marker.getPose().getPosition().setX((from[0] + to[0]) / 2.0);
        marker.getPose().getPosition().setY((from[1] + to[1]) / 2.0);
        marker.getPose().getPosition().setZ(PATH_Z);

        // Yaw the box so its local +X axis runs along the (horizontal) segment.
        double halfYaw = Math.atan2(dy, dx) / 2.0;
        marker.getPose().getOrientation().setZ(Math.sin(halfYaw));
        marker.getPose().getOrientation().setW(Math.cos(halfYaw));

        marker.getColor().setR(PATH_COLOR[0]);
        marker.getColor().setG(PATH_COLOR[1]);
        marker.getColor().setB(PATH_COLOR[2]);
        marker.getColor().setA(0.7f);

        // Same jros2 1.0.1 empty-points workaround as GnssStreamTopology: a CUBE
        // ignores its points, so one dummy point is invisible and keeps the CDR
        // buffer correctly sized.
        marker.getPoints().add();
    }

    private void deleteBand(Marker band, int id) {
        band.getNs().append(PATH_NAMESPACE);
        band.setId(id);
        band.setAction(Marker.DELETE);
        band.getPose().getOrientation().setW(1.0);
        band.getPoints().add(); // same empty-points workaround
    }

    @PreDestroy
    public void stop() {
        if (node != null) {
            node.close();
        }
    }

}
