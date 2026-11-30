package fi.lapinamk.metsadigi.path_assistant.service;

import fi.lapinamk.metsadigi.path_assistant.entity.Polygon;
import fi.lapinamk.metsadigi.path_assistant.entity.PolygonPoint;
import fi.lapinamk.metsadigi.path_assistant.repository.PolygonRepository;
import fi.lapinamk.metsadigi.path_assistant.util.MapProjection;
import visualization_msgs.msg.dds.Marker;
import visualization_msgs.msg.dds.MarkerArray;
import jakarta.annotation.PostConstruct;
import jakarta.annotation.PreDestroy;
import org.springframework.stereotype.Service;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Publisher;
import us.ihmc.jros2.ROS2Topic;

import java.util.Comparator;
import java.util.List;
import java.util.Set;

/**
 * Publishes the vehicle's boundary polygons from the database as a single
 * MarkerArray for RViz. Each polygon edge is drawn as an upright CUBE, so a
 * boundary reads as a low 3D wall standing on the ground.
 */
@Service
public class PolygonMaker {

    private static final String TOPIC = "/boundries";
    private static final String FRAME_ID = "map";
    private static final String NAMESPACE = "boundries";
    private static final int VEHICLE_ID = 1;

    private static final double WALL_WIDTH = 2.0;  // wall thickness in metres; tune to your map scale
    private static final double WALL_HEIGHT = 0.5; // wall height in metres

    private static final float[] DEFAULT_COLOR = {0.12f, 0.53f, 0.90f, 1.0f};

    private final PolygonRepository polygonRepository;

    private ROS2Node node;

    public PolygonMaker(PolygonRepository polygonRepository) {
        this.polygonRepository = polygonRepository;
    }

    @PostConstruct
    public void publishPolygons() {
        node = new ROS2Node("polygon_maker");
        ROS2Topic<MarkerArray> topic = new ROS2Topic<>(TOPIC, MarkerArray.class);
        ROS2Publisher<MarkerArray> publisher = node.createPublisher(topic);

        Set<Polygon> polygons = polygonRepository.findPolygonByVehicleId(VEHICLE_ID);

        MarkerArray markerArray = new MarkerArray();
        int id = 0;
        for (Polygon polygon : polygons) {
            List<double[]> ring = toRing(polygon);
            if (ring.size() < 2) {
                continue; // not enough points to form an edge
            }
            float[] color = parseColor(polygon.getColor());
            // Close the ring: last vertex connects back to the first.
            for (int i = 0; i < ring.size(); i++) {
                double[] a = ring.get(i);
                double[] b = ring.get((i + 1) % ring.size());
                fillEdge(markerArray.getMarkers().add(), a, b, color, id++);
            }
        }

        publisher.publish(markerArray);
    }

    /** Builds one CUBE spanning the edge from {@code a} to {@code b} in the map frame. */
    private void fillEdge(Marker marker, double[] a, double[] b, float[] color, int id) {
        marker.getHeader().getFrameId().append(FRAME_ID);
        marker.getNs().append(NAMESPACE);
        marker.setId(id);
        marker.setType(Marker.CUBE);
        marker.setAction(Marker.ADD);

        double dx = b[0] - a[0];
        double dy = b[1] - a[1];
        double length = Math.sqrt((dx * dx) + (dy * dy));

        marker.getScale().setX(length);      // long axis runs along the edge
        marker.getScale().setY(WALL_WIDTH);  // thickness across the edge
        marker.getScale().setZ(WALL_HEIGHT); // wall height

        marker.getPose().getPosition().setX((a[0] + b[0]) / 2.0);
        marker.getPose().getPosition().setY((a[1] + b[1]) / 2.0);
        marker.getPose().getPosition().setZ(WALL_HEIGHT / 2.0); // base sits on the ground plane

        // Yaw the box so its local +X axis runs along the (horizontal) edge.
        double halfYaw = Math.atan2(dy, dx) / 2.0;
        marker.getPose().getOrientation().setZ(Math.sin(halfYaw));
        marker.getPose().getOrientation().setW(Math.cos(halfYaw));

        marker.getColor().setR(color[0]);
        marker.getColor().setG(color[1]);
        marker.getColor().setB(color[2]);
        marker.getColor().setA(color[3]); // alpha must be non-zero or the marker is invisible
    }

    /** Projects the polygon's points, in sequence order, to map-frame [x, y]. */
    private List<double[]> toRing(Polygon polygon) {
        return polygon.getPolygonPoints().stream()
                .sorted(Comparator.comparingInt(PolygonPoint::getSequence))
                .map(p -> MapProjection.latLonToMap(p.getLatitude(), p.getLongitude()))
                .toList();
    }

    /**
     * Colour is stored as "r,g,b,a" floats in 0.0-1.0. Falls back to a visible
     * default if the value is missing or malformed.
     */
    private float[] parseColor(String value) {
        try {
            String[] rgba = value.split(",");
            return new float[]{
                    Float.parseFloat(rgba[0]),
                    Float.parseFloat(rgba[1]),
                    Float.parseFloat(rgba[2]),
                    Float.parseFloat(rgba[3])
            };
        } catch (NumberFormatException | NullPointerException | ArrayIndexOutOfBoundsException e) {
            return DEFAULT_COLOR;
        }
    }

    @PreDestroy
    public void stop() {
        if (node != null) {
            node.close();
        }
    }

}
