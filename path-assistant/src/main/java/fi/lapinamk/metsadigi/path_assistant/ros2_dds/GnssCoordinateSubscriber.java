package fi.lapinamk.metsadigi.path_assistant.ros2_dds;

import fi.lapinamk.metsadigi.path_assistant.entity.GnssCoordinate;
import fi.lapinamk.metsadigi.path_assistant.entity.Vehicle;
import fi.lapinamk.metsadigi.path_assistant.repository.GnssCoordinateRepository;
import fi.lapinamk.metsadigi.path_assistant.repository.VehicleRepository;
import fi.lapinamk.metsadigi.path_assistant.service.CorridorDistanceVisualizer;
import fi.lapinamk.metsadigi.path_assistant.service.CorridorService;
import fi.lapinamk.metsadigi.path_assistant.util.GeoDistance;
import jakarta.annotation.PostConstruct;
import jakarta.annotation.PreDestroy;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.springframework.stereotype.Service;
import sbg_driver.msg.dds.SbgEkfNav;
import sensor_msgs.msg.dds.NavSatFix;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Topic;

@Service
public class GnssCoordinateSubscriber {

    private static final Logger log = LoggerFactory.getLogger(GnssCoordinateSubscriber.class);

    // Minimum movement (metres) between two saved coordinates.
    private static final double MIN_DISTANCE_METERS = 1.0;

    private final GnssCoordinateRepository gnssCoordinateRepository;
    private final VehicleRepository vehicleRepository;
    private final CorridorService corridorService;
    private final CorridorDistanceVisualizer distanceVisualizer;

    private ROS2Node node;

    // Last saved position [latitude, longitude] in degrees; null until first save.
    private double[] previous = null;

    public GnssCoordinateSubscriber(GnssCoordinateRepository gnssCoordinateRepository,
                                    VehicleRepository vehicleRepository,
                                    CorridorService corridorService,
                                    CorridorDistanceVisualizer distanceVisualizer) {
        this.gnssCoordinateRepository = gnssCoordinateRepository;
        this.vehicleRepository = vehicleRepository;
        this.corridorService = corridorService;
        this.distanceVisualizer = distanceVisualizer;
    }

    @PostConstruct
    public void start() {
        node = new ROS2Node("gnss_cordinate_handler");
        ROS2Topic<NavSatFix> topic = new ROS2Topic<>("/imu/nav_sat_fix", NavSatFix.class);
//        ROS2Topic<SbgEkfNav> topic = new ROS2Topic<>("/sbg/ekf_nav", SbgEkfNav.class);
        Vehicle vehicle = vehicleRepository.getReferenceById(1);

        node.createSubscription(topic, reader -> {
            NavSatFix msg = reader.read();
            GnssCoordinate gnss = GnssCoordinate.fromNavSatFix(msg, vehicle);
//            SbgEkfNav msg = reader.read();
//            GnssCoordinate gnss = GnssCoordinate.fromSbgEkfNav(msg, vehicle);

            double[] current = {gnss.getLatitude(), gnss.getLongitude()};
            if (previous != null && GeoDistance.latLonMeters(previous, current) < MIN_DISTANCE_METERS) {
                return; // skip points that haven't moved far enough from the last saved one
            }

            corridorService.linkToActiveCorridor(gnss);
            gnssCoordinateRepository.save(gnss);

            try {
                distanceVisualizer.publishDistances(current);
            } catch (RuntimeException e) {
                // Guidance markers are auxiliary; never let them break coordinate ingestion.
                log.warn("Corridor distance visualization failed: {}", e.getMessage());
            }
            previous = current;
        });
    }

    @PreDestroy
    public void stop() {
        if (node != null) {
            node.close();
        }
    }

}