package fi.lapinamk.metsadigi.path_assistant.ros2_dds;

import fi.lapinamk.metsadigi.path_assistant.service.CorridorService;
import jakarta.annotation.PostConstruct;
import jakarta.annotation.PreDestroy;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.springframework.stereotype.Service;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Topic;

/**
 * Listens to the corridor button events: "start" opens a new corridor and
 * "end" closes it. While a corridor is open, incoming GNSS coordinates are
 * linked to it (see {@link GnssCoordinateSubscriber}).
 */
@Service
public class CorridorCreatorSubscriber {

    private static final Logger log = LoggerFactory.getLogger(CorridorCreatorSubscriber.class);

    private static final String TOPIC = "/corridor_creator";
    private static final String START_COMMAND = "start";
    private static final String END_COMMAND = "end";

    private final CorridorService corridorService;

    private ROS2Node node;

    public CorridorCreatorSubscriber(CorridorService corridorService) {
        this.corridorService = corridorService;
    }

    @PostConstruct
    public void start() {
        node = new ROS2Node("corridor_creator_handler");
        ROS2Topic<std_msgs.msg.dds.String> topic = new ROS2Topic<>(TOPIC, std_msgs.msg.dds.String.class);

        node.createSubscription(topic, reader -> {
            String command = reader.read().getData().toString().trim().toLowerCase();
            switch (command) {
                case START_COMMAND -> corridorService.startCorridor();
                case END_COMMAND -> corridorService.endCorridor();
                default -> log.warn("Unknown corridor command '{}'; expected '{}' or '{}'.",
                        command, START_COMMAND, END_COMMAND);
            }
        });
    }

    @PreDestroy
    public void stop() {
        if (node != null) {
            node.close();
        }
    }

}
