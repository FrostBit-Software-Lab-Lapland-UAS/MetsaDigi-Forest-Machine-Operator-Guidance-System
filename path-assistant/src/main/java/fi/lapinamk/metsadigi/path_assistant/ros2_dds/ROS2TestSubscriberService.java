package fi.lapinamk.metsadigi.path_assistant.ros2_dds;

import jakarta.annotation.PostConstruct;
import jakarta.annotation.PreDestroy;
import org.springframework.stereotype.Service;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Topic;

@Service
public class ROS2TestSubscriberService {

    private ROS2Node node;

    @PostConstruct
    public void start() {
        node = new ROS2Node("jros_node");
        ROS2Topic<std_msgs.msg.dds.String> topic = new ROS2Topic<>("/chatter", std_msgs.msg.dds.String.class);

        node.createSubscription(topic, reader -> {
            std_msgs.msg.dds.String msg = reader.read();
            System.out.println(msg.getData());
        });
    }

    @PreDestroy
    public void stop() {
        if (node != null) {
            node.close();
        }
    }

}