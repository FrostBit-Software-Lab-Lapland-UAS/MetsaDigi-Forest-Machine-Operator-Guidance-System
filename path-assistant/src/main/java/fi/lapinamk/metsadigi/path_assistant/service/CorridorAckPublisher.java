package fi.lapinamk.metsadigi.path_assistant.service;

import jakarta.annotation.PostConstruct;
import jakarta.annotation.PreDestroy;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.springframework.stereotype.Service;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Publisher;
import us.ihmc.jros2.ROS2Topic;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/**
 * Publishes the corridor recording state on {@code /corridor_ack}: true while a
 * corridor is being recorded, false otherwise.
 *
 * <p>{@link CorridorService} pushes the state in as it changes, so the value on
 * the wire flips the instant the button event lands. The 5 Hz timer only
 * repeats whatever the current state is; it never asks for it. Repeating
 * matters because the consumer is the start/stop button's LED, which has to
 * settle on the right state even if it misses a message, starts late, or
 * reconnects mid-corridor.
 */
@Service
public class CorridorAckPublisher {

    private static final Logger log = LoggerFactory.getLogger(CorridorAckPublisher.class);

    private static final String TOPIC = "/corridor_ack";
    private static final long PERIOD_MILLIS = 200; // 5 Hz

    private ROS2Node node;
    private ROS2Publisher<std_msgs.msg.dds.Bool> publisher;
    private ScheduledExecutorService scheduler;

    // The state the heartbeat repeats. Written by the corridor start/end events,
    // read by the timer thread, so it must be volatile.
    private volatile boolean recording = false;

    @PostConstruct
    public void start() {
        node = new ROS2Node("corridor_ack_publisher");
        publisher = node.createPublisher(new ROS2Topic<>(TOPIC, std_msgs.msg.dds.Bool.class));

        scheduler = Executors.newSingleThreadScheduledExecutor(runnable -> {
            Thread thread = new Thread(runnable, "corridor-ack");
            thread.setDaemon(true); // never hold up JVM shutdown
            return thread;
        });
        scheduler.scheduleAtFixedRate(this::publishAck, 0, PERIOD_MILLIS, TimeUnit.MILLISECONDS);
    }

    /** A corridor has started: the beat carries 1 from now on. */
    public void corridorStarted() {
        setRecording(true);
    }

    /** A corridor has ended: the beat carries 0 from now on. */
    public void corridorEnded() {
        setRecording(false);
    }

    private void setRecording(boolean value) {
        recording = value;
        log.info("Corridor acknowledgement now {}", value ? "1 (recording)" : "0 (idle)");
        publishAck(); // send it straight away rather than waiting for the next beat
    }

    private void publishAck() {
        // An exception escaping here would cancel the schedule for good and the
        // LED would freeze at its last value, so nothing is allowed to escape.
        try {
            std_msgs.msg.dds.Bool message = new std_msgs.msg.dds.Bool();
            message.setData(recording);
            publisher.publish(message);
        } catch (RuntimeException e) {
            log.warn("Corridor acknowledgement publish failed: {}", e.getMessage());
        }
    }

    @PreDestroy
    public void stop() {
        // Stop the beat before closing the node, so no tick can publish into it.
        if (scheduler != null) {
            scheduler.shutdownNow();
            try {
                scheduler.awaitTermination(PERIOD_MILLIS * 2, TimeUnit.MILLISECONDS);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
        if (node != null) {
            node.close();
        }
    }

}
