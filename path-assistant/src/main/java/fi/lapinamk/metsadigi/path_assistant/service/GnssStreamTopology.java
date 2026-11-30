package fi.lapinamk.metsadigi.path_assistant.service;

import builtin_interfaces.msg.dds.Time;
import fi.lapinamk.metsadigi.path_assistant.util.GeoDistance;
import fi.lapinamk.metsadigi.path_assistant.util.MapProjection;
import io.confluent.kafka.serializers.AbstractKafkaSchemaSerDeConfig;
import io.confluent.kafka.streams.serdes.avro.GenericAvroSerde;
import jakarta.annotation.PostConstruct;
import org.apache.avro.generic.GenericRecord;
import org.apache.kafka.common.serialization.Serdes;
import org.apache.kafka.streams.StreamsBuilder;
import org.apache.kafka.streams.kstream.Consumed;
import org.apache.kafka.streams.kstream.KStream;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.springframework.beans.factory.annotation.Value;
import org.springframework.stereotype.Service;
import std_msgs.msg.dds.Header;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Publisher;
import us.ihmc.jros2.ROS2Topic;
import visualization_msgs.msg.dds.Marker;

import java.util.Map;

@Service
public class GnssStreamTopology {

    private static final Logger log = LoggerFactory.getLogger(GnssStreamTopology.class);

    // Minimum distance (metres) between two points before drawing a new segment.
    private static final double   MIN_SEGMENT_METERS = 6.0;

    // Cuboid path-tile dimensions (metres): width across travel, thin height, height off the ground.
    private static final double   PATH_WIDTH  = 4.0;
    private static final double   PATH_HEIGHT = 0.1;
    private static final double   PATH_Z      = 1.0;

    private final StreamsBuilder streamsBuilder;
    private final String kafkaTopic;
    private final ROS2Publisher<Marker> publisher;
    private final ROS2Node node = new ROS2Node("path_publisher");
    private final ROS2Topic<Marker> topic = new ROS2Topic<>("/vehicle_path", Marker.class);

    double[] previous = null;
    int id = 0;

    public GnssStreamTopology(StreamsBuilder streamsBuilder,
                              @Value("${kafka.topics.gnss-coordinate}") String kafkaTopic) {
        this.streamsBuilder = streamsBuilder;
        this.kafkaTopic = kafkaTopic;
        this.publisher = node.createPublisher(topic);
        log.info("Datum UTM origin: easting={} northing={}",
                MapProjection.datumEasting(), MapProjection.datumNorthing());
    }

    @PostConstruct
    public void buildTopology() {
        Map<String, String> serdeConfig = Map.of(
                AbstractKafkaSchemaSerDeConfig.SCHEMA_REGISTRY_URL_CONFIG, "http://localhost:8081"
        );
        GenericAvroSerde valueSerde = new GenericAvroSerde();
        valueSerde.configure(serdeConfig, false);

        KStream<Long, GenericRecord> stream = streamsBuilder.stream(
                kafkaTopic,
                Consumed.with(Serdes.Long(), valueSerde)
        );

        stream
                .filter((key, envelope) -> {
                    String op = envelope.get("op").toString();
                    return op.equals("c") || op.equals("u") || op.equals("r");
                })
                .foreach((key, envelope) -> {
                    GenericRecord after = (GenericRecord) envelope.get("after");
                    if (after != null) {
                        double lat = (Double) after.get("latitude");
                        double lon = (Double) after.get("longitude");
                        double alt = (Double) after.get("altitude");

                        double[] current = MapProjection.latLonToMap(lat, lon);

                        if (previous != null) {
                            if (GeoDistance.planarMeters(previous, current) > MIN_SEGMENT_METERS) {
                                log.info("map x={} y={} (from lat={} lon={})", current[0], current[1], lat, lon);
                                buildMarker(previous, current);
                                id++;
                                previous = current;
                            }
                        } else {
                            previous = current;
                        }
                    }
                });
    }

    // ---------------------------------------------------------------------------
    // Builds and publishes a flat CUBE tile spanning two map points.
    // ---------------------------------------------------------------------------
    private void buildMarker(double[] prev, double[] curr) {

        Marker marker = new Marker();

        Header header = marker.getHeader();
        header.getFrameId().setLength(3);
        header.getFrameId().setCharAt(0, 'm');
        header.getFrameId().setCharAt(1, 'a');
        header.getFrameId().setCharAt(2, 'p');

        long now = System.currentTimeMillis();
        Time timeNow = new Time();
        timeNow.setSec((int) (now / 1000));
        timeNow.setNanosec((int) ((now % 1000) * 1_000_000));
        header.getStamp().set(timeNow);

        marker.getNs().setLength(2);
        marker.getNs().setCharAt(0, 'v');
        marker.getNs().setCharAt(1, '2');
        marker.setId(this.id);

        marker.setType(Marker.CUBE);
        marker.setAction(Marker.ADD);

        double dx = curr[0] - prev[0];
        double dy = curr[1] - prev[1];
        double length = Math.sqrt((dx * dx) + (dy * dy));

        // Flat tile: long along the segment, PATH_WIDTH across, thin in height.
        // A CUBE ignores points, so it is sized by scale and placed by pose.
        marker.getScale().setX(length);
        marker.getScale().setY(PATH_WIDTH);
        marker.getScale().setZ(PATH_HEIGHT);

        marker.getPose().getPosition().setX((prev[0] + curr[0]) / 2.0);
        marker.getPose().getPosition().setY((prev[1] + curr[1]) / 2.0);
        marker.getPose().getPosition().setZ(PATH_Z);

        // Yaw the box so its local +X axis runs along the (horizontal) segment.
        double halfYaw = Math.atan2(dy, dx) / 2.0;
        marker.getPose().getOrientation().setZ(Math.sin(halfYaw));
        marker.getPose().getOrientation().setW(Math.cos(halfYaw));

        marker.getColor().setR(1.0f);
        marker.getColor().setG(0.0f);
        marker.getColor().setB(0.0f);
        marker.getColor().setA(0.5f);

        // Workaround for a jros2 1.0.1 bug: Marker.calculateSizeBytes() under-counts
        // by 4 bytes when the points list is empty, so ROS2Publisher under-sizes the
        // CDR buffer and serialize() throws BufferOverflowException. A CUBE ignores
        // its points, so one dummy point is invisible and restores the correct size.
        marker.getPoints().add();

        publisher.publish(marker);

    }
}