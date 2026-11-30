package fi.lapinamk.metsadigi.path_assistant.config;

import org.springframework.boot.context.properties.ConfigurationProperties;
import java.util.Map;

@ConfigurationProperties(prefix = "kafka.connect")
public record KafkaConnectProperties(
        String url,
        String connectorName,
        Map<String, String> connectorConfig
) {}