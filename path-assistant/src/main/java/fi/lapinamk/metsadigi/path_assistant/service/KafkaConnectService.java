package fi.lapinamk.metsadigi.path_assistant.service;

import fi.lapinamk.metsadigi.path_assistant.config.KafkaConnectProperties;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.springframework.stereotype.Service;
import org.springframework.web.client.HttpClientErrorException;
import org.springframework.web.client.RestClient;

import java.util.Map;

@Service
public class KafkaConnectService {

    private static final Logger log = LoggerFactory.getLogger(KafkaConnectService.class);

    private final RestClient restClient;
    private final KafkaConnectProperties props;

    public KafkaConnectService(RestClient kafkaConnectRestClient, KafkaConnectProperties props) {
        this.restClient = kafkaConnectRestClient;
        this.props = props;
    }

    public boolean connectorExists() {
        try {
            restClient.get()
                    .uri("/connectors/{name}", props.connectorName())
                    .retrieve()
                    .toBodilessEntity();
            return true;
        } catch (HttpClientErrorException.NotFound e) {
            return false;
        }
    }

    public void createConnector() {
        Map<String, Object> body = Map.of(
                "name", props.connectorName(),
                "config", props.connectorConfig()
        );

        restClient.post()
                .uri("/connectors")
                .body(body)
                .retrieve()
                .toBodilessEntity();

        log.info("Kafka connector '{}' created successfully.", props.connectorName());
    }
}