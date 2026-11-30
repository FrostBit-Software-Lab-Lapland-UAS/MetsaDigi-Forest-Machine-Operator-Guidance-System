package fi.lapinamk.metsadigi.path_assistant.init;

import fi.lapinamk.metsadigi.path_assistant.service.KafkaConnectService;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.springframework.boot.context.event.ApplicationReadyEvent;
import org.springframework.context.event.EventListener;
import org.springframework.core.retry.RetryException;
import org.springframework.core.retry.RetryTemplate;
import org.springframework.core.retry.RetryPolicy;
import org.springframework.stereotype.Component;
import org.springframework.web.client.ResourceAccessException;

import java.time.Duration;

@Component
public class ConnectorInitializer {

    private static final Logger log = LoggerFactory.getLogger(ConnectorInitializer.class);

    private final KafkaConnectService connectService;
    private final RetryTemplate retryTemplate;

    public ConnectorInitializer(KafkaConnectService connectService) {
        this.connectService = connectService;
        this.retryTemplate = new RetryTemplate(
                RetryPolicy.builder()
                        .includes(ResourceAccessException.class)
                        .maxRetries(10)
                        .delay(Duration.ofSeconds(2))
                        .multiplier(2)
                        .maxDelay(Duration.ofSeconds(30))
                        .build()
        );
    }

    @EventListener(ApplicationReadyEvent.class)
    public void onApplicationReady() {
        try {
            retryTemplate.execute(() -> {
                if (connectService.connectorExists()) {
                    log.info("Connector already exists, skipping creation.");
                    return null;
                }
                connectService.createConnector();
                return null;
            });
        } catch (RetryException e) {
            log.error("Kafka Connect unavailable after all retry attempts. ");
            log.error("Connector '{}' was not registered. Cause: {}", "gnss-postgres-source", e.getCause().getMessage());
        }
    }
}