package fi.lapinamk.metsadigi.path_assistant.config;

import org.springframework.boot.context.properties.EnableConfigurationProperties;
import org.springframework.context.annotation.Bean;
import org.springframework.context.annotation.Configuration;
import org.springframework.web.client.RestClient;

@Configuration
@EnableConfigurationProperties(KafkaConnectProperties.class)
public class KafkaConnectConfig {

    @Bean
    public RestClient kafkaConnectRestClient(KafkaConnectProperties props) {
        return RestClient.builder()
                .baseUrl(props.url())
                .defaultHeader("Content-Type", "application/json")
                .build();
    }
}