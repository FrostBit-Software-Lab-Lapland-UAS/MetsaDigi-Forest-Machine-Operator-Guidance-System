# Read Me First
The following was discovered as part of building this project:

# Getting Started

### Reference Documentation
For further reference, please consider the following sections:

* [Official Gradle documentation](https://docs.gradle.org)
* [Spring Boot Gradle Plugin Reference Guide](https://docs.spring.io/spring-boot/4.0.5/gradle-plugin)
* [Create an OCI image](https://docs.spring.io/spring-boot/4.0.5/gradle-plugin/packaging-oci-image.html)
* [Docker Compose Support](https://docs.spring.io/spring-boot/4.0.5/reference/features/dev-services.html#features.dev-services.docker-compose)
* [Spring Web](https://docs.spring.io/spring-boot/4.0.5/reference/web/servlet.html)
* [Spring Boot DevTools](https://docs.spring.io/spring-boot/4.0.5/reference/using/devtools.html)
* [Spring Data JPA](https://docs.spring.io/spring-boot/4.0.5/reference/data/sql.html#data.sql.jpa-and-spring-data)

### Guides
The following guides illustrate how to use some features concretely:

* [Building a RESTful Web Service](https://spring.io/guides/gs/rest-service/)
* [Serving Web Content with Spring MVC](https://spring.io/guides/gs/serving-web-content/)
* [Building REST services with Spring](https://spring.io/guides/tutorials/rest/)
* [Accessing Data with JPA](https://spring.io/guides/gs/accessing-data-jpa/)

### PostgreSQL

Install the postgreSQL
sudo apt install -y postgresql postgresql-contrib

Create a superuser
sudo -u postgres psql
CREATE ROLE root WITH SUPERUSER LOGIN PASSWORD 'YOUR_PASSWORD';

change /etc/postgresql/*/main/postgresql.conf
listen_addresses = '*'

add /etc/postgresql/*/main/pg_hba.conf
host    metsadigi    root    172.21.0.0/16    md5

replica -> logical
sudo -u postgres psql
SHOW wal_level; 
ALTER SYSTEM SET wal_level = logical;
sudo systemctl restart postgresql

### Create Kafka Source Connector manually (PostgreSQL -> Kafka topic)

Create the source connector 
curl -X POST http://localhost:8083/connectors   -H "Content-Type: application/json"   -d '{
    "name": "gnss-postgres-source",
    "config": {
      "connector.class": "io.debezium.connector.postgresql.PostgresConnector",
      "database.hostname": "host.docker.internal",
      "database.port": "5432",
      "database.user": "root",
      "database.password": "",
      "database.dbname": "metsadigi",
      "database.server.name": "metsadigi",
      "table.include.list": "public.gnss_coordinate",
      "plugin.name": "pgoutput",
      "topic.prefix": "metsadigi",
      "transforms": "extractKey",
      "transforms.extractKey.type": "org.apache.kafka.connect.transforms.ExtractField$Key",
      "transforms.extractKey.field": "id",
      "key.converter": "org.apache.kafka.connect.converters.LongConverter",
      "value.converter": "io.confluent.connect.avro.AvroConverter",
      "value.converter.schema.registry.url": "http://kafka-schema-registry:8081"
    }
  }'

### Additional Links
These additional references should also help you:

* [Gradle Build Scans – insights for your project's build](https://scans.gradle.com#gradle)
