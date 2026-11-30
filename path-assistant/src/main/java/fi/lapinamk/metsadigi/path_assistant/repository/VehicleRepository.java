package fi.lapinamk.metsadigi.path_assistant.repository;

import fi.lapinamk.metsadigi.path_assistant.entity.Vehicle;
import org.springframework.data.jpa.repository.JpaRepository;

public interface VehicleRepository extends JpaRepository<Vehicle, Integer> {
}
