package fi.lapinamk.metsadigi.path_assistant.repository;

import fi.lapinamk.metsadigi.path_assistant.entity.Polygon;
import org.springframework.data.jpa.repository.JpaRepository;
import org.springframework.data.jpa.repository.Query;
import org.springframework.data.repository.query.Param;

import java.util.Set;

public interface PolygonRepository extends JpaRepository<Polygon, Integer> {

    @Query("""
    SELECT DISTINCT p FROM
    Polygon p LEFT JOIN FETCH p.polygonPoints
    JOIN VehiclePolygon vp ON vp.polygon = p
    WHERE vp.vehicle.id = :vehicleId
        """)
    Set<Polygon> findPolygonByVehicleId(@Param("vehicleId") int vehicleId);
}
