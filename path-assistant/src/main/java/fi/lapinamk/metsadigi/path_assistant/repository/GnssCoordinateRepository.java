package fi.lapinamk.metsadigi.path_assistant.repository;

import fi.lapinamk.metsadigi.path_assistant.entity.Corridor;
import fi.lapinamk.metsadigi.path_assistant.entity.GnssCoordinate;
import org.springframework.data.jpa.repository.JpaRepository;

import java.util.Optional;

public interface GnssCoordinateRepository extends JpaRepository<GnssCoordinate, Long> {

    Optional<GnssCoordinate> findFirstByCorridorOrderByRosStampAsc(Corridor corridor);

    Optional<GnssCoordinate> findFirstByCorridorOrderByRosStampDesc(Corridor corridor);
}
