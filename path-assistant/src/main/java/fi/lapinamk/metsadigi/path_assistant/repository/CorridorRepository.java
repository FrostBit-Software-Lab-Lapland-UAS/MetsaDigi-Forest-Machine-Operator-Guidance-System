package fi.lapinamk.metsadigi.path_assistant.repository;

import fi.lapinamk.metsadigi.path_assistant.entity.Corridor;
import org.springframework.data.jpa.repository.JpaRepository;
import org.springframework.data.jpa.repository.Query;

import java.util.List;

public interface CorridorRepository extends JpaRepository<Corridor, Integer> {

    /**
     * Every finalized corridor with its recorded coordinates already loaded.
     *
     * <p>One SQL round trip instead of 1 + N: the proximity lookup walks every
     * corridor's full track once per metre driven, and a lazy
     * {@code gnssCoordinates} would fire a select per corridor every time.
     *
     * <p>No {@code distinct}: Hibernate already de-duplicates root entities from
     * a fetch join, and the keyword would now pass through to SQL and force the
     * database to sort the whole denormalised join for nothing.
     */
    @Query("""
           select c
           from Corridor c
           left join fetch c.gnssCoordinates
           where c.endPoint is not null
           """)
    List<Corridor> findFinalizedWithCoordinates();
}
