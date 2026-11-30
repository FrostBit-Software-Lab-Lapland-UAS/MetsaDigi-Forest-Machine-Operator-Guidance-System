package fi.lapinamk.metsadigi.path_assistant.service;

import fi.lapinamk.metsadigi.path_assistant.entity.Corridor;
import fi.lapinamk.metsadigi.path_assistant.entity.GnssCoordinate;
import fi.lapinamk.metsadigi.path_assistant.repository.CorridorRepository;
import fi.lapinamk.metsadigi.path_assistant.repository.GnssCoordinateRepository;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.springframework.stereotype.Service;

import java.time.Instant;

/**
 * Tracks the corridor currently being recorded. Between a "start" and an "end"
 * command every saved GNSS coordinate is linked to the active corridor; on
 * "end" the corridor's start/end points and mid point are filled in from the
 * linked coordinates.
 */
@Service
public class CorridorService {

    private static final Logger log = LoggerFactory.getLogger(CorridorService.class);

    private final CorridorRepository corridorRepository;
    private final GnssCoordinateRepository gnssCoordinateRepository;
    private final CorridorAckPublisher ackPublisher;

    // Corridor being recorded; null when no recording is in progress. Guarded by this.
    private Corridor activeCorridor;

    public CorridorService(CorridorRepository corridorRepository,
                           GnssCoordinateRepository gnssCoordinateRepository,
                           CorridorAckPublisher ackPublisher) {
        this.corridorRepository = corridorRepository;
        this.gnssCoordinateRepository = gnssCoordinateRepository;
        this.ackPublisher = ackPublisher;
    }

    public synchronized void startCorridor() {
        if (activeCorridor != null) {
            log.warn("Received 'start' while corridor {} is still active; finalizing it first.",
                    activeCorridor.getId());
            finalizeCorridor(activeCorridor);
        }
        Corridor corridor = new Corridor();
        corridor.setTime(Instant.now());
        activeCorridor = corridorRepository.save(corridor);
        log.info("Started corridor {}", activeCorridor.getId());
        ackPublisher.corridorStarted();
    }

    public synchronized void endCorridor() {
        if (activeCorridor == null) {
            log.warn("Received 'end' but no corridor is active; ignoring.");
            return;
        }
        finalizeCorridor(activeCorridor);
        activeCorridor = null;
        ackPublisher.corridorEnded();
    }

    /** Links a coordinate to the corridor being recorded; no-op when none is active. */
    public synchronized void linkToActiveCorridor(GnssCoordinate gnss) {
        if (activeCorridor != null) {
            gnss.setCorridor(activeCorridor);
        }
    }

    private void finalizeCorridor(Corridor corridor) {
        GnssCoordinate start = gnssCoordinateRepository
                .findFirstByCorridorOrderByRosStampAsc(corridor).orElse(null);
        if (start == null) {
            // No coordinates were recorded between start and end; drop the empty corridor.
            corridorRepository.delete(corridor);
            log.warn("Corridor {} ended without any GNSS coordinates; deleted.", corridor.getId());
            return;
        }
        GnssCoordinate end = gnssCoordinateRepository
                .findFirstByCorridorOrderByRosStampDesc(corridor).orElse(start);

        corridor.setStartPoint(start);
        corridor.setEndPoint(end);
        corridor.setMidLati((start.getLatitude() + end.getLatitude()) / 2.0);
        corridor.setMidLongi((start.getLongitude() + end.getLongitude()) / 2.0);
        corridor.setMidAlti((start.getAltitude() + end.getAltitude()) / 2.0);
        corridorRepository.save(corridor);
        log.info("Ended corridor {}: start point {}, end point {}",
                corridor.getId(), start.getId(), end.getId());
    }

}
