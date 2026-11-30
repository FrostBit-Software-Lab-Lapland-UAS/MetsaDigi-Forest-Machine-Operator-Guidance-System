package fi.lapinamk.metsadigi.path_assistant.entity;

import jakarta.persistence.*;
import lombok.*;
import sbg_driver.msg.dds.SbgEkfNav;
import sensor_msgs.msg.dds.NavSatFix;

import java.time.Instant;

@Entity
@Getter
@Setter
@Table(name="gnss_coordinate")
@NoArgsConstructor(access = AccessLevel.PROTECTED)
public class GnssCoordinate {

    @Id
    @GeneratedValue
    @Column(name = "id")
    private long id;

    @ManyToOne
    @JoinColumn(name = "vehicle_id", nullable = false)
    private Vehicle vehicle;

    @ManyToOne
    @JoinColumn(name = "corridor_id", nullable = true)
    private Corridor corridor;

    @Column(name = "ros_stamp")
    private Instant rosStamp;

    @Column(name = "frame_id", length = 64)
    private String frameId;

    // -1 = NO_FIX, 0 = FIX, 1 = SBAS_FIX, 2 = GBAS_FIX
    @Column(name = "fix_status")
    private short fixStatus;

    // 1=GPS, 2=GLONASS, 4=COMPASS, 8=GALILEO
    @Column(name = "fix_service")
    private short fixService;

    @Column(name = "latitude")
    private double latitude;

    @Column(name = "longitude")
    private double longitude;

    @Column(name = "altitude")
    private double altitude;

    @Column(name = "var_east")
    private double varEast;    // position_covariance[0]
    @Column(name = "var_north")
    private double varNorth;   // cov[4]
    @Column(name = "var_up")
    private double varUp;      // cov[8]


    // 0 = UNKNOWN, 1 = APPROXIMATED, 2 = DIAGONAL_KNOWN, 3 = KNOWN
    @Column(name = "covariance_type")
    private short covarianceType;

    public static GnssCoordinate fromSbgEkfNav(SbgEkfNav msg, Vehicle vehicle) {
        GnssCoordinate gnss = new GnssCoordinate();

        long nanos = (long) msg.getHeader().getStamp().getSec() * 1_000_000_000L
                + msg.getHeader().getStamp().getNanosec();
        gnss.setRosStamp(Instant.ofEpochSecond(0, nanos));
        gnss.setFrameId(msg.getHeader().getFrameId().toString());

        // solution_mode: 4=NAV_POSITION (full fix), 3=NAV_VELOCITY, <3=degraded
        gnss.setFixStatus(msg.getStatus().getSolutionMode());
        // GPS=1 when GPS position is used in solution
        gnss.setFixService((short) (msg.getStatus().isGps1PosUsed() ? 1 : 0));

        gnss.setLatitude(msg.getLatitude());
        gnss.setLongitude(msg.getLongitude());
        gnss.setAltitude(msg.getAltitude());

        // position_accuracy is 1-sigma [m] in East/North/Vertical (ENU)
        gnss.setVarEast(msg.getPositionAccuracy().getX());
        gnss.setVarNorth(msg.getPositionAccuracy().getY());
        gnss.setVarUp(msg.getPositionAccuracy().getZ());

        // DIAGONAL_KNOWN when position is valid, UNKNOWN otherwise
        gnss.setCovarianceType(msg.getStatus().isPositionValid() ? (short) 2 : (short) 0);

        gnss.setVehicle(vehicle);
        return gnss;
    }

    public static GnssCoordinate fromNavSatFix(NavSatFix msg, Vehicle vehicle) {
        GnssCoordinate gnss = new GnssCoordinate();

        long nanos = (long) msg.getHeader().getStamp().getSec() * 1_000_000_000L
                + msg.getHeader().getStamp().getNanosec();
        gnss.setRosStamp(Instant.ofEpochSecond(0, nanos));
        gnss.setFrameId(msg.getHeader().getFrameId().toString());

        gnss.setFixStatus(msg.getStatus().getStatus());
        gnss.setFixService(msg.getStatus().getService());

        gnss.setLatitude(msg.getLatitude());
        gnss.setLongitude(msg.getLongitude());
        gnss.setAltitude(msg.getAltitude());

        double[] cov = msg.getPositionCovariance();
        gnss.setVarEast(cov[0]);
        gnss.setVarNorth(cov[4]);
        gnss.setVarUp(cov[8]);

        gnss.setCovarianceType(msg.getPositionCovarianceType());
        gnss.setVehicle(vehicle);

        return gnss;
    }

}
