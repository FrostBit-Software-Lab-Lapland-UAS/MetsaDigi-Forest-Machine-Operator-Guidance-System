package fi.lapinamk.metsadigi.path_assistant.entity;

import geometry_msgs.msg.dds.Point32;
import jakarta.persistence.*;
import lombok.Getter;
import lombok.Setter;

import java.util.Set;

@Entity
@Getter
@Setter
@Table(name="polygon_point")
public class PolygonPoint {

    @Id
    @GeneratedValue
    @Column(name = "id")
    private int id;

    @ManyToOne
    @JoinColumn(name = "polygon_id", nullable = false)
    private Polygon polygon;

    @Column(name = "latitude")
    private double latitude;

    @Column(name = "longitude")
    private double longitude;

    @Column(name = "altitude")
    private double altitude;

    @Column(name = "sequence", nullable = false)
    private int sequence;

}
