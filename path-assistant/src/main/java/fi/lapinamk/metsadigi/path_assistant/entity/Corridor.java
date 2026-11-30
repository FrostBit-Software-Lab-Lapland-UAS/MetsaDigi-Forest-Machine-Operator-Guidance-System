package fi.lapinamk.metsadigi.path_assistant.entity;

import jakarta.persistence.*;
import lombok.Getter;
import lombok.Setter;

import java.time.Instant;
import java.util.Set;

@Entity
@Getter
@Setter
@Table(name="corridor")
public class Corridor {

    @Id
    @GeneratedValue
    @Column(name = "id")
    private int id;

    @Column(name = "time_stamp")
    private Instant time;

    @ManyToOne
    @JoinColumn(name = "start_point_id")
    private GnssCoordinate startPoint;

    @ManyToOne
    @JoinColumn(name = "end_point_id")
    private GnssCoordinate endPoint;

    @Column(name = "mid_lati")
    private double midLati;

    @Column(name = "mid_longi")
    private double midLongi;

    @Column(name = "mid_alti")
    private double midAlti;

    @OneToMany(mappedBy = "corridor")
    private Set<GnssCoordinate> gnssCoordinates;

}
