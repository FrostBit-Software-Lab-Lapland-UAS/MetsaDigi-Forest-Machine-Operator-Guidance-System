package fi.lapinamk.metsadigi.path_assistant.entity;

import jakarta.persistence.*;
import lombok.Getter;
import lombok.Setter;

import java.util.Set;

@Entity
@Getter
@Setter
@Table(name="polygon")
public class Polygon {

    @Id
    @GeneratedValue
    @Column(name = "id")
    private int id;

    @Column(name = "name")
    private String name;

    @Column(name = "color")
    private String color;

    @Column(name = "description")
    private String description;

    @OneToMany(mappedBy = "polygon")
    private Set<PolygonPoint> polygonPoints;

}
