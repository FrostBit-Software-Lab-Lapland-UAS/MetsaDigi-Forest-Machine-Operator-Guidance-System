package fi.lapinamk.metsadigi.path_assistant.entity;

import jakarta.persistence.*;
import lombok.*;

import java.util.Set;

@Entity
@Getter
@Setter
@Table(name = "vehicle")
@RequiredArgsConstructor
@NoArgsConstructor(access = AccessLevel.PROTECTED)
public class Vehicle {

    @Id
    @GeneratedValue
    @Column(name = "id")
    private int id;

    @NonNull
    @Column(name = "name")
    private String name;

    @NonNull
    @Column(name = "make")
    private String make;

    @NonNull
    @Column(name = "model")
    private String model;

    @NonNull
    @Column(name = "description")
    private String description;

    @OneToMany(mappedBy = "vehicle")
    private Set<VehiclePolygon> vehiclePolygons;

}
