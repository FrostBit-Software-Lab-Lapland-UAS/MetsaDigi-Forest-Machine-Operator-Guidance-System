package sbg_driver.msg.dds;

import us.ihmc.fastddsjava.cdr.CDRBuffer;
import us.ihmc.jros2.ROS2Message;

public class SbgEkfNav implements ROS2Message<SbgEkfNav>
{
   public static final java.lang.String name = "sbg_driver::msg::dds_::SbgEkfNav_";

   private final std_msgs.msg.dds.Header header_;
   private int time_stamp_;
   private final geometry_msgs.msg.dds.Vector3 velocity_;
   private final geometry_msgs.msg.dds.Vector3 velocity_accuracy_;
   private double latitude_;
   private double longitude_;
   private double altitude_;
   private float undulation_;
   private final geometry_msgs.msg.dds.Vector3 position_accuracy_;
   private final SbgEkfStatus status_;

   public SbgEkfNav()
   {
      header_ = new std_msgs.msg.dds.Header();
      velocity_ = new geometry_msgs.msg.dds.Vector3();
      velocity_accuracy_ = new geometry_msgs.msg.dds.Vector3();
      position_accuracy_ = new geometry_msgs.msg.dds.Vector3();
      status_ = new SbgEkfStatus();
   }

   @Override
   public int calculateSizeBytes(int currentAlignment)
   {
      int initialAlignment = currentAlignment;

      currentAlignment += header_.calculateSizeBytes(currentAlignment);
      currentAlignment += 4 + CDRBuffer.alignment(currentAlignment, 4); // time_stamp_
      currentAlignment += velocity_.calculateSizeBytes(currentAlignment);
      currentAlignment += velocity_accuracy_.calculateSizeBytes(currentAlignment);
      currentAlignment += 8 + CDRBuffer.alignment(currentAlignment, 8); // latitude_
      currentAlignment += 8 + CDRBuffer.alignment(currentAlignment, 8); // longitude_
      currentAlignment += 8 + CDRBuffer.alignment(currentAlignment, 8); // altitude_
      currentAlignment += 4 + CDRBuffer.alignment(currentAlignment, 4); // undulation_
      currentAlignment += position_accuracy_.calculateSizeBytes(currentAlignment);
      currentAlignment += status_.calculateSizeBytes(currentAlignment);

      return currentAlignment - initialAlignment;
   }

   @Override
   public void serialize(CDRBuffer buffer)
   {
      header_.serialize(buffer);
      buffer.writeInt(time_stamp_);
      velocity_.serialize(buffer);
      velocity_accuracy_.serialize(buffer);
      buffer.writeDouble(latitude_);
      buffer.writeDouble(longitude_);
      buffer.writeDouble(altitude_);
      buffer.writeFloat(undulation_);
      position_accuracy_.serialize(buffer);
      status_.serialize(buffer);
   }

   @Override
   public void deserialize(CDRBuffer buffer)
   {
      header_.deserialize(buffer);
      time_stamp_ = buffer.readInt();
      velocity_.deserialize(buffer);
      velocity_accuracy_.deserialize(buffer);
      latitude_ = buffer.readDouble();
      longitude_ = buffer.readDouble();
      altitude_ = buffer.readDouble();
      undulation_ = buffer.readFloat();
      position_accuracy_.deserialize(buffer);
      status_.deserialize(buffer);
   }

   @Override
   public void set(SbgEkfNav from)
   {
      header_.set(from.header_);
      time_stamp_ = from.time_stamp_;
      velocity_.set(from.velocity_);
      velocity_accuracy_.set(from.velocity_accuracy_);
      latitude_ = from.latitude_;
      longitude_ = from.longitude_;
      altitude_ = from.altitude_;
      undulation_ = from.undulation_;
      position_accuracy_.set(from.position_accuracy_);
      status_.set(from.status_);
   }

   public std_msgs.msg.dds.Header getHeader() { return header_; }
   public int getTimeStamp() { return time_stamp_; }
   public void setTimeStamp(int time_stamp_) { this.time_stamp_ = time_stamp_; }
   public geometry_msgs.msg.dds.Vector3 getVelocity() { return velocity_; }
   public geometry_msgs.msg.dds.Vector3 getVelocityAccuracy() { return velocity_accuracy_; }
   public double getLatitude() { return latitude_; }
   public void setLatitude(double latitude_) { this.latitude_ = latitude_; }
   public double getLongitude() { return longitude_; }
   public void setLongitude(double longitude_) { this.longitude_ = longitude_; }
   public double getAltitude() { return altitude_; }
   public void setAltitude(double altitude_) { this.altitude_ = altitude_; }
   public float getUndulation() { return undulation_; }
   public void setUndulation(float undulation_) { this.undulation_ = undulation_; }
   public geometry_msgs.msg.dds.Vector3 getPositionAccuracy() { return position_accuracy_; }
   public SbgEkfStatus getStatus() { return status_; }
}
