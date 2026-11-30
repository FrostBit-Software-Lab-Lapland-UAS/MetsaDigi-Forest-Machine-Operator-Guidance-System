package sbg_driver.msg.dds;

import us.ihmc.fastddsjava.cdr.CDRBuffer;
import us.ihmc.jros2.ROS2Message;

public class SbgEkfStatus implements ROS2Message<SbgEkfStatus>
{
   public static final java.lang.String name = "sbg_driver::msg::dds_::SbgEkfStatus_";

   // 0=UNINITIALIZED, 1=VERTICAL_GYRO, 2=AHRS, 3=NAV_VELOCITY, 4=NAV_POSITION
   private byte solution_mode_;
   private boolean attitude_valid_;
   private boolean heading_valid_;
   private boolean velocity_valid_;
   private boolean position_valid_;
   private boolean vert_ref_used_;
   private boolean mag_ref_used_;
   private boolean gps1_vel_used_;
   private boolean gps1_pos_used_;
   private boolean gps1_hdt_used_;
   private boolean gps2_vel_used_;
   private boolean gps2_pos_used_;
   private boolean gps2_hdt_used_;
   private boolean odo_used_;
   private boolean dvl_bt_used_;
   private boolean dvl_wt_used_;
   private boolean vel1_used_;
   private boolean usbl_used_;
   private boolean air_data_used_;
   private boolean zupt_used_;
   private boolean align_valid_;
   private boolean depth_used_;
   private boolean zaru_used_;

   public SbgEkfStatus()
   {
   }

   @Override
   public int calculateSizeBytes(int currentAlignment)
   {
      int initialAlignment = currentAlignment;

      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // solution_mode_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // attitude_valid_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // heading_valid_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // velocity_valid_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // position_valid_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // vert_ref_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // mag_ref_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // gps1_vel_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // gps1_pos_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // gps1_hdt_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // gps2_vel_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // gps2_pos_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // gps2_hdt_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // odo_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // dvl_bt_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // dvl_wt_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // vel1_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // usbl_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // air_data_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // zupt_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // align_valid_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // depth_used_
      currentAlignment += 1 + CDRBuffer.alignment(currentAlignment, 1); // zaru_used_

      return currentAlignment - initialAlignment;
   }

   @Override
   public void serialize(CDRBuffer buffer)
   {
      buffer.writeByte(solution_mode_);
      buffer.writeBoolean(attitude_valid_);
      buffer.writeBoolean(heading_valid_);
      buffer.writeBoolean(velocity_valid_);
      buffer.writeBoolean(position_valid_);
      buffer.writeBoolean(vert_ref_used_);
      buffer.writeBoolean(mag_ref_used_);
      buffer.writeBoolean(gps1_vel_used_);
      buffer.writeBoolean(gps1_pos_used_);
      buffer.writeBoolean(gps1_hdt_used_);
      buffer.writeBoolean(gps2_vel_used_);
      buffer.writeBoolean(gps2_pos_used_);
      buffer.writeBoolean(gps2_hdt_used_);
      buffer.writeBoolean(odo_used_);
      buffer.writeBoolean(dvl_bt_used_);
      buffer.writeBoolean(dvl_wt_used_);
      buffer.writeBoolean(vel1_used_);
      buffer.writeBoolean(usbl_used_);
      buffer.writeBoolean(air_data_used_);
      buffer.writeBoolean(zupt_used_);
      buffer.writeBoolean(align_valid_);
      buffer.writeBoolean(depth_used_);
      buffer.writeBoolean(zaru_used_);
   }

   @Override
   public void deserialize(CDRBuffer buffer)
   {
      solution_mode_ = buffer.readByte();
      attitude_valid_ = buffer.readBoolean();
      heading_valid_ = buffer.readBoolean();
      velocity_valid_ = buffer.readBoolean();
      position_valid_ = buffer.readBoolean();
      vert_ref_used_ = buffer.readBoolean();
      mag_ref_used_ = buffer.readBoolean();
      gps1_vel_used_ = buffer.readBoolean();
      gps1_pos_used_ = buffer.readBoolean();
      gps1_hdt_used_ = buffer.readBoolean();
      gps2_vel_used_ = buffer.readBoolean();
      gps2_pos_used_ = buffer.readBoolean();
      gps2_hdt_used_ = buffer.readBoolean();
      odo_used_ = buffer.readBoolean();
      dvl_bt_used_ = buffer.readBoolean();
      dvl_wt_used_ = buffer.readBoolean();
      vel1_used_ = buffer.readBoolean();
      usbl_used_ = buffer.readBoolean();
      air_data_used_ = buffer.readBoolean();
      zupt_used_ = buffer.readBoolean();
      align_valid_ = buffer.readBoolean();
      depth_used_ = buffer.readBoolean();
      zaru_used_ = buffer.readBoolean();
   }

   @Override
   public void set(SbgEkfStatus from)
   {
      solution_mode_ = from.solution_mode_;
      attitude_valid_ = from.attitude_valid_;
      heading_valid_ = from.heading_valid_;
      velocity_valid_ = from.velocity_valid_;
      position_valid_ = from.position_valid_;
      vert_ref_used_ = from.vert_ref_used_;
      mag_ref_used_ = from.mag_ref_used_;
      gps1_vel_used_ = from.gps1_vel_used_;
      gps1_pos_used_ = from.gps1_pos_used_;
      gps1_hdt_used_ = from.gps1_hdt_used_;
      gps2_vel_used_ = from.gps2_vel_used_;
      gps2_pos_used_ = from.gps2_pos_used_;
      gps2_hdt_used_ = from.gps2_hdt_used_;
      odo_used_ = from.odo_used_;
      dvl_bt_used_ = from.dvl_bt_used_;
      dvl_wt_used_ = from.dvl_wt_used_;
      vel1_used_ = from.vel1_used_;
      usbl_used_ = from.usbl_used_;
      air_data_used_ = from.air_data_used_;
      zupt_used_ = from.zupt_used_;
      align_valid_ = from.align_valid_;
      depth_used_ = from.depth_used_;
      zaru_used_ = from.zaru_used_;
   }

   public byte getSolutionMode() { return solution_mode_; }
   public void setSolutionMode(byte solution_mode_) { this.solution_mode_ = solution_mode_; }

   public boolean isAttitudeValid() { return attitude_valid_; }
   public boolean isHeadingValid() { return heading_valid_; }
   public boolean isVelocityValid() { return velocity_valid_; }
   public boolean isPositionValid() { return position_valid_; }
   public boolean isAlignValid() { return align_valid_; }
   public boolean isGps1PosUsed() { return gps1_pos_used_; }
   public boolean isGps1VelUsed() { return gps1_vel_used_; }
}
