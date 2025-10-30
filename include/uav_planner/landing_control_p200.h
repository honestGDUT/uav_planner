#include <ros/ros.h>
#include <iostream>
#include <cmath>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <sensor_msgs/Imu.h>
#include <mavros_msgs/PositionTarget.h>
#include <sensor_msgs/NavSatFix.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Bool.h>
#include "std_msgs/Int32.h"
#include <std_msgs/UInt32.h>
#include <std_msgs/Float64.h>
#include "offboard_control.h"
#include "px4_control_cfg.h"
#include <tf/transform_datatypes.h>
#include <eigen3/Eigen/Eigen>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include <eigen3/Eigen/Eigenvalues>

#include "WGS84toCartesian.hpp"
#include <aruco_msgs/MarkerArray.h>
#include <uav_planner/DebugInfo.h>

using namespace std;
using namespace Eigen;

class PX4Landing {
 public:
    /**
     *默认构造函数
     */
    PX4Landing(const ros::NodeHandle& nh, const ros::NodeHandle& nh_private);
    /**
     * 析构函数
     */
    ~PX4Landing();
    void Initialize();
   OffboardControl OffboardControl_;
 private:
  ros::NodeHandle nh_;
  ros::NodeHandle nh_private_;
  ros::Timer cmdloop_timer_;
  void CmdLoopCallback(const ros::TimerEvent& event);
  void LandingStateUpdate();
  void ArPoseSmallCallback(const geometry_msgs::PoseStamped::ConstPtr& transform_msg);
  void ArPoseBigCallback(const geometry_msgs::PoseStamped::ConstPtr& transform_msg);
  void GpsCallback(const sensor_msgs::NavSatFix::ConstPtr &msg);
  void Px4PosCallback(const geometry_msgs::PoseStamped::ConstPtr &msg);
  void GlobalPosCallback(const sensor_msgs::NavSatFix::ConstPtr &msg);
  void Px4VelCallback(const geometry_msgs::TwistStamped::ConstPtr &msg);
  void Px4RelAltCallback(const std_msgs::Float64::ConstPtr &msg);
  void Px4StateCallback(const mavros_msgs::State::ConstPtr& msg);
  void cmdCallback(const std_msgs::Int32::ConstPtr& msg);
  void imuCallback(const sensor_msgs::Imu::ConstPtr& msg);
  bool land_detector();
  void gps_to_local(float &local_E, float &local_N,
                  const float &target_lat, const float &target_lon,
                    const float &ref_E, const float &ref_N,
                      const float &ref_lat, const float &ref_lon);
  
  Eigen::Vector4d LandingPidProcess(Eigen::Vector3d &currentPos,float currentYaw,Eigen::Vector3d &expectPos,float expectYaw);
  Eigen::Vector3d temp_pos_drone;
  Eigen::Vector3d posxyz_target;//期望飞机的空间位置
  Eigen::Vector3d velxy_posz_target;//offboard模式下，发送给飞控的期望值
  Eigen::Vector3d ar_pose_big_;  //大二维码相对飞机位置
  Eigen::Vector3d ar_pose_small_; //小二维码相对飞机位置
  Eigen::Vector3d  px4_pose_; //接收来自飞控的飞机位置 
  Eigen::Vector3d  px4_vel_; //接收来自飞控的飞机速度
  Eigen::Vector3d desire_pose_;//期望的飞机相对降落板的位置
  Eigen::Vector3d desire_pose_approach;//期望的飞机相对降落板的位置
  float desire_yaw_;//期望的飞机相对降落板的偏航角
  mavros_msgs::State px4_state_;//飞机的状态
  double rel_alt_;//飞机的真实高度
  mavros_msgs::SetMode mode_cmd_; 
  mavros_msgs::CommandBool arm_cmd_;  //spx

   // 参数
    double landing_velocity_threshold_;    // 着陆速度阈值 (m/s)
    double landing_altitude_threshold_;    // 着陆高度阈值 (m)
    double landing_tilt_threshold_;        // 着陆倾斜角阈值 (度)
    double max_landing_duration_;          // 最大着陆检测持续时间 (秒)
    
    // 内部状态
    geometry_msgs::PoseStamped local_position_;
    geometry_msgs::TwistStamped velocity_;
    ros::Time landing_start_time_;
    bool was_in_land_mode_;
    sensor_msgs::Imu imu_data_;
    bool landing_detected_ = false;

  enum State_t
	{
		MANUAL_CTRL = 1, // px4ctrl is deactived. FCU is controled by the remote controller only
		AUTO_HOVER, // px4ctrl is actived, it will keep the drone hover from odom measurments while waiting for commands from PositionCommand topic.
		CMD_CTRL,	// px4ctrl is actived, and controling the drone.
		AUTO_TAKEOFF,
		AUTO_LAND
	};


  int approach_count = 0;
  int small_count = 0;
  int detect_count = 0;
  int land_count = 0;
  int Thres_count_approach;
  int Thres_count_small;
  int Thres_count_detect;
  int Thres_count_land;
  float Thres_height_small;
  std_msgs::Int32 command;

  bool is_gps_received_ = false;
  float mavLat_;
  float mavLon_;
  float mavLat_init_;
  float mavLon_init_;
  float mavPE_init_;
  float mavPN_init_; 
  float target_latitude_;
  float target_longitude_;
  float target_altitude_;

  // TF相关
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  
  // 标签帧名称
  std::string small_tag_frame_ = "aruco_marker_1";  // 假设标签1是小标签
  std::string big_tag_frame_ = "aruco_marker_2";    // 假设标签2是大标签

  float v_heading_;//飞机的速度方向
  float landing_vel;
  float scale_factor;
  float search_alt_;
  float big_marker_id_;
  float small_marker_id_;
  float big_marker_size;
  float small_marker_size;
  float markers_yaw_;//二维码相对飞机的偏航角
  float landoverH_;
  float landoverH_tag_;
  float landoverXY_;
  bool detect_state;//是否检测到降落板标志位
  bool detect_small;//是否检测到小二维码
  bool detect_big;//是否检测到大二维码
  Eigen::Vector4d desire_vel_;
	Eigen::Vector3d desire_xyVel_;
	float desire_yawVel_;
  S_PID s_PidXY,s_PidZ,s_PidYaw;
  S_PID_ITEM s_PidItemX;
  S_PID_ITEM s_PidItemY;
  S_PID_ITEM s_PidItemZ;
  S_PID_ITEM s_PidItemYaw;
  enum
 {
  WAITING,		//等待offboard模式
  CHECKING,		//检查飞机状态
  PREPARE,		//起飞到指定高度
  GPS_POINT, //飞到搜索位置
  SEARCH,		//搜索
  APPROACH,   //水平接近
  ALIGN,     //旋转对齐二维码的方向
  LANDING,	    //检测到降落板，开始引导降落降落
  LANDING_SMALL,  //小二维码引导降落
  LANDOVER,		//结束，切AUTO.LAND		
}LandingState = WAITING;//初始状态WAITING

  ros::Publisher debug_pub_;
  ros::Subscriber ar_pose_small_sub_;
  ros::Subscriber ar_pose_big_sub_;  
  ros::Subscriber gps_sub_;
  ros::Subscriber position_sub_;
  ros::Subscriber global_pos_sub_;
  ros::Subscriber mavtwistSub_;
  ros::Subscriber rel_alt_sub_;
  ros::Subscriber imu_sub_;
  ros::Subscriber state_sub_;
  ros::ServiceClient set_mode_client_;
  ros::ServiceClient arming_client_; //spx
  ros::Subscriber cmd_sub;//spx
};
