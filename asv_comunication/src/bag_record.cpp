#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"                  //Interface Imu data
#include "sensor_msgs/msg/nav_sat_fix.hpp"          //Interface gps global data
#include "std_msgs/msg/float64.hpp"                 //Interface yaw data topic compass_hdg
#include "mavros_msgs/msg/rc_out.hpp"               //Interface rc out pwm value actual
#include "mavros_msgs/msg/rc_in.hpp"                //Interface rc inputs
#include "mavros_msgs/msg/override_rc_in.hpp"       //Interface rc override inputs
#include "geometry_msgs/msg/vector3.hpp"            //Interface reference_llc x->u y->r z->psi
#include "mavros_msgs/msg/state.hpp"                //Interface state ardupilot
#include "geometry_msgs/msg/pose_stamped.hpp"       //Interface gps local data
#include "asv_interfaces/msg/state_observer.hpp"    //Interface state observer
#include "asv_interfaces/msg/xbee_observer.hpp"     //Interface xbee observer
#include "geometry_msgs/msg/twist_stamped.hpp"       //Interface velocity
#include "geometry_msgs/msg/twist.hpp"              //Interface cmd vel ardupilot
#include "asv_interfaces/msg/pwm_values.hpp"        //Interface pwm values override
#include "geometry_msgs/msg/twist.hpp"              //Interface accel computed
#include "nav_msgs/msg/odometry.hpp"                //Interface gps global local data
#include "asv_interfaces/msg/state_neighbor.hpp"    //Interface state observer
#include "std_msgs/msg/float32_multi_array.hpp"          // Interface coeficientes polinomio
#include "std_msgs/msg/bool.hpp"                    //Interface armed data
#include "std_msgs/msg/float32_multi_array.hpp"     //Interface data core
#include "asv_interfaces/msg/reference_llc.hpp"     //Interface vector reference_llc x->u y->r z->psi
#include "std_msgs/msg/float64_multi_array.hpp"     // UKF output state vector



#include <rosbag2_cpp/writer.hpp>
#include <filesystem>
#include <ctime>

namespace fs = std::filesystem;

class BagRecordNode : public rclcpp::Node 
{
public:
    BagRecordNode() : Node("bag_record") 
    {
        // Obtener la fecha y hora actual
        this-> declare_parameter("my_id", 0);
        this->declare_parameter<std::string>("controller_tag", "");

        my_id = std::to_string(this->get_parameter("my_id").as_int());
        std::string controller_tag = this->get_parameter("controller_tag").as_string();

        name_id = "ASV" + my_id;
        std::time_t now = std::time(0);
        std::tm *local_time = std::localtime(&now);

        int day = local_time->tm_mday;
        int month = local_time->tm_mon + 1;

        // Si quieres dos dígitos: 05, 06, etc.
        std::string day_str = (day < 10 ? "0" : "") + std::to_string(day);
        std::string month_str = (month < 10 ? "0" : "") + std::to_string(month);

        if (controller_tag.empty()) {
            prefix = "ASV" + my_id + "-" + day_str + "-" + month_str + "-bag-";
        } else {
            prefix = "ASV" + my_id + "-" + day_str + "-" + month_str + "-" + controller_tag + "-bag-";
        }

        RCLCPP_INFO(this->get_logger(), "Bag prefix: %s", prefix.c_str());

        subscriber_param_obs = this-> create_subscription<std_msgs::msg::Float32MultiArray>("/" + name_id + "/observer/observer_param",rclcpp::SensorDataQoS(),
                std::bind(&BagRecordNode::callbackParamObs, this, std::placeholders::_1));
        subscriber_kalmangains= this-> create_subscription<std_msgs::msg::Float32MultiArray>("/" + name_id + "/observer/kalman_gains",rclcpp::SensorDataQoS(),
                std::bind(&BagRecordNode::callbackKalmanGains, this, std::placeholders::_1));
        subscriber_velocities_SG= this-> create_subscription<geometry_msgs::msg::TwistStamped>("/" + name_id + "/observer/velocities",rclcpp::SensorDataQoS(),
                std::bind(&BagRecordNode::callbackVelocitiesSG, this, std::placeholders::_1));
        subscriber_setparam= this-> create_subscription<std_msgs::msg::Bool>("/" + name_id + "/observer/set_param",rclcpp::SensorDataQoS(),
                std::bind(&BagRecordNode::callbackSetParam, this, std::placeholders::_1));        
        subscriber_state = this-> create_subscription<mavros_msgs::msg::State>("/" + name_id + "/mavros/state",1,
                std::bind(&BagRecordNode::callbackMavrosState, this, std::placeholders::_1));
        subscriber_imu = this-> create_subscription<sensor_msgs::msg::Imu>("/" + name_id + "/mavros/imu/data",rclcpp::SensorDataQoS(),
                std::bind(&BagRecordNode::callbackImuData, this, std::placeholders::_1));
        subscriber_imu_ext = this-> create_subscription<sensor_msgs::msg::Imu>("/" + name_id + "/comunication/imu_ext/data",rclcpp::SensorDataQoS(),
                std::bind(&BagRecordNode::callbackImuDataExt, this, std::placeholders::_1));
        subscriber_gps_global = this-> create_subscription<sensor_msgs::msg::NavSatFix>("/" + name_id + "/mavros/global_position/global",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackGpsGlobalData, this, std::placeholders::_1));
        subscriber_gps_= this-> create_subscription<nav_msgs::msg::Odometry>("/" + name_id + "/mavros/global_position/local",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackGpsData, this, std::placeholders::_1));
        subscriber_gps_local= this-> create_subscription<geometry_msgs::msg::PoseStamped>("/" + name_id + "/mavros/local_position/pose",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackGpsLocalData, this, std::placeholders::_1));
        subscriber_rcout = this-> create_subscription<mavros_msgs::msg::RCOut>("/" + name_id + "/mavros/rc/out",1,
                std::bind(&BagRecordNode::callbackRcoutData, this, std::placeholders::_1));
        subscriber_rcin = this-> create_subscription<mavros_msgs::msg::RCIn>("/" + name_id + "/mavros/rc/in",1,
                std::bind(&BagRecordNode::callbackRcinData, this, std::placeholders::_1));
        subscriber_rc_over_in = this-> create_subscription<mavros_msgs::msg::OverrideRCIn>("/" + name_id + "/mavros/rc/override",10,
                std::bind(&BagRecordNode::callbackRcOverinData, this, std::placeholders::_1));
        subscriber_reference = this-> create_subscription<asv_interfaces::msg::ReferenceLlc>("/" + name_id + "/control/reference_llc",1,
                std::bind(&BagRecordNode::callbackReference, this, std::placeholders::_1));
        subscriber_cmd_vel = this-> create_subscription<geometry_msgs::msg::Twist>("/" + name_id + "/mavros/setpoint_velocity/cmd_vel_unstamped"
                ,1, std::bind(&BagRecordNode::callbackCmdVel, this, std::placeholders::_1));
        subscriber_pwm = this-> create_subscription<asv_interfaces::msg::PwmValues>("/" + name_id + "/control/pwm_values",1,
                std::bind(&BagRecordNode::callbackPwms, this, std::placeholders::_1));
        subscriber_mpc_state_llc= this-> create_subscription<geometry_msgs::msg::Vector3>("/" + name_id + "/control/mpc_state_llc",1,
                std::bind(&BagRecordNode::callbackMpcStateLlc, this, std::placeholders::_1));
        subscriber_mpc_state_mlc= this-> create_subscription<geometry_msgs::msg::Vector3>("/" + name_id + "/control/mpc_state_mlc",1,
                std::bind(&BagRecordNode::callbackMpcStateMlc, this, std::placeholders::_1));
        subscriber_los_state_mlc= this-> create_subscription<geometry_msgs::msg::Vector3>("/" + name_id + "/control/los_state_mlc",1,
                std::bind(&BagRecordNode::callbackLosStateMlc, this, std::placeholders::_1));
        subscriber_data_core= this-> create_subscription<std_msgs::msg::Float32MultiArray>("/" + name_id + "/observer/data_sensors",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackDataCore, this, std::placeholders::_1));       
        subscriber_state_bejarano= this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_bejarano",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateGuilleData, this, std::placeholders::_1));
        subscriber_state_liu= this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_liu",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateLiulData, this, std::placeholders::_1));
        subscriber_state_zono= this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_zono",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateZonoData, this, std::placeholders::_1));
        subscriber_state_zono_min= this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_zono_min",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateZonoMinData, this, std::placeholders::_1));
        subscriber_state_zono_max= this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_zono_max",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateZonoMaxData, this, std::placeholders::_1));
        subscriber_states= this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateData, this, std::placeholders::_1));
        subscriber_pose= this-> create_subscription<geometry_msgs::msg::PoseStamped>("/" + name_id + "/control/pose",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackPoseData, this, std::placeholders::_1));
        subscriber_pose_neighbor= this-> create_subscription<geometry_msgs::msg::PoseStamped>("/" + name_id + "/control/pose_neighbor",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackPoseNeighborData, this, std::placeholders::_1));
        subscriber_pose_bejarano= this-> create_subscription<geometry_msgs::msg::PoseStamped>("/" + name_id + "/observer/pose_bejarano",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackPoseGuilleData, this, std::placeholders::_1));
        subscriber_pose_liu= this-> create_subscription<geometry_msgs::msg::PoseStamped>("/" + name_id + "/observer/pose_liu",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackPoseLiuData, this, std::placeholders::_1));
        subscriber_pose_zono= this-> create_subscription<geometry_msgs::msg::PoseStamped>("/" + name_id + "/observer/pose_zono",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackPoseZonoData, this, std::placeholders::_1));
        subscriber_sigmas_zono = this-> create_subscription<geometry_msgs::msg::Vector3>("/" + name_id + "/observer/sigmas_zono",1,
                std::bind(&BagRecordNode::callbackSigmaZono, this, std::placeholders::_1));
        subscriber_compass= this-> create_subscription<std_msgs::msg::Float64>("/" + name_id + "/mavros/global_position/compass_hdg",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackCompassData, this, std::placeholders::_1));
        subscriber_vel_body= this-> create_subscription<geometry_msgs::msg::TwistStamped>("/" + name_id + "/mavros/local_position/velocity_body",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackVelocityBodyData, this, std::placeholders::_1));
        subscriber_vel_local= this-> create_subscription<geometry_msgs::msg::TwistStamped>("/" + name_id + "/mavros/local_position/velocity_local",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackVelocityLocalData, this, std::placeholders::_1));
        subscriber_xbee= this-> create_subscription<asv_interfaces::msg::XbeeObserver>("/" + name_id + "/comunication/xbee_observer",1,
                std::bind(&BagRecordNode::callbackXbeeData, this, std::placeholders::_1));
        subscriber_IG = this-> create_subscription<geometry_msgs::msg::Vector3>("/" + name_id + "/control/IG_ifac",1,
                std::bind(&BagRecordNode::callbackIG, this, std::placeholders::_1));
        subscriber_ref_mlc = this-> create_subscription<std_msgs::msg::Float64>("/" + name_id + "/control/reference_mlc", 1,
                std::bind(&BagRecordNode::callbackRefMlc, this, std::placeholders::_1));
        subscriber_error_mlc = this-> create_subscription<geometry_msgs::msg::Vector3>("/" + name_id + "/control/error_mlc",1,
                std::bind(&BagRecordNode::callbackErrorMlc, this, std::placeholders::_1));
        subscriber_accel = this-> create_subscription<geometry_msgs::msg::Twist>("/" + name_id + "/control/accel_imu",1,
                std::bind(&BagRecordNode::callbackAcceleration, this, std::placeholders::_1));
        subscriber_accel_ext = this-> create_subscription<geometry_msgs::msg::Twist>("/" + name_id + "/control/accel_imu_ext",1,
                std::bind(&BagRecordNode::callbackAccelerationExt, this, std::placeholders::_1));
        subscriber_w_pred = this-> create_subscription<std_msgs::msg::Float32MultiArray>("/" + name_id + "/control/w_pred",1,
                std::bind(&BagRecordNode::callbackWPred, this, std::placeholders::_1));
        subscriber_observer_state_ukf = this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_ukf",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackObserverStateUkf, this, std::placeholders::_1));
                
        subscriber_state_estimate_ukf = this->create_subscription<std_msgs::msg::Float64MultiArray>("/" + name_id + "/observer/state_ukf",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateUkf,this,std::placeholders::_1));
        subscriber_observer_state_ukf_lowrate = this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_ukf_lowrate",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackObserverStateUkfLowrate, this, std::placeholders::_1));

        subscriber_state_estimate_ukf_unarmed = this->create_subscription<std_msgs::msg::Float64MultiArray>("/" + name_id + "/observer/state_ukf_unarmed",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateUkfUnarmed,this,std::placeholders::_1));
        subscriber_observer_state_ukf_unarmed = this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_ukf_unarmed",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackObserverStateUkfUnarmed, this, std::placeholders::_1));
        subscriber_state_estimate_ukf_lowrate = this->create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_ukf_lowrate_unarmed",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateUkfLowrateUnarmed,this,std::placeholders::_1));

        subscriber_state_estimate_zkf = this->create_subscription<std_msgs::msg::Float64MultiArray>("/" + name_id + "/observer/state_zkf_multi_rate",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateZkf,this,std::placeholders::_1));
        subscriber_observer_state_zkf = this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_zkf_multi_rate",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackObserverStateZkf, this, std::placeholders::_1));
        subscriber_state_estimate_zkf_min = this->create_subscription<std_msgs::msg::Float64MultiArray>("/" + name_id + "/observer/state_zkf_multi_rate_min",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateZkfMin,this,std::placeholders::_1));
        subscriber_observer_state_zkf_min = this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_zkf_multi_rate_min",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackObserverStateZkfMin, this, std::placeholders::_1));
        subscriber_state_estimate_zkf_max = this->create_subscription<std_msgs::msg::Float64MultiArray>("/" + name_id + "/observer/state_zkf_multi_rate_max",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackStateZkfMax,this,std::placeholders::_1));
        subscriber_observer_state_zkf_max = this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_zkf_multi_rate_max",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackObserverStateZkfMax, this, std::placeholders::_1));
        subscriber_diagnostics_zkf = this-> create_subscription<std_msgs::msg::Float64MultiArray>("/" + name_id + "/observer/zkf_multi_rate_diagnostics",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackDiagnosticsZkf, this, std::placeholders::_1));
        subcriber_observer_state_zkf_lowrate = this-> create_subscription<asv_interfaces::msg::StateObserver>("/" + name_id + "/observer/state_observer_zkf_multi_rate_lowrate",
                rclcpp::SensorDataQoS(), std::bind(&BagRecordNode::callbackObserverStateZkfLowrate, this, std::placeholders::_1));
    	RCLCPP_INFO(this->get_logger(), "Bag Record Node has been started.");
    }

private:

    void callbackParamObs(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/observer_param", "std_msgs/msg/Float32MultiArray", time_stamp);
        }
    }
    void callbackKalmanGains(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/kalman_gains", "std_msgs/msg/Float32MultiArray", time_stamp);
        }
    }
    void callbackVelocitiesSG(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/velocities", "geometry_msgs/msg/TwistStamped", time_stamp);
        }
    }
    void callbackSetParam(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/set_param", "std_msgs/msg/Bool", time_stamp);
        }
    }

    void callbackXbeeData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/comunication/xbee_observer", "asv_interfaces/msg/XbeeObserver", time_stamp);
        }
    }

    void callbackVelocityBodyData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/local_position/velocity_body", "geometry_msgs/msg/TwistStamped", time_stamp);
        }
    }

    void callbackVelocityLocalData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/local_position/velocity_local", "geometry_msgs/msg/TwistStamped", time_stamp);
        }
    }

    void callbackCompassData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/global_position/compass_hdg", "std_msgs/msg/Float64", time_stamp);
        }
    }

    void callbackPoseData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/pose", "geometry_msgs/msg/PoseStamped", time_stamp);
        }
    }

    void callbackPoseNeighborData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/pose_neighbor", "geometry_msgs/msg/PoseStamped", time_stamp);
        }
    }

    void callbackPoseGuilleData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/pose_bejarano", "geometry_msgs/msg/PoseStamped", time_stamp);
        }
    }

    void callbackPoseLiuData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/pose_liu", "geometry_msgs/msg/PoseStamped", time_stamp);
        }
    }

    void callbackPoseZonoData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/pose_zono", "geometry_msgs/msg/PoseStamped", time_stamp);
        }
    }

    void callbackDataCore(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/data_sensors", "std_msgs/msg/Float32MultiArray", time_stamp);
        }
    }

    void callbackStateGuilleData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_bejarano", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackStateLiulData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_liu", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackStateZonoData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_zono", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    // callback of ukf state observer, which is a StateObserver message
    void callbackObserverStateUkf(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_ukf", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    // Callback of ukf state vector, which is a Float64MultiArray with the 12 states of the system
    void callbackStateUkf(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_ukf", "std_msgs/msg/Float64MultiArray", time_stamp);
        }
    }

    // Adding a separate callback for the low-rate UKF output, which is published only when a low-rate packet is incorporated. 
    // This allows us to compare the high-rate UKF output (which is published at IMU rate) with the low-rate one, and see the effect of incorporating the low-rate measurements on the state estimate. 
    // The low-rate UKF output is expected to have better accuracy but lower update rate, while the high-rate one may be noisier but more responsive. 
    // By recording both, we can analyze the trade-offs and benefits of each approach in post-processing.
    void callbackObserverStateUkfLowrate(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_ukf_lowrate", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackObserverStateUkfUnarmed(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_ukf_unarmed", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackStateUkfUnarmed(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_ukf_unarmed", "std_msgs/msg/Float64MultiArray", time_stamp);
        }
    }

    void callbackStateUkfLowrateUnarmed(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_ukf_lowrate_unarmed", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackObserverStateZkf(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_zkf_multi_rate", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackObserverStateZkfLowrate(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_zkf_multi_rate_lowrate", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackObserverStateZkfMin(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_zkf_multi_rate_min", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackObserverStateZkfMax(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_zkf_multi_rate_max", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackStateZkf(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_zkf_multi_rate", "std_msgs/msg/Float64MultiArray", time_stamp);
        }
    }


    void callbackStateZkfMin(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_zkf_multi_rate_min", "std_msgs/msg/Float64MultiArray", time_stamp);
        }
    }

    void callbackStateZkfMax(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_zkf_multi_rate_max", "std_msgs/msg/Float64MultiArray", time_stamp);
        }
    }

    void callbackDiagnosticsZkf(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/zkf_multi_rate_diagnostics", "std_msgs/msg/Float64MultiArray", time_stamp);
        }
    }

    void callbackStateZonoMinData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_zono_min", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackStateZonoMaxData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer_zono_max", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackSigmaZono(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/sigmas_zono", "geometry_msgs/msg/Vector3", time_stamp);
        }
    }

    void callbackStateData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/observer/state_observer", "asv_interfaces/msg/StateObserver", time_stamp);
        }
    }

    void callbackGpsGlobalData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/global_position/global", "sensor_msgs/msg/NavSatFix", time_stamp);
        }
    }

    void callbackGpsLocalData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/local_position/pose", "geometry_msgs/msg/PoseStamped", time_stamp);
        }
    }

    void callbackGpsData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/global_position/local", "nav_msgs/msg/Odometry", time_stamp);
        }
    }

    void callbackRcoutData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/rc/out", "mavros_msgs/msg/RCOut", time_stamp);
        }
    }

    void callbackRcinData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/rc/in", "mavros_msgs/msg/RCIn", time_stamp);
        }
    }

    void callbackRcOverinData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/rc/override", "mavros_msgs/msg/OverrideRCIn", time_stamp);
        }
    }

    void callbackReference(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/reference_llc", "asv_interfaces/msg/ReferenceLlc", time_stamp);
        }
    }

    void callbackCmdVel(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/setpoint_velocity/cmd_vel_unstamped", "geometry_msgs/msg/Twist", time_stamp);
        }
    }

    void callbackPwms(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/pwm_values", "asv_interfaces/msg/PwmValues", time_stamp);
        }
    }

    void callbackMpcStateLlc(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/mpc_state_llc", "geometry_msgs/msg/Vector3", time_stamp);
        }
    }

    void callbackMpcStateMlc(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/mpc_state_mlc", "geometry_msgs/msg/Vector3", time_stamp);
        }
    }

    void callbackLosStateMlc(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/los_state_mlc", "geometry_msgs/msg/Vector3", time_stamp);
        }
    }

    void callbackImuData(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/mavros/imu/data", "sensor_msgs/msg/Imu", time_stamp);
        }
    }

    void callbackImuDataExt(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/comunication/imu_ext/data", "sensor_msgs/msg/Imu", time_stamp);
        }
    }

    void callbackMavrosState(const mavros_msgs::msg::State::SharedPtr msg)
    {
        if(armed != msg->armed){
            if(msg->armed == true){
                std::string current_directory = fs::current_path();
                int max_bag = 0;
                for (const auto &entry : fs::directory_iterator(current_directory))
                {
                    if (entry.is_directory()    )
                    {
                        std::string directory_name = entry.path().filename().string();
                        if (directory_name.compare(0, prefix.length(), prefix) == 0) {
                            int bag_num = std::stoi(directory_name.substr(prefix.length()));
                            if(bag_num >= max_bag){
                                max_bag = bag_num+1;
                            }
                        } 
                    }
                }
                name_bag = prefix + std::to_string(max_bag);
                writer_ = std::make_unique<rosbag2_cpp::Writer>();
                writer_->open(name_bag);
            }else{
                writer_->close();
            }
        }
        armed= msg->armed;
    }

    void callbackIG(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/IG_ifac", "geometry_msgs/msg/Vector3", time_stamp);
        }
    }

    void callbackRefMlc(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/reference_mlc", "std_msgs/msg/Float64", time_stamp);
        }
    }

    void callbackErrorMlc(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/error_mlc", "geometry_msgs/msg/Vector3", time_stamp);
        }
    }

    void callbackAcceleration(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/accel_imu", "geometry_msgs/msg/Twist", time_stamp);
        }
    }

    void callbackAccelerationExt(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/accel_imu_ext", "geometry_msgs/msg/Twist", time_stamp);
        }
    }
    
    void callbackWPred(const std::shared_ptr<rclcpp::SerializedMessage> msg) 
    {
        if(armed==true){
            rclcpp::Time time_stamp = this->now();
            writer_->write(msg, "/" + name_id + "/control/w_pred", "std_msgs/msg/Float32MultiArray", time_stamp);
        }
    }
   

    std::string my_id, name_id;
    std::string name_bag;
    bool armed = false;
    std::string prefix;
    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr subscriber_state;
    std::unique_ptr<rosbag2_cpp::Writer> writer_;

    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscriber_param_obs;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscriber_kalmangains;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subscriber_velocities_SG;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscriber_setparam;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscriber_imu;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscriber_imu_ext;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr subscriber_gps_global;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscriber_gps_local;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscriber_gps_;
    rclcpp::Subscription<mavros_msgs::msg::RCOut>::SharedPtr subscriber_rcout;
    rclcpp::Subscription<mavros_msgs::msg::RCIn>::SharedPtr subscriber_rcin;
    rclcpp::Subscription<mavros_msgs::msg::OverrideRCIn>::SharedPtr subscriber_rc_over_in;
    rclcpp::Subscription<asv_interfaces::msg::ReferenceLlc>::SharedPtr subscriber_reference;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscriber_cmd_vel;
    rclcpp::Subscription<asv_interfaces::msg::PwmValues>::SharedPtr subscriber_pwm;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr subscriber_mpc_state_llc;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr subscriber_mpc_state_mlc;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr subscriber_los_state_mlc;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_states;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscriber_pose_liu;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_state_liu;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_state_zono;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_state_zono_min;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_state_zono_max;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscriber_pose_zono;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr subscriber_sigmas_zono;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscriber_pose_bejarano;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscriber_data_core; 
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_state_bejarano;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscriber_pose;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscriber_pose_neighbor;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscriber_compass;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subscriber_vel_local;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subscriber_vel_body;
    rclcpp::Subscription<asv_interfaces::msg::XbeeObserver>::SharedPtr subscriber_xbee;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscriber_ref_mlc;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr subscriber_IG;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr subscriber_error_mlc;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscriber_accel;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscriber_accel_ext;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscriber_w_pred;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_observer_state_ukf;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscriber_state_estimate_ukf;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_observer_state_ukf_lowrate;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscriber_state_estimate_ukf_unarmed;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_observer_state_ukf_unarmed;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_state_estimate_ukf_lowrate;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscriber_state_estimate_zkf;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_observer_state_zkf;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscriber_state_estimate_zkf_min;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_observer_state_zkf_min;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscriber_state_estimate_zkf_max;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subscriber_observer_state_zkf_max;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscriber_diagnostics_zkf;
    rclcpp::Subscription<asv_interfaces::msg::StateObserver>::SharedPtr subcriber_observer_state_zkf_lowrate;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<BagRecordNode>(); 
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}