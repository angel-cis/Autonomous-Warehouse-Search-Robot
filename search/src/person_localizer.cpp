#include <search/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <stdexcept>
#include <deque>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;
namespace {
/**
 * Converts a ROS timestamp to seconds so image timestamps can be compared
 * with the configured synchronization tolerance.
 */
double stampSec(const builtin_interfaces::msg::Time &t) {
  return static_cast<double>(t.sec)+1e-9*static_cast<double>(t.nanosec);
}

/**
 * Rejects unset timestamps. Zero is commonly used for placeholder sensor data
 * and should not be treated as a valid observation time.
 */
bool stamped(const builtin_interfaces::msg::Time &t) { return t.sec!=0 || t.nanosec!=0; }
}

/**
 * Turns timestamped person detections and registered depth into map-frame
 * observations. This node only subscribes and publishes perception markers;
 * it never sends navigation goals.
 */
// 
namespace search {
}

namespace PersonTracker {

}

public:
  /**
   * Declares topics and localization thresholds, validates the parameters,
   * and connects subscriptions, timers, and the marker publisher.
   */
  explicit PersonLocalizer(rclcpp::Node & node)
  : Node("person_localizer"), tracker_(*this),
    buffer_(std::make_shared<tf2_ros::Buffer>(get_clock())),
    listener_(std::make_shared<tf2_ros::TransformListener>(*buffer_)) {
    const auto depth_topic=declare_parameter<std::string>("depth_topic", "/camera/depth/image_raw");
    const auto info_topic=declare_parameter<std::string>("camera_info_topic", "/camera/color/camera_info");
    const auto detection_topic=declare_parameter<std::string>("detections_topic", "/people/detections");
    const auto trigger_topic=declare_parameter<std::string>("trigger_topic", "/trigger");
    min_confidence_=node_.declare_parameter<double>("min_confidence",0.60);
    max_delta_=node_.declare_parameter<double>("max_image_delta_seconds",0.08);
    depth_min_=node_.declare_parameter<double>("min_depth_m",0.35);
    depth_max_=node_.declare_parameter<double>("max_depth_m",8.0);
    torso_valid_fraction_=node_.declare_parameter<double>("min_torso_valid_fraction",.25);
    torso_consensus_=node_.declare_parameter<double>("min_torso_depth_consensus",.60);
    torso_max_mad_=node_.declare_parameter<double>("max_torso_depth_mad_m",.35);
    merge_radius_=node_.declare_parameter<double>("merge_radius_m",0.60);
    frame_sep_=node_.declare_parameter<double>("min_frame_separation_seconds",0.20);
    min_hits_=node_.declare_parameter<int>("confirmation_hits",2);
    report_path_=node_.declare_parameter<std::string>("report_csv_path","warehouse_people.csv");
    if(!std::isfinite(min_confidence_)||min_confidence_<=0||min_confidence_>1||
       !std::isfinite(max_delta_)||max_delta_<=0||
       !std::isfinite(depth_min_)||!std::isfinite(depth_max_)||
       depth_min_<=0||depth_max_<=depth_min_||
       !std::isfinite(merge_radius_)||merge_radius_<=0||
       !std::isfinite(frame_sep_)||frame_sep_<0||min_hits_<1||
       !std::isfinite(torso_valid_fraction_)||torso_valid_fraction_<=0||
       torso_valid_fraction_>1||!std::isfinite(torso_consensus_)||
       torso_consensus_<=0||torso_consensus_>1||
       !std::isfinite(torso_max_mad_)||torso_max_mad_<0)
      throw std::runtime_error("Invalid person_localizer ROS parameters");

    depth_sub_=create_subscription<sensor_msgs::msg::Image>(
      depth_topic,rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr m){onDepth(std::move(m));});
    info_sub_=create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic,rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){
        std::lock_guard<std::mutex> lock(state_mutex_);
        calibration_=std::move(m);
      });
    detections_sub_=create_subscription<vision_msgs::msg::Detection2DArray>(
      detection_topic,rclcpp::SensorDataQoS(),
      [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr m){
        if(!stamped(m->header.stamp))return;
        std::lock_guard<std::mutex> lock(state_mutex_);
        ++received_frames_;
        if(m->detections.empty())return;
        pending_.push_back({std::move(m),std::chrono::steady_clock::now()});
        while(pending_.size()>30)pending_.pop_front();
      });
    markers_pub_=create_publisher<visualization_msgs::msg::MarkerArray>(
      "/people/markers",rclcpp::QoS(5).reliable().transient_local());
    fusion_timer_=create_wall_timer(100ms,[this]{processPending();});
    marker_timer_=create_wall_timer(500ms,[this]{publishMarkers();});
    RCLCPP_INFO(get_logger(),"Perception only: %s and %s -> %s -> /people/markers. NO navigation goals.",
                depth_topic.c_str(),info_topic.c_str(),detection_topic.c_str());
    
    
  }

  /**
   * Writes confirmed tracks to the configured CSV and reports final counts
   * for confirmed people, accepted detections, and rejected observations.
   */
  void printFinalReport() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::ofstream csv(report_path_);
    if(csv)csv<<"person_id,map_x_m,map_y_m,detections,observation_scatter_m\n";
    else RCLCPP_ERROR(get_logger(),"Could not open person report CSV: %s",report_path_.c_str());
    int count=0;
    for(const auto &person:people_) {
      if(person.hits<min_hits_)continue;
      ++count;
      const double spread=search_core::positionScatter(person);
      RCLCPP_INFO(get_logger(),"Person %d: map (%.3f, %.3f); %d detections; scatter %.3f m",
                  person.id,person.x,person.y,person.hits,spread);
      if(csv)csv<<person.id<<","<<person.x<<","<<person.y<<","<<person.hits<<","<<spread<<"\n";
    }
    RCLCPP_INFO(get_logger(),"FINAL: %d confirmed people. CSV: %s",count,report_path_.c_str());
    RCLCPP_INFO(get_logger(),"Quality: frames=%llu accepted=%llu depth_reject=%llu tf_reject=%llu",
                static_cast<unsigned long long>(received_frames_),
                static_cast<unsigned long long>(accepted_),
                static_cast<unsigned long long>(depth_rejected_),
                static_cast<unsigned long long>(tf_rejected_));
  }

private:
  /**
   * Holds a detection batch while waiting briefly for matching depth or TF.
   * The wall-clock arrival time limits how long each batch is retried.
   */
  struct Pending {
    vision_msgs::msg::Detection2DArray::ConstSharedPtr detections;
    std::chrono::steady_clock::time_point received_at;
  };

  /**
   * Reads and validates one depth pixel. Float samples remain in meters,
   * while 16-bit samples are converted from millimeters. Byte order is
   * normalized before copying the native numeric value.
   */
  static bool depthAt(const sensor_msgs::msg::Image &image,int u,int v,double &meters) {
    if(u<0||v<0||u>=static_cast<int>(image.width)||v>=static_cast<int>(image.height))return false;
    if(image.encoding!="32FC1"&&image.encoding!="16UC1")return false;
    const size_t bytes=(image.encoding=="32FC1")?4:2;
    if(static_cast<size_t>(image.step)<static_cast<size_t>(image.width)*bytes)return false;
    const size_t offset=static_cast<size_t>(v)*image.step+static_cast<size_t>(u)*bytes;
    if(offset+bytes>image.data.size())return false;
    std::array<uint8_t,4> buffer{};
    std::memcpy(buffer.data(),image.data.data()+offset,bytes);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    if(image.is_bigendian)std::reverse(buffer.begin(),buffer.begin()+bytes);
#else
    if(!image.is_bigendian)std::reverse(buffer.begin(),buffer.begin()+bytes);
#endif
    if(bytes==4){float raw;std::memcpy(&raw,buffer.data(),4);meters=raw;}
    else{uint16_t raw;std::memcpy(&raw,buffer.data(),2);meters=raw*.001;}
    return std::isfinite(meters)&&meters>0;
  }

  /**
   * Estimates a stable torso depth from a detector bounding box. It samples
   * the central torso region, requires enough valid samples, and rejects
   * distributions that lack sufficient consensus or are too spread out.
   */
  std::optional<double> torsoDepth(const sensor_msgs::msg::Image &image,
                                   const vision_msgs::msg::Detection2D &det) const {
    const double u=det.bbox.center.position.x,v=det.bbox.center.position.y;
    const double w=det.bbox.size_x,h=det.bbox.size_y;
    if(!std::isfinite(u)||!std::isfinite(v)||!std::isfinite(w)||!std::isfinite(h)||
       w<8||h<8)return std::nullopt;
    // Central 46% x 34% of the box, so samples land on the body rather than
    // the background around it, on a grid of about 23 x 23 whatever its size.
    const int xa=std::max(0,int(std::floor(u-.23*w)));
    const int xb=std::min(int(image.width)-1,int(std::ceil(u+.23*w)));
    const int ya=std::max(0,int(std::floor(v-.17*h)));
    const int yb=std::min(int(image.height)-1,int(std::ceil(v+.17*h)));
    if(xb<=xa||yb<=ya)return std::nullopt;
    const int step_x=std::max(1,(xb-xa)/22),step_y=std::max(1,(yb-ya)/22);
    int attempted=0;
    std::vector<double> valid;
    for(int iy=ya;iy<=yb;iy+=step_y)for(int ix=xa;ix<=xb;ix+=step_x){
      ++attempted;double d;
      if(depthAt(image,ix,iy,d)&&d>=depth_min_&&d<=depth_max_)valid.push_back(d);
    }
    if(valid.size()<15||static_cast<double>(valid.size())/std::max(1,attempted)<torso_valid_fraction_)
      return std::nullopt;
    const auto quality=search_core::summarizeDepth(
      std::move(valid),15,torso_consensus_,torso_max_mad_);
    return quality ? std::optional<double>(quality->median_m) : std::nullopt;
  }

  /**
   * Keeps a bounded recent depth history and resets it after a detected
   * Gazebo time reset so stale frames cannot synchronize with new detections.
   */
  void onDepth(sensor_msgs::msg::Image::ConstSharedPtr message) {
    if(!stamped(message->header.stamp))return;
    if(message->encoding!="32FC1"&&message->encoding!="16UC1"){
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,
        "Depth encoding %s unsupported: use registered 32FC1 or 16UC1",message->encoding.c_str());
      return;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    if(!depth_frames_.empty()&&
       stampSec(message->header.stamp)<stampSec(depth_frames_.back()->header.stamp)-1.0){
      depth_frames_.clear();pending_.clear(); // Gazebo simulation restarted
    }
    depth_frames_.push_back(std::move(message));
    while(depth_frames_.size()>100)depth_frames_.pop_front();
    while(depth_frames_.size()>1 &&
          stampSec(depth_frames_.back()->header.stamp)-stampSec(depth_frames_.front()->header.stamp)>8.0)
      depth_frames_.pop_front();
  }

  /**
   * Synchronizes queued detections with the nearest depth frame and map
   * transform, filters invalid observations, and merges confirmed tracks.
   * Inputs that arrive too late are rejected; inputs that may still arrive
   * within the retry window are preserved for the next timer cycle.
   */
  void processPending() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::deque<Pending> work;work.swap(pending_);
    std::deque<Pending> retry;
    const auto wall_now=std::chrono::steady_clock::now();
    for(const auto &item:work){
      const auto &msg=*item.detections;
      sensor_msgs::msg::Image::ConstSharedPtr matching_depth;
      double delta=std::numeric_limits<double>::infinity();
      double latest=-1;
      for(const auto &frame:depth_frames_){
        const double frame_stamp=stampSec(frame->header.stamp);
        latest=std::max(latest,frame_stamp);
        const double error=std::abs(frame_stamp-stampSec(msg.header.stamp));
        if(error<delta){delta=error;matching_depth=frame;}
      }
      if(!matching_depth||!calibration_||delta>max_delta_){
        // Retry for up to 2 s while a closer depth frame could still arrive.
        // Once depth newer than the tolerance window is in, none later can match.
        if(wall_now-item.received_at<2s&&latest<stampSec(msg.header.stamp)+max_delta_)
          retry.push_back(item);
        else ++depth_rejected_;
        continue;
      }
      const auto &info=*calibration_;
      if(info.width!=matching_depth->width||info.height!=matching_depth->height||
         info.header.frame_id!=msg.header.frame_id||
         matching_depth->header.frame_id!=msg.header.frame_id||
         !std::isfinite(info.k[0])||!std::isfinite(info.k[4])||
         !std::isfinite(info.k[2])||!std::isfinite(info.k[5])||
         info.k[0]<=0||info.k[4]<=0){
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,
          "Camera frames/calibration differ: register depth to RGB optical frame");
        ++depth_rejected_; continue;
      }
      geometry_msgs::msg::TransformStamped transform;
      try {
        // Zero timeout: this runs under state_mutex_, so a missing transform
        // is retried on the next tick rather than waited for here.
        transform=buffer_->lookupTransform("map",msg.header.frame_id,
            rclcpp::Time(msg.header.stamp),rclcpp::Duration::from_seconds(0.0));
      }catch(const tf2::TransformException &error){
        if(wall_now-item.received_at<2s)retry.push_back(item);
        else {
          ++tf_rejected_;
          RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"TF at image stamp failed: %s",error.what());
        }
        continue;
      }
      for(const auto &det:msg.detections){
        bool person=false;
        for(const auto &hypothesis:det.results) {
          // "0" is the COCO class index for person, which YOLO models may
          // report in place of a name.
          if((hypothesis.hypothesis.class_id=="person"||hypothesis.hypothesis.class_id=="0")&&
             hypothesis.hypothesis.score>=min_confidence_) {person=true;break;}
        }
        if(!person)continue;
        const auto depth=torsoDepth(*matching_depth,det);
        if(!depth){++depth_rejected_;continue;}
        geometry_msgs::msg::PointStamped camera_point,map_point;
        camera_point.header=msg.header;
        search_core::projectPixel(det.bbox.center.position.x,det.bbox.center.position.y,*depth,
            info.k[0],info.k[4],info.k[2],info.k[5],
            camera_point.point.x,camera_point.point.y,camera_point.point.z);
        tf2::doTransform(camera_point,map_point,transform);
        // A torso below the floor or above ~2.6 m means bad depth or a bad
        // transform. Such points are dropped without counting as rejections.
        if(!std::isfinite(map_point.point.x)||!std::isfinite(map_point.point.y)||
           !std::isfinite(map_point.point.z)||map_point.point.z<-.25||map_point.point.z>2.6)
          continue;
        const double bearing=std::atan2(map_point.point.y-transform.transform.translation.y,
                                        map_point.point.x-transform.transform.translation.x);
        int updated=0;
        if(search_core::addObservation(people_,map_point.point.x,map_point.point.y,
             stampSec(msg.header.stamp),bearing,merge_radius_,frame_sep_,next_id_,updated)){
          ++accepted_;
          // Log once, on the hit that reaches confirmation.
          for(const auto &p:people_)if(p.id==updated&&p.hits==min_hits_){
            RCLCPP_INFO(get_logger(),"CONFIRMED P%d at map (%.2f,%.2f)",p.id,p.x,p.y);
            break;
          }
        }
      }
    }
    for(auto &item:retry)pending_.push_back(std::move(item));
    while(pending_.size()>30)pending_.pop_front();
  }

  /**
   * Publishes confirmed tracks to RViz as a sphere, a text label, and a
   * bounded cylinder representing observation spread. Unconfirmed tracks
   * remain internal and are not published.
   */
  void publishMarkers(){
    std::lock_guard<std::mutex> lock(state_mutex_);
    visualization_msgs::msg::MarkerArray array;
    for(const auto &p:people_){
      if(p.hits<min_hits_)continue;
      visualization_msgs::msg::Marker m;
      m.header.frame_id="map";m.header.stamp=now();
      m.ns="people";m.id=p.id;m.type=visualization_msgs::msg::Marker::SPHERE;
      m.action=visualization_msgs::msg::Marker::ADD;
      m.pose.position.x=p.x;m.pose.position.y=p.y;m.pose.position.z=.35;
      m.pose.orientation.w=1.0;m.scale.x=.4;m.scale.y=.4;m.scale.z=.4;
      m.color.r=.1f;m.color.g=.95f;m.color.b=.3f;m.color.a=.95f;
      array.markers.push_back(m);
      auto label=m;
      label.ns="person_labels";label.type=visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      label.pose.position.z=.85;label.scale.z=.30;
      std::ostringstream text;
      text<<std::fixed<<std::setprecision(2)<<"P"<<p.id<<" / "<<p.hits
          <<" detections / scatter "<<search_core::positionScatter(p)<<" m";
      label.text=text.str();
      array.markers.push_back(label);
      auto spread=m;
      spread.ns="person_spread";spread.type=visualization_msgs::msg::Marker::CYLINDER;
      spread.pose.position.z=.03;
      const double diameter=std::clamp(2*search_core::positionScatter(p),.20,1.20);
      spread.scale.x=diameter;spread.scale.y=diameter;spread.scale.z=.025;
      spread.color.r=1.0f;spread.color.g=.75f;spread.color.b=.10f;spread.color.a=.30f;
      array.markers.push_back(spread);
    }
    markers_pub_->publish(array);
  }

  /**
   * Detection, depth, and tracking thresholds control confidence, valid
   * depth ranges, torso quality, duplicate merging, and confirmation count.
   */
  double min_confidence_=0.6,max_delta_=0.08,depth_min_=0.35,depth_max_=8.0;
  double torso_valid_fraction_=0.25,torso_consensus_=0.60,torso_max_mad_=0.35;
  double merge_radius_=0.6,frame_sep_=0.20;
  int min_hits_=2,next_id_=1;

  /**
   * Tracks run-level diagnostics and output state: received detection batches,
   * accepted observations, and depth or TF failures.
   */
  uint64_t received_frames_=0,accepted_=0,depth_rejected_=0,tf_rejected_=0;
  std::string report_path_;
  mutable std::mutex state_mutex_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> depth_frames_;
  std::deque<Pending> pending_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr calibration_;
  std::vector<search_core::Person> people_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::TimerBase::SharedPtr fusion_timer_,marker_timer_;
};

int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  try {
    auto node=std::make_shared<PersonLocalizer>();
    rclcpp::spin(node); // only subscribes and publishes; never navigates
    node->finalReport();
  }catch(const std::exception &error){
    fprintf(stderr,"person_localizer failed: %s\n",error.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
