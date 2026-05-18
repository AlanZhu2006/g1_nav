// global_init_node (ROS2/rclcpp) : 一键全局定位自举
//  /start_localization 触发 -> 累积 fast_lio /cloud_registered_1 若干秒
//  -> FPFH+RANSAC 全局配准 + ICP (精确复刻 global_reg.py 配方) -> 发 /initialpose
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <Eigen/Dense>
#include <open3d/Open3D.h>
#include "open3d_conversions/open3d_conversions.h"
#include <mutex>
#include <memory>
#include <tuple>
#include <functional>
#include <vector>
#include <cmath>

namespace o3dreg = open3d::pipelines::registration;
using PCPtr = std::shared_ptr<open3d::geometry::PointCloud>;
using FPtr  = std::shared_ptr<o3dreg::Feature>;

static std::pair<PCPtr, FPtr> prep(PCPtr p, double v)
{
    auto d = p->VoxelDownSample(v);
    d->EstimateNormals(open3d::geometry::KDTreeSearchParamHybrid(v * 2.0, 30));
    auto f = o3dreg::ComputeFPFHFeature(
        *d, open3d::geometry::KDTreeSearchParamHybrid(v * 5.0, 100));
    return std::make_pair(d, f);
}

class GlobalInit : public rclcpp::Node
{
public:
    GlobalInit() : rclcpp::Node("global_init_node")
    {
        std::string map_path = declare_parameter<std::string>("path_map", "");
        accum_dur_   = declare_parameter<double>("accum_dur", 5.0);
        voxel_       = declare_parameter<double>("voxel", 0.4);
        fitness_min_ = declare_parameter<double>("fitness_min", 0.3);

        map_ = std::make_shared<open3d::geometry::PointCloud>();
        if (!open3d::io::ReadPointCloud(map_path, *map_) || map_->points_.empty())
        {
            RCLCPP_ERROR(get_logger(), "global_init: read map failed: %s", map_path.c_str());
            rclcpp::shutdown();
            return;
        }
        RCLCPP_WARN(get_logger(), "global_init: map loaded %zu pts, preprocessing FPFH ...",
                    map_->points_.size());

        auto latched = rclcpp::QoS(1).transient_local();
        pub_priormap_ = create_publisher<sensor_msgs::msg::PointCloud2>("/global_init/prior_map", latched);
        {
            sensor_msgs::msg::PointCloud2 pm;
            open3d_conversions::open3dToRos(*map_, pm, "map");
            pm.header.stamp = now();
            pub_priormap_->publish(pm);
        }
        std::tie(map_down_, map_fpfh_) = prep(map_, voxel_);
        RCLCPP_WARN(get_logger(), "global_init: map preprocessed -> %zu pts. READY, waiting /start_localization",
                    map_down_->points_.size());

        submap_ = std::make_shared<open3d::geometry::PointCloud>();
        sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered_1", rclcpp::QoS(400),
            std::bind(&GlobalInit::cloudCb, this, std::placeholders::_1));
        sub_trigger_ = create_subscription<std_msgs::msg::Empty>(
            "/start_localization", 1,
            std::bind(&GlobalInit::triggerCb, this, std::placeholders::_1));
        pub_pose_    = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 1);
        pub_submap_  = create_publisher<sensor_msgs::msg::PointCloud2>("/global_init/submap", latched);
        pub_aligned_ = create_publisher<sensor_msgs::msg::PointCloud2>("/global_init/submap_aligned", latched);
    }

    void triggerCb(const std_msgs::msg::Empty::ConstSharedPtr)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (busy_) { RCLCPP_WARN(get_logger(), "global_init: busy, ignore trigger"); return; }
        submap_->Clear();
        accumulating_ = true;
        accum_start_  = now();
        RCLCPP_WARN(get_logger(), "global_init: ====== START: walk the robot now for %.0f s ======", accum_dur_);
    }

    void cloudCb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    {
        bool do_reg = false;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            if (!accumulating_) return;
            open3d::geometry::PointCloud pc;
            open3d_conversions::rosToOpen3d(msg, pc);
            *submap_ += pc;
            if ((now() - accum_start_).seconds() >= accum_dur_)
            {
                accumulating_ = false;
                busy_ = true;
                do_reg = true;
            }
        }
        if (do_reg)
        {
            runRegistration();
            std::lock_guard<std::mutex> lk(mtx_);
            busy_ = false;
        }
    }

    void runRegistration()
    {
        RCLCPP_WARN(get_logger(), "global_init: accumulated %zu pts, running FPFH+RANSAC ...",
                    submap_->points_.size());
        {
            sensor_msgs::msg::PointCloud2 sm;
            open3d_conversions::open3dToRos(*submap_, sm, "camera_init");
            sm.header.stamp = now();
            pub_submap_->publish(sm);
        }

        PCPtr sd; FPtr sf;
        std::tie(sd, sf) = prep(submap_, voxel_);
        RCLCPP_WARN(get_logger(), "global_init: submap down -> %zu pts, map down -> %zu pts",
                    sd->points_.size(), map_down_->points_.size());

        double dmax = voxel_ * 1.5;
        o3dreg::CorrespondenceCheckerBasedOnEdgeLength edge(0.9);
        o3dreg::CorrespondenceCheckerBasedOnDistance dist(dmax);
        std::vector<std::reference_wrapper<const o3dreg::CorrespondenceChecker>> checkers;
        checkers.push_back(edge);
        checkers.push_back(dist);

        auto ransac = o3dreg::RegistrationRANSACBasedOnFeatureMatching(
            *sd, *map_down_, *sf, *map_fpfh_, true, dmax,
            o3dreg::TransformationEstimationPointToPoint(false), 3, checkers,
            o3dreg::RANSACConvergenceCriteria(4000000, 0.999));
        RCLCPP_WARN(get_logger(), "global_init: RANSAC fitness=%.3f rmse=%.3f",
                    ransac.fitness_, ransac.inlier_rmse_);

        auto icp = o3dreg::RegistrationICP(
            *sd, *map_down_, voxel_, ransac.transformation_,
            o3dreg::TransformationEstimationPointToPlane());
        Eigen::Matrix4d T = icp.transformation_;
        RCLCPP_WARN(get_logger(), "global_init: ICP fitness=%.3f rmse=%.3f",
                    icp.fitness_, icp.inlier_rmse_);

        if (icp.fitness_ < fitness_min_)
        {
            RCLCPP_ERROR(get_logger(),
                "global_init: ====== LOCALIZATION FAILED (fitness %.3f < %.2f) ====== walk more, retry",
                icp.fitness_, fitness_min_);
            return;
        }

        {
            auto al = std::make_shared<open3d::geometry::PointCloud>(*submap_);
            al->Transform(T);
            sensor_msgs::msg::PointCloud2 a;
            open3d_conversions::open3dToRos(*al, a, "map");
            a.header.stamp = now();
            pub_aligned_->publish(a);
        }

        Eigen::Matrix3d R = T.block<3, 3>(0, 0);
        Eigen::Quaterniond q(R);
        q.normalize();
        geometry_msgs::msg::PoseWithCovarianceStamped p;
        p.header.stamp = now();
        p.header.frame_id = "map";
        p.pose.pose.position.x = T(0, 3);
        p.pose.pose.position.y = T(1, 3);
        p.pose.pose.position.z = T(2, 3);
        p.pose.pose.orientation.x = q.x();
        p.pose.pose.orientation.y = q.y();
        p.pose.pose.orientation.z = q.z();
        p.pose.pose.orientation.w = q.w();
        pub_pose_->publish(p);
        double yaw = atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI;
        RCLCPP_WARN(get_logger(),
            "global_init: ====== LOCALIZED: x=%.2f y=%.2f z=%.2f yaw=%.1f deg -> /initialpose published ======",
            T(0, 3), T(1, 3), T(2, 3), yaw);
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_trigger_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_submap_, pub_aligned_, pub_priormap_;
    PCPtr map_, map_down_, submap_;
    FPtr  map_fpfh_;
    std::mutex mtx_;
    bool accumulating_ = false, busy_ = false;
    rclcpp::Time accum_start_;
    double accum_dur_ = 5.0, voxel_ = 0.4, fitness_min_ = 0.3;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GlobalInit>());
    rclcpp::shutdown();
    return 0;
}
