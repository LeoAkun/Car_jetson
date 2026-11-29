#include "utility.hpp"
#include "imu_ready_cloud_queue.hpp"
#include "frontend_factories.hpp"
#include "lio_sam/msg/cloud_info.hpp"

#include <rclcpp_components/node_factory_template.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>

struct VelodynePointXYZIRT
{
    PCL_ADD_POINT4D
    PCL_ADD_INTENSITY;
    uint16_t ring;
    float time;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;
POINT_CLOUD_REGISTER_POINT_STRUCT (VelodynePointXYZIRT,
    (float, x, x) (float, y, y) (float, z, z) (float, intensity, intensity)
    (uint16_t, ring, ring) (float, time, time)
)

struct OusterPointXYZIRT {
    PCL_ADD_POINT4D;
    float intensity;
    uint32_t t;
    uint16_t reflectivity;
    uint8_t ring;
    uint16_t noise;
    uint32_t range;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;
POINT_CLOUD_REGISTER_POINT_STRUCT(OusterPointXYZIRT,
    (float, x, x) (float, y, y) (float, z, z) (float, intensity, intensity)
    (uint32_t, t, t) (uint16_t, reflectivity, reflectivity)
    (uint8_t, ring, ring) (uint16_t, noise, noise) (uint32_t, range, range)
)

// Use the Velodyne point format as a common representation
using PointXYZIRT = VelodynePointXYZIRT;

const int queueLength = 2000;

class ImageProjection : public ParamServer
{
private:

    std::mutex imuLock;
    std::mutex odoLock;
    std::mutex pendingScanLock;
    std::mutex scanProcessingLock;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subLaserCloud;
    rclcpp::CallbackGroup::SharedPtr callbackGroupLidar;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloud;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubExtractedCloud;
    rclcpp::Publisher<lio_sam::msg::CloudInfo>::SharedPtr pubLaserCloudInfo;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubPipelineTiming;
    rclcpp::TimerBase::SharedPtr pendingScanTimer;
    bool enablePipelineTiming = false;
    bool intraProcessEnabled = false;
    double imuReadyScanMaxAgeMs = 250.0;
    int imuReadyScanMaxQueueSize = 20;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subImu;
    rclcpp::CallbackGroup::SharedPtr callbackGroupImu;
    std::deque<sensor_msgs::msg::Imu> imuQueue;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom;
    rclcpp::CallbackGroup::SharedPtr callbackGroupOdom;
    std::deque<nav_msgs::msg::Odometry> odomQueue;

    struct PendingScan
    {
        std_msgs::msg::Header header;
        pcl::PointCloud<PointXYZIRT>::Ptr cloud;
        double scan_start = 0.0;
        double scan_end = 0.0;
        int ring_flag = 0;
        int deskew_flag = 0;
        int64_t callback_enter_ns = 0;
        int64_t convert_end_ns = 0;
    };
    std::deque<PendingScan> pendingScans;
    size_t currentPendingQueueDepth = 0;
    double currentImuWaitMs = 0.0;
    double currentScanAgeMs = 0.0;
    double currentScanDurationMs = 0.0;
    std::atomic<uint64_t> pendingScanReceivedCount{0};
    std::atomic<uint64_t> pendingScanEnqueuedCount{0};
    std::atomic<uint64_t> pendingScanProcessedCount{0};
    std::atomic<uint64_t> pendingScanDroppedCount{0};
    bool hasLastObservedScanStart = false;
    double lastObservedScanStart = 0.0;
    bool missingTimeWarningIssued = false;

    double *imuTime = new double[queueLength];
    double *imuRotX = new double[queueLength];
    double *imuRotY = new double[queueLength];
    double *imuRotZ = new double[queueLength];

    int imuPointerCur;
    bool firstPointFlag;
    Eigen::Affine3f transStartInverse;

    pcl::PointCloud<PointXYZIRT>::Ptr laserCloudIn;
    pcl::PointCloud<OusterPointXYZIRT>::Ptr tmpOusterCloudIn;
    pcl::PointCloud<PointType>::Ptr   fullCloud;
    pcl::PointCloud<PointType>::Ptr   extractedCloud;

    int ringFlag = 0;
    int deskewFlag;
    cv::Mat rangeMat;

    bool odomDeskewFlag;
    float odomIncreX;
    float odomIncreY;
    float odomIncreZ;

    lio_sam::msg::CloudInfo cloudInfo;
    double timeScanCur;
    double timeScanEnd;
    std_msgs::msg::Header cloudHeader;

    vector<int> columnIdnCountVec;


public:
    ImageProjection(const rclcpp::NodeOptions & options) :
            ParamServer("lio_sam_imageProjection", options), deskewFlag(0)
    {
        callbackGroupLidar = create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        callbackGroupImu = create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        callbackGroupOdom = create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);

        auto lidarOpt = rclcpp::SubscriptionOptions();
        lidarOpt.callback_group = callbackGroupLidar;
        auto imuOpt = rclcpp::SubscriptionOptions();
        imuOpt.callback_group = callbackGroupImu;
        auto odomOpt = rclcpp::SubscriptionOptions();
        odomOpt.callback_group = callbackGroupOdom;

        subImu = create_subscription<sensor_msgs::msg::Imu>(
            imuTopic, qos_imu,
            std::bind(&ImageProjection::imuHandler, this, std::placeholders::_1),
            imuOpt); // 订阅imu数据
        subOdom = create_subscription<nav_msgs::msg::Odometry>(
            odomTopic + "_incremental", qos_imu,
            std::bind(&ImageProjection::odometryHandler, this, std::placeholders::_1),
            odomOpt); // 订阅imu里程计
        subLaserCloud = create_subscription<sensor_msgs::msg::PointCloud2>(
            pointCloudTopic, qos_lidar,
            std::bind(&ImageProjection::cloudHandler, this, std::placeholders::_1),
            lidarOpt); // 订阅点云数据

        pubExtractedCloud = create_publisher<sensor_msgs::msg::PointCloud2>(
            "lio_sam/deskew/cloud_deskewed", 1);  
        pubLaserCloudInfo = create_publisher<lio_sam::msg::CloudInfo>(
            "lio_sam/deskew/cloud_info", qos_cloud_info); // 发布去畸变，待提取特征的点云
        declare_parameter("enablePipelineTiming", false);
        get_parameter("enablePipelineTiming", enablePipelineTiming);
        declare_parameter("imuReadyScanMaxAgeMs", 250.0);
        get_parameter("imuReadyScanMaxAgeMs", imuReadyScanMaxAgeMs);
        declare_parameter("imuReadyScanMaxQueueSize", 20);
        get_parameter(
            "imuReadyScanMaxQueueSize", imuReadyScanMaxQueueSize);
        intraProcessEnabled = options.use_intra_process_comms();
        imuReadyScanMaxAgeMs = std::max(1.0, imuReadyScanMaxAgeMs);
        imuReadyScanMaxQueueSize = std::max(1, imuReadyScanMaxQueueSize);
        pubPipelineTiming = create_publisher<std_msgs::msg::String>(
            "/lio_sam/pipeline_timing", 100);
        pendingScanTimer = create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&ImageProjection::drainPendingScans, this));

        allocateMemory();
        resetParameters();

        pcl::console::setVerbosityLevel(pcl::console::L_ERROR);
        RCLCPP_INFO(
            get_logger(), "Image Projection Started (intra_process=%s)",
            intraProcessEnabled ? "true" : "false");
    }

    void allocateMemory()
    {
        laserCloudIn.reset(new pcl::PointCloud<PointXYZIRT>());
        tmpOusterCloudIn.reset(new pcl::PointCloud<OusterPointXYZIRT>());
        fullCloud.reset(new pcl::PointCloud<PointType>());
        extractedCloud.reset(new pcl::PointCloud<PointType>());

        fullCloud->points.resize(N_SCAN*Horizon_SCAN);

        cloudInfo.start_ring_index.assign(N_SCAN, 0);
        cloudInfo.end_ring_index.assign(N_SCAN, 0);

        cloudInfo.point_col_ind.assign(N_SCAN*Horizon_SCAN, 0);
        cloudInfo.point_range.assign(N_SCAN*Horizon_SCAN, 0);

        resetParameters();
    }

    void resetParameters()
    {
        laserCloudIn->clear();
        extractedCloud->clear();
        // reset range matrix for range image projection
        rangeMat = cv::Mat(N_SCAN, Horizon_SCAN, CV_32F, cv::Scalar::all(FLT_MAX));

        imuPointerCur = 0;
        firstPointFlag = true;
        odomDeskewFlag = false;

        for (int i = 0; i < queueLength; ++i)
        {
            imuTime[i] = 0;
            imuRotX[i] = 0;
            imuRotY[i] = 0;
            imuRotZ[i] = 0;
        }
        columnIdnCountVec.assign(N_SCAN, 0);
    }

    ~ImageProjection() override
    {
        delete[] imuTime;
        delete[] imuRotX;
        delete[] imuRotY;
        delete[] imuRotZ;
    }

    void imuHandler(const sensor_msgs::msg::Imu::SharedPtr imuMsg)
    {
        sensor_msgs::msg::Imu thisImu = imuConverter(*imuMsg);

        {
            std::lock_guard<std::mutex> lock1(imuLock);
            imuQueue.push_back(thisImu);
        }
        drainPendingScans();

        // debug IMU data
        // cout << std::setprecision(6);
        // cout << "IMU acc: " << endl;
        // cout << "x: " << thisImu.linear_acceleration.x << 
        //       ", y: " << thisImu.linear_acceleration.y << 
        //       ", z: " << thisImu.linear_acceleration.z << endl;
        // cout << "IMU gyro: " << endl;
        // cout << "x: " << thisImu.angular_velocity.x << 
        //       ", y: " << thisImu.angular_velocity.y << 
        //       ", z: " << thisImu.angular_velocity.z << endl;
        // double imuRoll, imuPitch, imuYaw;
        // tf2::Quaternion orientation;
        // tf2::fromMsg(thisImu.orientation, orientation);
        // tf2::Matrix3x3(orientation).getRPY(imuRoll, imuPitch, imuYaw);
        // cout << "IMU roll pitch yaw: " << endl;
        // cout << "roll: " << imuRoll << ", pitch: " << imuPitch << ", yaw: " << imuYaw << endl << endl;
    }

    void odometryHandler(const nav_msgs::msg::Odometry::SharedPtr odometryMsg)
    {
        std::lock_guard<std::mutex> lock2(odoLock);
        odomQueue.push_back(*odometryMsg);
    }

    // 当接收到点云数据时，自动执行回调
    void cloudHandler(const sensor_msgs::msg::PointCloud2::SharedPtr laserCloudMsg)
    {
        ++pendingScanReceivedCount;
        const int64_t callbackEnterNs = steadyNowNanoseconds();
        if (enablePipelineTiming)
        {
            std::ostringstream stream;
            stream << "{\"stage\":\"image_input\",\"stamp_ns\":"
                   << rclcpp::Time(laserCloudMsg->header.stamp).nanoseconds()
                   << ",\"steady_ns\":" << callbackEnterNs
                   << ",\"ros_now_ns\":" << now().nanoseconds()
                   << ",\"received_total\":" << pendingScanReceivedCount.load()
                   << "}";
            std_msgs::msg::String message;
            message.data = stream.str();
            pubPipelineTiming->publish(message);
        }
        PendingScan pendingScan;
        if (!preparePendingScan(
                laserCloudMsg, callbackEnterNs, pendingScan))
        {
            return;
        }

        bool enqueued = false;
        {
            std::lock_guard<std::mutex> lock(pendingScanLock);
            if (hasLastObservedScanStart &&
                pendingScan.scan_start <= lastObservedScanStart)
            {
                ++pendingScanDroppedCount;
                publishPendingScanEvent(
                    pendingScan, "drop", "NON_MONOTONIC_SCAN", 0.0,
                    scanAgeMilliseconds(pendingScan.scan_end),
                    std::numeric_limits<double>::quiet_NaN(),
                    std::numeric_limits<double>::quiet_NaN(),
                    pendingScans.size());
            }
            else
            {
                hasLastObservedScanStart = true;
                lastObservedScanStart = pendingScan.scan_start;
                pendingScans.push_back(std::move(pendingScan));
                ++pendingScanEnqueuedCount;
                enqueued = true;
            }
            while (pendingScans.size() >
                   static_cast<size_t>(imuReadyScanMaxQueueSize))
            {
                PendingScan dropped = std::move(pendingScans.front());
                pendingScans.pop_front();
                ++pendingScanDroppedCount;
                publishPendingScanEvent(
                    dropped, "drop", "QUEUE_OVERFLOW", 0.0, 0.0,
                    std::numeric_limits<double>::quiet_NaN(),
                    std::numeric_limits<double>::quiet_NaN(),
                    pendingScans.size());
            }
        }
        if (enqueued)
            drainPendingScans();
    }

    static int64_t steadyNowNanoseconds()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void publishPipelineTiming(
        int64_t callbackEnterNs, int64_t cacheEndNs,
        int64_t processingStartNs, int64_t deskewInfoEndNs, int64_t projectEndNs,
        int64_t extractionEndNs, int64_t publishEndNs)
    {
        if (!enablePipelineTiming)
            return;
        const int64_t stampNs =
            static_cast<int64_t>(cloudHeader.stamp.sec) * 1000000000LL +
            cloudHeader.stamp.nanosec;
        std::ostringstream stream;
        stream << "{\"stage\":\"image_summary\",\"stamp_ns\":" << stampNs
               << ",\"steady_ns\":" << publishEndNs
               << ",\"ros_now_ns\":" << now().nanoseconds()
               << ",\"queue_mode\":\"imu_ready\""
               << ",\"intra_process\":"
               << (intraProcessEnabled ? "true" : "false")
               << ",\"pending_depth\":" << currentPendingQueueDepth
               << ",\"imu_wait_ms\":" << currentImuWaitMs
               << ",\"scan_age_at_process_ms\":" << currentScanAgeMs
               << ",\"scan_duration_ms\":" << currentScanDurationMs
               << ",\"received_total\":"
               << pendingScanReceivedCount.load()
               << ",\"enqueued_total\":"
               << pendingScanEnqueuedCount.load()
               << ",\"processed_total\":"
               << pendingScanProcessedCount.load()
               << ",\"dropped_total\":"
               << pendingScanDroppedCount.load()
               << ",\"callback_total_ms\":"
               << (publishEndNs - callbackEnterNs) * 1e-6
               << ",\"cache_convert_ms\":"
               << (cacheEndNs - callbackEnterNs) * 1e-6
               << ",\"queue_wait_ms\":"
               << (processingStartNs - cacheEndNs) * 1e-6
               << ",\"deskew_info_ms\":"
               << (deskewInfoEndNs - processingStartNs) * 1e-6
               << ",\"project_ms\":"
               << (projectEndNs - deskewInfoEndNs) * 1e-6
               << ",\"extract_ms\":"
               << (extractionEndNs - projectEndNs) * 1e-6
               << ",\"publish_ms\":"
               << (publishEndNs - extractionEndNs) * 1e-6
               << ",\"input_points\":" << laserCloudIn->size()
               << ",\"output_points\":" << extractedCloud->size() << "}";
        std_msgs::msg::String message;
        message.data = stream.str();
        pubPipelineTiming->publish(message);
    }

    #include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <iostream>
#include <iomanip>
#include <limits>

void printPointCloud2Info(const sensor_msgs::msg::PointCloud2::SharedPtr& msg)
{
    std::cout << "=== PointCloud2 Info ===" 
              << std::endl;

    std::cout << "Width: " << msg->width 
              << ", Height: " << msg->height 
              << std::endl;

    std::cout << "Point step: " << msg->point_step 
              << ", Row step: " << msg->row_step 
              << std::endl;

    std::cout << "Is dense: " << (msg->is_dense ? "true" : "false") 
              << std::endl;

    std::cout << "Fields: " 
              << std::endl;

    for (const auto& field : msg->fields)
    {
        std::cout << "  name: " << field.name
                  << ", offset: " << field.offset
                  << ", datatype: " << static_cast<int>(field.datatype)
                  << ", count: " << field.count
                  << std::endl;
        
    }
   size_t num_points = std::min<size_t>(5, msg->width * msg->height);

    std::cout << "=== First " << num_points << " points ===" << std::endl;

    for (size_t i = 0; i < num_points; ++i)
    {
        std::cout << "Point[" << i << "]: ";
        const uint8_t* point_ptr = &msg->data[i * msg->point_step]; // 指向第 i 个点的起始字节

        for (const auto& field : msg->fields)
        {
            const uint8_t* field_ptr = point_ptr + field.offset; // 字段实际存储地址

            // 这里只处理常见的 FLOAT32、UINT8、INT32 等类型，其他类型可扩展
            switch (field.datatype)
            {
                case sensor_msgs::msg::PointField::FLOAT32:
                {
                    float value;
                    std::memcpy(&value, field_ptr, sizeof(float));
                    std::cout << field.name << "=" << value << " ";
                    break;
                }
                case sensor_msgs::msg::PointField::FLOAT64:
                {
                    double value;
                    std::memcpy(&value, field_ptr, sizeof(double));
                    std::cout << field.name << "=" << value << " ";
                    break;
                }
                case sensor_msgs::msg::PointField::UINT8:
                {
                    uint8_t value = *field_ptr;
                    std::cout << field.name << "=" << static_cast<int>(value) << " ";
                    break;
                }
                case sensor_msgs::msg::PointField::INT32:
                {
                    int32_t value;
                    std::memcpy(&value, field_ptr, sizeof(int32_t));
                    std::cout << field.name << "=" << value << " ";
                    break;
                }
                case sensor_msgs::msg::PointField::UINT32:
                {
                    uint32_t value;
                    std::memcpy(&value, field_ptr, sizeof(uint32_t));
                    std::cout << field.name << "=" << value << " ";
                    break;
                }
                default:
                    std::cout << field.name << "=<unhandled> ";
            }
        }
        std::cout << "\n" << std::endl ;
    }
}

void printPCLCloudInfo(const pcl::PointCloud<PointXYZIRT>::Ptr& cloud)
{
    std::cout << "=== PCL PointCloud Info ===" << std::endl;
    std::cout << "Width: " << cloud->width 
              << ", Height: " << cloud->height 
              << ", Points: " << cloud->points.size() << std::endl;
    std::cout << "Is dense: " << (cloud->is_dense ? "true" : "false") << std::endl;

    size_t num_points = std::min<size_t>(5, cloud->points.size());
    std::cout << "=== First " << num_points << " points ===" << std::endl;

    for (size_t i = 0; i < num_points; ++i)
    {
        const auto& p = cloud->points[i];

        // 模拟 PointCloud2 的字段遍历格式打印
        struct Field {
            std::string name;
            const void* ptr;
            enum Type { FLOAT32, UINT8 } type;
        };
        Field fields[] = {
            {"x", &p.x, Field::FLOAT32},
            {"y", &p.y, Field::FLOAT32},
            {"z", &p.z, Field::FLOAT32},
            {"intensity", &p.intensity, Field::FLOAT32},
            {"ring", &p.ring, Field::UINT8},
            {"time", &p.time, Field::FLOAT32}
        };

        std::cout << "Point[" << i << "]: ";
        for (const auto& f : fields)
        {
            switch (f.type)
            {
                case Field::FLOAT32:
                {
                    float value;
                    std::memcpy(&value, f.ptr, sizeof(float));
                    std::cout << f.name << "=" << std::fixed << std::setprecision(6) << value << " ";
                    break;
                }
                case Field::UINT8:
                {
                    uint8_t value;
                    std::memcpy(&value, f.ptr, sizeof(uint8_t));
                    std::cout << f.name << "=" << static_cast<int>(value) << " ";
                    break;
                }
            }
        }
        std::cout << "\n" << std::endl;
    }
}


    double scanAgeMilliseconds(double scanEnd) const
    {
        const double rosNow = now().seconds();
        if (!std::isfinite(rosNow) || rosNow <= 0.0 ||
            !std::isfinite(scanEnd))
        {
            return std::numeric_limits<double>::quiet_NaN();
        }
        return (rosNow - scanEnd) * 1000.0;
    }

    void publishPendingScanEvent(
        const PendingScan & scan,
        const char * event,
        const char * reason,
        double queueWaitMs,
        double scanAgeMs,
        double oldestImuTime,
        double newestImuTime,
        size_t queueDepth = 0)
    {
        if (!enablePipelineTiming)
            return;
        const int64_t stampNs =
            static_cast<int64_t>(scan.header.stamp.sec) * 1000000000LL +
            scan.header.stamp.nanosec;
        std::ostringstream stream;
        stream << "{\"stage\":\"image_queue_event\",\"event\":\""
               << event << "\",\"reason\":\"" << reason << "\""
               << ",\"stamp_ns\":" << stampNs
               << ",\"steady_ns\":" << steadyNowNanoseconds()
               << ",\"queue_depth\":" << queueDepth
               << ",\"queue_wait_ms\":" << queueWaitMs
               << ",\"scan_age_ms\":";
        if (std::isfinite(scanAgeMs))
            stream << scanAgeMs;
        else
            stream << "null";
        stream << ",\"scan_duration_ms\":"
               << (scan.scan_end - scan.scan_start) * 1000.0
               << ",\"oldest_imu_time\":";
        if (std::isfinite(oldestImuTime))
            stream << oldestImuTime;
        else
            stream << "null";
        stream << ",\"newest_imu_time\":";
        if (std::isfinite(newestImuTime))
            stream << newestImuTime;
        else
            stream << "null";
        stream << ",\"received_total\":"
               << pendingScanReceivedCount.load()
               << ",\"enqueued_total\":"
               << pendingScanEnqueuedCount.load()
               << ",\"processed_total\":"
               << pendingScanProcessedCount.load()
               << ",\"dropped_total\":"
               << pendingScanDroppedCount.load() << "}";
        std_msgs::msg::String message;
        message.data = stream.str();
        pubPipelineTiming->publish(message);
    }

    bool preparePendingScan(
        const sensor_msgs::msg::PointCloud2::SharedPtr & laserCloudMsg,
        int64_t callbackEnterNs,
        PendingScan & pendingScan)
    {
        pendingScan.header = laserCloudMsg->header;
        pendingScan.callback_enter_ns = callbackEnterNs;
        pendingScan.scan_start = stamp2Sec(laserCloudMsg->header.stamp);
        pendingScan.scan_end = pendingScan.scan_start;
        pendingScan.cloud.reset(new pcl::PointCloud<PointXYZIRT>());

        bool hasRing = false;
        bool hasPointTime = false;
        for (const auto & field : laserCloudMsg->fields)
        {
            hasRing = hasRing || field.name == "ring";
            hasPointTime = hasPointTime || field.name == "time" ||
                field.name == "t" || field.name == "time_stamp";
        }
        pendingScan.ring_flag = hasRing ? 1 :
            (sensor == SensorType::VELODYNE ? 2 : -1);
        pendingScan.deskew_flag = hasPointTime ? 1 : -1;

        try
        {
            if (sensor == SensorType::VELODYNE || sensor == SensorType::LIVOX)
            {
                pcl::fromROSMsg(*laserCloudMsg, *pendingScan.cloud);
            }
            else if (sensor == SensorType::OUSTER)
            {
                pcl::PointCloud<OusterPointXYZIRT> ousterCloud;
                pcl::fromROSMsg(*laserCloudMsg, ousterCloud);
                pendingScan.cloud->points.resize(ousterCloud.size());
                for (size_t i = 0; i < ousterCloud.size(); ++i)
                {
                    const auto & src = ousterCloud.points[i];
                    auto & dst = pendingScan.cloud->points[i];
                    dst.x = src.x;
                    dst.y = src.y;
                    dst.z = src.z;
                    dst.intensity = src.intensity;
                    dst.ring = src.ring;
                    dst.time = src.t * 1e-9f;
                }
            }
            else
            {
                RCLCPP_ERROR_STREAM(
                    get_logger(), "Unknown sensor type: " << int(sensor));
                rclcpp::shutdown();
                return false;
            }
        }
        catch (const std::exception & error)
        {
            ++pendingScanDroppedCount;
            RCLCPP_ERROR(
                get_logger(), "Point cloud conversion failed: %s",
                error.what());
            publishPendingScanEvent(
                pendingScan, "drop", "CONVERSION_FAILURE", 0.0,
                scanAgeMilliseconds(pendingScan.scan_end),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN());
            return false;
        }

        size_t validPointCount = 0;
        double maximumRelativeTime = 0.0;
        for (size_t i = 0; i < pendingScan.cloud->points.size(); ++i)
        {
            PointXYZIRT point = pendingScan.cloud->points[i];
            if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                !std::isfinite(point.z) || !std::isfinite(point.intensity))
            {
                continue;
            }
            if (hasPointTime)
            {
                if (!lio_sam::updateMaximumValidRelativeTime(
                        point.time, maximumRelativeTime))
                {
                    continue;
                }
            }
            else
            {
                point.time = 0.0f;
            }
            pendingScan.cloud->points[validPointCount++] = point;
        }
        pendingScan.cloud->points.resize(validPointCount);
        pendingScan.cloud->width = validPointCount;
        pendingScan.cloud->height = 1;
        pendingScan.cloud->is_dense = true;
        pendingScan.scan_end = pendingScan.scan_start + maximumRelativeTime;
        pendingScan.convert_end_ns = steadyNowNanoseconds();

        if (validPointCount == 0 || !std::isfinite(pendingScan.scan_start) ||
            !std::isfinite(pendingScan.scan_end))
        {
            ++pendingScanDroppedCount;
            publishPendingScanEvent(
                pendingScan, "drop", "INVALID_OR_EMPTY_CLOUD", 0.0,
                scanAgeMilliseconds(pendingScan.scan_end),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN());
            return false;
        }
        if (pendingScan.ring_flag == -1)
        {
            ++pendingScanDroppedCount;
            RCLCPP_ERROR(
                get_logger(), "Point cloud ring channel not available");
            publishPendingScanEvent(
                pendingScan, "drop", "MISSING_RING_FIELD", 0.0,
                scanAgeMilliseconds(pendingScan.scan_end),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN());
            return false;
        }
        if (!hasPointTime && !missingTimeWarningIssued)
        {
            missingTimeWarningIssued = true;
            RCLCPP_WARN(
                get_logger(),
                "Point cloud timestamp not available; deskew is disabled");
        }
        return true;
    }

    void processPendingScan(
        PendingScan && pendingScan,
        size_t queueDepth,
        double queueWaitMs,
        double scanAgeMs)
    {
        resetParameters();
        laserCloudIn = pendingScan.cloud;
        cloudHeader = pendingScan.header;
        timeScanCur = pendingScan.scan_start;
        timeScanEnd = pendingScan.scan_end;
        ringFlag = pendingScan.ring_flag;
        deskewFlag = pendingScan.deskew_flag;
        currentPendingQueueDepth = queueDepth;
        currentImuWaitMs = queueWaitMs;
        currentScanAgeMs = scanAgeMs;
        currentScanDurationMs = (timeScanEnd - timeScanCur) * 1000.0;
        const int64_t processingStartNs = steadyNowNanoseconds();

        if (!deskewInfo())
        {
            ++pendingScanDroppedCount;
            publishPendingScanEvent(
                pendingScan, "drop", "IMU_COVERAGE_CHANGED", queueWaitMs,
                scanAgeMs, std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(), queueDepth);
            resetParameters();
            return;
        }
        const int64_t deskewInfoEndNs = steadyNowNanoseconds();

        projectPointCloud();
        const int64_t projectEndNs = steadyNowNanoseconds();
        cloudExtraction();
        const int64_t extractionEndNs = steadyNowNanoseconds();
        publishClouds();
        const int64_t publishEndNs = steadyNowNanoseconds();
        ++pendingScanProcessedCount;

        publishPipelineTiming(
            pendingScan.callback_enter_ns, pendingScan.convert_end_ns,
            processingStartNs, deskewInfoEndNs, projectEndNs,
            extractionEndNs, publishEndNs);
        resetParameters();
    }

    void drainPendingScans()
    {
        std::unique_lock<std::mutex> processingLock(
            scanProcessingLock, std::try_to_lock);
        if (!processingLock.owns_lock())
            return;

        while (rclcpp::ok())
        {
            bool hasImu = false;
            double oldestImuTime =
                std::numeric_limits<double>::quiet_NaN();
            double newestImuTime =
                std::numeric_limits<double>::quiet_NaN();
            {
                std::lock_guard<std::mutex> lock(imuLock);
                hasImu = !imuQueue.empty();
                if (hasImu)
                {
                    oldestImuTime = stamp2Sec(imuQueue.front().header.stamp);
                    newestImuTime = stamp2Sec(imuQueue.back().header.stamp);
                }
            }

            PendingScan pendingScan;
            lio_sam::PendingScanDecision decision;
            double queueWaitMs = 0.0;
            double scanAgeMs = 0.0;
            size_t queueDepth = 0;
            {
                std::lock_guard<std::mutex> lock(pendingScanLock);
                if (pendingScans.empty())
                    return;
                const PendingScan & front = pendingScans.front();
                queueWaitMs =
                    (steadyNowNanoseconds() - front.callback_enter_ns) * 1e-6;
                scanAgeMs = scanAgeMilliseconds(front.scan_end);
                decision = lio_sam::evaluatePendingScan(
                    front.scan_start, front.scan_end, hasImu,
                    oldestImuTime, newestImuTime, queueWaitMs, scanAgeMs,
                    imuReadyScanMaxAgeMs);
                if (decision == lio_sam::PendingScanDecision::WAIT_FOR_IMU)
                    return;
                pendingScan = std::move(pendingScans.front());
                pendingScans.pop_front();
                queueDepth = pendingScans.size();
            }

            if (decision != lio_sam::PendingScanDecision::READY)
            {
                ++pendingScanDroppedCount;
                publishPendingScanEvent(
                    pendingScan, "drop",
                    lio_sam::pendingScanDecisionName(decision), queueWaitMs,
                    scanAgeMs, oldestImuTime, newestImuTime, queueDepth);
                continue;
            }
            processPendingScan(
                std::move(pendingScan), queueDepth, queueWaitMs, scanAgeMs);
        }
    }

    bool deskewInfo()
    {
        std::lock_guard<std::mutex> lock1(imuLock);
        std::lock_guard<std::mutex> lock2(odoLock);

        // make sure IMU data available for the scan
        if (imuQueue.empty() ||
            stamp2Sec(imuQueue.front().header.stamp) > timeScanCur ||
            stamp2Sec(imuQueue.back().header.stamp) < timeScanEnd)
        {
            RCLCPP_INFO(get_logger(), "Waiting for IMU data ...");
            return false;
        }

        imuDeskewInfo();

        odomDeskewInfo();

        return true;
    }

    void imuDeskewInfo()
    {
        cloudInfo.imu_available = false;

        while (!imuQueue.empty())
        {
            if (stamp2Sec(imuQueue.front().header.stamp) < timeScanCur - 0.01)
                imuQueue.pop_front();
            else
                break;
        }

        if (imuQueue.empty())
            return;

        imuPointerCur = 0;

        for (int i = 0; i < (int)imuQueue.size(); ++i)
        {
            sensor_msgs::msg::Imu thisImuMsg = imuQueue[i];
            double currentImuTime = stamp2Sec(thisImuMsg.header.stamp);

            // get roll, pitch, and yaw estimation for this scan
            if (currentImuTime <= timeScanCur)
                imuRPY2rosRPY(&thisImuMsg, &cloudInfo.imu_roll_init, &cloudInfo.imu_pitch_init, &cloudInfo.imu_yaw_init);
            if (currentImuTime > timeScanEnd + 0.01)
                break;

            if (imuPointerCur == 0){
                imuRotX[0] = 0;
                imuRotY[0] = 0;
                imuRotZ[0] = 0;
                imuTime[0] = currentImuTime;
                ++imuPointerCur;
                continue;
            }

            // get angular velocity
            double angular_x, angular_y, angular_z;
            imuAngular2rosAngular(&thisImuMsg, &angular_x, &angular_y, &angular_z);

            // integrate rotation
            double timeDiff = currentImuTime - imuTime[imuPointerCur-1];
            imuRotX[imuPointerCur] = imuRotX[imuPointerCur-1] + angular_x * timeDiff;
            imuRotY[imuPointerCur] = imuRotY[imuPointerCur-1] + angular_y * timeDiff;
            imuRotZ[imuPointerCur] = imuRotZ[imuPointerCur-1] + angular_z * timeDiff;
            imuTime[imuPointerCur] = currentImuTime;
            ++imuPointerCur;
        }

        --imuPointerCur;

        if (imuPointerCur <= 0)
            return;

        cloudInfo.imu_available = true;
    }

    void odomDeskewInfo()
    {
        cloudInfo.odom_available = false;

        while (!odomQueue.empty())
        {
            if (stamp2Sec(odomQueue.front().header.stamp) < timeScanCur - 0.01)
                odomQueue.pop_front();
            else
                break;
        }

        if (odomQueue.empty())
            return;

        if (stamp2Sec(odomQueue.front().header.stamp) > timeScanCur)
            return;

        // get start odometry at the beinning of the scan
        nav_msgs::msg::Odometry startOdomMsg;

        for (int i = 0; i < (int)odomQueue.size(); ++i)
        {
            startOdomMsg = odomQueue[i];

            if (stamp2Sec(startOdomMsg.header.stamp) < timeScanCur)
                continue;
            else
                break;
        }

        tf2::Quaternion orientation;
        tf2::fromMsg(startOdomMsg.pose.pose.orientation, orientation);

        double roll, pitch, yaw;
        tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);

        // Initial guess used in mapOptimization
        cloudInfo.initial_guess_x = startOdomMsg.pose.pose.position.x;
        cloudInfo.initial_guess_y = startOdomMsg.pose.pose.position.y;
        cloudInfo.initial_guess_z = startOdomMsg.pose.pose.position.z;
        cloudInfo.initial_guess_roll = roll;
        cloudInfo.initial_guess_pitch = pitch;
        cloudInfo.initial_guess_yaw = yaw;

        cloudInfo.odom_available = true;

        // get end odometry at the end of the scan
        odomDeskewFlag = false;

        if (stamp2Sec(odomQueue.back().header.stamp) < timeScanEnd)
            return;

        nav_msgs::msg::Odometry endOdomMsg;

        for (int i = 0; i < (int)odomQueue.size(); ++i)
        {
            endOdomMsg = odomQueue[i];

            if (stamp2Sec(endOdomMsg.header.stamp) < timeScanEnd)
                continue;
            else
                break;
        }

        if (int(round(startOdomMsg.pose.covariance[0])) != int(round(endOdomMsg.pose.covariance[0])))
            return;

        Eigen::Affine3f transBegin = pcl::getTransformation(startOdomMsg.pose.pose.position.x, startOdomMsg.pose.pose.position.y, startOdomMsg.pose.pose.position.z, roll, pitch, yaw);

        tf2::fromMsg(endOdomMsg.pose.pose.orientation, orientation);
        tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
        Eigen::Affine3f transEnd = pcl::getTransformation(endOdomMsg.pose.pose.position.x, endOdomMsg.pose.pose.position.y, endOdomMsg.pose.pose.position.z, roll, pitch, yaw);

        Eigen::Affine3f transBt = transBegin.inverse() * transEnd;

        float rollIncre, pitchIncre, yawIncre;
        pcl::getTranslationAndEulerAngles(transBt, odomIncreX, odomIncreY, odomIncreZ, rollIncre, pitchIncre, yawIncre);

        odomDeskewFlag = true;
    }

    void findRotation(double pointTime, float *rotXCur, float *rotYCur, float *rotZCur)
    {
        *rotXCur = 0; *rotYCur = 0; *rotZCur = 0;

        int imuPointerFront = 0;
        while (imuPointerFront < imuPointerCur)
        {
            if (pointTime < imuTime[imuPointerFront])
                break;
            ++imuPointerFront;
        }

        if (pointTime > imuTime[imuPointerFront] || imuPointerFront == 0)
        {
            *rotXCur = imuRotX[imuPointerFront];
            *rotYCur = imuRotY[imuPointerFront];
            *rotZCur = imuRotZ[imuPointerFront];
        } else {
            int imuPointerBack = imuPointerFront - 1;
            double ratioFront = (pointTime - imuTime[imuPointerBack]) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);
            double ratioBack = (imuTime[imuPointerFront] - pointTime) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);
            *rotXCur = imuRotX[imuPointerFront] * ratioFront + imuRotX[imuPointerBack] * ratioBack;
            *rotYCur = imuRotY[imuPointerFront] * ratioFront + imuRotY[imuPointerBack] * ratioBack;
            *rotZCur = imuRotZ[imuPointerFront] * ratioFront + imuRotZ[imuPointerBack] * ratioBack;
        }
    }

    void findPosition(double relTime, float *posXCur, float *posYCur, float *posZCur)
    {
        *posXCur = 0; *posYCur = 0; *posZCur = 0;

        // If the sensor moves relatively slow, like walking speed, positional deskew seems to have little benefits. Thus code below is commented.

        // if (cloudInfo.odomAvailable == false || odomDeskewFlag == false)
        //     return;

        // float ratio = relTime / (timeScanEnd - timeScanCur);

        // *posXCur = ratio * odomIncreX;
        // *posYCur = ratio * odomIncreY;
        // *posZCur = ratio * odomIncreZ;
    }

    PointType deskewPoint(PointType *point, double relTime)
    {
        if (deskewFlag == -1 || cloudInfo.imu_available == false)
            return *point;

        double pointTime = timeScanCur + relTime;

        float rotXCur, rotYCur, rotZCur;
        findRotation(pointTime, &rotXCur, &rotYCur, &rotZCur);

        float posXCur, posYCur, posZCur;
        findPosition(relTime, &posXCur, &posYCur, &posZCur);

        if (firstPointFlag == true)
        {
            transStartInverse = (pcl::getTransformation(posXCur, posYCur, posZCur, rotXCur, rotYCur, rotZCur)).inverse();
            firstPointFlag = false;
        }

        // transform points to start
        Eigen::Affine3f transFinal = pcl::getTransformation(posXCur, posYCur, posZCur, rotXCur, rotYCur, rotZCur);
        Eigen::Affine3f transBt = transStartInverse * transFinal;

        PointType newPoint;
        newPoint.x = transBt(0,0) * point->x + transBt(0,1) * point->y + transBt(0,2) * point->z + transBt(0,3);
        newPoint.y = transBt(1,0) * point->x + transBt(1,1) * point->y + transBt(1,2) * point->z + transBt(1,3);
        newPoint.z = transBt(2,0) * point->x + transBt(2,1) * point->y + transBt(2,2) * point->z + transBt(2,3);
        newPoint.intensity = point->intensity;

        return newPoint;
    }

    void projectPointCloud()
    {
        int cloudSize = laserCloudIn->points.size();
        // range image projection
        for (int i = 0; i < cloudSize; ++i)
        {
            PointType thisPoint;
            thisPoint.x = laserCloudIn->points[i].x;
            thisPoint.y = laserCloudIn->points[i].y;
            thisPoint.z = laserCloudIn->points[i].z;
            thisPoint.intensity = laserCloudIn->points[i].intensity;

            float range = pointDistance(thisPoint);
            if (range < lidarMinRange || range > lidarMaxRange)
                continue;

            int rowIdn = laserCloudIn->points[i].ring;
            // if sensor is a velodyne (ringFlag = 2) calculate rowIdn based on number of scans
            if (ringFlag == 2) { 
                float verticalAngle =
                    atan2(thisPoint.z,
                        sqrt(thisPoint.x * thisPoint.x + thisPoint.y * thisPoint.y)) *
                    180 / M_PI;
                rowIdn = (verticalAngle + (N_SCAN - 1)) / 2.0;
            }

            if (rowIdn < 0 || rowIdn >= N_SCAN)
                continue;

            if (rowIdn % downsampleRate != 0)
                continue;

            int columnIdn = -1;
            if (sensor == SensorType::VELODYNE || sensor == SensorType::OUSTER)
            {
                float horizonAngle = atan2(thisPoint.x, thisPoint.y) * 180 / M_PI;
                static float ang_res_x = 360.0/float(Horizon_SCAN);
                columnIdn = -round((horizonAngle-90.0)/ang_res_x) + Horizon_SCAN/2;
                if (columnIdn >= Horizon_SCAN)
                    columnIdn -= Horizon_SCAN;
            }
            else if (sensor == SensorType::LIVOX)
            {
                columnIdn = columnIdnCountVec[rowIdn];
                columnIdnCountVec[rowIdn] += 1;
            }


            if (columnIdn < 0 || columnIdn >= Horizon_SCAN)
                continue;

            if (rangeMat.at<float>(rowIdn, columnIdn) != FLT_MAX)
                continue;
            
            // 点云去畸变
            thisPoint = deskewPoint(&thisPoint, laserCloudIn->points[i].time);

            rangeMat.at<float>(rowIdn, columnIdn) = range;

            int index = columnIdn + rowIdn * Horizon_SCAN;
            fullCloud->points[index] = thisPoint;
        }
    }

    void cloudExtraction()
    {
        int count = 0;
        // extract segmented cloud for lidar odometry
        for (int i = 0; i < N_SCAN; ++i)
        {
            cloudInfo.start_ring_index[i] = count - 1 + 5;
            for (int j = 0; j < Horizon_SCAN; ++j)
            {
                if (rangeMat.at<float>(i,j) != FLT_MAX)
                {
                    // mark the points' column index for marking occlusion later
                    cloudInfo.point_col_ind[count] = j;
                    // save range info
                    cloudInfo.point_range[count] = rangeMat.at<float>(i,j);
                    // save extracted cloud
                    extractedCloud->push_back(fullCloud->points[j + i*Horizon_SCAN]);
                    // size of extracted cloud
                    ++count;
                }
            }
            cloudInfo.end_ring_index[i] = count -1 - 5;
        }
    }
    
    void publishClouds()
    {
        cloudInfo.header = cloudHeader;
        cloudInfo.cloud_deskewed  = publishCloud(pubExtractedCloud, extractedCloud, cloudHeader.stamp, lidarFrame);
        pubLaserCloudInfo->publish(cloudInfo);
    }
};

namespace lio_sam
{
namespace frontend
{

rclcpp_components::NodeInstanceWrapper create_image_projection(
    const rclcpp::NodeOptions & options)
{
    rclcpp_components::NodeFactoryTemplate<ImageProjection> factory;
    return factory.create_node_instance(options);
}

}  // namespace frontend
}  // namespace lio_sam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(ImageProjection)
