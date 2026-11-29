#include "utility.hpp"
#include "frontend_factories.hpp"
#include "lio_sam/msg/cloud_info.hpp"

#include <rclcpp_components/node_factory_template.hpp>

#include <atomic>
#include <chrono>

struct smoothness_t{ 
    float value;
    size_t ind;
};

struct by_value{ 
    bool operator()(smoothness_t const &left, smoothness_t const &right) { 
        return left.value < right.value;
    }
};

class FeatureExtraction : public ParamServer
{

public:

    rclcpp::Subscription<lio_sam::msg::CloudInfo>::SharedPtr subLaserCloudInfo;

    rclcpp::Publisher<lio_sam::msg::CloudInfo>::SharedPtr pubLaserCloudInfo;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubCornerPoints;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubSurfacePoints;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubPipelineTiming;
    bool enablePipelineTiming = false;
    bool intraProcessEnabled = false;
    std::atomic<uint64_t> receivedCloudInfoCount{0};
    std::atomic<uint64_t> publishedCloudInfoCount{0};

    pcl::PointCloud<PointType>::Ptr extractedCloud;
    pcl::PointCloud<PointType>::Ptr cornerCloud;
    pcl::PointCloud<PointType>::Ptr surfaceCloud;

    pcl::VoxelGrid<PointType> downSizeFilter;

    lio_sam::msg::CloudInfo cloudInfo;
    std_msgs::msg::Header cloudHeader;

    std::vector<smoothness_t> cloudSmoothness;
    float *cloudCurvature;
    int *cloudNeighborPicked;
    int *cloudLabel;

    FeatureExtraction(const rclcpp::NodeOptions & options) :
        ParamServer("lio_sam_featureExtraction", options)
    {
        subLaserCloudInfo = create_subscription<lio_sam::msg::CloudInfo>(
            "lio_sam/deskew/cloud_info", qos_cloud_info,
            std::bind(&FeatureExtraction::laserCloudInfoHandler, this, std::placeholders::_1)); // 订阅去畸变后的点云

        pubLaserCloudInfo = create_publisher<lio_sam::msg::CloudInfo>(
            "lio_sam/feature/cloud_info", qos_cloud_info);
        pubCornerPoints = create_publisher<sensor_msgs::msg::PointCloud2>(
            "lio_sam/feature/cloud_corner", 1);
        pubSurfacePoints = create_publisher<sensor_msgs::msg::PointCloud2>(
            "lio_sam/feature/cloud_surface", 1);
        declare_parameter("enablePipelineTiming", false);
        get_parameter("enablePipelineTiming", enablePipelineTiming);
        intraProcessEnabled = options.use_intra_process_comms();
        pubPipelineTiming = create_publisher<std_msgs::msg::String>(
            "/lio_sam/pipeline_timing", 100);

        initializationValue();
        RCLCPP_INFO(
            get_logger(), "Feature Extraction Started (intra_process=%s)",
            intraProcessEnabled ? "true" : "false");
    }

    ~FeatureExtraction() override
    {
        delete[] cloudCurvature;
        delete[] cloudNeighborPicked;
        delete[] cloudLabel;
    }

    void initializationValue()
    {
        cloudSmoothness.resize(N_SCAN*Horizon_SCAN);

        downSizeFilter.setLeafSize(odometrySurfLeafSize, odometrySurfLeafSize, odometrySurfLeafSize);

        extractedCloud.reset(new pcl::PointCloud<PointType>());
        cornerCloud.reset(new pcl::PointCloud<PointType>());
        surfaceCloud.reset(new pcl::PointCloud<PointType>());

        cloudCurvature = new float[N_SCAN*Horizon_SCAN];
        cloudNeighborPicked = new int[N_SCAN*Horizon_SCAN];
        cloudLabel = new int[N_SCAN*Horizon_SCAN];
    }

    void laserCloudInfoHandler(const lio_sam::msg::CloudInfo::SharedPtr msgIn)
    {
        ++receivedCloudInfoCount;
        const int64_t callbackEnterNs = steadyNowNanoseconds();
        cloudInfo = *msgIn; // new cloud info
        cloudHeader = msgIn->header; // new cloud header
        pcl::fromROSMsg(msgIn->cloud_deskewed, *extractedCloud); // new cloud for extraction
        const int64_t decodeEndNs = steadyNowNanoseconds();

        // 计算曲率大小（弯曲的程度，而非真的曲率），判别是否为边、角点
        calculateSmoothness();
        const int64_t smoothnessEndNs = steadyNowNanoseconds();
 
        markOccludedPoints();
        const int64_t occlusionEndNs = steadyNowNanoseconds();

        // 提取特征点
        extractFeatures();
        const int64_t extractionEndNs = steadyNowNanoseconds();

        publishFeatureCloud();
        const int64_t publishEndNs = steadyNowNanoseconds();
        publishPipelineTiming(
            callbackEnterNs, decodeEndNs, smoothnessEndNs,
            occlusionEndNs, extractionEndNs, publishEndNs);
    }

    static int64_t steadyNowNanoseconds()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void publishPipelineTiming(
        int64_t callbackEnterNs, int64_t decodeEndNs,
        int64_t smoothnessEndNs, int64_t occlusionEndNs,
        int64_t extractionEndNs, int64_t publishEndNs)
    {
        if (!enablePipelineTiming)
            return;
        const int64_t stampNs =
            static_cast<int64_t>(cloudHeader.stamp.sec) * 1000000000LL +
            cloudHeader.stamp.nanosec;
        std::ostringstream stream;
        stream << "{\"stage\":\"feature_summary\",\"stamp_ns\":" << stampNs
               << ",\"steady_ns\":" << publishEndNs
               << ",\"ros_now_ns\":" << now().nanoseconds()
               << ",\"intra_process\":"
               << (intraProcessEnabled ? "true" : "false")
               << ",\"received_total\":"
               << receivedCloudInfoCount.load()
               << ",\"published_total\":"
               << publishedCloudInfoCount.load()
               << ",\"callback_total_ms\":"
               << (publishEndNs - callbackEnterNs) * 1e-6
               << ",\"decode_ms\":"
               << (decodeEndNs - callbackEnterNs) * 1e-6
               << ",\"smoothness_ms\":"
               << (smoothnessEndNs - decodeEndNs) * 1e-6
               << ",\"occlusion_ms\":"
               << (occlusionEndNs - smoothnessEndNs) * 1e-6
               << ",\"extract_ms\":"
               << (extractionEndNs - occlusionEndNs) * 1e-6
               << ",\"publish_ms\":"
               << (publishEndNs - extractionEndNs) * 1e-6
               << ",\"input_points\":" << extractedCloud->size()
               << ",\"corner_points\":" << cornerCloud->size()
               << ",\"surface_points\":" << surfaceCloud->size() << "}";
        std_msgs::msg::String message;
        message.data = stream.str();
        pubPipelineTiming->publish(message);
    }

    void calculateSmoothness()
    {
        int cloudSize = extractedCloud->points.size();
        // 左5右5相加，减去最中间*10，最后平方，即可计算弯曲程度
        for (int i = 5; i < cloudSize - 5; i++)
        {
            float diffRange = cloudInfo.point_range[i-5] + cloudInfo.point_range[i-4]
                            + cloudInfo.point_range[i-3] + cloudInfo.point_range[i-2]
                            + cloudInfo.point_range[i-1] - cloudInfo.point_range[i] * 10
                            + cloudInfo.point_range[i+1] + cloudInfo.point_range[i+2]
                            + cloudInfo.point_range[i+3] + cloudInfo.point_range[i+4]
                            + cloudInfo.point_range[i+5];

            cloudCurvature[i] = diffRange*diffRange;//diffX * diffX + diffY * diffY + diffZ * diffZ;

            cloudNeighborPicked[i] = 0;
            cloudLabel[i] = 0;
            // 存储 cloudSmoothness for sorting
            cloudSmoothness[i].value = cloudCurvature[i];
            cloudSmoothness[i].ind = i;
        }
    }

    void markOccludedPoints()
    {
        int cloudSize = extractedCloud->points.size();
        // mark occluded points and parallel beam points
        for (int i = 5; i < cloudSize - 6; ++i)
        {
            // occluded points
            float depth1 = cloudInfo.point_range[i];
            float depth2 = cloudInfo.point_range[i+1];
            int columnDiff = std::abs(int(cloudInfo.point_col_ind[i+1] - cloudInfo.point_col_ind[i]));
            if (columnDiff < 10){
                // 10 pixel diff in range image
                if (depth1 - depth2 > 0.3){
                    cloudNeighborPicked[i - 5] = 1;
                    cloudNeighborPicked[i - 4] = 1;
                    cloudNeighborPicked[i - 3] = 1;
                    cloudNeighborPicked[i - 2] = 1;
                    cloudNeighborPicked[i - 1] = 1;
                    cloudNeighborPicked[i] = 1;
                }else if (depth2 - depth1 > 0.3){
                    cloudNeighborPicked[i + 1] = 1;
                    cloudNeighborPicked[i + 2] = 1;
                    cloudNeighborPicked[i + 3] = 1;
                    cloudNeighborPicked[i + 4] = 1;
                    cloudNeighborPicked[i + 5] = 1;
                    cloudNeighborPicked[i + 6] = 1;
                }
            }
            // parallel beam
            float diff1 = std::abs(float(cloudInfo.point_range[i-1] - cloudInfo.point_range[i]));
            float diff2 = std::abs(float(cloudInfo.point_range[i+1] - cloudInfo.point_range[i]));

            if (diff1 > 0.02 * cloudInfo.point_range[i] && diff2 > 0.02 * cloudInfo.point_range[i])
                cloudNeighborPicked[i] = 1;
        }
    }

    void extractFeatures()
    {
        cornerCloud->clear();
        surfaceCloud->clear();

        pcl::PointCloud<PointType>::Ptr surfaceCloudScan(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr surfaceCloudScanDS(new pcl::PointCloud<PointType>());

        for (int i = 0; i < N_SCAN; i++)
        {
            surfaceCloudScan->clear();

            for (int j = 0; j < 6; j++)
            {

                int sp = (cloudInfo.start_ring_index[i] * (6 - j) + cloudInfo.end_ring_index[i] * j) / 6;
                int ep = (cloudInfo.start_ring_index[i] * (5 - j) + cloudInfo.end_ring_index[i] * (j + 1)) / 6 - 1;

                if (sp >= ep)
                    continue;
                
                // 按曲率从小到达排序
                std::sort(cloudSmoothness.begin()+sp, cloudSmoothness.begin()+ep, by_value());

                // 按曲率从小到大遍历
                int largestPickedNum = 0;
                for (int k = ep; k >= sp; k--)
                {
                    int ind = cloudSmoothness[k].ind;
                    // 当前激光点还未被处理，且曲率大于阈值，则认为是角点
                    if (cloudNeighborPicked[ind] == 0 && cloudCurvature[ind] > edgeThreshold)
                    {
                        largestPickedNum++;
                        if (largestPickedNum <= 20){
                            cloudLabel[ind] = 1;
                            cornerCloud->push_back(extractedCloud->points[ind]);
                        } else {
                            break;
                        }

                        cloudNeighborPicked[ind] = 1;
                        for (int l = 1; l <= 5; l++)
                        {
                            int columnDiff = std::abs(int(cloudInfo.point_col_ind[ind + l] - cloudInfo.point_col_ind[ind + l - 1]));
                            if (columnDiff > 10)
                                break;
                            cloudNeighborPicked[ind + l] = 1;
                        }
                        for (int l = -1; l >= -5; l--)
                        {
                            int columnDiff = std::abs(int(cloudInfo.point_col_ind[ind + l] - cloudInfo.point_col_ind[ind + l + 1]));
                            if (columnDiff > 10)
                                break;
                            cloudNeighborPicked[ind + l] = 1;
                        }
                    }
                }

                for (int k = sp; k <= ep; k++)
                {
                    int ind = cloudSmoothness[k].ind;
                    if (cloudNeighborPicked[ind] == 0 && cloudCurvature[ind] < surfThreshold)
                    {

                        cloudLabel[ind] = -1;
                        cloudNeighborPicked[ind] = 1;

                        for (int l = 1; l <= 5; l++) {
                            int columnDiff = std::abs(int(cloudInfo.point_col_ind[ind + l] - cloudInfo.point_col_ind[ind + l - 1]));
                            if (columnDiff > 10)
                                break;

                            cloudNeighborPicked[ind + l] = 1;
                        }
                        for (int l = -1; l >= -5; l--) {
                            int columnDiff = std::abs(int(cloudInfo.point_col_ind[ind + l] - cloudInfo.point_col_ind[ind + l + 1]));
                            if (columnDiff > 10)
                                break;

                            cloudNeighborPicked[ind + l] = 1;
                        }
                    }
                }

                for (int k = sp; k <= ep; k++)
                {
                    if (cloudLabel[k] <= 0){
                        surfaceCloudScan->push_back(extractedCloud->points[k]);
                    }
                }
            }

            surfaceCloudScanDS->clear();
            downSizeFilter.setInputCloud(surfaceCloudScan);
            downSizeFilter.filter(*surfaceCloudScanDS);

            *surfaceCloud += *surfaceCloudScanDS;
        }
    }

    void freeCloudInfoMemory()
    {
        cloudInfo.start_ring_index.clear();
        cloudInfo.end_ring_index.clear();
        cloudInfo.point_col_ind.clear();
        cloudInfo.point_range.clear();
    }

    void publishFeatureCloud()
    {
        // free cloud info memory
        freeCloudInfoMemory();
        // save newly extracted features
        cloudInfo.cloud_corner = publishCloud(pubCornerPoints,  cornerCloud,  cloudHeader.stamp, lidarFrame);
        cloudInfo.cloud_surface = publishCloud(pubSurfacePoints, surfaceCloud, cloudHeader.stamp, lidarFrame);
        // publish to mapOptimization
        pubLaserCloudInfo->publish(cloudInfo);
        ++publishedCloudInfoCount;
    }
};

namespace lio_sam
{
namespace frontend
{

rclcpp_components::NodeInstanceWrapper create_feature_extraction(
    const rclcpp::NodeOptions & options)
{
    rclcpp_components::NodeFactoryTemplate<FeatureExtraction> factory;
    return factory.create_node_instance(options);
}

}  // namespace frontend
}  // namespace lio_sam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(FeatureExtraction)
