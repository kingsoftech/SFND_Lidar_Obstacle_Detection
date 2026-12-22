// PCL lib Functions for processing point clouds

#include "processPointClouds.h"
#include <cmath>
#include <random>
#include <unordered_set>


//constructor:
template<typename PointT>
ProcessPointClouds<PointT>::ProcessPointClouds() {}


//de-constructor:
template<typename PointT>
ProcessPointClouds<PointT>::~ProcessPointClouds() {}


template<typename PointT>
void ProcessPointClouds<PointT>::numPoints(typename pcl::PointCloud<PointT>::Ptr cloud)
{
    std::cout << cloud->points.size() << std::endl;
}


template<typename PointT>
typename pcl::PointCloud<PointT>::Ptr ProcessPointClouds<PointT>::FilterCloud(typename pcl::PointCloud<PointT>::Ptr cloud, float filterRes, Eigen::Vector4f minPoint, Eigen::Vector4f maxPoint)
{
    auto startTime = std::chrono::steady_clock::now();

    typename pcl::PointCloud<PointT>::Ptr filteredCloud (new pcl::PointCloud<PointT>);
    pcl::VoxelGrid<PointT> sor;
    sor.setInputCloud (cloud);
    sor.setLeafSize (filterRes, filterRes, filterRes);
    sor.filter (*filteredCloud);

    typename pcl::PointCloud<PointT>::Ptr regionCloud (new pcl::PointCloud<PointT>);
    pcl::CropBox<PointT> crop;
    crop.setInputCloud (filteredCloud);
    crop.setMin (minPoint);
    crop.setMax (maxPoint);
    crop.filter (*regionCloud);

    //removing the roof
    std::vector<int> indices;

    pcl::CropBox<PointT> roof(true);
    roof.setMin(Eigen::Vector4f(-1.5f, -1.7f, -1.0f, 1.0f));
    roof.setMax(Eigen::Vector4f(2.6f, 1.7f, -0.4f, 1.0f));
    roof.setInputCloud(regionCloud);
    roof.filter(indices);

    pcl::PointIndices::Ptr inliers {new pcl::PointIndices};
    for(int point : indices)
        inliers->indices.push_back(point);

    if (!inliers->indices.empty())
    {
        pcl::ExtractIndices<PointT> extract;
        extract.setInputCloud(regionCloud);
        extract.setIndices(inliers);
        extract.setNegative(true);
        extract.filter(*regionCloud);
    }


    auto endTime = std::chrono::steady_clock::now();
    auto elapsedTime = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
    std::cout << "filtering took " << elapsedTime.count() << " milliseconds" << std::endl;

    return regionCloud;

}


template<typename PointT>
std::pair<typename pcl::PointCloud<PointT>::Ptr, typename pcl::PointCloud<PointT>::Ptr> ProcessPointClouds<PointT>::SeparateClouds(pcl::PointIndices::Ptr inliers, typename pcl::PointCloud<PointT>::Ptr cloud)
{
  // TODO: Create two new point clouds, one cloud with obstacles and other with segmented plane
    typename pcl::PointCloud<PointT>::Ptr obstCloud (new pcl::PointCloud<PointT>());
    typename pcl::PointCloud<PointT>::Ptr planeCloud (new pcl::PointCloud<PointT>());

    for(int index: inliers->indices)
        planeCloud->points.push_back(cloud->points[index]);
    planeCloud->width = planeCloud->points.size();
    planeCloud->height = 1;

    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud (cloud);
    extract.setIndices (inliers);
    extract.setNegative (true);
    extract.filter (*obstCloud);


    std::pair<typename pcl::PointCloud<PointT>::Ptr, typename pcl::PointCloud<PointT>::Ptr> segResult(obstCloud, planeCloud);
    return segResult;
}


/*
// Original PCL RANSAC implementation:
template<typename PointT>
std::pair<typename pcl::PointCloud<PointT>::Ptr, typename pcl::PointCloud<PointT>::Ptr> ProcessPointClouds<PointT>::SegmentPlane(typename pcl::PointCloud<PointT>::Ptr cloud, int maxIterations, float distanceThreshold)
{
    auto startTime = std::chrono::steady_clock::now();
    pcl::ModelCoefficients::Ptr coefficients (new pcl::ModelCoefficients ());
    pcl::PointIndices::Ptr inliers (new pcl::PointIndices ());
    pcl::SACSegmentation<PointT> seg;
    seg.setOptimizeCoefficients (true);
    seg.setModelType (pcl::SACMODEL_PLANE);
    seg.setMethodType (pcl::SAC_RANSAC);
    seg.setMaxIterations (maxIterations);
    seg.setDistanceThreshold (distanceThreshold);
    seg.setInputCloud (cloud);
    seg.segment (*inliers, *coefficients);
    if (inliers->indices.size () == 0)
        std::cerr << "Could not estimate a planar model for the given dataset." << std::endl;

    auto endTime = std::chrono::steady_clock::now();
    auto elapsedTime = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
    std::cout << "plane segmentation took " << elapsedTime.count() << " milliseconds" << std::endl;

    return SeparateClouds(inliers, cloud);
}
*/

template<typename PointT>
std::pair<typename pcl::PointCloud<PointT>::Ptr, typename pcl::PointCloud<PointT>::Ptr> ProcessPointClouds<PointT>::SegmentPlane(typename pcl::PointCloud<PointT>::Ptr cloud, int maxIterations, float distanceThreshold)
{

    // Time segmentation process
    auto startTime = std::chrono::steady_clock::now();

    pcl::PointIndices::Ptr inliers (new pcl::PointIndices ());

    if (!cloud || cloud->empty() || maxIterations <= 0)
    {
        std::cerr << "Could not estimate a planar model for the given dataset." << std::endl;
    }
    else
    {
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_int_distribution<int> dist(0, static_cast<int>(cloud->size()) - 1);

        std::unordered_set<int> bestInliers;

        for (int iteration = 0; iteration < maxIterations; ++iteration)
        {
            std::unordered_set<int> sample;
            while (sample.size() < 3)
                sample.insert(dist(gen));

            auto sampleIt = sample.begin();
            const PointT& p1 = cloud->points[*sampleIt++];
            const PointT& p2 = cloud->points[*sampleIt++];
            const PointT& p3 = cloud->points[*sampleIt];

            float v1x = p2.x - p1.x;
            float v1y = p2.y - p1.y;
            float v1z = p2.z - p1.z;
            float v2x = p3.x - p1.x;
            float v2y = p3.y - p1.y;
            float v2z = p3.z - p1.z;

            float a = v1y * v2z - v1z * v2y;
            float b = v1z * v2x - v1x * v2z;
            float c = v1x * v2y - v1y * v2x;
            float d = -(a * p1.x + b * p1.y + c * p1.z);

            float magnitude = std::sqrt(a * a + b * b + c * c);
            if (magnitude < 1e-8f)
                continue;

            std::unordered_set<int> candidateInliers = sample;
            for (int index = 0; index < static_cast<int>(cloud->size()); ++index)
            {
                if (candidateInliers.count(index))
                    continue;

                const PointT& point = cloud->points[index];
                float distance = std::fabs(a * point.x + b * point.y + c * point.z + d) / magnitude;
                if (distance <= distanceThreshold)
                    candidateInliers.insert(index);
            }

            if (candidateInliers.size() > bestInliers.size())
                bestInliers = candidateInliers;
        }

        if (bestInliers.empty())
        {
            std::cerr << "Could not estimate a planar model for the given dataset." << std::endl;
        }
        else
        {
            inliers->indices.reserve(bestInliers.size());
            for (int index : bestInliers)
                inliers->indices.push_back(index);
        }
    }

    auto endTime = std::chrono::steady_clock::now();
    auto elapsedTime = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
    std::cout << "plane segmentation took " << elapsedTime.count() << " milliseconds" << std::endl;

    std::pair<typename pcl::PointCloud<PointT>::Ptr, typename pcl::PointCloud<PointT>::Ptr> segResult = SeparateClouds(inliers,cloud);
    return segResult;
}


template<typename PointT>
struct EuclideanKdNode
{
    float x;
    float y;
    float z;
    int id;
    EuclideanKdNode* left;
    EuclideanKdNode* right;

    EuclideanKdNode(const PointT& point, int setId)
    : x(point.x), y(point.y), z(point.z), id(setId), left(nullptr), right(nullptr)
    {}

    ~EuclideanKdNode()
    {
        delete left;
        delete right;
    }
};

template<typename PointT>
struct EuclideanKdTree
{
    EuclideanKdNode<PointT>* root;

    EuclideanKdTree()
    : root(nullptr)
    {}

    ~EuclideanKdTree()
    {
        delete root;
    }

    EuclideanKdNode<PointT>* insertHelper(
        EuclideanKdNode<PointT>* node,
        const PointT& point,
        int id,
        unsigned int depth
    )
    {
        if (!node)
            return new EuclideanKdNode<PointT>(point, id);

        unsigned int axis = depth % 3;
        float nodeCoordinate = axis == 0 ? node->x : (axis == 1 ? node->y : node->z);
        float pointCoordinate = axis == 0 ? point.x : (axis == 1 ? point.y : point.z);

        if (pointCoordinate < nodeCoordinate)
            node->left = insertHelper(node->left, point, id, depth + 1);
        else
            node->right = insertHelper(node->right, point, id, depth + 1);

        return node;
    }

    void insert(const PointT& point, int id)
    {
        root = insertHelper(root, point, id, 0);
    }

    void searchHelper(
        EuclideanKdNode<PointT>* node,
        unsigned int depth,
        float targetX,
        float targetY,
        float targetZ,
        float distanceTol,
        std::vector<int>& ids
    )
    {
        if (!node)
            return;

        float dx = node->x - targetX;
        float dy = node->y - targetY;
        float dz = node->z - targetZ;
        if (dx * dx + dy * dy + dz * dz <= distanceTol * distanceTol)
            ids.push_back(node->id);

        unsigned int axis = depth % 3;
        float nodeCoordinate = axis == 0 ? node->x : (axis == 1 ? node->y : node->z);
        float targetCoordinate = axis == 0 ? targetX : (axis == 1 ? targetY : targetZ);

        if (targetCoordinate - distanceTol <= nodeCoordinate)
            searchHelper(node->left, depth + 1, targetX, targetY, targetZ, distanceTol, ids);
        if (targetCoordinate + distanceTol >= nodeCoordinate)
            searchHelper(node->right, depth + 1, targetX, targetY, targetZ, distanceTol, ids);
    }

    std::vector<int> search(const PointT& target, float distanceTol)
    {
        std::vector<int> ids;
        searchHelper(root, 0, target.x, target.y, target.z, distanceTol, ids);
        return ids;
    }
};

/*
// Original PCL Euclidean clustering implementation:
template<typename PointT>
std::vector<typename pcl::PointCloud<PointT>::Ptr> ProcessPointClouds<PointT>::Clustering(typename pcl::PointCloud<PointT>::Ptr cloud, float clusterTolerance, int minSize, int maxSize)
{
    auto startTime = std::chrono::steady_clock::now();
    std::vector<typename pcl::PointCloud<PointT>::Ptr> clusters;

    if (!cloud || cloud->empty())
        return clusters;

    typename pcl::search::KdTree<PointT>::Ptr tree (new pcl::search::KdTree<PointT>);
    tree->setInputCloud (cloud);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<PointT> ec;
    ec.setClusterTolerance (clusterTolerance);
    ec.setMinClusterSize (minSize);
    ec.setMaxClusterSize (maxSize);
    ec.setSearchMethod (tree);
    ec.setInputCloud (cloud);
    ec.extract (cluster_indices);

    for (const auto& cluster : cluster_indices)
    {
        typename pcl::PointCloud<PointT>::Ptr cloud_cluster (new pcl::PointCloud<PointT>);
        cloud_cluster->reserve(cluster.indices.size());
        for (const auto& idx : cluster.indices)
            cloud_cluster->push_back(cloud->points[idx]);
        cloud_cluster->width = cloud_cluster->size();
        cloud_cluster->height = 1;
        cloud_cluster->is_dense = true;
        clusters.push_back(cloud_cluster);
    }

    return clusters;
}
*/

template<typename PointT>
std::vector<typename pcl::PointCloud<PointT>::Ptr> ProcessPointClouds<PointT>::Clustering(typename pcl::PointCloud<PointT>::Ptr cloud, float clusterTolerance, int minSize, int maxSize)
{
    auto startTime = std::chrono::steady_clock::now();

    std::vector<typename pcl::PointCloud<PointT>::Ptr> clusters;

    if (!cloud || cloud->empty())
    {
        auto endTime = std::chrono::steady_clock::now();
        auto elapsedTime = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
        std::cout << "clustering took " << elapsedTime.count() << " milliseconds and found 0 clusters" << std::endl;
        return clusters;
    }

    EuclideanKdTree<PointT> tree;
    for (int index = 0; index < static_cast<int>(cloud->size()); ++index)
        tree.insert(cloud->points[index], index);

    std::vector<bool> processed(cloud->size(), false);

    for (int index = 0; index < static_cast<int>(cloud->size()); ++index)
    {
        if (processed[index])
            continue;

        std::vector<int> indices;
        std::vector<int> toProcess = {index};
        processed[index] = true;

        while (!toProcess.empty())
        {
            int current = toProcess.back();
            toProcess.pop_back();
            indices.push_back(current);

            std::vector<int> nearby = tree.search(cloud->points[current], clusterTolerance);
            for (int nearbyIndex : nearby)
            {
                if (!processed[nearbyIndex])
                {
                    processed[nearbyIndex] = true;
                    toProcess.push_back(nearbyIndex);
                }
            }
        }

        if (indices.size() >= static_cast<size_t>(minSize) &&
            indices.size() <= static_cast<size_t>(maxSize))
        {
            typename pcl::PointCloud<PointT>::Ptr cloudCluster(new pcl::PointCloud<PointT>);
            cloudCluster->reserve(indices.size());
            for (int clusterIndex : indices)
                cloudCluster->push_back(cloud->points[clusterIndex]);

            cloudCluster->width = cloudCluster->size();
            cloudCluster->height = 1;
            cloudCluster->is_dense = true;
            clusters.push_back(cloudCluster);
        }
    }

    auto endTime = std::chrono::steady_clock::now();
    auto elapsedTime = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
    std::cout << "clustering took " << elapsedTime.count() << " milliseconds and found " << clusters.size() << " clusters" << std::endl;

    return clusters;
}


template<typename PointT>
Box ProcessPointClouds<PointT>::BoundingBox(typename pcl::PointCloud<PointT>::Ptr cluster)
{

    // Find bounding box for one of the clusters
    PointT minPoint, maxPoint;
    pcl::getMinMax3D(*cluster, minPoint, maxPoint);

    Box box;
    box.x_min = minPoint.x;
    box.y_min = minPoint.y;
    box.z_min = minPoint.z;
    box.x_max = maxPoint.x;
    box.y_max = maxPoint.y;
    box.z_max = maxPoint.z;

    return box;
}


template<typename PointT>
void ProcessPointClouds<PointT>::savePcd(typename pcl::PointCloud<PointT>::Ptr cloud, std::string file)
{
    pcl::io::savePCDFileASCII (file, *cloud);
    std::cerr << "Saved " << cloud->points.size () << " data points to "+file << std::endl;
}


template<typename PointT>
typename pcl::PointCloud<PointT>::Ptr ProcessPointClouds<PointT>::loadPcd(std::string file)
{

    typename pcl::PointCloud<PointT>::Ptr cloud (new pcl::PointCloud<PointT>);

    if (pcl::io::loadPCDFile<PointT> (file, *cloud) == -1) //* load the file
    {
        PCL_ERROR ("Couldn't read file \n");
    }
    std::cerr << "Loaded " << cloud->points.size () << " data points from "+file << std::endl;

    return cloud;
}


template<typename PointT>
std::vector<boost::filesystem::path> ProcessPointClouds<PointT>::streamPcd(std::string dataPath)
{

    std::vector<boost::filesystem::path> paths(boost::filesystem::directory_iterator{dataPath}, boost::filesystem::directory_iterator{});

    // sort files in accending order so playback is chronological
    sort(paths.begin(), paths.end());

    return paths;

}