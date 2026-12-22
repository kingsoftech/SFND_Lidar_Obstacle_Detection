/* \author Aaron Brown */
// Quiz on implementing simple RANSAC line fitting

#include "../../render/render.h"
#include <unordered_set>
#include "../../processPointClouds.h"
// using templates for processPointClouds so also include .cpp to help linker
#include "../../processPointClouds.cpp"
pcl::PointCloud<pcl::PointXYZ>::Ptr CreateData()
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>()
    );

    float scatter = 0.6;

    // Add inliers
    for (int i = -5; i < 5; i++)
    {
        double rx = 2 * (((double)rand() / RAND_MAX) - 0.5);
        double ry = 2 * (((double)rand() / RAND_MAX) - 0.5);

        pcl::PointXYZ point;

        point.x = i + scatter * rx;
        point.y = i + scatter * ry;
        point.z = 0;

        cloud->points.push_back(point);
    }

    // Add outliers
    int numOutliers = 10;

    while (numOutliers--)
    {
        double rx = 2 * (((double)rand() / RAND_MAX) - 0.5);
        double ry = 2 * (((double)rand() / RAND_MAX) - 0.5);

        pcl::PointXYZ point;

        point.x = 5 * rx;
        point.y = 5 * ry;
        point.z = 0;

        cloud->points.push_back(point);
    }

    cloud->width = cloud->points.size();
    cloud->height = 1;

    return cloud;
}


pcl::PointCloud<pcl::PointXYZ>::Ptr CreateData3D()
{
    ProcessPointClouds<pcl::PointXYZ> pointProcessor;

    return pointProcessor.loadPcd(
        "../../../sensors/data/pcd/simpleHighway.pcd"
    );
}


pcl::visualization::PCLVisualizer::Ptr initScene()
{
    pcl::visualization::PCLVisualizer::Ptr viewer(
        new pcl::visualization::PCLVisualizer("3D Viewer")
    );

    viewer->setBackgroundColor(0, 0, 0);
    viewer->initCameraParameters();

    viewer->setCameraPosition(0, 0, 15, 0, 1, 0);
    viewer->addCoordinateSystem(1.0);

    return viewer;
}


// ---------------------------------------------------------
// RANSAC
// ---------------------------------------------------------

std::unordered_set<int> Ransac(
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud,
    int maxIterations,
    float distanceTol
)
{
    std::unordered_set<int> inliersResult;

    if (!cloud || cloud->size() < 3 || maxIterations <= 0)
    {
        return inliersResult;
    }

    // Random number generator
    std::random_device rd;
    std::mt19937 gen(rd());

    std::uniform_int_distribution<int> dist(
        0,
        static_cast<int>(cloud->points.size()) - 1
    );

    // RANSAC iterations
    while (maxIterations--)
    {
        std::unordered_set<int> inliers;

        // Randomly select three distinct points
        while (inliers.size() < 3)
        {
            inliers.insert(dist(gen));
        }

        // Retrieve the three selected points
        auto itr = inliers.begin();

        pcl::PointXYZ p1 = cloud->points[*itr];
        itr++;

        pcl::PointXYZ p2 = cloud->points[*itr];
        itr++;

        pcl::PointXYZ p3 = cloud->points[*itr];

        // Convert points to vectors
        std::vector<float> point1 = {p1.x, p1.y, p1.z};
        std::vector<float> point2 = {p2.x, p2.y, p2.z};
        std::vector<float> point3 = {p3.x, p3.y, p3.z};

        // Calculate two vectors
        std::vector<float> v1(3);
        std::vector<float> v2(3);

        for (int i = 0; i < 3; i++)
        {
            v1[i] = point2[i] - point1[i];
            v2[i] = point3[i] - point1[i];
        }

        // Calculate cross product
        std::vector<float> normal = {
            v1[1] * v2[2] - v1[2] * v2[1],
            v1[2] * v2[0] - v1[0] * v2[2],
            v1[0] * v2[1] - v1[1] * v2[0]
        };

        // Plane coefficients
        float a = normal[0];
        float b = normal[1];
        float c = normal[2];

        float d = -(a * point1[0] +
                    b * point1[1] +
                    c * point1[2]);

        // Calculate normal magnitude
        float magnitude = std::sqrt(
            a * a + b * b + c * c
        );

        // Reject degenerate plane
        if (magnitude < 1e-8)
            continue;

        // Measure distance from every point to the plane
        for (int index = 0;
             index < cloud->points.size();
             index++)
        {
            if (inliers.count(index) > 0)
                continue;

            const auto& point = cloud->points[index];

            float distance = std::fabs(
                a * point.x +
                b * point.y +
                c * point.z +
                d
            ) / magnitude;

            if (distance <= distanceTol)
            {
                inliers.insert(index);
            }
        }

        // Keep the largest inlier set
        if (inliers.size() > inliersResult.size())
        {
            inliersResult = inliers;
        }
    }

    return inliersResult;
}

// ---------------------------------------------------------
// MAIN
// ---------------------------------------------------------

int main()
{
    // Create viewer
    pcl::visualization::PCLVisualizer::Ptr viewer =
        initScene();

    // Create data
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud =
        CreateData3D();

    if (!cloud || cloud->empty())
    {
        std::cerr << "Failed to load point cloud!" << std::endl;
        return -1;
    }

    // Run RANSAC
    std::unordered_set<int> inliers =
        Ransac(cloud, 100, 0.2f);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloudInliers(
        new pcl::PointCloud<pcl::PointXYZ>()
    );

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloudOutliers(
        new pcl::PointCloud<pcl::PointXYZ>()
    );

    for (int index = 0;
         index < cloud->points.size();
         index++)
    {
        pcl::PointXYZ point = cloud->points[index];

        if (inliers.count(index))
            cloudInliers->points.push_back(point);
        else
            cloudOutliers->points.push_back(point);
    }

    cloudInliers->width = cloudInliers->points.size();
    cloudInliers->height = 1;

    cloudOutliers->width = cloudOutliers->points.size();
    cloudOutliers->height = 1;

    std::cout << "Total points: "
              << cloud->points.size() << std::endl;

    std::cout << "Inliers: "
              << inliers.size() << std::endl;

    std::cout << "Outliers: "
              << cloud->points.size() - inliers.size()
              << std::endl;

    // Render point cloud
    if (!inliers.empty())
    {
        renderPointCloud(
            viewer,
            cloudInliers,
            "inliers",
            Color(0, 1, 0)
        );

        renderPointCloud(
            viewer,
            cloudOutliers,
            "outliers",
            Color(1, 0, 0)
        );
    }
    else
    {
        renderPointCloud(viewer, cloud, "data");
    }

    while (!viewer->wasStopped())
    {
        viewer->spinOnce();
    }

    return 0;
}