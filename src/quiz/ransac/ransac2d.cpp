/* \author Aaron Brown */
// Quiz on implementing simple RANSAC line fitting

#include "../../render/render.h"
#include <unordered_set>
#include "../../processPointClouds.h"
// using templates for processPointClouds so also include .cpp to help linker
#include "../../processPointClouds.cpp"
#include "ransac.h"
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
    return RansacPlane(cloud, maxIterations, distanceTol);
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