#ifndef EUCLIDEAN_CLUSTER_H_
#define EUCLIDEAN_CLUSTER_H_

#include "kdtree.h"
#include <vector>

inline void clusterHelper(
	int indice,
	const std::vector<std::vector<float>>& points,
	std::vector<int>& cluster,
	std::vector<bool>& processed,
	KdTree* tree,
	float distanceTol
)
{
	processed[indice] = true;
	cluster.push_back(indice);

	std::vector<int> nearby = tree->search(points[indice], distanceTol);
	for (int id : nearby)
	{
		if (!processed[id])
			clusterHelper(id, points, cluster, processed, tree, distanceTol);
	}
}

inline std::vector<std::vector<int>> euclideanCluster(
	const std::vector<std::vector<float>>& points,
	KdTree* tree,
	float distanceTol
)
{
	std::vector<std::vector<int>> clusters;
	std::vector<bool> processed(points.size(), false);

	for (int i = 0; i < static_cast<int>(points.size()); ++i)
	{
		if (processed[i])
			continue;

		std::vector<int> cluster;
		clusterHelper(i, points, cluster, processed, tree, distanceTol);
		clusters.push_back(cluster);
	}

	return clusters;
}

template<typename PointT>
inline std::vector<std::vector<int>> euclideanCluster(
	typename pcl::PointCloud<PointT>::Ptr cloud,
	EuclideanKdTree<PointT>* tree,
	float distanceTol,
	int minSize,
	int maxSize
)
{
	std::vector<std::vector<int>> clusters;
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

			std::vector<int> nearby = tree->search(cloud->points[current], distanceTol);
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
			clusters.push_back(indices);
	}

	return clusters;
}

#endif
