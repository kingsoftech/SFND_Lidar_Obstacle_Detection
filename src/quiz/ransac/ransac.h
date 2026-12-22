#ifndef RANSAC_H_
#define RANSAC_H_

#include <cmath>
#include <random>
#include <unordered_set>

template<typename PointCloudPtr>
std::unordered_set<int> RansacPlane(
	PointCloudPtr cloud,
	int maxIterations,
	float distanceTol
)
{
	std::unordered_set<int> inliersResult;

	if (!cloud || cloud->size() < 3 || maxIterations <= 0)
		return inliersResult;

	std::random_device rd;
	std::mt19937 gen(rd());
	std::uniform_int_distribution<int> dist(
		0,
		static_cast<int>(cloud->size()) - 1
	);

	for (int iteration = 0; iteration < maxIterations; ++iteration)
	{
		std::unordered_set<int> inliers;
		while (inliers.size() < 3)
			inliers.insert(dist(gen));

		auto sample = inliers.begin();
		const auto& p1 = cloud->points[*sample++];
		const auto& p2 = cloud->points[*sample++];
		const auto& p3 = cloud->points[*sample];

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

		std::unordered_set<int> candidateInliers = inliers;
		for (int index = 0; index < static_cast<int>(cloud->size()); ++index)
		{
			if (candidateInliers.count(index))
				continue;

			const auto& point = cloud->points[index];
			float distance = std::fabs(a * point.x + b * point.y + c * point.z + d) / magnitude;
			if (distance <= distanceTol)
				candidateInliers.insert(index);
		}

		if (candidateInliers.size() > inliersResult.size())
			inliersResult = candidateInliers;
	}

	return inliersResult;
}

#endif
