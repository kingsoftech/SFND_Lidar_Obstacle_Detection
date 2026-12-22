/* \author Aaron Brown */
// Quiz on implementing kd tree

#ifndef KDTREE_H_
#define KDTREE_H_

#include <cstddef>
#include <cmath>
#include <vector>


// Structure to represent node of kd tree
struct Node
{
	std::vector<float> point;
	int id;
	Node* left;
	Node* right;

	Node(std::vector<float> arr, int setId)
	:	point(arr), id(setId), left(NULL), right(NULL)
	{}

	~Node()
	{
		delete left;
		delete right;
	}
};

struct KdTree
{
	Node* root;

	KdTree()
	: root(NULL)
	{}

	~KdTree()
	{
		delete root;
	}
	void insertHelper(Node** node, unsigned int depth, const std::vector<float>& point, int id)
	{
		if(*node==NULL)
			*node = new Node(point, id);
		else{
			unsigned int cd = depth % 2;
			if(point[cd] < ((*node)->point[cd]))
				insertHelper(&((*node)->left), depth+1, point, id);
			else
				insertHelper(&((*node)->right), depth+1, point, id);
		}
	}
	void insert(std::vector<float> point, int id)
	{
		insertHelper(&root, 0, point, id);
	}

	void searchHelper(
		Node* node,
		unsigned int depth,
		const std::vector<float>& target,
		float distanceTol,
		std::vector<int>& ids
	)
	{
		if (node != NULL)
		{
			if (node->point[0] >= (target[0] - distanceTol) &&
				node->point[0] <= (target[0] + distanceTol) &&
				node->point[1] >= (target[1] - distanceTol) &&
				node->point[1] <= (target[1] + distanceTol))
			{
				float dx = node->point[0] - target[0];
				float dy = node->point[1] - target[1];
				float distance = std::sqrt(dx * dx + dy * dy);
				if (distance <= distanceTol)
					ids.push_back(node->id);
			}
		}

		if (node == NULL)
			return;

		unsigned int cd = depth % 2;
		if (target[cd] - distanceTol <= node->point[cd])
		{
			searchHelper(node->left, depth + 1, target, distanceTol, ids);
		}
		if (target[cd] + distanceTol >= node->point[cd])
		{
			searchHelper(node->right, depth + 1, target, distanceTol, ids);
		}
	}

	// return a list of point ids in the tree that are within distance of target
	std::vector<int> search(std::vector<float> target, float distanceTol)
	{
		std::vector<int> ids;
		searchHelper(root, 0, target, distanceTol, ids);
		return ids;
	}


};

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
	: x(point.x), y(point.y), z(point.z), id(setId), left(NULL), right(NULL)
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
	: root(NULL)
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

#endif
