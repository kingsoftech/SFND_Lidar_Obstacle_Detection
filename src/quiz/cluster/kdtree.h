/* \author Aaron Brown */
// Quiz on implementing kd tree

#include "../../render/render.h"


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
