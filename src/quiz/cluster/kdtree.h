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

	void inserthelper(Node** node, uint depth, const std::vector<float>& point, int id)
	{
		if( *node==NULL)
		{
			*node = new Node(point, id);
		}
		else
		{
			uint cd = depth % 3;
			if(point[cd] < ((*node)->point[cd]))
			{
				inserthelper(&((*node)->left), depth+1, point , id);
			}
			else
			{
				inserthelper(&((*node)->right), depth+1, point , id);
			}
		}
	}

	void insert(const std::vector<float>& point, int id)
	{
		// TODO: Fill in this function to insert a new point into the tree
		// the function should create a new node and place correctly with in the root 
		
		inserthelper(&root,0,point,id);

	}

	void searchhelper(const std::vector<float>& target , Node* node, uint depth , float distanceTol, std::vector<int>& ids)
	{
		if(node!=NULL)
		{
				if((node->point[0]>=(target[0]-distanceTol)&&node->point[0]<=(target[0]+distanceTol)) && (node->point[1]>=(target[1]-distanceTol))&&(node->point[1]<=(target[1]+distanceTol)) && (node->point[2]>=(target[2]-distanceTol))&&(node->point[2]<=(target[2]+distanceTol)))
				{
					float distance = sqrt(((node->point[0]-target[0])*(node->point[0]-target[0]))+((node->point[1]-target[1])*(node->point[1]-target[1]))+((node->point[2]-target[2])*(node->point[2]-target[2])));
					if(distance <= distanceTol)
					{
						ids.push_back(node->id);
					}	
				}

				if(node->point[depth%3]<(target[depth%3]+distanceTol))
					searchhelper(target,node->right,depth+1,distanceTol,ids);
				if(node->point[depth%3]>(target[depth%3]-distanceTol))
					searchhelper(target,node->left,depth+1,distanceTol,ids);


		}
	}
	// return a list of point ids in the tree that are within distance of target
	std::vector<int> search(std::vector<float> target, float distanceTol)
	{
		std::vector<int> ids;
		searchhelper(target,root,0,distanceTol,ids);
		return ids;
	}
	

};




