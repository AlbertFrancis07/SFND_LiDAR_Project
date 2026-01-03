/* \author Aaron Brown */
// Quiz on implementing simple RANSAC line fitting

#include "../../render/render.h"
#include "../../render/box.h"
#include <chrono>
#include <string>
#include "kdtree.h"

// Arguments:
// window is the region to draw box around
// increase zoom to see more of the area
pcl::visualization::PCLVisualizer::Ptr initScene(Box window, int zoom)
{
	pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer ("2D Viewer"));
	viewer->setBackgroundColor (0, 0, 0);
  	viewer->initCameraParameters();
  	viewer->setCameraPosition(0, 0, zoom, 0, 1, 0);
  	viewer->addCoordinateSystem (1.0);

  	viewer->addCube(window.x_min, window.x_max, window.y_min, window.y_max, 0, 0, 1, 1, 1, "window");
  	return viewer;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr CreateData(std::vector<std::vector<float>> points)
{
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
  	
  	for(int i = 0; i < points.size(); i++)
  	{
  		pcl::PointXYZ point;
  		point.x = points[i][0];
  		point.y = points[i][1];
  		point.z = 0;

  		cloud->points.push_back(point);

  	}
  	cloud->width = cloud->points.size();
  	cloud->height = 1;

  	return cloud;

}




pcl::PointCloud<pcl::PointXYZ>::Ptr CreateData3D(std::vector<std::vector<float>> points)
{
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
  	
  	for(int i = 0; i < points.size(); i++)
  	{
  		pcl::PointXYZ point;
  		point.x = points[i][0];
  		point.y = points[i][1];
  		point.z = points[i][2];

  		cloud->points.push_back(point);

  	}
  	cloud->width = cloud->points.size();
  	cloud->height = 1;

  	return cloud;

}




void render2DTree(Node* node, pcl::visualization::PCLVisualizer::Ptr& viewer, Box window, int& iteration, uint depth=0)
{

	if(node!=NULL)
	{
		Box upperWindow = window;
		Box lowerWindow = window;
		// split on x axis
		if(depth%2==0)
		{
			viewer->addLine(pcl::PointXYZ(node->point[0], window.y_min, 0),pcl::PointXYZ(node->point[0], window.y_max, 0),0,0,1,"line"+std::to_string(iteration));
			lowerWindow.x_max = node->point[0];
			upperWindow.x_min = node->point[0];
		}
		// split on y axis
		else
		{
			viewer->addLine(pcl::PointXYZ(window.x_min, node->point[1], 0),pcl::PointXYZ(window.x_max, node->point[1], 0),1,0,0,"line"+std::to_string(iteration));
			lowerWindow.y_max = node->point[1];
			upperWindow.y_min = node->point[1];
		}
		iteration++;

		render2DTree(node->left,viewer, lowerWindow, iteration, depth+1);
		render2DTree(node->right,viewer, upperWindow, iteration, depth+1);


	}

}



void render3DTree(Node* node, pcl::visualization::PCLVisualizer::Ptr& viewer, Box window, int& iteration, uint depth=0)
{

	if(node!=NULL)
	{
		Box upperWindow = window;
		Box lowerWindow = window;

   	    pcl::ModelCoefficients coeff;
    	coeff.values.resize(4);

    if (depth % 3 == 0) // X split
    {
        coeff.values = {1, 0, 0, -node->point[0]};
        lowerWindow.x_max = node->point[0];
        upperWindow.x_min = node->point[0];
    }
    else if (depth % 3 == 1) // Y split
    {
        coeff.values = {0, 1, 0, -node->point[1]};
        lowerWindow.y_max = node->point[1];
        upperWindow.y_min = node->point[1];
    }
    else // Z split
    {
        coeff.values = {0, 0, 1, -node->point[2]};
        lowerWindow.z_max = node->point[2];
        upperWindow.z_min = node->point[2];
    }

    viewer->addPlane(coeff, "plane" + std::to_string(iteration));
    iteration++;

    render3DTree(node->left, viewer, lowerWindow, iteration, depth + 1);
    render3DTree(node->right, viewer, upperWindow, iteration, depth + 1);

	}

}


void clusterhelper(uint indice, const std::vector<std::vector<float>>points, std::vector<int>& cluster, std::vector<bool>& processed, KdTree* tree, float distanceTol)
{
	processed[indice]=true;
	cluster.push_back(indice);

	std::vector<int> nearest = tree->search(points[indice],distanceTol);

	for(int id : nearest)
	{
		if(!processed[id])
		{
			clusterhelper(id,points,cluster,processed,tree,distanceTol);
		}
	}
}

std::vector<std::vector<int>> euclideanCluster(const std::vector<std::vector<float>>& points, KdTree* tree, float distanceTol)
{

	// TODO: Fill out this function to return list of indices for each cluster

	std::vector<std::vector<int>> clusters;
	
	std::vector<bool> processed(points.size(),false);

	int i =0 ;
	while(i<points.size())
	{
		if(processed[i])
		{
			i++;
			continue;
		}
		std::vector<int> cluster ;
		clusterhelper(i,points,cluster,processed,tree,distanceTol);
		clusters.push_back(cluster);
		i++;
	}
 
	return clusters;

}

int main ()
{

	// Create viewer
	Box window;
  	window.x_min = -10;
  	window.x_max =  10;
  	window.y_min = -10;
  	window.y_max =  10;
  	window.z_min =  -10; // Give value only when using 3D Data otherwise keep it 0
  	window.z_max =  10; // Give value only when using 3D Data otherwise keep it 0
	pcl::visualization::PCLVisualizer::Ptr viewer = initScene(window, 25);

	// Create data

	//2D Data
	//std::vector<std::vector<float>> points = { {-6.2,7}, {-6.3,8.4}, {-5.2,7.1}, {-5.7,6.3}, {7.2,6.1}, {8.0,5.3}, {7.2,7.1}, {0.2,-7.1}, {1.7,-6.9}, {-1.2,-7.2}, {2.2,-8.9} };
	//std::vector<std::vector<float>> points = { {-6.2,7}, {-6.3,8.4}, {-5.2,7.1}, {-5.7,6.3} };
	
	//3D Data
	std::vector<std::vector<float>> points = {
    {-6.2f,  7.0f,  1.2f},
    {-6.3f,  8.4f,  0.8f},
    {-5.2f,  7.1f,  1.5f},
    {-5.7f,  6.3f,  0.4f},
    { 7.2f,  6.1f,  2.0f},
    { 8.0f,  5.3f,  1.7f},
    { 7.2f,  7.1f,  2.3f},
    { 0.2f, -7.1f, -1.2f},
    { 1.7f, -6.9f, -0.8f},
    {-1.2f, -7.2f, -1.5f},
    { 2.2f, -8.9f, -2.1f}
};

	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud = CreateData3D(points);

	KdTree* tree = new KdTree;
  
    for (int i=0; i<points.size(); i++) 
    	tree->insert(points[i],i); 

  	int it = 0;
  	//render2DTree(tree->root,viewer,window, it);
	render3DTree(tree->root,viewer,window, it);
  
  	std::cout << "Test Search" << std::endl;
  	//std::vector<int> nearby = tree->search({-6,7},3.0);  // 2D
	std::vector<int> nearby = tree->search({-6,7,1.0},3.0);    // 3D
  	for(int index : nearby)  
      std::cout << index << ",";
  	std::cout << std::endl;

  	// Time segmentation process
  	auto startTime = std::chrono::steady_clock::now();
  	//
  	std::vector<std::vector<int>> clusters = euclideanCluster(points, tree, 3.0);
  	//
  	auto endTime = std::chrono::steady_clock::now();
  	auto elapsedTime = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
  	std::cout << "clustering found " << clusters.size() << " and took " << elapsedTime.count() << " milliseconds" << std::endl;

  	// Render clusters
  	int clusterId = 0;
	std::vector<Color> colors = {Color(1,0,0), Color(0,1,0), Color(0,0,1)};
  	for(std::vector<int> cluster : clusters)
  	{
  		pcl::PointCloud<pcl::PointXYZ>::Ptr clusterCloud(new pcl::PointCloud<pcl::PointXYZ>());
  		for(int indice: cluster)
  			//clusterCloud->points.push_back(pcl::PointXYZ(points[indice][0],points[indice][1],0)); //2D
			clusterCloud->points.push_back(pcl::PointXYZ(points[indice][0],points[indice][1],points[indice][2])); //3D
  		renderPointCloud(viewer, clusterCloud,"cluster"+std::to_string(clusterId),colors[clusterId%3]);
  		++clusterId;
  	}
  	if(clusters.size()==0)
  		renderPointCloud(viewer,cloud,"data");
	
  	while (!viewer->wasStopped ())
  	{
  	  viewer->spinOnce ();
  	}
  	
}
