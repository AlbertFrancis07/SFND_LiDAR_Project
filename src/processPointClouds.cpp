// PCL lib Functions for processing point clouds 

#include "processPointClouds.h"
#include <boost/filesystem.hpp>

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

    // Time segmentation process
    auto startTime = std::chrono::steady_clock::now();

    // TODO:: Fill in the function to do voxel grid point reduction and region based filtering

    typename pcl::PointCloud<PointT>::Ptr filtered_Cloud (new pcl::PointCloud<PointT>); 
    pcl::VoxelGrid<PointT>sor;
    sor.setInputCloud(cloud);
    sor.setLeafSize(filterRes,filterRes,filterRes);
    sor.filter(*filtered_Cloud);

    typename pcl::PointCloud<PointT>::Ptr cloudRegion (new pcl::PointCloud<PointT>);
    pcl::CropBox<PointT> region(true);
    region.setMin(minPoint);
    region.setMax(maxPoint);
    region.setInputCloud(filtered_Cloud);
    region.filter(*cloudRegion);
    
    std::vector<int> indices;

    pcl::CropBox<PointT> roof(true);
    roof.setMin(Eigen::Vector4f (-2.0,-1.5,-5.0,1));
    roof.setMax(Eigen::Vector4f (2.0,1.5,5.0,1));
    roof.setInputCloud(cloudRegion);
    roof.filter(indices);

    pcl::PointIndices::Ptr inliers ( new pcl::PointIndices);
    for(int point : indices)
    {
        inliers->indices.push_back(point);
    }

    // Create the filtering object
    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud (cloudRegion);
    extract.setIndices (inliers);
    extract.setNegative (true);
    extract.filter (*cloudRegion);

    auto endTime = std::chrono::steady_clock::now();
    auto elapsedTime = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
    std::cout << "filtering took " << elapsedTime.count() << " milliseconds" << std::endl;

    return cloudRegion;

}

//CUSTOM made RANSAC Function
template<typename PointT>
std::unordered_set<int> ProcessPointClouds<PointT>::RansacPlane(typename pcl::PointCloud<PointT>::Ptr cloud, int maxIterations, float distanceTol)
{
	std::unordered_set<int> inliersResult;
	srand(time(NULL));
	
	while(maxIterations--)
	{
		std::unordered_set<int>inliers;
		while(inliers.size()<3)
		{
			inliers.insert(rand()%(cloud->points.size()));
		}
		float x1,x2,x3,y1,y2,y3,z1,z2,z3;

		auto itr = inliers.begin();
		x1 = cloud->points[*itr].x;
		y1 = cloud->points[*itr].y;
		z1 = cloud->points[*itr].z;
		itr++;
		x2 = cloud->points[*itr].x;
		y2 = cloud->points[*itr].y;
		z2 = cloud->points[*itr].z;
		itr++;
		x3 = cloud->points[*itr].x;
		y3 = cloud->points[*itr].y;
		z3 = cloud->points[*itr].z;

		float a, b, c, d ;

		a=(((y2-y1)*(z3-z1))-((z2-z1)*(y3-y1)));
		b=(((z2-z1)*(x3-x1))-((x2-x1)*(z3-z1)));
		c=(((x2-x1)*(y3-y1))-((y2-y1)*(x3-x1)));
		d=-((a*x1)+(b*y1)+(c*z1));
		for(int index=0 ; index < cloud->points.size() ; index++)
		{
			if(inliers.count(index)>0)
			{
				continue;
			}
			
			pcl::PointXYZI point = cloud->points[index];
			float x4=point.x;
			float y4=point.y;
			float z4=point.z;
			float dis = fabs(a*x4 + b*y4 + c*z4 + d)/sqrt(a*a + b*b + c*c);

			if(dis<=distanceTol)
			{
				inliers.insert(index);
			}


		}

		if(inliers.size()>inliersResult.size())
		{
			inliersResult=inliers;
		}
	}
	
	return inliersResult;

}





template<typename PointT>
void ProcessPointClouds<PointT>::clusterhelper(uint indice, typename pcl::PointCloud<PointT>::Ptr points, std::vector<int>& cluster, std::vector<bool>& processed, KdTree* tree, float distanceTol)
{
	processed[indice]=true;
	cluster.push_back(indice);

        // KD-tree expects vector<float>
    pcl::PointXYZI p = points->points[indice];
    std::vector<float> pointVec = {p.x, p.y, p.z};

	std::vector<int> nearest = tree->search(pointVec,distanceTol);

	for(int id : nearest)
	{
		if(!processed[id])
		{
			clusterhelper(id,points,cluster,processed,tree,distanceTol);
		}
	}
}



template<typename PointT>
std::vector<typename pcl::PointCloud<PointT>::Ptr> ProcessPointClouds<PointT>::euclideanCluster(typename pcl::PointCloud<PointT>::Ptr points, KdTree* tree, float distanceTol, int minsize , int maxsize)
{

	// TODO: Fill out this function to return list of indices for each cluster

	std::vector<typename pcl::PointCloud<PointT>::Ptr> clusters;
	
	std::vector<bool> processed(points->points.size(),false);

	int i =0 ;
	while(i<points->points.size())
	{
		if(processed[i])
		{
			i++;
			continue;
		}
		std::vector<int> clusterIndices ;
		clusterhelper(i,points,clusterIndices,processed,tree,distanceTol);

        // Convert indices to PointCloud
        if((clusterIndices.size() >= minsize) && (clusterIndices.size()<maxsize))
        {

        typename pcl::PointCloud<PointT>::Ptr cloudCluster(new pcl::PointCloud<PointT>());
        for (int idx : clusterIndices)
            cloudCluster->points.push_back(points->points[idx]);

        cloudCluster->width = cloudCluster->points.size();
        cloudCluster->height = 1;
        cloudCluster->is_dense = true;

        clusters.push_back(cloudCluster);  
		i++;
	    }

        }

 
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