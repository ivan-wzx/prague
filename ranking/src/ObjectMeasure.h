#pragma once
//#ifndef __OBJ_MEASURE_H__
//#define __OBJ_MEASURE_H__

#include <stdio.h> //included for use of rand()
#include "stdafx.h"

#include <opencv2\imgproc\imgproc.hpp>

//#include <pcl/point_types.h>
#include <pcl/PolygonMesh.h>
#include <pcl/search/kdtree.h>

#include <pcl/filters/voxel_grid.h>

using namespace Eigen;

typedef pcl::Normal Normal_t;
typedef pcl::PointXYZ PointBW_t;
typedef PointBW_t Point_t;
typedef pcl::PolygonMesh Mesh_t;

typedef pcl::PointCloud<Normal_t> NormalCloud_t;
typedef pcl::PointCloud<Point_t> Cloud_t;

typedef pcl::search::KdTree<Point_t> Tree_t;


float randf(float a, float b);

float scoreSmoothness(Cloud_t::Ptr cloud, Cloud_t::Ptr cloud_filtered, NormalCloud_t::Ptr ncloud, float NNradius, int NUMBINS);
float scoreGlobalConvexity(Cloud_t::Ptr cloud, float NNradius);
float scoreLocalConvexity(Cloud_t::Ptr cloud, Cloud_t::Ptr cloud_filtered, NormalCloud_t::Ptr ncloud, float NNradius);
Vector3f& scoreBoundaryProperty(cv::Mat &rgb, cv::Mat &mask, int width, int height,
							pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, pcl::PointCloud<pcl::Normal>::Ptr pNormal);

Mesh_t::Ptr mesh_subdivide_recursive( const Mesh_t::ConstPtr &mesh, float thr, int num_ori);
Mesh_t::Ptr mesh_subdivide( const Mesh_t::ConstPtr &mesh, float thr);
float cloudAlignmentScoreDense(const Cloud_t::Ptr &cloud1, const Cloud_t::Ptr &cloud2);

//#endif