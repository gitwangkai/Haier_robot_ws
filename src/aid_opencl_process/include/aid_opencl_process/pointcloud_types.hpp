#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;
using NormalT = pcl::PointNormal;
using NormalCloudT = pcl::PointCloud<NormalT>;
