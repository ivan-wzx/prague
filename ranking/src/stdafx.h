#ifndef STDAFX_H
#define STDAFX_H

#include <iomanip>
#include <string>
#include <list>
#include <map>
#include <set>
#include <queue>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <numeric>
#include <functional>
#include <cfloat>
#include <cmath>
#include <ctime>
#include <stdexcept>

//
// Added changes by Yan.
//

#include "opencv2/opencv.hpp"
#include "opencv2/gpu/gpu.hpp"

// Added changes by Zhixiang
#include <pcl/point_types.h>
#include <eigen3/Eigen/Dense>

/*
#ifdef _DEBUG
#pragma comment(lib, "opencv_core247d.lib")
#pragma comment(lib, "opencv_video247d.lib")
#pragma comment(lib, "opencv_features2d247d.lib")
#pragma comment(lib, "opencv_highgui247d.lib")
#pragma comment(lib, "opencv_objdetect247d.lib")
#pragma comment(lib, "opencv_gpu247d.lib")
#pragma comment(lib, "opencv_imgproc247d.lib")
#pragma comment(lib, "opencv_calib3d247d.lib")
#else
#pragma comment(lib, "opencv_core247.lib")
#pragma comment(lib, "opencv_video247.lib")
#pragma comment(lib, "opencv_features2d247.lib")
#pragma comment(lib, "opencv_highgui247.lib")
#pragma comment(lib, "opencv_objdetect247.lib")
#pragma comment(lib, "opencv_gpu247.lib")
#pragma comment(lib, "opencv_imgproc247.lib")
#pragma comment(lib, "opencv_calib3d247.lib")
#endif
*/

// switches
//#define SLICWEIGHTS   // debugging, more prints about parameter tuning for SLIC
//#define VGRAPH    // debugging, visualization of the automatically constructed graph representation. built in the early stage, may not work now
#define VSEG        // debugging, visualize and output the segmentation the current folder with name reconstructed_xxx.jpg
//#define VCORR     // debugging, visualize the input of the RANSAC
#define VMARKER     // visualize the tracking result of some marker points, which are specified in Segmenter::markers
#define VMARKERIMG  // actually controls whether we will output the image to harddisk
#define RANSAC3D    // does 3D ransac when on, falls back to 2D when off
//#define VRANSAC   // not sure. guess to visualize the transformed output of RANSAC
#define UNITYOUT    // export matrices for unity, in stdout
//#define VCUBE     // debugging, to visualize a 3D cube along with the box's motion
//#define SHOWPIC   // show a separate window of a flower moving with the box when on, used in the final demo 1 
//#define HALFRES     // use half resolution when on, useful when integrating with benko's code
//#define SMOOTHPLANE   // debugging
//#define NOMULTI   // directly register every frame to the 0th one, when on, otherwise do frame by frame
//#define TRACKPLANE    // not sure, for a small demo
//#define TRACKCORNERS  // not sure
//#define UNITYOUTOFFLINE   // pretty like UNITYOUT, but not sure
//#define FINALDEMO     // some tweaks about parameter and manually annotated graph structure used in the final demo. 

#if defined(IMODEL) 
#error("not supported any more")
#endif

#if defined(SHOWPIC) && !defined(HALFRES)
#error("Incompatible configuration")
#endif

#endif
