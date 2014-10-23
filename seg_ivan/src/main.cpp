#include "stdafx.h"
#include "Utilities.h"
//#include "SLIC.h"
#include "SLICO.h"

#include "ObjectMeasure.h"

using namespace std;
//using namespace cv;
//using namespace Eigen;

struct distPair {
    int idx, idy;
    float dist;
    distPair(): idx(0), idy(0), dist(0) {}
    distPair(int i, int j, float d): idx(i), idy(j), dist(d) {}
};

static std::string PrintNo(int a, int fill) {
	stringstream ss;
	ss << setw(fill) << setfill('0') << a;
	return ss.str();
};

bool compareDistPair(const distPair &p1, const distPair &p2) {
    return p1.dist < p2.dist;
};

float computeXYZNormal(const unsigned int *imgPtr, const float *dPtr, int width, int height, 
					  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, pcl::PointCloud<pcl::Normal>::Ptr pNormal);


int main()
{
	string basePath = "D:\\dataset\\rgbd-scenes-v2\\imgs\\scene_01\\";
	string outputPath = "D:\\dataset\\output\\scene_01\\";
	auto ids = Func::Range(200, 1, 250);
	auto imgfns = Func::Map<int, string>(ids, [&](int i) { return Util::Print(basePath, PrintNo(i,5), "-color", ".png"); });
	auto dfns = Func::Map<int, string>(ids, [&](int i) { return Util::Print(basePath, PrintNo(i,5), "-depth", ".png"); });
	auto outputfns =  Func::Map<int, string>(ids, [&](int i) { return Util::Print(outputPath, PrintNo(i,5), "-output", ".png"); });
	if (imgfns.size() != dfns.size()) {
		cerr << "image files count and depth file count not the same!" << endl;
		return -1;
	}

	// load the image and depth files
	//vector<Mat> depths, imgs;
	for (unsigned i = 0; i < imgfns.size(); i++) {
		cv::Mat depth = cv::imread(dfns[i], CV_LOAD_IMAGE_ANYDEPTH | CV_LOAD_IMAGE_ANYCOLOR );
		for (unsigned u=0; u<depth.rows; u++)
			for (unsigned v=0; v<depth.cols; v++)
				depth.at<short>(u,v) = depth.at<short>(u,v) >> 3;
		depth.convertTo(depth, CV_32F);
		depth /= 10.0f;
		//depths.push_back(depth);
		cv::Mat rgb = cv::imread(imgfns[i]);
		//imgs.push_back(rgb);
		// visualize the loading
		cv::imshow("depth",depth);
		cv::imshow("rgb",rgb);
		cv::waitKey(1);
	//}
		//SLIC slic;
		SLICO slico;
	//for (unsigned i = 0; i < depths.size(); i++) {
		cout << "processing: " << i << "/" << imgfns.size() << endl;
		auto c1 = rgb;
		Util::RGB2ARGB(c1);
		//imshow("rgb2",c1); waitKey(1);
		unsigned int *imgPtr = (unsigned int *)c1.data;
		//auto depth = depths[i];
		auto dPtr = (const float*)depth.data;
		int k = 400;
		vector<int> labels;
		slico.PerformSLICO_ForGivenKPrague(imgPtr, dPtr, c1.cols, c1.rows, labels, k, 500);
		cout << "labels size: " << labels.size() << endl;
		slico.DrawContoursAroundSegments(imgPtr, labels, c1.cols, c1.rows, 0x00ff00);
		//slic.DoSuperpixelSegmentationYan(imgPtr, dPtr, c1.cols, c1.rows, labels, k, 400, 200);
		//slic.DrawContoursAroundSegments(imgPtr, labels, c1.cols, c1.rows, 0xff0000);
		Util::ARGB2RGB(c1);	// otherwise may cause memory leakage
		cv::Mat seg_result;
		c1.copyTo(seg_result);
		cv::imshow("seg",seg_result);
		cv::waitKey(1);
		imwrite(outputfns[i],seg_result);

		/* Test ranking */
		pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
		pcl::PointCloud<pcl::Normal>::Ptr pNormal(new pcl::PointCloud<pcl::Normal>);
		float NNradius = computeXYZNormal(imgPtr, dPtr, c1.cols, c1.rows, cloud, pNormal);
		cout << "radius: " << NNradius << " ";
		float smoothness = scoreSmoothness(cloud, pNormal, NNradius * 25, 8);
		float gConvexity = scoreGlobalConvexity(cloud);
		float lConvexity = scoreLocalConvexity(cloud, pNormal, NNradius * 25);
		cout << smoothness << " " << gConvexity << " " << lConvexity << endl;

	}

	cv::destroyAllWindows();
	return 0;
}


float computeXYZNormal(const unsigned int *imgPtr, const float *dPtr, int width, int height, 
					  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, pcl::PointCloud<pcl::Normal>::Ptr pNormal) {

	int k = 3, pCount = 0;
	float avg_dist = 0.0;
	cloud->points.clear();
	cloud->points.resize(width*height);
	pNormal->points.clear();
	pNormal->points.resize(width*height);

	for (int y = 0; y < height; y++) {
		for (int x = 0; x < width; x++) {
			// back project the points to 3D space to find out xyz coordinates
			int index = y * width + x;
			cloud->points[index].x = (x - width / 2) * dPtr[index] * Util::ZF * Util::XF;
			cloud->points[index].y = (y - height / 2) * dPtr[index] * Util::ZF * Util::YF;
			cloud->points[index].z = dPtr[index] * Util::ZF;
		}
	}
	
	// normal vector
	for (int y = 0; y < height; y++) {
		int startv = y - k >= 0 ? y - k : 0;
        int endv = y + k < height ? y + k : height;
		for (int x = 0; x < width; x++) {
			int startu = x - k >= 0 ? x - k : 0;
            int endu = x + k < width ? x + k : width;
			int index = y * width + x;
			if (cloud->points[index].x==0 && cloud->points[index].y==0 && cloud->points[index].z==0) {
				pNormal->points[index].normal_x = 0;
				pNormal->points[index].normal_y = 0;
				pNormal->points[index].normal_z = 0;
                continue;
            }
			vector<distPair> dists((endu-startu)*(endv-startv));
            int ind = 0;
            for (int i = startu; i < endu; i++) {
                for (int j = startv; j < endv; j++) {
                    int index2 = j * width + i;
					dists[ind++] = distPair(i, j, 
						sqrt((cloud->points[index].x - cloud->points[index2].x)*(cloud->points[index].x - cloud->points[index2].x)
						+ (cloud->points[index].y - cloud->points[index2].y)*(cloud->points[index].y - cloud->points[index2].y)
						+ (cloud->points[index].z - cloud->points[index2].z)*(cloud->points[index].z - cloud->points[index2].z)));
                }
            }

			sort(dists.begin(), dists.end(), compareDistPair);
			
			// compute the normal
			float avgdist = 0;
            size_t kEnd = dists.size() < 2*k ? dists.size() : 2*k;
            MatrixXf np(kEnd/2,3);
            for (int kk = 0; kk < kEnd; kk=kk+2) {
				avgdist += dists[kk].dist;
                int id = dists[kk].idx + (dists[kk].idy) * width;
                np(kk/2,0) = cloud->points[id].x;
				np(kk/2,1) = cloud->points[id].y;
				np(kk/2,2) = cloud->points[id].z;
            }
            //MatrixXf centered_np = np;
			MatrixXf np_cov = np.adjoint() * np;
			SelfAdjointEigenSolver<MatrixXf> np_eig(np_cov);
            Vector3f normal = np_eig.eigenvectors().col(2);
            Vector3f pt = np.colwise().mean();
            if (normal.dot(-pt) < 0) // adjust the direction assume the viewpoint is always (0,0,0)
                normal = -normal;
            if (normal(0)==normal(0) && normal(1)==normal(1) && normal(2)==normal(2)) { // check for nan
				pNormal->points[index].normal_x = normal(0);
				pNormal->points[index].normal_y = normal(1);
				pNormal->points[index].normal_z = normal(2);
            }
			else
			{
				pNormal->points[index].normal_x = 0;
				pNormal->points[index].normal_y = 0;
				pNormal->points[index].normal_z = 0;
			}
			avg_dist += avgdist / (kEnd/2);
			pCount++;
		}
	}

	return avg_dist / pCount;
}