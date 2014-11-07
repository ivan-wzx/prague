#include "stdafx.h"
#include "Utilities.h"
#include "dirent.h"
#include <omp.h>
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
					   pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, pcl::PointCloud<pcl::Normal>::Ptr pNormal,
					   vector<vector<unsigned> > &knn);

void getMaskPoint(cv::Mat &gt, 
				  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, pcl::PointCloud<pcl::Normal>::Ptr pNormal, vector<vector<unsigned int> > &kNN,
				  pcl::PointCloud<pcl::PointXYZ>::Ptr region_cloud, pcl::PointCloud<pcl::Normal>::Ptr region_pNormal, pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered, vector<vector<unsigned int> > &region_kNN, 
				  float NNradius);

enum SAMPLE_TYPE {
	POSITIVE,
	NEGATIVE
};

#define SAMPLE NEGATIVE

int main(int argc, char** argv)
{
	char* outputfilename;
	if (argc == 2)
		outputfilename = argv[1];
	else
		outputfilename = "output.txt";
	ofstream output(outputfilename);

	//string basePath = "/home/ivanwzx/Documents/RGBDsalient/rgbnew/";
	string basePath = "/home/ivanwzx/Documents/nyu_20/rgb/";
	//string basePath2 = "/home/ivanwzx/Documents/RGBDsalient/depthnew/";
	string basePath2 = "/home/ivanwzx/Documents/nyu_20/depth/";
	//string negPath = "/home/ivanwzx/Documents/RGBDsalient/negative/rgbd/";
	string negPath = "/home/ivanwzx/Documents/nyu_20/mask/";

	switch (SAMPLE) {
	case POSITIVE : {

		auto ids = Func::Range(1, 1, 1000);
		auto imgfns = Func::Map<int, string>(ids, [&](int i) { return Util::Print(basePath, PrintNo(i,5), "-color", ".jpg"); });
		auto dfns = Func::Map<int, string>(ids, [&](int i) { return Util::Print(basePath2, PrintNo(i,5), "-depth", ".png"); });
		auto gtfns =  Func::Map<int, string>(ids, [&](int i) { return Util::Print(basePath, PrintNo(i,5), "-gt", ".jpg"); });
		if (imgfns.size() != dfns.size() || dfns.size() != gtfns.size()) {
			cerr << "files count not the same!" << endl;
			return -1;
		}

		// load the image and depth files
		//vector<Mat> depths, imgs;
		for (unsigned i = 0; i < imgfns.size(); i++) {
			cv::Mat depth = cv::imread(dfns[i], CV_LOAD_IMAGE_ANYDEPTH | CV_LOAD_IMAGE_ANYCOLOR );
			/* for (unsigned u=0; u<depth.rows; u++)
			for (unsigned v=0; v<depth.cols; v++)
			depth.at<short>(u,v) = depth.at<short>(u,v) >> 3; */
			depth.convertTo(depth, CV_32F);
			depth /= 1000.0f;
			//depths.push_back(depth);
			cv::Mat rgb = cv::imread(imgfns[i]);
			if (rgb.empty()) continue;
			cv::Mat gt = cv::imread(gtfns[i]);
			if (gt.empty()) continue;
			cout << gtfns[i] << endl;
			//imgs.push_back(rgb);
			// visualize the loading
			//cv::imshow("depth",depth);
			//cv::imshow("rgb",rgb);
			//cv::imshow("ground truth",gt);
			//cv::waitKey(1);

			cout << "processing: " << i << "/" << imgfns.size() << endl;
			auto c1 = rgb;
			unsigned int *imgPtr = (unsigned int *)c1.data;
			auto dPtr = (const float*)depth.data;

			/* Test ranking */
			pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
			pcl::PointCloud<pcl::Normal>::Ptr pNormal(new pcl::PointCloud<pcl::Normal>);
			vector<vector<unsigned int> > kNN;
			float NNradius = computeXYZNormal(imgPtr, dPtr, c1.cols, c1.rows, cloud, pNormal, kNN);
			cout << "radius: " << NNradius << endl;

			pcl::PointCloud<pcl::PointXYZ>::Ptr region_cloud(new pcl::PointCloud<pcl::PointXYZ>);
			pcl::PointCloud<pcl::Normal>::Ptr region_pNormal(new pcl::PointCloud<pcl::Normal>);
			vector<vector<unsigned int> > region_kNN;
			pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
			getMaskPoint(gt, cloud, pNormal, kNN, region_cloud, region_pNormal, cloud_filtered, region_kNN, NNradius);
			if (region_cloud->points.size()<100) continue;
			if (cloud_filtered->points.size()<10) continue;

			float smoothness = scoreSmoothness(region_cloud, cloud_filtered, region_pNormal, NNradius * 10, 8);
			float gConvexity = scoreGlobalConvexity(cloud_filtered, NNradius);
			float lConvexity = scoreLocalConvexity(region_cloud, cloud_filtered, region_pNormal, NNradius * 10);
			Vector3f bDiff = scoreBoundaryProperty(rgb, gt, rgb.cols, rgb.rows, cloud, pNormal);
			output << smoothness << " " << gConvexity << " " << lConvexity << " " << bDiff(0) << " " << bDiff(1) << " " << bDiff(2) << endl;

		}
		break;
					}

	case NEGATIVE : {
		struct dirent **mFileList;
		int n, nn = 0;
		n = scandir(negPath.c_str(), &mFileList, 0, alphasort);
		while(nn<n) {
			cout << mFileList[nn]->d_name << endl;

		//DIR* trainingDir = opendir(negPath.c_str());
		string prev_file_no;
		cv::Mat rgb, depth;
		pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
		pcl::PointCloud<pcl::Normal>::Ptr pNormal(new pcl::PointCloud<pcl::Normal>);
		vector<vector<unsigned int> > kNN;
		float NNradius = 0.0;

		//if (trainingDir) {
		//	struct dirent *mFile;
			
				
		//	while ((mFile = readdir(trainingDir)) != NULL) {
				if (strcmp(mFileList[nn]->d_name, ".") == 0) {nn++;continue;}
				if (strcmp(mFileList[nn]->d_name, "..") == 0) {nn++;continue;}
				
				string cur_file_no(mFileList[nn]->d_name, 5);
				if (prev_file_no.compare(cur_file_no) != 0) {

					prev_file_no = cur_file_no;
					string maskfilename(mFileList[nn]->d_name);
					auto imgfn = Util::Print(basePath, prev_file_no, "-color", ".png");
					auto dfn = Util::Print(basePath2, prev_file_no, "-depth", ".png"); 
					auto gtfn =  Util::Print(negPath, maskfilename);

					if (!depth.empty())
						depth.release();
					if (!rgb.empty())
						rgb.release();
					depth = cv::imread(dfn, CV_LOAD_IMAGE_ANYDEPTH | CV_LOAD_IMAGE_ANYCOLOR );
					depth.convertTo(depth, CV_32F);
					depth /= 1000.0f;
					rgb = cv::imread(imgfn);
					if (rgb.empty()) {nn++;continue;}
					cv::Mat gt = cv::imread(gtfn);
					if (gt.empty()) {nn++;continue;}
					cout << gtfn << endl;

					// feature extraction
					auto c1 = rgb;
					unsigned int *imgPtr = (unsigned int *)c1.data;
					auto dPtr = (const float*)depth.data;

					cloud->points.clear();
					pNormal->points.clear();
					kNN.clear();
					NNradius = computeXYZNormal(imgPtr, dPtr, c1.cols, c1.rows, cloud, pNormal, kNN);
					cout << "radius: " << NNradius << endl;

					pcl::PointCloud<pcl::PointXYZ>::Ptr region_cloud(new pcl::PointCloud<pcl::PointXYZ>);
					pcl::PointCloud<pcl::Normal>::Ptr region_pNormal(new pcl::PointCloud<pcl::Normal>);
					vector<vector<unsigned int> > region_kNN;
					pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
					getMaskPoint(gt, cloud, pNormal, kNN, region_cloud, region_pNormal, cloud_filtered, region_kNN, NNradius);
					if (region_cloud->points.size()<100) {nn++;continue;}
					if (cloud_filtered->points.size()<10) {nn++;continue;}

					float smoothness = scoreSmoothness(region_cloud, cloud_filtered, region_pNormal, NNradius * 10, 8);
					float gConvexity = scoreGlobalConvexity(cloud_filtered, NNradius);
					float lConvexity = scoreLocalConvexity(region_cloud, cloud_filtered, region_pNormal, NNradius * 10);
					Vector3f bDiff = scoreBoundaryProperty(rgb, gt, rgb.cols, rgb.rows, cloud, pNormal);
					output << smoothness << " " << gConvexity << " " << lConvexity << " " << bDiff(0) << " " << bDiff(1) << " " << bDiff(2) << " " << gtfn << endl;

				}
				else {
					string maskfilename(mFileList[nn]->d_name);
					auto imgfn = Util::Print(basePath, prev_file_no, "-color", ".png");
					auto dfn = Util::Print(basePath2, prev_file_no, "-depth", ".png"); 
					auto gtfn =  Util::Print(negPath, maskfilename);

					if (depth.empty()) {nn++;continue;}
					if (rgb.empty()) {nn++;continue;}
					cv::Mat gt = cv::imread(gtfn);
					if (gt.empty()) {nn++;continue;}
					cout << gtfn << endl;

					// feature extraction
					auto c1 = rgb;
					unsigned int *imgPtr = (unsigned int *)c1.data;
					auto dPtr = (const float*)depth.data;

					if (cloud->points.size() == 0 || pNormal->points.size() == 0 || kNN.size() == 0)
						{nn++;continue;}
					if (cloud->points.size() != pNormal->points.size() || pNormal->points.size() != kNN.size())
						{nn++;continue;}
					cout << "radius: " << NNradius << endl;

					pcl::PointCloud<pcl::PointXYZ>::Ptr region_cloud(new pcl::PointCloud<pcl::PointXYZ>);
					pcl::PointCloud<pcl::Normal>::Ptr region_pNormal(new pcl::PointCloud<pcl::Normal>);
					vector<vector<unsigned int> > region_kNN;
					pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
					getMaskPoint(gt, cloud, pNormal, kNN, region_cloud, region_pNormal, cloud_filtered, region_kNN, NNradius);
					if (region_cloud->points.size()<100) {nn++;continue;}
					if (cloud_filtered->points.size()<10) {nn++;continue;}

					float smoothness = scoreSmoothness(region_cloud, cloud_filtered, region_pNormal, NNradius * 10, 8);
					float gConvexity = scoreGlobalConvexity(cloud_filtered, NNradius);
					float lConvexity = scoreLocalConvexity(region_cloud, cloud_filtered, region_pNormal, NNradius * 10);
					Vector3f bDiff = scoreBoundaryProperty(rgb, gt, rgb.cols, rgb.rows, cloud, pNormal);
					output << smoothness << " " << gConvexity << " " << lConvexity << " " << bDiff(0) << " " << bDiff(1) << " " << bDiff(2) << " " << gtfn << endl;

				} // end of else (of switching between rgb/depth file)
				nn++;
			} // end of scanning the folder
		//} // end of if (the folder is openable)

		break;
					}
	}

	output.close();
	cv::destroyAllWindows();
	return 0;
}


void getMaskPoint(cv::Mat &gt, 
				  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, 
				  pcl::PointCloud<pcl::Normal>::Ptr pNormal, 
				  vector<vector<unsigned int> > &kNN,
				  pcl::PointCloud<pcl::PointXYZ>::Ptr region_cloud, 
				  pcl::PointCloud<pcl::Normal>::Ptr region_pNormal, 
				  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered,
				  vector<vector<unsigned int> > &region_kNN, float NNradius) {

					  int region_size = 0, region_index = 0;
					  for (int y=0; y<gt.rows; y++) {
						  for (int x=0; x<gt.cols; x++) {
							  if (gt.at<uchar>(y,x) == 0)
								  continue;
							  region_size++;
						  }
					  }
					  cout << "region_size: " << region_size << endl;

					  region_cloud->points.resize(region_size);
					  region_pNormal->points.resize(region_size);
					  region_kNN.resize(region_size);
					  if (!region_size) return;

					  for (int y=0; y<gt.rows; y++) {
						  for (int x=0; x<gt.cols; x++) {
							  if (gt.at<uchar>(y,x) == 0)
								  continue;
							  int index = y * gt.cols + x;
							  region_cloud->points[region_index].x = cloud->points[index].x;
							  region_cloud->points[region_index].y = cloud->points[index].y;
							  region_cloud->points[region_index].z = cloud->points[index].z;
							  region_pNormal->points[region_index].normal_x = pNormal->points[index].normal_x;
							  region_pNormal->points[region_index].normal_y = pNormal->points[index].normal_y;
							  region_pNormal->points[region_index].normal_z = pNormal->points[index].normal_z;
							  for (unsigned t=0; t<kNN[index].size(); t++)
								  region_kNN[region_index].push_back(kNN[index][t]);
							  region_index++;
						  }
					  }

					  // Downsample the point cloud
					  pcl::VoxelGrid<pcl::PointXYZ> sor;
					  sor.setInputCloud (region_cloud);
					  sor.setLeafSize (NNradius*5, NNradius * 5, NNradius * 5);
					  sor.filter (*cloud_filtered);

}


float computeXYZNormal(const unsigned int *imgPtr, const float *dPtr, int width, int height, pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, pcl::PointCloud<pcl::Normal>::Ptr pNormal, vector<vector<unsigned> > &kNN) {

	int k = 10, pCount = 0;
	float avg_dist = 0.0;
	cloud->points.clear();
	cloud->points.resize(width*height);
	pNormal->points.clear();
	pNormal->points.resize(width*height);
	kNN.clear();
	kNN.resize(width*height);

	for (int y = 0; y < height; y++) {
		for (int x = 0; x < width; x++) {
			// back project the points to 3D space to find out xyz coordinates
			int index = y * width + x;
			cloud->points[index].x = (x - width / 2) * dPtr[index] * Util::ZF * Util::XF;
			cloud->points[index].y = (y - height / 2) * dPtr[index] * Util::ZF * Util::YF;
			cloud->points[index].z = dPtr[index] * Util::ZF;
		}
	}

#pragma omp parallel for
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
			if (kEnd < 6) {
				pNormal->points[index].normal_x = 0;
				pNormal->points[index].normal_y = 0;
				pNormal->points[index].normal_z = 0;
				continue;
			}
			MatrixXf np(kEnd/2,3);
			for (int kk = 0; kk < kEnd; kk=kk+2) {
				avgdist += dists[kk].dist;
				int id = dists[kk].idx + (dists[kk].idy) * width;
				unsigned id2 = dists[kk/2].idx + (dists[kk/2].idy) * width;
				kNN[index].push_back(id2);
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
#pragma omp critical
			{
				avg_dist += avgdist / (kEnd/2);
				pCount++;
			}
		}
	}

	return avg_dist / pCount;
}
