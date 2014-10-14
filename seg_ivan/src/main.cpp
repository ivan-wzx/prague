#include "stdafx.h"
#include "Utilities.h"
#include "SLIC.h"
#include "SLICO.h"

using namespace std;
using namespace cv;

static std::string PrintNo(int a, int fill) {
	stringstream ss;
	ss << setw(fill) << setfill('0') << a;
	return ss.str();
}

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
		Mat depth = imread(dfns[i], CV_LOAD_IMAGE_ANYDEPTH | CV_LOAD_IMAGE_ANYCOLOR );
		for (unsigned u=0; u<depth.rows; u++)
			for (unsigned v=0; v<depth.cols; v++)
				depth.at<short>(u,v) = depth.at<short>(u,v) >> 3;
		depth.convertTo(depth, CV_32F);
		depth /= 10.0f;
		//depths.push_back(depth);
		Mat rgb = imread(imgfns[i]);
		//imgs.push_back(rgb);
		// visualize the loading
		imshow("depth",depth);
		imshow("rgb",rgb);
		waitKey(1);
	//}
		SLIC slic;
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
		slico.DrawContoursAroundSegments(imgPtr, labels, c1.cols, c1.rows, 0x00ff00);
		//slic.DoSuperpixelSegmentationYan(imgPtr, dPtr, c1.cols, c1.rows, labels, k, 400, 200);
		//slic.DrawContoursAroundSegments(imgPtr, labels, c1.cols, c1.rows, 0xff0000);
		Util::ARGB2RGB(c1);	// otherwise may cause memory leakage
		Mat seg_result;
		c1.copyTo(seg_result);
		imshow("seg",seg_result);
		waitKey(1);
		imwrite(outputfns[i],seg_result);
	}

	destroyAllWindows();
	return 0;
}