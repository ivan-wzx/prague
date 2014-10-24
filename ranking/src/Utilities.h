#pragma once

#include "stdafx.h"
#include <cmath>

using namespace std;

// some syntax sugar for easier functional programming in C++ 11
class Func {
public:
	// Similar to python's range
	static std::vector<int> Range(int start, int step, int end) {
		std::vector<int> result;
		result.reserve((end - start) / step + 1);
		for (int i = start; i < end; i += step) {
			result.push_back(i);
		}
		return result;
	}

	static std::vector<int> Range(int start, int end) {
		std::vector<int> result(end - start);
		std::iota(result.begin(), result.end(), start);
		return result;
	}

	static std::vector<int> Range(int end) {
		return Range(0, end);
	}

	template<typename TIn, typename TOut>
	static std::vector<TOut> Map(const std::vector<TIn> &in, std::function<TOut(TIn)> f) {
		std::vector<TOut> result(in.size());
		std::transform(in.begin(), in.end(), result.begin(), f);
		return result;
	}

	template<typename TIn, typename TOut>
	static TOut Reduce(const std::vector<TIn> &in, std::function<TOut(TIn, TIn)> f) {
		TIn init = in[0];
		for (int i = 1; i < in.size(); i++) {
			init = f(init, in[i]);
		}
		return init;
	}

	template<typename T>
	static bool All(const std::vector<T> &in, std::function<bool(const T &)> f) {
		for (auto i : in) {
			if (!f(i)) {
				return false;
			}
		}
		return true;
	}

	template<typename T>
	static bool Any(const std::vector<T> &in, std::function<bool(const T &)> f) {
		for (auto i : in) {
			if (f(i)) {
				return true;
			}
		}
		return false;
	}

	template<typename TIn>
	static TIn Sum(const std::vector<TIn> &in) {
		return Reduce<TIn, TIn>(in, [](const TIn &a, const TIn &b) { return a + b; });
	}

	template<typename TIn, typename TOut>
	static TOut Average(const std::vector<TIn> &in, std::function<TOut(const TIn &)> f) {
		return Sum(Map<TIn, TOut>(in, f)) / in.size();
	}

	template<typename TIn>
	static TIn Average(const std::vector<TIn> &in) {
		return Sum(in) / in.size();
	}

	template<typename TIn>
	static TIn Min(const std::vector<TIn> &in) {
		return Reduce<TIn, TIn>(in, [](const TIn &a, const TIn &b) { return a < b ? a : b; });
	}

	template<typename TIn>
	static TIn Max(const std::vector<TIn> &in) {
		return Reduce<TIn, TIn>(in, [](const TIn &a, const TIn &b) { return a > b ? a : b; });
	}

	template<typename TIn, typename TOut>
	static TOut Min(const std::vector<TIn> &in, const std::function<TOut(TIn)> f) {
		return Func::Min(Func::Map(in, f));
	}

	template<typename TIn, typename TOut>
	static TOut Max(const std::vector<TIn> &in, const std::function<TOut(TIn)> f) {
		return Func::Max(Func::Map(in, f));
	}

	template<typename TIn>
	static size_t ArgMin(const std::vector<TIn> &in) {
		//if (in.empty()) throw runtime_error("No element in the sequence.");
		size_t mini = 0;
		for (size_t i = 1; i < in.size(); i++) {
			if (in[i] < in[mini]) {
				mini = i;
			}
		}
		return mini;
	}

	template<typename TIn, typename TOut>
	static size_t ArgMin(const std::vector<TIn> &in, const std::function<TOut(TIn)> f) {
		return ArgMin(Map<TIn, TOut>(in, f));
	}

	template<typename TIn, typename TOut>
	static size_t ArgMax(const std::vector<TIn> &in, const std::function<TOut(TIn)> f) {
		//if (in.empty()) throw runtime_error("No element in the sequence.");
		auto values = Map<TIn, TOut>(in, f);
		size_t maxi = 0;
		for (size_t i = 1; i < in.size(); i++) {
			if (values[i] < values[maxi]) {
				maxi = i;
			}
		}
		return maxi;
	}

	template<typename TIn>
	static TIn First(const std::vector<TIn> &in, std::function<bool(TIn)> f, const TIn &def = TIn()) {
		for (auto i : in) {
			if (f(i)) {
				return i;
			}
		}
		return def;
	}

	/*template<typename TIn, typename TOut>
	static std::vector<TOut> Zip(const std::vector<TIn> &in1, const std::vector<TIn> &in2, std::function<TOut(TIn, TIn)> f) {
		if (in1.size() != in2.size()) {
			throw exception("Inconsistent size.");
		}
		std::vector<TOut> result(in1.size());
		for (size_t i = 0; i < in1.size(); i++) {
			result[i] = f(in1[i], in2[i]);
		}
		return result;
	}*/

	template<typename T>
	static std::vector<T> Unique(const std::vector<T> &in) {
		set<T> s(in.begin(), in.end());
		return vector<T>(s.begin(), s.end());
	}

	template<typename T>
	static std::vector<T> Filter(const std::vector<T> &in, const std::function<bool(T)> f) {
		std::vector<T> result;
		result.reserve(in.size());
		for (auto i : in) {
			if (f(i)) {
				result.push_back(i);
			}
		}
		return result;
	}

	template<typename T>
	static size_t Count(const std::vector<T> &in, const std::function<bool(T)> f) {
		size_t count;
		for (auto i : in) {
			if (f(i)) {
				count++;
			}
		}
		return count;
	}

};


// the class to provide some utility functions.
// some global configurations are also put in this file.
class Util {
public:
#ifdef HALFRES
	static const int DEPTH_WIDTH = 512 / 2;
	static const int DEPTH_HEIGHT = 424 / 2;
	static const int COLOR_WIDTH = 512 / 2;
	static const int COLOR_HEIGHT = 424 / 2;
	static const int MAG_THRESHOLD = 3;
#else
	static const int DEPTH_WIDTH = 512;
	static const int DEPTH_HEIGHT = 424;
	static const int COLOR_WIDTH = 512;
	static const int COLOR_HEIGHT = 424;
	static const int MAG_THRESHOLD = 9;
#endif
	static float XF, YF, ZF, TimeScale;    // intrinsic matrix
	static int round(double r) { return (r > 0.0) ? (r + 0.5) : (r - 0.5); }
	static int idx(int y, int x) { return y * Util::COLOR_WIDTH + x; }
	static int idx(float y, float x) { return (int)(round(y) * Util::COLOR_WIDTH + round(x)); }

	static std::vector<int> GetNeighbors(int i) {
		int y = i / Util::COLOR_WIDTH, x = i % Util::COLOR_WIDTH;
		return GetNeighbors(y, x);
	}
	static std::vector<int> GetNeighbors(int y, int x) {
		std::vector<int> result;
		result.reserve(4);
		if (y) {
			result.push_back(idx(y - 1, x));
		}
		if (x) {
			result.push_back(idx(y, x - 1));
		}
		if (y < Util::COLOR_HEIGHT - 1) {
			result.push_back(idx(y + 1, x));
		}
		if (x < Util::COLOR_WIDTH - 1)  {
			result.push_back(idx(y, x + 1));
		}
		return result;
	}

	// read in a binary depth file and parse it into a OpenCV matrix
	/*static cv::Mat ReadDepth(std::string fn) {
		// read in the file content
		std::ifstream ifs(fn, std::ios::binary);
		if (!ifs) throw std::runtime_error("File cannot be opened.");
		std::vector<unsigned short int> vec(DEPTH_WIDTH * DEPTH_HEIGHT);
		ifs.read((char *)&vec[0], sizeof(unsigned short int)* vec.size());
		ifs.close();
		//std::vector<unsigned short int> vec(DEPTH_HEIGHT * DEPTH_WIDTH, 1000);

		// convert to opencv format and so some pre-processing
		cv::Mat result(::Func::Map<unsigned short int, float>(vec, [&](unsigned short int i) {
			return (float)i / 1000.f;
		}), true);
		result = result.reshape(1, DEPTH_HEIGHT);
		cv::flip(result, result, 1);
		return result;
	}

	// read in a binary depth file and parse it into a OpenCV matrix
	struct Flow { std::vector<float> flowx, flowy; Flow() : flowx(DEPTH_HEIGHT * DEPTH_WIDTH), flowy(DEPTH_HEIGHT * DEPTH_WIDTH) {} };
	static Flow ReadFlow(std::string fn) {
		// read in the file content
		std::ifstream ifs(fn, std::ios::binary);
		if (!ifs) throw std::exception("File cannot be opened.");
		Flow flow;
		ifs.read((char *)&flow.flowx[0], sizeof(float)* flow.flowx.size());
		ifs.read((char *)&flow.flowy[0], sizeof(float)* flow.flowy.size());
		ifs.close();

		return flow;
	}

	// read in a binary color file and parse it into a OpenCV matrix (gray-scale)
	static cv::Mat ReadColor(std::string fn) {
		auto result = cv::imread(fn);
		if (!result.data) {
			throw std::runtime_error("Cannot read image.");
		}
		return result;
	}*/

	static void RGB2ARGB(cv::Mat &src) {
		cvtColor(src, src, CV_RGB2BGRA);
		for (unsigned int *p = (unsigned int *)src.data; p != (unsigned int *)src.dataend; p++) {
			unsigned char b = (*p & 0xFF000000) >> 24;
			unsigned char g = (*p & 0x00FF0000) >> 16;
			unsigned char r = (*p & 0x0000FF00) >> 8;
			unsigned char a = (*p & 0x000000FF) >> 0;
			*p = a << 24 | r << 16 | g << 8 | b;
		}
	}

	static void ARGB2RGB(cv::Mat &src) {
		for (unsigned int *p = (unsigned int *)src.data; p != (unsigned int *)src.dataend; p++) {
			unsigned char a = (*p & 0xFF000000) >> 24;
			unsigned char r = (*p & 0x00FF0000) >> 16;
			unsigned char g = (*p & 0x0000FF00) >> 8;
			unsigned char b = (*p & 0x000000FF) >> 0;
			*p = b << 24 | g << 16 | r << 8 | a;
		}
		cvtColor(src, src, CV_BGRA2RGB);
	}

	/*template<typename T>
	static std::vector<T> ReadAllBytesFromFile(const std::string &fn, size_t size) {
		std::vector<T> result(size);
		std::ifstream ifs(fn, std::ios::binary);
		if (!ifs) {
			throw std::exception("Cannot open file!");
		}
		ifs.read((char *)&result[0], sizeof(T)* size);
		ifs.close();
		return result;
	}*/

	template<typename T1>
	static std::string Print(T1 a) {
		stringstream ss;
		ss << a;
		return ss.str();
	}

	template<typename T1, typename T2>
	static std::string Print(T1 a, T2 b) {
		stringstream ss;
		ss << a << b;
		return ss.str();
	}

	template<typename T1, typename T2, typename T3>
	static std::string Print(T1 a, T2 b, T3 c) {
		stringstream ss;
		ss << a << b << c;
		return ss.str();
	}

	template<typename T1, typename T2, typename T3, typename T4>
	static std::string Print(T1 a, T2 b, T3 c, T4 d) {
		stringstream ss;
		ss << a << b << c << d;
		return ss.str();
	}

	template<typename T1, typename T2, typename T3, typename T4, typename T5>
	static std::string Print(T1 a, T2 b, T3 c, T4 d, T5 e) {
		stringstream ss;
		ss << setw(2) << setfill('0');
		ss << a << b << c << d << e;
		return ss.str();
	}

	/*template<typename T>
	static void WriteAllBytesToFile(const std::string &fn, const std::vector<T> &vec) {
		ofstream ofs(fn, ios::binary);
		if (!ofs) {
			throw exception("Cannot open file.");
		}
		ofs.write((char *)&vec[0], sizeof(T)* vec.size());
		ofs.close();
	}

	static void WriteStringToFile(const std::string &fn, const std::string &content) {
		std::ofstream ofs(fn);
		if (!ofs) {
			throw std::exception("Cannot open file.");
		}
		ofs << content << std::endl;
		ofs.close();
	}*/

/*	static void WriteAllLinesToFile(const std::string &fn, const std::vector<std::string> &lines) {
		std::ofstream ofs(fn);
		if (!ofs) {
			throw std::exception("Cannot open file.");
		}
		for (auto line : lines) {
			ofs << line << std::endl;
		}
		ofs.close();
	}*/

	template<typename T>
	static void VisualizeMatrix(const std::vector<T> &mat, int height, int width,
		const std::string &imgfn = "",
		const std::string &dtype = "float32",
		const std::string &fn = std::string("tmp.dat")) {
		if (mat.size() != height * width) {
			throw exception("Inconsistent size.");
		}
		WriteAllBytesToFile(fn, mat);

		stringstream ss;
		ss << "python -c \"import numpy, pylab; a = numpy.fromfile('"
			<< fn << "', dtype='" << dtype << "'); "
			<< "pylab.imshow(numpy.reshape(a, ("
			<< height << ", " << width << "))); "
			<< "pylab.colorbar();";
		if (imgfn.empty()) {
			ss << " pylab.show(); \"";
		}
		else {
			ss << " pylab.savefig('" << imgfn << "');";
		}
		system(ss.str().c_str());
	}

#undef RGB
	struct RGB { uchar r, g, b; RGB(uchar _r, uchar _g, uchar _b) : r(_r), g(_g), b(_b) {} };
	static RGB JetColor(float val, float scale) {
		if (val > scale) {
			val = scale;
		}
		int yellowCount = (int)(scale * 0.6 + 0.5);
		int yellowLength = scale - yellowCount;
		int greenCount = yellowCount / 2;
		int greenLength = yellowCount - greenCount;
		int whiteLength = greenCount;
		if (val >= yellowCount) {
			int green = (int)(0xff - (val - yellowCount) * 0xff / yellowLength);
			return RGB(0xff, green, 0);
		}
		else if (val >= greenCount) {
			uchar red = (uchar)((val - greenCount) * 0xff / greenLength);
			return RGB(red, 0xff, 0);
		}
		else {
			uchar red = (uchar)(0xff - (val)* 0xff / whiteLength);
			return RGB(red, 0xff, red);
		}
	}
};


/*
namespace util3d{
	using namespace std;
	using namespace cv;
	struct Point3D {
		float x, y, z; Vec3b v; int seg;
		Point3D() : x(0), y(0), z(0), seg(-1) {}
		Point3D(float _x, float _y, float _z, Vec3b _v) : x(_x), y(_y), z(_z), v(_v), seg(-1) {}
		Point3D(float _x, float _y, float _z, Vec3b _v, int _seg) : x(_x), y(_y), z(_z), v(_v), seg(_seg) {}
		float Dist(const Point3D &p) const {
			float t1 = x - p.x, t2 = y - p.y, t3 = z - p.z;
			return sqrt(t1 * t1 + t2 * t2 + t3 * t3);
		}
	};
	struct Point2D {
		float row, column; int seg; Vec3b v; bool isActive;
		Point2D() :row(0), column(0), seg(0), isActive(false) {}
		Point2D(float _row, float _column) : row(_row), column(_column) {}
		Point2D(float _row, float _column, int _seg) : row(_row), column(_column), seg(_seg) {}
		Point2D(float _row, float _column, int _seg, Vec3b _v) : row(_row), column(_column), seg(_seg), v(_v) {}
		Point2D(float _row, float _column, int _seg, Vec3b _v, bool _isActive) : row(_row), column(_column), seg(_seg), v(_v), isActive(_isActive) {}
	};
	class Util3D {
	public:
		static Point3D UV2XYZ(float xx, float yy, float d, const cv::Vec3b &v, int seg) {
			float x = (xx - Util::COLOR_WIDTH / 2) * d * Util::ZF * Util::XF;
			float y = (yy - Util::COLOR_HEIGHT / 2) * d * Util::ZF * Util::YF;
			float z = d * Util::ZF;
			return util3d::Point3D(x, y, z, v, seg);
		}
		static Point2D XYZ2UV(const util3d::Point3D &p) {
			if (fabs(p.z) < 1e-6) return util3d::Point2D(Util::COLOR_WIDTH / 2, Util::COLOR_HEIGHT / 2);
			float x = p.x / Util::XF / p.z + Util::COLOR_WIDTH / 2;
			float y = p.y / Util::YF / p.z + Util::COLOR_HEIGHT / 2;
			return util3d::Point2D(y, x);
		}

		static string ExportPLY(const vector<Point3D> &p) {
			stringstream ss;
			ss << "ply" << endl
				<< "format ascii 1.0" << endl
				<< "element vertex " << p.size() << endl
				<< "property float x" << endl
				<< "property float y" << endl
				<< "property float z" << endl
				<< "property uchar red" << endl
				<< "property uchar green" << endl
				<< "property uchar blue" << endl
				<< "end_header" << endl;
			for (auto pp : p) {
				ss << pp.x << ' ' << pp.y << ' ' << pp.z << ' '
					<< (unsigned int)pp.v[2] << ' ' << (unsigned int)pp.v[1] << ' ' << (unsigned int)pp.v[0] << endl;
			}
			return ss.str();
		}

		static string ExportCorrespondenceToPly(const vector<Point3D> &p1, const vector<Point3D> &p2) {
			if (p1.size() != p2.size()) {
				throw runtime_error("Inconsistent size.");
			}

			// output the header
			stringstream ss;
			ss << "ply" << endl
				<< "format ascii 1.0" << endl
				<< "element vertex " << p1.size() * 3 << endl   // 2 for p1 and p2, and 1 for auxillary nodes for edge visualization
				<< "property float x" << endl
				<< "property float y" << endl
				<< "property float z" << endl
				<< "property uchar red" << endl
				<< "property uchar green" << endl
				<< "property uchar blue" << endl
				<< "element face " << p1.size() << endl
				<< "property list uchar int vertex_index" << endl
				<< "end_header" << endl;
			// generate new nodes for the edges
			stringstream ssedge;
			for (size_t i = 0; i < p1.size(); i++) {
				auto pp = p1[i];
				ss << pp.x << ' ' << pp.y << ' ' << pp.z << ' '
					<< "255 0 0" << endl;
				//<< (unsigned int)pp.v[2] << ' ' << (unsigned int)pp.v[1] << ' ' << (unsigned int)pp.v[0] << endl;
				// auxillary node for visualizing the edges
				ss << pp.x + 0.002 << ' ' << pp.y + 0.002 << ' ' << pp.z << ' '
					<< "255 0 0" << endl;
				//<< (unsigned int)pp.v[2] << ' ' << (unsigned int)pp.v[1] << ' ' << (unsigned int)pp.v[0] << endl;
				pp = p2[i];
				ss << pp.x << ' ' << pp.y << ' ' << pp.z << ' '
					<< "0 255 0" << endl;
				//<< (unsigned int)pp.v[2] << ' ' << (unsigned int)pp.v[1] << ' ' << (unsigned int)pp.v[0] << endl;
				// the face for correspondence
				ssedge << "3 " << i * 3 << ' ' << i * 3 + 1 << ' ' << i * 3 + 2 << endl;
			}
			// output to ply file
			ss << ssedge.str();
			return ss.str();
		}
	};
}
*/
