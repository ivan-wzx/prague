// SLIC.cpp: implementation of the SLIC class.
//
// Copyright (C) Radhakrishna Achanta 2012
// All rights reserved
// Email: firstname.lastname@epfl.ch
//////////////////////////////////////////////////////////////////////
#include "stdafx.h"
#include "SLIC.h"
#include "Utilities.h"

using namespace cv;
using namespace std;

float SLICPoint::labWeight = 1.0 / 100;
float SLICPoint::xyzWeight = 50 / 3;
float SLICPoint::flowWeight = 1.0;
float SLICPoint::nWeight = 0.0;

#ifdef SLICWEIGHTS
float SLICPoint::labcost = 0.0f;
float SLICPoint::xyzcost = 0.0f;
float SLICPoint::flowcost = 0.0f;
float SLICPoint::normalcost = 0.0f;
int SLICPoint::count = 0;
#endif

//////////////////////////////////////////////////////////////////////
// Construction/Destruction
//////////////////////////////////////////////////////////////////////

SLIC::SLIC()
{
	m_lvec = NULL;
	m_avec = NULL;
	m_bvec = NULL;

	m_lvecvec = NULL;
	m_avecvec = NULL;
	m_bvecvec = NULL;
}

SLIC::~SLIC()
{
	if (m_lvec) delete[] m_lvec;
	if (m_avec) delete[] m_avec;
	if (m_bvec) delete[] m_bvec;


	if (m_lvecvec)
	{
		for (int d = 0; d < m_depth; d++) delete[] m_lvecvec[d];
		delete[] m_lvecvec;
	}
	if (m_avecvec)
	{
		for (int d = 0; d < m_depth; d++) delete[] m_avecvec[d];
		delete[] m_avecvec;
	}
	if (m_bvecvec)
	{
		for (int d = 0; d < m_depth; d++) delete[] m_bvecvec[d];
		delete[] m_bvecvec;
	}
}

//==============================================================================
///	RGB2XYZ
///
/// sRGB (D65 illuninant assumption) to XYZ conversion
//==============================================================================
void SLIC::RGB2XYZ(
	const int&		sR,
	const int&		sG,
	const int&		sB,
	float&			X,
	float&			Y,
	float&			Z)
{
	float R = sR / 255.0;
	float G = sG / 255.0;
	float B = sB / 255.0;

	float r, g, b;

	if (R <= 0.04045)	r = R / 12.92;
	else				r = pow((R + 0.055) / 1.055, 2.4);
	if (G <= 0.04045)	g = G / 12.92;
	else				g = pow((G + 0.055) / 1.055, 2.4);
	if (B <= 0.04045)	b = B / 12.92;
	else				b = pow((B + 0.055) / 1.055, 2.4);

	X = r*0.4124564 + g*0.3575761 + b*0.1804375;
	Y = r*0.2126729 + g*0.7151522 + b*0.0721750;
	Z = r*0.0193339 + g*0.1191920 + b*0.9503041;
}

//===========================================================================
///	RGB2LAB
//===========================================================================
void SLIC::RGB2LAB(const int& sR, const int& sG, const int& sB, float& lval, float& aval, float& bval)
{
	//------------------------
	// sRGB to XYZ conversion
	//------------------------
	float X, Y, Z;
	RGB2XYZ(sR, sG, sB, X, Y, Z);

	//------------------------
	// XYZ to LAB conversion
	//------------------------
	float epsilon = 0.008856;	//actual CIE standard
	float kappa = 903.3;		//actual CIE standard

	float Xr = 0.950456;	//reference white
	float Yr = 1.0;		//reference white
	float Zr = 1.088754;	//reference white

	float xr = X / Xr;
	float yr = Y / Yr;
	float zr = Z / Zr;

	float fx, fy, fz;
	if (xr > epsilon)	fx = pow(xr, 1.0 / 3.0);
	else				fx = (kappa*xr + 16.0) / 116.0;
	if (yr > epsilon)	fy = pow(yr, 1.0 / 3.0);
	else				fy = (kappa*yr + 16.0) / 116.0;
	if (zr > epsilon)	fz = pow(zr, 1.0 / 3.0);
	else				fz = (kappa*zr + 16.0) / 116.0;

	lval = 116.0*fy - 16.0;
	aval = 500.0*(fx - fy);
	bval = 200.0*(fy - fz);
}

//===========================================================================
///	DoRGBtoLABConversion
///
///	For whole image: overlaoded floating point version
//===========================================================================
void SLIC::DoRGBtoLABConversion(
	const unsigned int*&		ubuff,
	float*&					lvec,
	float*&					avec,
	float*&					bvec)
{
	int sz = m_width*m_height;
	lvec = new float[sz];
	avec = new float[sz];
	bvec = new float[sz];

	for (int j = 0; j < sz; j++)
	{
		int r = (ubuff[j] >> 16) & 0xFF;
		int g = (ubuff[j] >> 8) & 0xFF;
		int b = (ubuff[j]) & 0xFF;

		RGB2LAB(r, g, b, lvec[j], avec[j], bvec[j]);
	}
}

//===========================================================================
///	DoRGBtoLABConversion
///
/// For whole volume
//===========================================================================
void SLIC::DoRGBtoLABConversion(
	unsigned int**&		ubuff,
	float**&					lvec,
	float**&					avec,
	float**&					bvec)
{
	int sz = m_width*m_height;
	for (int d = 0; d < m_depth; d++)
	{
		for (int j = 0; j < sz; j++)
		{
			int r = (ubuff[d][j] >> 16) & 0xFF;
			int g = (ubuff[d][j] >> 8) & 0xFF;
			int b = (ubuff[d][j]) & 0xFF;

			RGB2LAB(r, g, b, lvec[d][j], avec[d][j], bvec[d][j]);
		}
	}
}

//=================================================================================
/// DrawContoursAroundSegments
///
/// Internal contour drawing option exists. One only needs to comment the if
/// statement inside the loop that looks at neighbourhood.
//=================================================================================
void SLIC::DrawContoursAroundSegments(
	unsigned int*			ubuff,
	const vector<int> &		labels,
	const int&				width,
	const int&				height,
	const unsigned int&				color) const
{
	const int dx8[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };
	const int dy8[8] = { 0, -1, -1, -1, 0, 1, 1, 1 };

	int sz = width*height;
	vector<bool> istaken(sz, false);
	vector<int> contourx(sz); vector<int> contoury(sz);
	int mainindex(0); int cind(0);
	for (int j = 0; j < height; j++)
	{
		for (int k = 0; k < width; k++)
		{
			int np(0);
			for (int i = 0; i < 8; i++)
			{
				int x = k + dx8[i];
				int y = j + dy8[i];

				if ((x >= 0 && x < width) && (y >= 0 && y < height))
				{
					int index = y*width + x;

					//if( false == istaken[index] )//comment this to obtain internal contours
					{
						if (labels[mainindex] != labels[index]) np++;
					}
				}
			}
			if (np > 1)
			{
				contourx[cind] = k;
				contoury[cind] = j;
				istaken[mainindex] = true;
				//img[mainindex] = color;
				cind++;
			}
			mainindex++;
		}
	}

	int numboundpix = cind;//int(contourx.size());
	for (int j = 0; j < numboundpix; j++)
	{
		int ii = contoury[j] * width + contourx[j];
		ubuff[ii] = 0xffffff;

		for (int n = 0; n < 8; n++)
		{
			int x = contourx[j] + dx8[n];
			int y = contoury[j] + dy8[n];
			if ((x >= 0 && x < width) && (y >= 0 && y < height))
			{
				int ind = y*width + x;
				if (!istaken[ind]) ubuff[ind] = 0;
			}
		}
	}
}

//===========================================================================
///	GetLABXYSeeds_ForGivenStepSize
///
/// The k seed values are taken as uniform spatial pixel samples.
//===========================================================================
void SLIC::GetLABXYSeeds_ForGivenStepSizeYan(
	const vector<SLICPoint> &slicpoints,
	const int&					STEP)
{
	const bool hexgrid = false;
	int numseeds(0);
	int n(0);

	//int xstrips = m_width/STEP;
	//int ystrips = m_height/STEP;
	int xstrips = (0.5 + float(m_width) / float(STEP));
	int ystrips = (0.5 + float(m_height) / float(STEP));

	int xerr = m_width - STEP*xstrips; if (xerr < 0){ xstrips--; xerr = m_width - STEP*xstrips; }
	int yerr = m_height - STEP*ystrips; if (yerr < 0){ ystrips--; yerr = m_height - STEP*ystrips; }

	float xerrperstrip = float(xerr) / float(xstrips);
	float yerrperstrip = float(yerr) / float(ystrips);

	int xoff = STEP / 2;
	int yoff = STEP / 2;
	//-------------------------
	numseeds = xstrips*ystrips;
	//-------------------------
	centroids.resize(numseeds);

	for (int y = 0; y < ystrips; y++)
	{
		int ye = y*yerrperstrip;
		for (int x = 0; x < xstrips; x++)
		{
			int xe = x*xerrperstrip;
			int seedx = (x*STEP + xoff + xe);
			if (hexgrid){ seedx = x*STEP + (xoff << (y & 0x1)) + xe; seedx = min(m_width - 1, seedx); }//for hex grid sampling
			int seedy = (y*STEP + yoff + ye);
			int i = seedy*m_width + seedx;

			SLICPoint f;
			centroids[n].x2d = (x * STEP + xoff + xe);
			centroids[n].y2d = (y * STEP + yoff + ye);
			centroids[n].l = m_lvec[i];
			centroids[n].a = m_avec[i];
			centroids[n].b = m_bvec[i];
			centroids[n].nx = slicpoints[i].nx;
			centroids[n].ny = slicpoints[i].ny;
			centroids[n].nz = slicpoints[i].nz;
			centroids[n].x = slicpoints[i].x;
			centroids[n].y = slicpoints[i].y;
			centroids[n].z = slicpoints[i].z;
			//centroids[n].fx = slicpoints[i].fx;
			//centroids[n].fy = slicpoints[i].fy;
			//centroids[n].fz = slicpoints[i].fz;
			n++;
		}
	}
}

//===========================================================================
///	PerformSuperpixelSLIC
///
///	Performs k mean segmentation. It is fast because it looks locally, not
/// over the entire image.
//===========================================================================
void SLIC::PerformSuperpixelSLICYan(
	const vector<SLICPoint> &slicpoints,
	vector<int> &			klabels,
	const int&				STEP,
	const float&				M)
{
	int sz = m_width*m_height;
	const int numk = centroids.size();
	//----------------
	int offset = STEP;
	//if(STEP < 8) offset = STEP*1.5;//to prevent a crash due to a very small step size
	//----------------

	vector<float> clustersize(numk, 0);
	vector<float> inv(numk, 0);//to store 1/clustersize[k] values

	vector<float> distvec(sz, FLT_MAX);
	dists.resize(numk, vector<float>(sz, FLT_MAX));
	for (int itr = 0; itr < 6; itr++)
	{
		distvec.assign(sz, FLT_MAX);
		for (int n = 0; n < numk; n++)
		{
			//int y1 = max(0.0f, centroids[n].y2d - offset);
			//int y2 = min((float)m_height, centroids[n].y2d + offset);
			//int x1 = max(0.0f, centroids[n].x2d - offset);
			//int x2 = min((float)m_width, centroids[n].x2d + offset);
			int y1 = 0, y2 = m_height, x1 = 0, x2 = m_width;

			for (int y = y1; y < y2; y++)
			{
				for (int x = x1; x < x2; x++)
				{
					int i = y * m_width + x;
					auto dist = centroids[n].Distance(slicpoints[i]);
					//------------------------------------------------------------------------
					// make it a bit harder to switch / jump to other clusters
					dists[n][i] = dist;
					if (n == klabels[i] && dist < distvec[i] || dist < distvec[i])
					{
						distvec[i] = dist;
						klabels[i] = n;
					}
				}
			}
		}

		//-----------------------------------------------------------------
		// Recalculate the centroid and store in the seed values
		//-----------------------------------------------------------------
		//instead of reassigning memory on each iteration, just reset.
		clustersize.assign(numk, 0);
		//------------------------------------
		//edgesum.assign(numk, 0);
		//------------------------------------

		vector<SLICPoint> sigma(numk);
		{int ind(0);
		for (int r = 0; r < m_height; r++)
		{
			for (int c = 0; c < m_width; c++)
			{
				sigma[klabels[ind]].l += m_lvec[ind];
				sigma[klabels[ind]].a += m_avec[ind];
				sigma[klabels[ind]].b += m_bvec[ind];
				sigma[klabels[ind]].x2d += c;
				sigma[klabels[ind]].y2d += r;
				sigma[klabels[ind]].nx += slicpoints[ind].nx;
				sigma[klabels[ind]].ny += slicpoints[ind].ny;
				sigma[klabels[ind]].nz += slicpoints[ind].nz;
				sigma[klabels[ind]].x += slicpoints[ind].x;
				sigma[klabels[ind]].y += slicpoints[ind].y;
				sigma[klabels[ind]].z += slicpoints[ind].z;
				//sigma[klabels[ind]].fx += slicpoints[ind].fx;
				//sigma[klabels[ind]].fy += slicpoints[ind].fy;
				//sigma[klabels[ind]].fz += slicpoints[ind].fz;
				//------------------------------------
				//edgesum[klabels[ind]] += edgemag[ind];
				//------------------------------------
				clustersize[klabels[ind]] += 1.0;
				ind++;
			}
		}}

		{for (int k = 0; k < numk; k++)
		{
			if (clustersize[k] <= 0) clustersize[k] = 1;
			inv[k] = 1.0 / clustersize[k];//computing inverse now to multiply, than divide later
		}}

		{for (int k = 0; k < numk; k++)
		{
			centroids[k].l = sigma[k].l * inv[k];
			centroids[k].a = sigma[k].a * inv[k];
			centroids[k].b = sigma[k].b * inv[k];
			centroids[k].x2d = sigma[k].x2d * inv[k];
			centroids[k].y2d = sigma[k].y2d * inv[k];
			centroids[k].nx = sigma[k].nx * inv[k];
			centroids[k].ny = sigma[k].ny * inv[k];
			centroids[k].nz = sigma[k].nz * inv[k];
			centroids[k].x = sigma[k].x * inv[k];
			centroids[k].y = sigma[k].y * inv[k];
			centroids[k].z = sigma[k].z * inv[k];
			//centroids[k].fx = sigma[k].fx * inv[k];
			//centroids[k].fy = sigma[k].fy * inv[k];
			//centroids[k].fz = sigma[k].fz * inv[k];
			//------------------------------------
			//edgesum[k] *= inv[k];
			//------------------------------------
		}}
	}
}

//===========================================================================
///	SaveSuperpixelLabels
///
///	Save labels in raster scan order.
//===========================================================================
void SLIC::SaveSuperpixelLabels(
	const int*					labels,
	const int&					width,
	const int&					height,
	const string&				filename,
	const string&				path)
{
#ifdef WINDOWS
	char fname[256];
	char extn[256];
	_splitpath(filename.c_str(), NULL, NULL, fname, extn);
	string temp = fname;
	string finalpath = path + temp + string(".dat");
#else
	string nameandextension = filename;
	size_t pos = filename.find_last_of("/");
	if (pos != string::npos)//if a slash is found, then take the filename with extension
	{
		nameandextension = filename.substr(pos + 1);
	}
	string newname = nameandextension.replace(nameandextension.rfind(".") + 1, 3, "dat");//find the position of the dot and replace the 3 characters following it.
	string finalpath = path + newname;
#endif

	int sz = width*height;
	ofstream outfile;
	outfile.open(finalpath.c_str(), ios::binary);
	for (int i = 0; i < sz; i++)
	{
		outfile.write((const char*)&labels[i], sizeof(int));
	}
	outfile.close();
}

//===========================================================================
///	EnforceLabelConnectivity
///
///		1. finding an adjacent label for each new component at the start
///		2. if a certain component is too small, assigning the previously found
///		    adjacent label to this component, and not incrementing the label.
//===========================================================================
vector<int> SLIC::EnforceLabelConnectivity(
	const vector<int> &			labels, //input labels that need to be corrected to remove stray labels
	const int					width,
	const int					height,
	int&						numlabels,//the number of labels changes in the end if segments are removed
	const int&					K) //the number of superpixels desired by the user
{
	//	const int dx8[8] = {-1, -1,  0,  1, 1, 1, 0, -1};
	//	const int dy8[8] = { 0, -1, -1, -1, 0, 1, 1,  1};

	const int dx4[4] = { -1, 0, 1, 0 };
	const int dy4[4] = { 0, -1, 0, 1 };

	const int sz = width*height;
	const int SUPSZ = sz / K;
	vector<int> nlabels(sz, -1);
	//int label(0);
	int* xvec = new int[sz];
	int* yvec = new int[sz];
	int oindex(0);
	int adjlabel(0);//adjacent label
	// first count the size of the connected components and kill the islands
	for (int j = 0; j < height; j++) {
		for (int k = 0; k < width; k++) {
			if (0 > nlabels[oindex]) {
				nlabels[oindex] = labels[j * width + k];
				//--------------------
				// Start a new segment
				//--------------------
				xvec[0] = k;
				yvec[0] = j;
				//-------------------------------------------------------
				// Quickly find an adjacent label for use later if needed
				//-------------------------------------------------------
				{for (int n = 0; n < 4; n++) {
					int x = xvec[0] + dx4[n];
					int y = yvec[0] + dy4[n];
					if ((x >= 0 && x < width) && (y >= 0 && y < height)) {
						int nindex = y * width + x;
						if (nlabels[nindex] >= 0) adjlabel = nlabels[nindex];
					}
				}}

				int count(1);
				for (int c = 0; c < count; c++) {
					for (int n = 0; n < 4; n++) {
						int x = xvec[c] + dx4[n];
						int y = yvec[c] + dy4[n];

						if ((x >= 0 && x < width) && (y >= 0 && y < height)) {
							int nindex = y*width + x;

							if (0 > nlabels[nindex] && labels[oindex] == labels[nindex]) {
								xvec[count] = x;
								yvec[count] = y;
								nlabels[nindex] = labels[nindex];
								count++;
							}
						}
					}
				}
				//-------------------------------------------------------
				// If segment size is less then a limit, assign an
				// adjacent label found before, and decrement label count.
				//-------------------------------------------------------
				if (count <= SUPSZ >> 2) {
					int currentLabel = -1;
					for (int c = 0; c < count; c++) {
						int ind = yvec[c] * width + xvec[c];
						nlabels[ind] = adjlabel;
					}
				}
			}
			oindex++;
		}
	}

	// consolidate the labels
	map<int, int> labelmap;
	int currentLabel = 0;
	for (int j = 0; j < height; j++) {
		for (int k = 0; k < width; k++) {
			int i = j * width + k;
			int label = nlabels[i];
			auto newlabel = labelmap.find(label);
			if (newlabel == labelmap.end()) {
				labelmap.insert(pair<int, int>(label, currentLabel));
				newlabel = labelmap.find(label);
				currentLabel++;
			}
			nlabels[i] = newlabel->second;
		}
	}
	numlabels = currentLabel;
	// consolidate the centroids
	vector<SLICPoint> newcentroids;
	for (auto p : labelmap) {
		newcentroids.push_back(centroids[p.first]);
	}
	centroids = newcentroids;

	if (xvec) delete[] xvec;
	if (yvec) delete[] yvec;

	return nlabels;
}

//===========================================================================
///	DoSuperpixelSegmentation_ForGivenSuperpixelSize
///
/// The input parameter ubuff conains RGB values in a 32-bit unsigned integers
/// as follows:
///
/// [1 1 1 1 1 1 1 1]  [1 1 1 1 1 1 1 1]  [1 1 1 1 1 1 1 1]  [1 1 1 1 1 1 1 1]
///
///        Nothing              R                 G                  B
///
/// The RGB values are accessed from (and packed into) the unsigned integers
/// using bitwise operators as can be seen in the function DoRGBtoLABConversion().
///
/// compactness value depends on the input pixels values. For instance, if
/// the input is greyscale with values ranging from 0-100, then a compactness
/// value of 20.0 would give good results. A greater value will make the
/// superpixels more compact while a smaller value would make them more uneven.
///
/// The labels can be saved if needed using SaveSuperpixelLabels()
//===========================================================================
void SLIC::DoSuperpixelSegmentationYan(
	const unsigned int*         ubuff,  // 1 int = ARGB format.
	//const float*        flowx,
	//const float*        flowy,
	const float *depth,
	const int					width,
	const int					height,
	vector<int> &					klabels,
	int&						numlabels,
	const int&					superpixelsize,
	const float&               compactness)
{
	//------------------------------------------------
	const int STEP = sqrt(float(superpixelsize)) + 0.5;
	//------------------------------------------------

	// prepare for the data
	//--------------------------------------------------
	m_width = width;
	m_height = height;
	int sz = m_width*m_height;
	if (klabels.empty()) {
		klabels.resize(sz, -1);
	}
	//--------------------------------------------------
	if (1)//LAB, the default optio::n
	{
		DoRGBtoLABConversion(ubuff, m_lvec, m_avec, m_bvec);
	}
	else//RGB
	{
		m_lvec = new float[sz]; m_avec = new float[sz]; m_bvec = new float[sz];
		for (int i = 0; i < sz; i++)
		{
			m_lvec[i] = ubuff[i] >> 16 & 0xff;
			m_avec[i] = ubuff[i] >> 8 & 0xff;
			m_bvec[i] = ubuff[i] & 0xff;
		}
	}

	//--------------------------------------------------
	// compute the xyz
	vector<SLICPoint> slicpoints;
	for (int y = 0; y < height; y++) {
		for (int x = 0; x < width; x++) {
			SLICPoint p;
			// back project the points to 3D space to find out xyz coordinates
			int index = y * width + x;
			p.l = m_lvec[index];
			p.a = m_avec[index];
			p.b = m_bvec[index];
			p.x = (x - width / 2) * depth[index] * Util::ZF * Util::XF;
			p.y = (y - height / 2) * depth[index] * Util::ZF * Util::YF;
			p.z = depth[index] * Util::ZF;
			p.x2d = x;
			p.y2d = y;
			// normal vector
			int x2 = (x <= 4) ? 4 : x - 4;
			int y2 = (y <= 4) ? 4 : y - 5;
			float xx = (x2 - width / 2) * depth[y * width + x2] * Util::ZF * Util::XF;
			float zzx = depth[y * width + x2] * Util::ZF;
			float yy = (y2 - height / 2) * depth[y2 * width + x] * Util::ZF * Util::YF;
			float zzy = depth[y2 * width + x] * Util::ZF;
			float u1 = xx - p.x, u2 = 0, u3 = zzx - p.z,
				v1 = 0, v2 = yy - p.y, v3 = zzy - p.z;
			// do the cross product
			float nx = u2 * v3 - v2 * u3,
				ny = -(u1 * v3 - v1 * u3),
				nz = (u1 * v2 - v1 * u2);
			float sum = sqrt(nx * nx + ny * ny + nz * nz);
			// normalization
			if (!sum) {
				p.nx = nx;
				p.ny = ny;
				p.nz = nz;
			}
			else {
				if (nx + ny + nz > 0){
					p.nx = nx / sum;
					p.ny = ny / sum;
					p.nz = nz / sum;
				}
				else {
					p.nx = -nx / sum;
					p.ny = -ny / sum;
					p.nz = -nz / sum;
				}
			}
			/* // find corresponences to compute flowxyz
			if (x >= 0 && x < width && y >= 0 && y < height
				&& (y + flowy[index] >= 0) && (y + flowy[index] < height)
				&& (x + flowx[index] >= 0) && (x + flowx[index] < width)) {
				int index2 = (int)(y + flowy[index]) * width + (int)(x + flowx[index]);
				float xx2 = (x + flowx[index] * Util::TimeScale - width / 2) * depth[index2] * Util::XF * Util::ZF;
				float yy2 = (y + flowy[index] * Util::TimeScale - height / 2) * depth[index2] * Util::YF * Util::ZF;
				float zz2 = (depth[index2] - depth[index]) * Util::ZF;
				p.fx = flowx[index];
				p.fy = flowy[index];
			}*/
			slicpoints.push_back(p);
		}
	}

	if (!centroids.size())
		GetLABXYSeeds_ForGivenStepSizeYan(slicpoints, STEP);

	PerformSuperpixelSLICYan(slicpoints, klabels, STEP, compactness);
	numlabels = centroids.size();

	// DEBUG
	//cout << "Before connectivity: ";
	//for (auto l : Func::Unique(klabels)) cout << l << ", ";
	//cout << endl;
	klabels = EnforceLabelConnectivity(klabels, m_width, m_height, numlabels, float(sz) / float(STEP*STEP));
	//cout << "After connectivity: ";
	//for (auto l : Func::Unique(klabels)) cout << l << ", ";
	//cout << endl;
	cout << "numlabels = " << numlabels << endl << endl;

#ifdef VGRAPH
	// DEBUG: visualize the graph structure
	// recompute the dists
	dists.resize(numlabels, vector<float>(sz, FLT_MAX));
	for (int n = 0; n < numlabels; n++) {
		int y1 = max(0.0f, centroids[n].y2d - STEP);
		int y2 = min((float)m_height, centroids[n].y2d + STEP);
		int x1 = max(0.0f, centroids[n].x2d - STEP);
		int x2 = min((float)m_width, centroids[n].x2d + STEP);
		for (int y = y1; y < y2; y++) {
			for (int x = x1; x < x2; x++) {
				int i = y * m_width + x;
				dists[n][i] = centroids[n].Distance(slicpoints[i]);
			}
		}
	}
	// scan for the boundaries of superpixels
	struct Avg{ float sumx, sumy; size_t count; };
	vector<vector<float>> edges(numlabels, vector<float>(numlabels)), edgecount(numlabels, vector<float>(numlabels));
	auto idx = [&](int y, int x) { return y * m_width + x; };
	vector<float> mag(m_width * m_height);

	Mat visual(m_height, m_width, CV_8UC4);
	memset(visual.data, 0, visual.dataend - visual.data);
	vector<Avg> centers(numlabels, Avg{ 0.0f, 0.0f, 0 });
	for (size_t y = 0; y < m_height; y++) {
		for (size_t x = 0; x < m_width; x++) {
			int i = idx(y, x);
			if (depth[i] < 400 || depth[i] > 4000) continue;
			int label = klabels[i];
			centers[label].count++;
			centers[label].sumx += x;
			centers[label].sumy += y;
			// we are using 4-neighbor system
			int anotherLabel = label;
			vector<int> toCompare;
			if (y && klabels[idx(y - 1, x)] != label) {
				anotherLabel = klabels[idx(y - 1, x)];
				toCompare.push_back(idx(y - 1, x));
			}
			if (x && klabels[idx(y, x - 1)] != label) {
				anotherLabel = klabels[idx(y, x - 1)];
				toCompare.push_back(idx(y, x - 1));
			}
			if (y < m_height - 1 && klabels[idx(y + 1, x)] != label) {
				anotherLabel = klabels[idx(y + 1, x)];
				toCompare.push_back(idx(y + 1, x));
			}
			if (x < m_width - 1 && klabels[idx(y, x + 1)] != label)  {
				anotherLabel = klabels[idx(y, x + 1)];
				toCompare.push_back(idx(y, x + 1));
			}
			if (anotherLabel == label) continue;
			// now it is lying on the boundary, we assume there is only two superpixels involved
			auto costs = Func::Map<int, float>(toCompare, [&](int j) {
				auto d = dists[label][idx(y, x)] - dists[label][j];
				return d < -1000000 ? 0 : d;
			});
			auto cost = Func::Min(costs);
			cost = max(0.f, min(-cost, 100.0f)) / 100.0f * 255;
			mag[idx(y, x)] = cost;
			visual.at<Vec4b>(y, x) = Vec4b(max(255/5, (int)cost), max(255/5, (int)cost), 0, 1);
			edgecount[label][anotherLabel]++;
			edgecount[anotherLabel][label]++;
			edges[label][anotherLabel] += cost;
			edges[anotherLabel][label] += cost;
			//edges[label][anotherLabel] = max(cost, edges[label][anotherLabel]);
			//edges[anotherLabel][label] = max(cost, edges[anotherLabel][label]);
		}
	}
	// do averaging
	for (int y = 0; y < edges.size(); y++) {
		for (int x = 0; x < edges[y].size(); x++) {
			if (edgecount[y][x])
				edges[y][x] = edgecount[y][x] / edges[y][x];
			//cout << edges[y][x] << ", ";
		}
		//cout << endl;
	}
	// plot the nodes
	//for (auto c : centroids) {
	//	circle(visual, Point2f(c.x2d, c.y2d), 1, CV_RGB(255, 0, 0), 3);
	//}
	for (auto &c : centers) {
		c.sumx /= c.count;
		c.sumy /= c.count;
		circle(visual, Point2f(c.sumx, c.sumy), 1, CV_RGB(255, 0, 0), 3);
	}
	// connecting the edges
	for (size_t i1 = 0; i1 < edges.size(); i1++) {
		for (size_t i2 = 0; i2 < i1; i2++) {
			if (edges[i1][i2] > 0.2) {
				line(visual, 
					Point2f(centers[i1].sumx, centers[i1].sumy),
					Point2f(centers[i2].sumx, centers[i2].sumy),
					//Point2f(centroids[i1].x2d, centroids[i1].y2d),
					//Point2f(centroids[i2].x2d, centroids[i2].y2d),
					CV_RGB(255, 0, 0),
					//1);
					min(5.f, edges[i1][i2] / 0.2f));
			}
		}
	}
	//Util::VisualizeMatrix(mag, m_height, m_width, Util::Print("d_", pc, ".jpg"));
	imwrite(Util::Print(pc, "d.jpg"), visual);
#endif
}

#ifdef NODESPLIT
void SLIC::RefineSeeds(const vector<int> &klabels)
{
	// fit a Gaussian for every cluster in depth
	struct Gaussian {
		float mean, stdvar; size_t count;
		float pdf(float d) const {
			return 1.0f / stdvar / sqrt(2 * 3.1415f) * exp(-(d - mean) * (d - mean) / 2 / stdvar / stdvar);
		}
	};
	struct Depth { float d; int i; };
	vector<Gaussian> gaussians(centroids.size());
	vector<vector<Depth>> depths(centroids.size());
	auto idx = [&](int yy, int xx) { return yy * this->m_width + xx; };
	for (size_t y = 0; y < m_height; y++) {
		for (size_t x = 0; x < m_width; x++) {
			int i = idx(y, x);
			int label = klabels[i];
			gaussians[label].mean += slicpoints[i].z;
			gaussians[label].stdvar += slicpoints[i].z * slicpoints[i].z;
			gaussians[label].count++;
			if (slicpoints[i].z) {
				depths[label].push_back(Depth{ slicpoints[i].z, i });
			}
		}
	}
	for (auto &g : gaussians) {
		if (g.count) {
			g.mean /= g.count;
			g.stdvar = sqrt(g.stdvar / g.count - (g.mean * g.mean));
		}
		else {
			g.mean = 0;
			g.stdvar = 1;
		}
	}
	// compute the average error for each cluster in depth
	vector<float> sim(centroids.size());
	for (size_t i = 0; i < depths.size(); i++) {
		for (auto d : depths[i]) {
			sim[i] += gaussians[i].pdf(d.d);
		}
		if (depths[i].size()) {
			sim[i] /= depths[i].size();      // average error
		}
		else {
			sim[i] = 1;
		}
		// DEBUG
		cout << i << ", " << sim[i] << endl;
	}
	// get a list of the nodes to be splitted
	const float threshold = 0.5;
	auto toSplit = Func::Filter<int>(Func::Range(depths.size()), [&](int i) {
		return sim[i] < threshold;
	});
	cout << "Plan to split " << toSplit.size() << " nodes." << endl;
	for (auto i : toSplit) {
		cout << i << ' ';
	}
	cout << endl;
	cout << centroids[18].x2d << ", " << centroids[18].y2d << endl;
	// determine the new centers for the new nodes by fitting two Gaussians on it
	// and update the fundmental data structure: the centroids
	for (int i : toSplit) {
		// get two Gaussians
		vector<Gaussian> gs = { gaussians[i], gaussians[i] };
		// main loop
		size_t count = 0;
		while (count < 20) {
			// assign each pixel to one gaussian
			Gaussian tmp0{ 0, 0, 0 }, tmp1{ 0, 0, 0 };
			for (size_t j = 0; j < depths[i].size(); j++) {
				auto d = depths[i][j];
				auto pdf0 = gs[0].pdf(d.d);
				auto pdf1 = gs[1].pdf(d.d);
				size_t larger = 0;
				if (pdf0 == pdf1) {
					larger = rand() % 2;
				}
				else if (pdf0 > pdf1) {
					larger = 0;
				}
				else {
					larger = 1;
				}
				if (larger == 1){
					tmp1.mean += d.d;
					tmp1.stdvar += d.d * d.d;
					tmp1.count++;
				}
				else {
					tmp0.mean += d.d;
					tmp0.stdvar += d.d * d.d;
					tmp0.count++;
				}
			}
			// update the gaussian
			gs[0].mean = tmp0.mean / tmp0.count;
			gs[0].stdvar = sqrt(tmp0.stdvar / tmp0.count - gs[0].mean * gs[0].mean);
			gs[1].mean = tmp1.mean / tmp1.count;
			gs[1].stdvar = sqrt(tmp1.stdvar / tmp1.count - gs[1].mean * gs[1].mean);
			count++;
		}
		// compute the 2D centers for the two Gaussians
		float x0 = 0, x1 = 0, y0 = 0, y1 = 0;
		size_t count0 = 0, count1 = 0;
		for (auto d : depths[i]) {
			if (gs[0].pdf(d.d) < gs[1].pdf(d.d)){
				x1 += slicpoints[d.i].x2d;
				y1 += slicpoints[d.i].y2d;
				count1++;
			}
			else {
				x0 += slicpoints[d.i].x2d;
				y0 += slicpoints[d.i].y2d;
				count0++;
			}
		}
		x0 /= count0;
		y0 /= count0;
		x1 /= count1;
		y1 /= count1;
		// update the 2D center of the original centroid
		centroids[i].x2d = x0;
		centroids[i].y2d = y0;
		// add a new cluster centroid 
		SLICPoint p = centroids[i];
		p.x2d = x1;
		p.y2d = y1;
		centroids.push_back(p);
	}
}
#endif