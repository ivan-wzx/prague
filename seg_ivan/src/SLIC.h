// SLIC.h: interface for the SLIC class.
//===========================================================================
// This code implements the superpixel method described in:
//
// Radhakrishna Achanta, Appu Shaji, Kevin Smith, Aurelien Lucchi, Pascal Fua, and Sabine Susstrunk,
// "SLIC Superpixels",
// EPFL Technical Report no. 149300, June 2010.
//===========================================================================
//	Copyright (c) 2012 Radhakrishna Achanta [EPFL]. All rights reserved.
//===========================================================================
//////////////////////////////////////////////////////////////////////

#if !defined(_SLIC_H_INCLUDED_)
#define _SLIC_H_INCLUDED_

#include "SLICPoint.h"
using namespace std;

class SLIC
{
public:
	SLIC();
	virtual ~SLIC();
	//============================================================================
	// Superpixel segmentation for a given step size (superpixel size ~= step*step)
	//============================================================================
	void DoSuperpixelSegmentationYan(
		const unsigned int *ubuff,//Each 32 bit unsigned int contains ARGB pixel values.
		//const float *flowx,
		//const float *flowy,
		const float *depth,
		const int					width,
		const int					height,
		std::vector<int>&			klabels,
		int&						numlabels,
		const int&					superpixelsize,
		const float&                                   compactness);

	//============================================================================
	// Save superpixel labels in a text file in raster scan order
	//============================================================================
	void SaveSuperpixelLabels(
		const int*					labels,
		const int&					width,
		const int&					height,
		const string&				filename,
		const string&				path);
	//============================================================================
	// Function to draw boundaries around superpixels of a given 'color'.
	// Can also be used to draw boundaries around supervoxels, i.e layer by layer.
	//============================================================================
	void DrawContoursAroundSegments(
		unsigned int*				segmentedImage,
		const std::vector<int> &	labels,
		const int&					width,
		const int&					height,
		const unsigned int&			color) const;

private:
	//============================================================================
	// The main SLIC algorithm for generating superpixels
	//============================================================================
	void PerformSuperpixelSLICYan(
		const vector<SLICPoint> &slicpoints,
		std::vector<int> &			klabels,
		const int&					STEP,
		const float&				m = 10.0);

	void GetLABXYSeeds_ForGivenStepSizeYan(
		const vector<SLICPoint> &slicpoints,
		const int&					STEP);

	//============================================================================
	// sRGB to XYZ conversion; helper for RGB2LAB()
	//============================================================================
	void RGB2XYZ(
		const int&					sR,
		const int&					sG,
		const int&					sB,
		float&						X,
		float&						Y,
		float&						Z);
	//============================================================================
	// sRGB to CIELAB conversion (uses RGB2XYZ function)
	//============================================================================
	void RGB2LAB(
		const int&					sR,
		const int&					sG,
		const int&					sB,
		float&						lval,
		float&						aval,
		float&						bval);
	//============================================================================
	// sRGB to CIELAB conversion for 2-D images
	//============================================================================
	void DoRGBtoLABConversion(
		const unsigned int*&		ubuff,
		float*&					lvec,
		float*&					avec,
		float*&					bvec);
	//============================================================================
	// sRGB to CIELAB conversion for 3-D volumes
	//============================================================================
	void DoRGBtoLABConversion(
		unsigned int**&				ubuff,
		float**&					lvec,
		float**&					avec,
		float**&					bvec);
	//============================================================================
	// Post-processing of SLIC segmentation, to avoid stray labels.
	//============================================================================
	std::vector<int> EnforceLabelConnectivity(
		const std::vector<int> &	labels,
		const int					width,
		const int					height,
		int&						numlabels,//the number of labels changes in the end if segments are removed
		const int&					K); //the number of superpixels desired by the user

	void RefineSeeds(const vector<int> &klabels);

private:
	int										m_width;
	int										m_height;
	int										m_depth;

	float*									m_lvec;
	float*									m_avec;
	float*									m_bvec;

	float**								m_lvecvec;
	float**								m_avecvec;
	float**								m_bvecvec;

	vector<vector<float>> dists;

public:
	vector<SLICPoint> centroids;
	int pc;
};

#endif // !defined(_SLIC_H_INCLUDED_)
