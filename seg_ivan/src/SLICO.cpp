// SLIC.cpp: implementation of the SLIC class.
//===========================================================================
// This code implements the zero parameter superpixel segmentation technique
// described in:
//
//
//
// "SLIC Superpixels Compared to State-of-the-art Superpixel Methods"
//
// Radhakrishna Achanta, Appu Shaji, Kevin Smith, Aurelien Lucchi, Pascal Fua,
// and Sabine Susstrunk,
//
// IEEE TPAMI, Volume 34, Issue 11, Pages 2274-2282, November 2012.
//
//
//===========================================================================
// Copyright (c) 2013 Radhakrishna Achanta.
//
// For commercial use please contact the author:
//
// Email: firstname.lastname@epfl.ch
//===========================================================================

//===========================================================================
// This file was modified by Zhixiang Wu for the 'Prague' project
// It extends the original SLICO to handled both rgb and depth input.
//
// Email: zw2229@columbia.edu
// 2014.10
//===========================================================================

#include "stdafx.h"
#include <cfloat>
#include <cmath>
#include <iostream>
#include <fstream>
#include "SLICO.h"
#include "Utilities.h"


// For superpixels
const int dx4[4] = {-1,  0,  1,  0};
const int dy4[4] = { 0, -1,  0,  1};
//const int dx8[8] = {-1, -1,  0,  1, 1, 1, 0, -1};
//const int dy8[8] = { 0, -1, -1, -1, 0, 1, 1,  1};

// For supervoxels
const int dx10[10] = {-1,  0,  1,  0, -1,  1,  1, -1,  0, 0};
const int dy10[10] = { 0, -1,  0,  1, -1, -1,  1,  1,  0, 0};
const int dz10[10] = { 0,  0,  0,  0,  0,  0,  0,  0, -1, 1};

//////////////////////////////////////////////////////////////////////
// Construction/Destruction
//////////////////////////////////////////////////////////////////////

SLICO::SLICO()
{
	m_lvec = NULL;
	m_avec = NULL;
	m_bvec = NULL;

	m_lvecvec = NULL;
	m_avecvec = NULL;
	m_bvecvec = NULL;
}

SLICO::~SLICO()
{
	if(m_lvec) delete [] m_lvec;
	if(m_avec) delete [] m_avec;
	if(m_bvec) delete [] m_bvec;


	if(m_lvecvec)
	{
		for( int d = 0; d < m_depth; d++ ) delete [] m_lvecvec[d];
		delete [] m_lvecvec;
	}
	if(m_avecvec)
	{
		for( int d = 0; d < m_depth; d++ ) delete [] m_avecvec[d];
		delete [] m_avecvec;
	}
	if(m_bvecvec)
	{
		for( int d = 0; d < m_depth; d++ ) delete [] m_bvecvec[d];
		delete [] m_bvecvec;
	}
}

//==============================================================================
///	RGB2XYZ
///
/// sRGB (D65 illuninant assumption) to XYZ conversion
//==============================================================================
void SLICO::RGB2XYZ(
	const int&		sR,
	const int&		sG,
	const int&		sB,
	double&			X,
	double&			Y,
	double&			Z)
{
	double R = sR/255.0;
	double G = sG/255.0;
	double B = sB/255.0;

	double r, g, b;

	if(R <= 0.04045)	r = R/12.92;
	else				r = pow((R+0.055)/1.055,2.4);
	if(G <= 0.04045)	g = G/12.92;
	else				g = pow((G+0.055)/1.055,2.4);
	if(B <= 0.04045)	b = B/12.92;
	else				b = pow((B+0.055)/1.055,2.4);

	X = r*0.4124564 + g*0.3575761 + b*0.1804375;
	Y = r*0.2126729 + g*0.7151522 + b*0.0721750;
	Z = r*0.0193339 + g*0.1191920 + b*0.9503041;
}

//===========================================================================
///	RGB2LAB
//===========================================================================
void SLICO::RGB2LAB(const int& sR, const int& sG, const int& sB, double& lval, double& aval, double& bval)
{
	//------------------------
	// sRGB to XYZ conversion
	//------------------------
	double X, Y, Z;
	RGB2XYZ(sR, sG, sB, X, Y, Z);

	//------------------------
	// XYZ to LAB conversion
	//------------------------
	double epsilon = 0.008856;	//actual CIE standard
	double kappa   = 903.3;		//actual CIE standard

	double Xr = 0.950456;	//reference white
	double Yr = 1.0;		//reference white
	double Zr = 1.088754;	//reference white

	double xr = X/Xr;
	double yr = Y/Yr;
	double zr = Z/Zr;

	double fx, fy, fz;
	if(xr > epsilon)	fx = pow(xr, 1.0/3.0);
	else				fx = (kappa*xr + 16.0)/116.0;
	if(yr > epsilon)	fy = pow(yr, 1.0/3.0);
	else				fy = (kappa*yr + 16.0)/116.0;
	if(zr > epsilon)	fz = pow(zr, 1.0/3.0);
	else				fz = (kappa*zr + 16.0)/116.0;

	lval = 116.0*fy-16.0;
	aval = 500.0*(fx-fy);
	bval = 200.0*(fy-fz);
}

//===========================================================================
///	DoRGBtoLABConversion
///
///	For whole image: overlaoded floating point version
//===========================================================================
void SLICO::DoRGBtoLABConversion(
	const unsigned int*&		ubuff,
	double*&					lvec,
	double*&					avec,
	double*&					bvec)
{
	int sz = m_width*m_height;
	lvec = new double[sz];
	avec = new double[sz];
	bvec = new double[sz];

	for( int j = 0; j < sz; j++ )
	{
		int r = (ubuff[j] >> 16) & 0xFF;
		int g = (ubuff[j] >>  8) & 0xFF;
		int b = (ubuff[j]      ) & 0xFF;

		RGB2LAB( r, g, b, lvec[j], avec[j], bvec[j] );
	}
}

//===========================================================================
///	DoRGBtoLABConversion
///
/// For whole volume
//===========================================================================
void SLICO::DoRGBtoLABConversion(
	const unsigned int**&		ubuff,
	double**&					lvec,
	double**&					avec,
	double**&					bvec)
{
	int sz = m_width*m_height;
	for( int d = 0; d < m_depth; d++ )
	{
		for( int j = 0; j < sz; j++ )
		{
			int r = (ubuff[d][j] >> 16) & 0xFF;
			int g = (ubuff[d][j] >>  8) & 0xFF;
			int b = (ubuff[d][j]      ) & 0xFF;

			RGB2LAB( r, g, b, lvec[d][j], avec[d][j], bvec[d][j] );
		}
	}
}

//=================================================================================
/// DrawContoursAroundSegments
///
/// Internal contour drawing option exists. One only needs to comment the if
/// statement inside the loop that looks at neighbourhood.
//=================================================================================
void SLICO::DrawContoursAroundSegments(
	unsigned int*			ubuff,
	const vector<int>&		labels,
	const int&				width,
	const int&				height,
	const unsigned int&				color )
{
	const int dx8[8] = {-1, -1,  0,  1, 1, 1, 0, -1};
	const int dy8[8] = { 0, -1, -1, -1, 0, 1, 1,  1};

	int sz = width*height;

	vector<bool> istaken(sz, false);

	int mainindex(0);
	for( int j = 0; j < height; j++ )
	{
		for( int k = 0; k < width; k++ )
		{
			int np(0);
			for( int i = 0; i < 8; i++ )
			{
				int x = k + dx8[i];
				int y = j + dy8[i];

				if( (x >= 0 && x < width) && (y >= 0 && y < height) )
				{
					int index = y*width + x;

					if( false == istaken[index] )//comment this to obtain internal contours
					{
						if( labels[mainindex] != labels[index] ) np++;
					}
				}
			}
			if( np > 1 )//change to 2 or 3 for thinner lines
			{
				ubuff[mainindex] = color;
				istaken[mainindex] = true;
			}
			mainindex++;
		}
	}
}

//=================================================================================
/// DrawContoursAroundSegmentsTwoColors
///
/// Internal contour drawing option exists. One only needs to comment the if
/// statement inside the loop that looks at neighbourhood.
//=================================================================================
void SLICO::DrawContoursAroundSegmentsTwoColors(
	unsigned int*			img,
	const int*				labels,
	const int&				width,
	const int&				height)
{
	const int dx[8] = {-1, -1,  0,  1, 1, 1, 0, -1};
	const int dy[8] = { 0, -1, -1, -1, 0, 1, 1,  1};

	int sz = width*height;

	vector<bool> istaken(sz, false);

	vector<int> contourx(sz);
	vector<int> contoury(sz);
	int mainindex(0);
	int cind(0);
	for( int j = 0; j < height; j++ )
	{
		for( int k = 0; k < width; k++ )
		{
			int np(0);
			for( int i = 0; i < 8; i++ )
			{
				int x = k + dx[i];
				int y = j + dy[i];

				if( (x >= 0 && x < width) && (y >= 0 && y < height) )
				{
					int index = y*width + x;

					//if( false == istaken[index] )//comment this to obtain internal contours
					{
						if( labels[mainindex] != labels[index] ) np++;
					}
				}
			}
			if( np > 1 )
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

	for( int j = 0; j < numboundpix; j++ )
	{
		int ii = contoury[j]*width + contourx[j];
		img[ii] = 0xffffff;
		//----------------------------------
		// Uncomment this for thicker lines
		//----------------------------------
		for( int n = 0; n < 8; n++ )
		{
			int x = contourx[j] + dx[n];
			int y = contoury[j] + dy[n];
			if( (x >= 0 && x < width) && (y >= 0 && y < height) )
			{
				int ind = y*width + x;
				if(!istaken[ind]) img[ind] = 0;
			}
		}
	}
}


//==============================================================================
///	DetectLabEdges
//==============================================================================
void SLICO::DetectLabEdges(
	const double*				lvec,
	const double*				avec,
	const double*				bvec,
	const int&					width,
	const int&					height,
	vector<double>&				edges)
{
	int sz = width*height;

	edges.resize(sz,0);
	for( int j = 1; j < height-1; j++ )
	{
		for( int k = 1; k < width-1; k++ )
		{
			int i = j*width+k;

			double dx = (lvec[i-1]-lvec[i+1])*(lvec[i-1]-lvec[i+1]) +
						(avec[i-1]-avec[i+1])*(avec[i-1]-avec[i+1]) +
						(bvec[i-1]-bvec[i+1])*(bvec[i-1]-bvec[i+1]);

			double dy = (lvec[i-width]-lvec[i+width])*(lvec[i-width]-lvec[i+width]) +
						(avec[i-width]-avec[i+width])*(avec[i-width]-avec[i+width]) +
						(bvec[i-width]-bvec[i+width])*(bvec[i-width]-bvec[i+width]);

			//edges[i] = (sqrt(dx) + sqrt(dy));
			edges[i] = (dx + dy);
		}
	}
}

//===========================================================================
///	PerturbSeeds
//===========================================================================
void SLICO::PerturbSeedsPrague(
	const vector<SLICPoint>&	slicpoints,
	const vector<double>&		edges)
{
	const int dx8[8] = {-1, -1,  0,  1, 1, 1, 0, -1};
	const int dy8[8] = { 0, -1, -1, -1, 0, 1, 1,  1};
	
	int numseeds = centroids.size();

	for( int n = 0; n < numseeds; n++ )
	{
		int ox = centroids[n].x2d;//original x
		int oy = centroids[n].y2d;//original y
		int oind = oy*m_width + ox;

		int storeind = oind;
		for( int i = 0; i < 8; i++ )
		{
			int nx = ox+dx8[i];//new x
			int ny = oy+dy8[i];//new y

			if( nx >= 0 && nx < m_width && ny >= 0 && ny < m_height)
			{
				int nind = ny*m_width + nx;
				if( edges[nind] < edges[storeind])
				{
					storeind = nind;
				}
			}
		}
		if(storeind != oind)
		{
			centroids[n].x2d = storeind%m_width;
			centroids[n].y2d = storeind/m_width;
			centroids[n].l = slicpoints[storeind].l;
			centroids[n].a = slicpoints[storeind].a;
			centroids[n].b = slicpoints[storeind].b;
			centroids[n].x = slicpoints[storeind].x;
			centroids[n].y = slicpoints[storeind].y;
			centroids[n].z = slicpoints[storeind].z;
			centroids[n].nx = slicpoints[storeind].nx;
			centroids[n].ny = slicpoints[storeind].ny;
			centroids[n].nz = slicpoints[storeind].nz;
			centroids[n].x2d = slicpoints[storeind].x2d;
			centroids[n].y2d = slicpoints[storeind].y2d;
		}
	}
}


//===========================================================================
///	GetLABXYSeeds_ForGivenStepSize
///
/// The k seed values are taken as uniform spatial pixel samples.
//===========================================================================
void SLICO::GetLABXYSeeds_ForGivenStepSizePrague(
	const vector<SLICPoint>&	slicpoints,
	const int&					STEP
	//const bool&					perturbseeds,
	//const vector<double>&		edgemag
	)
{
	int numseeds(0);
	int n(0);

	//int xstrips = m_width/STEP;
	//int ystrips = m_height/STEP;
	int xstrips = (0.5+double(m_width)/double(STEP));
	int ystrips = (0.5+double(m_height)/double(STEP));

	int xerr = m_width  - STEP*xstrips;
	int yerr = m_height - STEP*ystrips;

	double xerrperstrip = double(xerr)/double(xstrips);
	double yerrperstrip = double(yerr)/double(ystrips);

	int xoff = STEP/2;
	int yoff = STEP/2;
	//-------------------------
	numseeds = xstrips*ystrips;
	//-------------------------
	centroids.resize(numseeds);
	//kseedsl.resize(numseeds);
	//kseedsa.resize(numseeds);
	//kseedsb.resize(numseeds);
	//kseedsx.resize(numseeds);
	//kseedsy.resize(numseeds);

	for( int y = 0; y < ystrips; y++ )
	{
		int ye = y*yerrperstrip;
		for( int x = 0; x < xstrips; x++ )
		{			
			int xe = x*xerrperstrip;
			int seedx = (x*STEP + xoff + xe);
			//if (hexgrid){ seedx = x*STEP + (xoff << (y & 0x1)) + xe; seedx = min(m_width - 1, seedx); }//for hex grid sampling
			int seedy = (y*STEP + yoff + ye);
			int i = seedy*m_width + seedx;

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
			n++;
		}
	}

	//if(perturbseeds)
	//{
	//	PerturbSeeds(slicpoints, edgemag);
	//}
}

//===========================================================================
///	GetLABXYSeeds_ForGivenK
///
/// The k seed values are taken as uniform spatial pixel samples.
//===========================================================================
void SLICO::GetLABXYSeeds_ForGivenKPrague(
	//vector<double>&				kseedsl,
	//vector<double>&				kseedsa,
	//vector<double>&				kseedsb,
	//vector<double>&				kseedsx,
	//vector<double>&				kseedsy,
	const vector<SLICPoint>&	slicpoints,
	const int&					K,
	const bool&					perturbseeds,
	const vector<double>&		edgemag
	)
{
	int sz = m_width*m_height;
	double step = sqrt(double(sz)/double(K));
	int T = step;
	int xoff = step/2;
	int yoff = step/2;
	
	centroids.clear();
	int n(0);int r(0);
	for( int y = 0; y < m_height; y++ )
	{
		int Y = y*step + yoff;
		if( Y > m_height-1 ) break;

		for( int x = 0; x < m_width; x++ )
		{
			//int X = x*step + xoff;//square grid
			int X = x*step + (xoff<<(r&0x1));//hex grid
			if(X > m_width-1) break;

			int i = Y*m_width + X;

			//_ASSERT(n < K);
			
			//kseedsl[n] = m_lvec[i];
			//kseedsa[n] = m_avec[i];
			//kseedsb[n] = m_bvec[i];
			//kseedsx[n] = X;
			//kseedsy[n] = Y;
			//kseedsl.push_back(m_lvec[i]);
			//kseedsa.push_back(m_avec[i]);
			//kseedsb.push_back(m_bvec[i]);
			//kseedsx.push_back(X);
			//kseedsy.push_back(Y);

			SLICPoint newslicpoint;
			newslicpoint.x2d = X;
			newslicpoint.y2d = Y;
			newslicpoint.l = m_lvec[i];
			newslicpoint.a = m_avec[i];
			newslicpoint.b = m_bvec[i];
			newslicpoint.nx = slicpoints[i].nx;
			newslicpoint.ny = slicpoints[i].ny;
			newslicpoint.nz = slicpoints[i].nz;
			newslicpoint.x = slicpoints[i].x;
			newslicpoint.y = slicpoints[i].y;
			newslicpoint.z = slicpoints[i].z;
			centroids.push_back(newslicpoint);
			n++;
		}
		r++;
	}

	if(perturbseeds)
	{
		PerturbSeedsPrague(slicpoints, edgemag);
	}
}


//===========================================================================
///	PerformSuperpixelSegmentation_VariableSandM
///
///	Magic SLIC - no parameters
///
///	Performs k mean segmentation. It is fast because it looks locally, not
/// over the entire image.
/// This function picks the maximum value of color distance as compact factor
/// M and maximum pixel distance as grid step size S from each cluster (13 April 2011).
/// So no need to input a constant value of M and S. There are two clear
/// advantages:
///
/// [1] The algorithm now better handles both textured and non-textured regions
/// [2] There is not need to set any parameters!!!
///
/// SLICO (or SLIC Zero) dynamically varies only the compactness factor S,
/// not the step size S.
//===========================================================================
void SLICO::PerformSuperpixelSegmentation_VariableSandMPrague(
	vector<SLICPoint>&			slicpoints,
	vector<int>&				klabels,
	const int&					STEP,
	const int&					NUMITR)
{
	int sz = m_width*m_height;
	const int numk = centroids.size();
	//double cumerr(99999.9);
	int numitr(0);

	//----------------
	int offset = STEP;
	if(STEP < 10) offset = STEP*1.5;
	//----------------

	vector<int> clustersize(numk, 0);
	vector<double> inv(numk, 0);//to store 1/clustersize[k] values
	vector<double> distxy(sz, DBL_MAX);
	//vector<double> distlab(sz, DBL_MAX);
	vector<double> distvec(sz, DBL_MAX);
	//vector<double> maxlab(numk, 10*10);//THIS IS THE VARIABLE VALUE OF M, just start with 10
	vector<double> maxxy(numk, STEP*STEP);//THIS IS THE VARIABLE VALUE OF M, just start with 10
	vector<double> distp(sz, DBL_MAX);
	vector<double> maxdist(numk, STEP*STEP);

	double invxywt = 1.0/(STEP*STEP);//NOTE: this is different from how usual SLIC/LKM works

	while( numitr < NUMITR )
	{
		//------
		//cumerr = 0;
		numitr++;
		//------

		distvec.assign(sz, DBL_MAX);
		for( int n = 0; n < numk; n++ )
		{
			int y1 = max(0,			(int)centroids[n].y2d-offset);
			int y2 = min(m_height,	(int)centroids[n].y2d+offset);
			int x1 = max(0,			(int)centroids[n].x2d-offset);
			int x2 = min(m_width,	(int)centroids[n].x2d+offset);

			for( int y = y1; y < y2; y++ )
			{
				for( int x = x1; x < x2; x++ )
				{
					int i = y*m_width + x;
					_ASSERT( y < m_height && x < m_width && y >= 0 && x >= 0 );

					double l = m_lvec[i];
					double a = m_avec[i];
					double b = m_bvec[i];

					distp[i] = centroids[n].Distance(slicpoints[i]);
					//distlab[i] =	(l - kseedsl[n])*(l - kseedsl[n]) +
					//				(a - kseedsa[n])*(a - kseedsa[n]) +
					//				(b - kseedsb[n])*(b - kseedsb[n]);
					distxy[i] =	(x - centroids[n].x2d)*(x - centroids[n].x2d) +
							(y - centroids[n].y2d)*(y - centroids[n].y2d) ;

					//------------------------------------------------------------------------
					double dist;
					double featuredist = distp[i]/maxdist[n], xydist = distxy[i] / maxxy[n];
					if (featuredist <= xydist)
						dist = sqrt(featuredist + xydist);
					else
						dist = sqrt(featuredist);
					//double dist = distlab[i]/maxlab[n] + distxy[i]*invxywt;//only varying m, prettier superpixels
					//double dist = distlab[i]/maxlab[n] + distxy[i]/maxxy[n];//varying both m and S
					//------------------------------------------------------------------------
					
					if( dist < distvec[i] )
					{
						distvec[i] = dist;
						klabels[i]  = n;
					}
				}
			}
		}
		//-----------------------------------------------------------------
		// Assign the max color distance for a cluster
		//-----------------------------------------------------------------
		if(0 == numitr)
		{
			//maxlab.assign(numk,1);
			maxxy.assign(numk,1);
			maxdist.assign(numk,1);
		}
		{for( int i = 0; i < sz; i++ )
		{
			if (maxdist[klabels[i]] < distp[i]) maxdist[klabels[i]] = distp[i];
			//if(maxlab[klabels[i]] < distlab[i]) maxlab[klabels[i]] = distlab[i];
			if(maxxy[klabels[i]] < distxy[i]) maxxy[klabels[i]] = distxy[i];
		}}
		//-----------------------------------------------------------------
		// Recalculate the centroid and store in the seed values
		//-----------------------------------------------------------------
		vector<SLICPoint> sigma(numk);
		clustersize.assign(numk, 0);

		for( int j = 0; j < sz; j++ )
		{
			int temp = klabels[j];
			_ASSERT(klabels[j] >= 0);
			sigma[temp].l += m_lvec[j];
			sigma[temp].a += m_avec[j];
			sigma[temp].b += m_bvec[j];
			sigma[temp].x2d += (j%m_width);
			sigma[temp].y2d += (j/m_width);
			sigma[temp].nx += slicpoints[j].nx;
			sigma[temp].ny += slicpoints[j].ny;
			sigma[temp].nz += slicpoints[j].nz;
			sigma[temp].x += slicpoints[j].x;
			sigma[temp].y += slicpoints[j].y;
			sigma[temp].z += slicpoints[j].z;
			
			clustersize[klabels[j]]++;
		}

		{for( int k = 0; k < numk; k++ )
		{
			//_ASSERT(clustersize[k] > 0);
			if( clustersize[k] <= 0 ) clustersize[k] = 1;
			inv[k] = 1.0/double(clustersize[k]);//computing inverse now to multiply, than divide later
		}}
		
		{for( int k = 0; k < numk; k++ )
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
		}}
	}
}

//===========================================================================
///	SaveSuperpixelLabels
///
///	Save labels in raster scan order.
//===========================================================================
void SLICO::SaveSuperpixelLabels(
	const int*					labels,
	const int&					width,
	const int&					height,
	const string&				filename,
	const string&				path) 
{
	int sz = width*height;

	char fname[_MAX_FNAME];
	char extn[_MAX_FNAME];
	_splitpath(filename.c_str(), NULL, NULL, fname, extn);
	string temp = fname;

	ofstream outfile;
	string finalpath = path + temp + string(".dat");
	outfile.open(finalpath.c_str(), ios::binary);
	for( int i = 0; i < sz; i++ )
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
void SLICO::EnforceLabelConnectivity(
	const vector<int>&			labels,//input labels that need to be corrected to remove stray labels
	const int&					width,
	const int&					height,
	int*						nlabels,//new labels
	int&						numlabels,//the number of labels changes in the end if segments are removed
	const int&					K) //the number of superpixels desired by the user
{
//	const int dx8[8] = {-1, -1,  0,  1, 1, 1, 0, -1};
//	const int dy8[8] = { 0, -1, -1, -1, 0, 1, 1,  1};

	const int dx4[4] = {-1,  0,  1,  0};
	const int dy4[4] = { 0, -1,  0,  1};

	const int sz = width*height;
	const int SUPSZ = sz/K;
	//nlabels.resize(sz, -1);
	for( int i = 0; i < sz; i++ ) nlabels[i] = -1;
	int label(0);
	int* xvec = new int[sz];
	int* yvec = new int[sz];
	int oindex(0);
	int adjlabel(0);//adjacent label
	for( int j = 0; j < height; j++ )
	{
		for( int k = 0; k < width; k++ )
		{
			if( 0 > nlabels[oindex] )
			{
				nlabels[oindex] = label;
				//--------------------
				// Start a new segment
				//--------------------
				xvec[0] = k;
				yvec[0] = j;
				//-------------------------------------------------------
				// Quickly find an adjacent label for use later if needed
				//-------------------------------------------------------
				{for( int n = 0; n < 4; n++ )
				{
					int x = xvec[0] + dx4[n];
					int y = yvec[0] + dy4[n];
					if( (x >= 0 && x < width) && (y >= 0 && y < height) )
					{
						int nindex = y*width + x;
						if(nlabels[nindex] >= 0) adjlabel = nlabels[nindex];
					}
				}}

				int count(1);
				for( int c = 0; c < count; c++ )
				{
					for( int n = 0; n < 4; n++ )
					{
						int x = xvec[c] + dx4[n];
						int y = yvec[c] + dy4[n];

						if( (x >= 0 && x < width) && (y >= 0 && y < height) )
						{
							int nindex = y*width + x;

							if( 0 > nlabels[nindex] && labels[oindex] == labels[nindex] )
							{
								xvec[count] = x;
								yvec[count] = y;
								nlabels[nindex] = label;
								count++;
							}
						}

					}
				}
				//-------------------------------------------------------
				// If segment size is less then a limit, assign an
				// adjacent label found before, and decrement label count.
				//-------------------------------------------------------
				if(count <= SUPSZ >> 2)
				{
					for( int c = 0; c < count; c++ )
					{
						int ind = yvec[c]*width+xvec[c];
						nlabels[ind] = adjlabel;
					}
					label--;
				}
				label++;
			}
			oindex++;
		}
	}
	numlabels = label;

	if(xvec) delete [] xvec;
	if(yvec) delete [] yvec;
}

//===========================================================================
///	PerformSLICO_ForGivenStepSize
///
/// There is option to save the labels if needed.
//===========================================================================
void SLICO::PerformSLICO_ForGivenStepSizePrague(
	const unsigned int*			ubuff,
	const const float*			depth,
	const int					width,
	const int					height,
	vector<int>&				klabels,
	int&						numlabels,
	const int&					STEP
	//const double&				m
	)
{
	centroids.clear();

	//--------------------------------------------------
	m_width  = width;
	m_height = height;
	int sz = m_width*m_height;
	//klabels.resize( sz, -1 );
	//--------------------------------------------------
	//klabels = new int[sz];
	//for( int s = 0; s < sz; s++ ) klabels[s] = -1;
	if (klabels.empty()) {
		klabels.resize(sz, -1);
	}
	//--------------------------------------------------
	DoRGBtoLABConversion(ubuff, m_lvec, m_avec, m_bvec);
	//--------------------------------------------------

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
			slicpoints.push_back(p);
		}
	}
	//-----------------------------------------------

	bool perturbseeds(true);
	vector<double> edgemag(0);
	if(perturbseeds) DetectLabEdges(m_lvec, m_avec, m_bvec, m_width, m_height, edgemag);
	GetLABXYSeeds_ForGivenStepSizePrague(slicpoints, STEP);

	PerformSuperpixelSegmentation_VariableSandMPrague(slicpoints,klabels,STEP,10);
	numlabels = centroids.size();

	int* nlabels = new int[sz];
	EnforceLabelConnectivity(klabels, m_width, m_height, nlabels, numlabels, double(sz)/double(STEP*STEP));
	{for(int i = 0; i < sz; i++ ) klabels[i] = nlabels[i];}
	if(nlabels) delete [] nlabels;
}

//===========================================================================
///	PerformSLICO_ForGivenK
///
/// Zero parameter SLIC algorithm for a given number K of superpixels.
//===========================================================================
void SLICO::PerformSLICO_ForGivenKPrague(
	const unsigned int*			ubuff,
	const float*				depth,
	const int					width,
	const int					height,
	vector<int>&				klabels,
	int&						numlabels,
	const int&					K //required number of superpixels
	//const double&				m//weight given to spatial distance
	)
{
	centroids.clear();

	//--------------------------------------------------
	m_width  = width;
	m_height = height;
	int sz = m_width*m_height;
	//--------------------------------------------------
	//if(0 == klabels) klabels = new int[sz];
	//for( int s = 0; s < sz; s++ ) klabels[s] = -1;
	if (klabels.empty()) {
		klabels.resize(sz, -1);
	}
	//--------------------------------------------------
	if(0)//LAB
	{
		DoRGBtoLABConversion(ubuff, m_lvec, m_avec, m_bvec);
	}
	else//RGB
	{
		m_lvec = new double[sz]; m_avec = new double[sz]; m_bvec = new double[sz];
		for( int i = 0; i < sz; i++ )
		{
			m_lvec[i] = ubuff[i] >> 16 & 0xff;
			m_avec[i] = ubuff[i] >>  8 & 0xff;
			m_bvec[i] = ubuff[i]       & 0xff;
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
			slicpoints.push_back(p);
		}
	}
	//-----------------------------------------------

	bool perturbseeds(true);
	vector<double> edgemag(0);
	if(perturbseeds) DetectLabEdges(m_lvec, m_avec, m_bvec, m_width, m_height, edgemag);
	GetLABXYSeeds_ForGivenKPrague(slicpoints, K, perturbseeds, edgemag);

	int STEP = sqrt(double(sz)/double(K)) + 2.0;//adding a small value in the even the STEP size is too small.
	//PerformSuperpixelSLIC(kseedsl, kseedsa, kseedsb, kseedsx, kseedsy, klabels, STEP, edgemag, m);
	PerformSuperpixelSegmentation_VariableSandMPrague(slicpoints,klabels,STEP,10);
	numlabels = centroids.size();

	int* nlabels = new int[sz];
	EnforceLabelConnectivity(klabels, m_width, m_height, nlabels, numlabels, K);
	{for(int i = 0; i < sz; i++ ) klabels[i] = nlabels[i];}
	if(nlabels) delete [] nlabels;
}