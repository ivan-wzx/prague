#include <vector>
#include <omp.h>
#include "ObjectMeasure.h"

#include <pcl/surface/convex_hull.h>
#include <pcl/surface/impl/convex_hull.hpp>

using namespace std;
using namespace Eigen;

float randf(float a, float b) {
	return ((float)rand()/(float)RAND_MAX)*(b-a)+a;
}


Vector3f scoreBoundaryProperty(cv::Mat &rgb, cv::Mat &mask_in, int width, int height,
							pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, pcl::PointCloud<pcl::Normal>::Ptr pNormal)
{
	cv::Mat maskEdge, gray, mask;
	float lowThreshold = 50;
	int k = 5;
	cv::cvtColor(rgb, gray, CV_RGB2GRAY);
	gray.convertTo(gray, CV_32F);
	cv::cvtColor(mask_in, mask, CV_RGB2GRAY);
	cv::Canny(mask, maskEdge, lowThreshold, lowThreshold * 3);
	mask.convertTo(mask, CV_32S);
	//cv::imshow("mask edge", maskEdge);
	//cv::waitKey(1);
	
	int edge_count = 0;
	float diff_text = 0, diff_centroid = 0, diff_normal = 0;
	for (int u=0; u<height; u++) {
		for (int v=0; v<width; v++) {
			if (maskEdge.at<unsigned char>(u,v) == 0) continue;
			edge_count++;
			int startu = u - k < 0 ? 0 : u - k;
			int endu = u + k > height ? height : u + k;
			int startv = v - k < 0 ? 0 : v - k;
			int endv = v + k > width ? width : v + k;

			int textin = 0, textout = 0;
			Vector3f centroid_in(0,0,0), centroid_out(0,0,0), normal_in(0,0,0), normal_out(0,0,0);
			int count_in = 0, count_out = 0;
			for (int i = startu; i < endu; i++ ) {
				for (int j = startv; j < endv; j++) {
					int index = i * width + j;
					if (mask.at<int>(i,j)==0) { 
						textout += gray.at<float>(i,j);
						centroid_out(0) += cloud->points[index].x;
						centroid_out(1) += cloud->points[index].y;
						centroid_out(2) += cloud->points[index].z;
						normal_out(0) += pNormal->points[index].normal_x;
						normal_out(1) += pNormal->points[index].normal_y;
						normal_out(2) += pNormal->points[index].normal_z;
						count_out++;
					}
					else {
						textin += gray.at<float>(i,j);
						centroid_in(0) += cloud->points[index].x;
						centroid_in(1) += cloud->points[index].y;
						centroid_in(2) += cloud->points[index].z;
						normal_in(0) += pNormal->points[index].normal_x;
						normal_in(1) += pNormal->points[index].normal_y;
						normal_in(2) += pNormal->points[index].normal_z;
						count_in++;
					}
				}
			}
			if (count_out == 0 || count_in == 0)
				continue;
			if (count_out > 0) {
				textout /= count_out;
				centroid_out /= count_out;
				normal_out /= count_out;
			}
			if (count_in > 0) {
				textin /= count_in;
				centroid_in /= count_in;
				normal_in /= count_in;
			}
			int textdiff= textout - textin;
			if (textdiff < 0) textdiff = -textdiff;
			diff_text += textdiff;
			diff_centroid += (centroid_in - centroid_out).norm();
			if (normal_in.norm()!=0) normal_in.normalize();
			if (normal_out.norm()!=0) normal_out.normalize();
			if ((centroid_out - centroid_in).dot(normal_out) > 0)
				diff_normal += (1 - normal_in.dot(normal_out)) * (1 - normal_in.dot(normal_out));
			else
				diff_normal += (1 - normal_in.dot(normal_out));
		}
	}
	diff_text /= edge_count;
	diff_centroid /= edge_count;
	diff_normal /= edge_count;
	Vector3f result;
	result(0) = diff_text; result(1) = diff_centroid; result(2) = diff_normal;
	return result;
}


// Projects local points to tangent plane of every point and is high when
// there is a lot of mass in all directions around a point. i.e. 
// entropy is high of the angle distribution histogram of surrounding mass in 
// the local 2D coordinate system.
float scoreSmoothness(Cloud_t::Ptr cloud, Cloud_t::Ptr cloud_filtered, NormalCloud_t::Ptr ncloud, float NNradius, int NUMBINS) {

	Tree_t nntree;
	nntree.setInputCloud(cloud);
	int N= cloud_filtered->points.size();
	vector<int> ix;   // kNN index
	vector<float> dd;   // kNN distance
	float Hs=0.0;

	for(int i=0;i<N;i++) {
		nntree.radiusSearch(cloud_filtered->points[i], NNradius, ix, dd);
		if (ix.size()==0) continue;
		int cur_pt = ix[0];
		// find a vector perpendicular to n1 by orthogonalizing
		Vector3f n1(ncloud->points[cur_pt].normal_x, ncloud->points[cur_pt].normal_y, ncloud->points[cur_pt].normal_z);
		//Normal_t &n1= ncloud->points[i];
		if (n1(0)==0 && n1(1)==0 && n1(2)==0)
			continue;
		Vector3f n2;
		if (n1(0) == 0.5 && n1(1) == 0.5 && n1(2) == 0.5) {
			n2(0) = -0.5;
			n2(1) = 0.5;
			n2(2) = 0.5;
		}
		else {
			n2(0) = 0.5;
			n2(1) = 0.5;
			n2(2) = 0.5;
		}
		//Normal_t n2(0.5, 0.5, 0.5);
		float dot= n1.dot(n2); //n1.normal_x*n2.normal_x + n1.normal_y*n2.normal_y + n1.normal_z*n2.normal_z;
		n2 = n2 - dot * n1;
		//n2.normal_x=n2.normal_x-dot*n1.normal_x;
		//n2.normal_y=n2.normal_y-dot*n1.normal_y;
		//n2.normal_z=n2.normal_z-dot*n1.normal_z;

		// normalize the orthogonal vector
		//float ddd = sqrt(n2.normal_x*n2.normal_x + n2.normal_y*n2.normal_y + n2.normal_z*n2.normal_z);
		//n2.normal_x/=ddd; n2.normal_y/=ddd; n2.normal_z/=ddd; 
		if (n2.norm()!=0) n2.normalize();
		else
			continue;

		// find the second vector using cross product
		Vector3f n3 = n1.cross(n2);
		//Normal_t n3;
		//n3.normal_x= n1.normal_y*n2.normal_z - n1.normal_z*n2.normal_y;
		//n3.normal_y= n1.normal_z*n2.normal_x - n1.normal_x*n2.normal_z;
		//n3.normal_z= n1.normal_x*n2.normal_y - n1.normal_y*n2.normal_x;

		Point_t &p1= cloud->points[cur_pt];
		vector<float> bins(NUMBINS, 1.0);
		float binsum= NUMBINS;
		//nntree.radiusSearch(i, NNradius, ix, dd);
#pragma omp parallel for
		for(int j=1;j<ix.size();j++) {
			if(ix[j]==cur_pt) continue;
			Point_t &p2= cloud->points[ix[j]];
			float a= p2.x-p1.x;
			float b= p2.y-p1.y;
			float c= p2.z-p1.z;
			//float d= sqrt(a*a+b*b+c*c);
			//a/=d;b/=d;c/=d;
			Vector3f tmp(a,b,c);
			if (tmp.norm()!=0) tmp.normalize();

			float dot1= n2.dot(tmp); //n2.normal_x*a + n2.normal_y*b + n2.normal_z*c;
			float dot2= n3.dot(tmp); //n3.normal_x*a + n3.normal_y*b + n3.normal_z*c;
			float theta= (atan2(dot1, dot2) + M_PI)/2.0/M_PI; // angle in range 0->1

			int binid= (int)((theta-0.001)*NUMBINS); // subbing 0.001 is an ugly hack but that's ok. It prevents binid=NUMBINS
#pragma omp critical
			{
				bins[binid] += 1.0;
				binsum += 1.0;
			}
		}

		float H=0.0;
		for(int j=0;j<NUMBINS;j++) bins[j]/=binsum;
		for(int j=0;j<NUMBINS;j++) {
			H -= bins[j]*log(bins[j]);
		}
		Hs += H;
	}
	return Hs/N; // high entropy = good.
}

// global convexity: the convex hull should be a good approximation of the segment
float scoreGlobalConvexity(Cloud_t::Ptr cloud, float NNradius) {

	pcl::ConvexHull<Point_t> chull;
	chull.setInputCloud(cloud);
	chull.setDimension(3);
	vector<pcl::Vertices> polygons;
	Cloud_t::Ptr hull (new Cloud_t);
	chull.reconstruct(*hull, polygons);

	// make a full Mesh_t out of it
	Mesh_t::Ptr m (new Mesh_t);
	m->polygons= polygons;
	pcl::toPCLPointCloud2(*hull, m->cloud);

	// subdivide it 
	// 0.01 is not really a free parameter. The smaller the better and 1.5cm is reasonable.
	Mesh_t::Ptr msub= mesh_subdivide_recursive(m, NNradius, cloud->points.size()*5); 
	Cloud_t::Ptr verts(new Cloud_t);
	pcl::fromPCLPointCloud2(msub->cloud, *verts);

	// calculate alignment from object to hull
	float overlap= cloudAlignmentScoreDense(cloud, verts);
	return overlap / NNradius;
}

// objects are usually composed of many locally convex regions
float scoreLocalConvexity(Cloud_t::Ptr cloud, Cloud_t::Ptr cloud_filtered, NormalCloud_t::Ptr ncloud, float NNradius) {

	Tree_t nntree;
	nntree.setInputCloud(cloud);
	int N= cloud_filtered->points.size();
	vector<int> ix;
	vector<float> dd;
	float score= 0.0;
	for(int i=0;i<N;i++) {
		nntree.radiusSearch(cloud_filtered->points[i], NNradius, ix, dd);
		if (ix.size() == 0) continue;
		int cur_pt = ix[0];
		Normal_t &n1= ncloud->points[cur_pt];
		Point_t &p1= cloud->points[cur_pt];
		float dots= 0.0;
		int nc=0;
#pragma omp parallel for
		for(int j=1;j<ix.size();j++) {
			if(ix[j]==cur_pt) continue;
			Normal_t &n2= ncloud->points[ix[j]];
			Point_t &p2= cloud->points[ix[j]];

			float dot= n1.normal_x*n2.normal_x + n1.normal_y*n2.normal_y + n1.normal_z*n2.normal_z;

			float a= p2.x-p1.x;
			float b= p2.y-p1.y;
			float c= p2.z-p1.z;
			float d= sqrt(a*a+b*b+c*c);
			a/=d;b/=d;c/=d;
			float dot2= n2.normal_x*a + n2.normal_y*b + n2.normal_z*c;
#pragma omp critical
			{
				if(dot2>0.0) nc++;
			}
		}
		score += (1.0*nc)/ix.size();
	}
	return score/N; 
}



// just return mean of distances from points in cloud1 to their nearest neighbors in cloud2 
float cloudAlignmentScoreDense(const Cloud_t::Ptr &cloud1, const Cloud_t::Ptr &cloud2) {

	vector<int> ix;
	vector<float> dd;
	Tree_t nntree;
	nntree.setInputCloud(cloud2);
	int N= cloud1->points.size();
	float accum=0;
	for(int i=0;i<N;i++) {
		nntree.nearestKSearch(cloud1->points[i], 1, ix, dd);
		accum += sqrt(dd[0]);
	}
	return accum/N;

}

Mesh_t::Ptr mesh_subdivide( const Mesh_t::ConstPtr &mesh, float thr) {

	// make a replicate for our new mesh
	Mesh_t::Ptr meshout(new Mesh_t);
	*meshout= *mesh;

	// unfold mesh, which is stored as ros message
	Cloud_t::Ptr pcl_cloud (new Cloud_t);
	pcl::fromPCLPointCloud2( mesh->cloud, *pcl_cloud );
	vector<pcl::Vertices> toadd;
	int processed= 0;
	for(size_t i=0;i<mesh->polygons.size();i++) {

		const pcl::Vertices& v= mesh->polygons[i];

		// Get the 3 points
		Point_t& p1= pcl_cloud->points[v.vertices[0]];
		Point_t& p2= pcl_cloud->points[v.vertices[1]];
		Point_t& p3= pcl_cloud->points[v.vertices[2]];

		// Convert to eigen points
		Vector3d pe1(p1.x,p1.y,p1.z);
		Vector3d pe2(p2.x,p2.y,p2.z);
		Vector3d pe3(p3.x,p3.y,p3.z);

		// Find length of maximal edge
		float l1= (pe1-pe2).norm();
		float l2= (pe2-pe3).norm();
		float l3= (pe3-pe1).norm();
		float maxedge= max(max(l1, l2), l3);
		if(maxedge < thr) continue; // below threshold, let's not subdivide

		// Find edge points of the polygon
		Vector3d c1= (pe1+pe2)/2;
		Vector3d c2= (pe2+pe3)/2;
		Vector3d c3= (pe1+pe3)/2;

		//Vector3d vcenter= (pe1 + pe2 + pe3)/3.0;
		//Point_t pcenter( vcenter[0], vcenter[1], vcenter[2] );

		// Subdivide this polygon

		pcl::Vertices pnew;
		pnew.vertices.resize(3);

		int dontadd= -1;
		size_t n1,n2;
		// find indices of largest 2 edges
		if(l3<=l1 && l3<=l2) { 
			Point_t pt1; pt1.x = c1[0]; pt1.y = c1[1]; pt1.z = c1[2];
			Point_t pt2; pt2.x = c2[0]; pt2.y = c2[1]; pt2.z = c2[2];
#ifdef USE_COLOR
			pt1.rgb = blend_colors(p1.rgb, p2.rgb);
			pt2.rgb = blend_colors(p2.rgb, p3.rgb);
#endif
			pcl_cloud->points.push_back(pt1);  
			pcl_cloud->points.push_back(pt2);
			n1= pcl_cloud->points.size() - 2;
			n2= pcl_cloud->points.size() - 1;

			pnew.vertices[0]= v.vertices[0];
			pnew.vertices[1]= v.vertices[2];
			pnew.vertices[2]= n2;

			dontadd= 2;
		}
		else if(l2<=l1 && l2<=l3) { 
			Point_t pt1; pt1.x = c3[0]; pt1.y = c3[1]; pt1.z = c3[2];
			Point_t pt2; pt2.x = c1[0]; pt2.y = c1[1]; pt2.z = c1[2];
#ifdef USE_COLOR
			pt1.rgb = blend_colors(p1.rgb, p3.rgb);
			pt2.rgb = blend_colors(p1.rgb, p2.rgb);
#endif
			pcl_cloud->points.push_back(pt1);
			pcl_cloud->points.push_back(pt2);        
			n1= pcl_cloud->points.size() - 2;
			n2= pcl_cloud->points.size() - 1;

			pnew.vertices[0]= v.vertices[2];
			pnew.vertices[1]= v.vertices[1];
			pnew.vertices[2]= n2;

			dontadd= 1;
		}
		else{ //if(l1<=l2 && l1<=l3) { 
			Point_t pt1; pt1.x = c2[0]; pt1.y = c2[1]; pt1.z = c2[2];
			Point_t pt2; pt2.x = c3[0]; pt2.y = c3[1]; pt2.z = c3[2];
#ifdef USE_COLOR
			pt1.rgb = blend_colors(p2.rgb, p3.rgb);
			pt2.rgb = blend_colors(p1.rgb, p3.rgb);
#endif
			pcl_cloud->points.push_back(pt1);
			pcl_cloud->points.push_back(pt2);        
			n1= pcl_cloud->points.size() - 2;
			n2= pcl_cloud->points.size() - 1;

			pnew.vertices[0]= v.vertices[1];
			pnew.vertices[1]= v.vertices[0];
			pnew.vertices[2]= n2;

			dontadd= 0;
		}

		//overwrite one polygon
		meshout->polygons[i]= pnew;

		// add other polygons to our toadd vector
		for(size_t j=0;j<3;j++) {
			if(j == dontadd) continue;
			pnew.vertices[0]= v.vertices[j];
			pnew.vertices[1]= n1;
			pnew.vertices[2]= n2;
			toadd.push_back(pnew);
		}

		processed++;
	} 
	//printf("Subdivided total of %d/%d meshes.\n", processed, mesh->polygons.size());

	//add all new polygons in toadd to mesh->polygons
	//meshout->polygons.insert(meshout->polygons.end(), toadd.begin(), toadd.end());
	for(size_t k=0;k<toadd.size();k++) meshout->polygons.push_back(toadd[k]);

	//printf("Old #polygons = %d, New #polygons = %d.\n", mesh->polygons.size(), meshout->polygons.size());

	// Also copy over the new cloud of points to new mesh
	pcl_cloud->width= pcl_cloud->points.size();
	pcl_cloud->height= 1;
	pcl::toPCLPointCloud2( *pcl_cloud, meshout->cloud );
	return meshout;

}


Mesh_t::Ptr mesh_subdivide_recursive( const Mesh_t::ConstPtr &mesh, float thr, int num_ori) {
	Mesh_t::Ptr mesh2(new Mesh_t);
	*mesh2= *mesh;
	while(true) {
		int num_before= mesh2->polygons.size();
		mesh2= mesh_subdivide(mesh2, thr);
		int num_after= mesh2->polygons.size(); 
		if (num_after==num_before) return mesh2;
		if (num_after>num_ori*1.5) return mesh2;
	}
}
