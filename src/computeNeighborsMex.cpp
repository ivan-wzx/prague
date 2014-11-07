
/* Original code from the osaka2 repository
 * modified by ivan -
 *  1) disabled some c++11 feature for easier compilation;
 *  2) disabled multi-threading support under win32;
 *  3) the input is changed to structured 3d point, generated from a depth image.
 *  4) generate the normals for each point besides nearest point index
 * To support openMP, please compile with:
 * mex computeNeighborsMex.cpp CXXFLAGS="\$CXXFLAGS -fopenmp" LDFLAGS="\$LDFLAGS -fopenmp"
 */

#include "mex.h"
#include <cmath>
#include <cstdlib>
#include <vector>
#include <algorithm>
#include <string>

#include "omp.h"
#include <eigen3/Eigen/Dense>

double dist(const double *x1, const double *x2, const double *y1, const double *y2, const double *z1, const double *z2) {
    return sqrt((x1[0] - x2[0]) * (x1[0] - x2[0]) +
            (y1[0] - y2[0]) * (y1[0] - y2[0]) +
            (z1[0] - z2[0]) * (z1[0] - z2[0]));
}

struct distPair {
    int idx, idy;
    float dist;
    distPair(): idx(0), idy(0), dist(0) {}
    distPair(int i, int j, float d): idx(i), idy(j), dist(d) {}
};

bool compareDistPair(const distPair &p1, const distPair &p2) {
    return p1.dist < p2.dist;
}

using namespace std;
using namespace Eigen;

// [nb, normals] = ComputeNeighbors(v, k)
void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
    if (nrhs != 4 || nlhs != 2)
        mexErrMsgTxt("Wrong number of parameters. [nb, normals] = ComputeNeighbors(vx, vy, vz, k);");
    
    // parse the input
#define VX_IN prhs[0]
#define VY_IN prhs[1]
#define VZ_IN prhs[2]
#define K_IN prhs[3]
#define N_OUT plhs[0]
#define NM_OUT plhs[1]
    
    //if (mxGetM(V_IN) != 3)
    //    mexErrMsgTxt("v must have 3 rows.");
    int m = mxGetM(VX_IN), n = mxGetN(VX_IN);
    int k = mxGetScalar(K_IN);
    mexPrintf("m: %d, n: %d\n", m, n);

    // allocate the output memory
    vector<int> dim;
    dim.push_back(m*n);
    N_OUT = mxCreateCellArray(1, &dim[0]);
	NM_OUT = mxCreateDoubleMatrix(3, m*n, mxREAL);
    double *pNormals = mxGetPr(NM_OUT);
    
    // compute neighbors
    const double *pvx = mxGetPr(VX_IN);
    const double *pvy = mxGetPr(VY_IN);
    const double *pvz = mxGetPr(VZ_IN);
    
    int index = 0;
#pragma omp parallel for
    for (int v = 0; v < n; v++) {
        int startv = v - k >= 0 ? v - k : 0;
        int endv = v + k < n ? v + k : n;
        
        for (int u = 0 ; u < m; u++) {
            int startu = u - k >= 0 ? u - k : 0;
            int endu = u + k < m ? u + k : m;
            vector<distPair> dists((endu-startu)*(endv-startv));
            int ind = 0;
            for (int i = startu; i < endu; i++) {
                for (int j = startv; j < endv; j++) {
                    // MATLAB's storage is column-major
                    dists[ind++] = distPair(i + 1, j + 1, dist(pvx + u + v * m, pvx + i + j * m,
                            pvy + u + v * m, pvy + i + j * m, pvz + u + v * m, pvz + i + j * m));
                }
            }

            // special case when the pixel is void as (0,0,0)
            if (pvx[u+v*m]==0 && pvy[u+v*m]==0 && pvz[u+v*m]==0) {
#pragma omp critical
                {
                mxArray *nns = mxCreateDoubleMatrix(2, 1, mxREAL);
                double *pNns = mxGetPr(nns);
                pNns[0] = 0;
                pNns[1] = 0;
                mxSetCell(N_OUT, v*m+u, nns);
				index++;
                }
                continue;
            }
            
            sort(dists.begin(), dists.end(), compareDistPair);
#pragma omp critical
            {
                size_t kEnd = k; //vn < k ? vn : k;
                mxArray *nns = mxCreateDoubleMatrix(2, kEnd, mxREAL);
                double *pNns = mxGetPr(nns);
                for (int kk = 0; kk < kEnd; kk++) {
                    pNns[kk*2] = dists[kk].idx;
                    pNns[kk*2+1] = dists[kk].idy;
                }
                mxSetCell(N_OUT, v*m+u, nns);
				index++;
            }
            
            // compute the normal
            size_t kEnd = dists.size() < 2*k ? dists.size() : 2*k;
            MatrixXf np(kEnd/2,3);
            for (int kk = 0; kk < kEnd; kk=kk+2) {
                int id = dists[kk].idx - 1 + (dists[kk].idy - 1) * m;
                np(kk/2,0) = pvx[id];
                np(kk/2,1) = pvy[id];
                np(kk/2,2) = pvz[id];
            }
            MatrixXf centered_np = np; //.rowwise() - np.colwise().mean();
			MatrixXf np_cov = centered_np.adjoint() * centered_np;
			SelfAdjointEigenSolver<MatrixXf> np_eig(np_cov);
            Vector3f normal = np_eig.eigenvectors().col(2);
            Vector3f pt = np.colwise().mean();
            if (normal.dot(-pt) < 0) // adjust the direction assume the viewpoint is always (0,0,0)
                normal = -normal;
            #pragma omp critical
            {
            if (normal(0)==normal(0) && normal(1)==normal(1) && normal(2)==normal(2)) { // check for nan
                int id = v * m + u;
                pNormals[id * 3] = normal(0);
                pNormals[id * 3 + 1] = normal(1);
                pNormals[id * 3 + 2] = normal(2);
            }
            }
            
            if (!(index % 5000)) {
                mexPrintf("%d/%d\n", index, m*n);
                //mexEvalString("drawnow");
            }
        }
    }
    
    return;
}
