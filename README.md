# Prague

## SLIC - Matlab source code 

Inside the src folder is a simple framework for rgbd segmentation using the matlab SLIC interface inside the vl_feat toolbox. There's also a mex file computing the knn and normals for the structured 3d input (from depth image).

## C++ project of SLIC

Inside the seg_ivan folder is a c++ project for the modified version of the SLIC algorithm. It only contains all the source files and a cmake file. So you can easily compile it either under linux or generate a VS project in windows platform.
