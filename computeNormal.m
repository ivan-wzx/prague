
d_raw = imread(depthfile);
depth = depthRaw2m(d_raw);

% convert depth to point cloud
[pcloud,distance] = depthToCloud(depth);

% replace nan with 0
x= pcloud(:,:,1);
x(isnan(x)) = 0;
pcloud(:,:,1) = x;
y= pcloud(:,:,2);
y(isnan(y)) = 0;
pcloud(:,:,2) = y;
z= pcloud(:,:,3);
z(isnan(z)) = 0;
pcloud(:,:,3) = z;

% compute the normal for the point cloud
mesh = computeNeighbors(pcloud, 40);