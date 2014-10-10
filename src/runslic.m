function [seg,vis] = runslic(rgbfile,depthfile)
% Takes the depth file name as input and do SLIC segmentation on 1)the raw
% depth image and 2)the XYZ point cloud build from the depth image 
%
% Also run SLIC on rgb image.
% Function depthToCloud.m is from the UW-RGBD dataset toolbox

%% run slic on rgb
rgb = imread(rgbfile);
seg_rgb = vl_slic(single(rgb),25,500);
vis = segBoundary(rgb,seg_rgb);

%%
d_raw = imread(depthfile);
depth = depthRaw2m(d_raw);

%% run slic on raw depth
% convert the depth to 3 channel - by replicate the image and scale it to
% 0-255
[h,w] = size(depth);
depth3ch = zeros(h,w,3);
depth3ch(:,:,1) = depth / max(depth(:)) * 255;
depth3ch(:,:,2) = 0; %depth / max(depth(:)) * 255;
depth3ch(:,:,3) = 0; %depth / max(depth(:)) * 255;

seg = vl_slic(single(depth3ch),15,20);
vis = segBoundary(rgb,seg);
    
%% run slic on point cloud(XYZ) from depth
[pcloud, distance] = depthToCloud(depth);
x = pcloud(:,:,1);
y = pcloud(:,:,2);
z = pcloud(:,:,3);
pcloud(:,:,1) = pcloud(:,:,1) - min(x(:));
pcloud(:,:,2) = pcloud(:,:,2) - min(y(:));
pcloud(:,:,3) = pcloud(:,:,3) - min(z(:));
pcloud_ = pcloud / max(distance(:)) * 255;
seg_xyz = vl_slic(single(pcloud_), 15, 20);
vis_xyz = segBoundary(rgb,seg_xyz);

end

%% visualize the segmentation result
function vis = segBoundary(orig,seg)

boundary = zeros(size(seg));
    for i=1:size(seg,1)
        for j=1:size(seg,2)
        if i+1<size(seg,1) && seg(i+1,j)~=seg(i,j)
            boundary(i,j) = 1;
        end
        if j+1<size(seg,2) && seg(i,j+1)~=seg(i,j)
            boundary(i,j) = 1;
        end
    end
    end
boundary = uint8(boundary);
if size(orig,3)==3
    vis = orig;
    singleChannel = vis(:,:,1);
    vis(:,:,1) = vis(:,:,1) + boundary * max(singleChannel(:));
    vis(:,:,2) = vis(:,:,2) + boundary * max(singleChannel(:));
    vis(:,:,3) = vis(:,:,3) + boundary * max(singleChannel(:));
else
    vis = double(orig) + boundary * max(double(orig(:)));
end
imshow(vis);
end