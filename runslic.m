
d_raw = imread('frame_1188_d.png');

depth = depthRaw2m(d_raw);

% convert the depth to 3 channel - by replicate the image and scale it to
% 0-255
[h,w] = size(depth);
depth3ch = zeros(h,w,3);
depth3ch(:,:,1) = depth / max(depth(:)) * 255;
depth3ch(:,:,2) = depth / max(depth(:)) * 255;
depth3ch(:,:,3) = depth / max(depth(:)) * 255;

seg = vl_slic(single(depth3ch),25,30);

%% visualize the segmentation result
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
seg_visualization = depth + boundary;
imshow(seg_visualization);